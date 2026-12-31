#include "actors.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

#include <components/esm3/esmreader.hpp>
#include <components/esm3/esmwriter.hpp>

#include <components/debug/debuglog.hpp>
#include <components/misc/mathutil.hpp>
#include <components/misc/resourcehelpers.hpp>
#include <components/misc/rng.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/settings/values.hpp>

#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadgmst.hpp>
#include <components/esm3/loadmgef.hpp>
#include <components/esm3/loadstat.hpp>
#include <components/esm3/loadweap.hpp>

#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/inventorystore.hpp"
#include "../mwworld/player.hpp"
#include "../mwworld/scene.hpp"
#include "../mwworld/worldmodel.hpp"

#include "../mwbase/dialoguemanager.hpp"
#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/soundmanager.hpp"
#include "../mwbase/statemanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwmechanics/aibreathe.hpp"
#include "../mwmechanics/difficultyscaling.hpp"

#include "../mwphysics/playerkinetics.hpp"

#include "../mwrender/animation.hpp"
#include "../mwrender/vismask.hpp"
#include "../mwrender/weaponactoranimation.hpp"

#include "../mwsound/constants.hpp"

#include "actor.hpp"
#include "actorutil.hpp"
#include "aicombat.hpp"
#include "brutaloptions.hpp"
#include "combat.hpp"
#include "aicombataction.hpp"
#include "aifollow.hpp"
#include "aipursue.hpp"
#include "aiwander.hpp"
#include "aiyield.hpp"
#include "attacktype.hpp"
#include "character.hpp"
#include "combat.hpp"
#include "creaturestats.hpp"
#include "greetingstate.hpp"
#include "movement.hpp"
#include "npcapproach.hpp"
#include "npcstats.hpp"
#include "spelleffects.hpp"
#include "steering.hpp"
#include "summoning.hpp"
#include "weapontype.hpp"

namespace
{

    bool isConscious(const MWWorld::Ptr& ptr)
    {
        const MWMechanics::CreatureStats& stats = ptr.getClass().getCreatureStats(ptr);
        return !stats.isDead() && !stats.getKnockedDown();
    }

    bool isCommanded(const MWWorld::Ptr& actor)
    {
        const auto& actorClass = actor.getClass();
        const auto& stats = actorClass.getCreatureStats(actor);
        const bool isActorNpc = actorClass.isNpc();
        const auto level = stats.getLevel();
        for (const auto& params : stats.getActiveSpells())
        {
            for (const auto& effect : params.getEffects())
            {
                if (((effect.mEffectId == ESM::MagicEffect::CommandHumanoid && isActorNpc)
                        || (effect.mEffectId == ESM::MagicEffect::CommandCreature && !isActorNpc))
                    && effect.mMagnitude >= level)
                    return true;
            }
        }
        return false;
    }

    // Check for command effects having ended and remove package if necessary
    void adjustCommandedActor(const MWWorld::Ptr& actor)
    {
        if (isCommanded(actor))
            return;

        MWMechanics::CreatureStats& stats = actor.getClass().getCreatureStats(actor);

        stats.getAiSequence().erasePackageIf([](auto& entry) {
            if (entry->getTypeId() == MWMechanics::AiPackageTypeId::Follow
                && static_cast<const MWMechanics::AiFollow*>(entry.get())->isCommanded())
            {
                return true;
            }
            return false;
        });
    }

    std::pair<float, float> getRestorationPerHourOfSleep(const MWWorld::Ptr& ptr)
    {
        const MWMechanics::CreatureStats& stats = ptr.getClass().getCreatureStats(ptr);
        const MWWorld::Store<ESM::GameSetting>& settings
            = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();

        const float endurance = stats.getAttribute(ESM::Attribute::Endurance).getModified();
        const float health = 0.1f * endurance;

        static const float fRestMagicMult = settings.find("fRestMagicMult")->mValue.getFloat();
        const float magicka = fRestMagicMult * stats.getAttribute(ESM::Attribute::Intelligence).getModified();

        return { health, magicka };
    }

    template <class T>
    void forEachFollowingPackage(
        const std::list<MWMechanics::Actor>& actors, const MWWorld::Ptr& actorPtr, const MWWorld::Ptr& player, T&& func)
    {
        for (const MWMechanics::Actor& actor : actors)
        {
            if (actor.isInvalid())
                continue;
            const MWWorld::Ptr& iteratedActor = actor.getPtr();
            if (iteratedActor == player || iteratedActor == actorPtr)
                continue;

            const MWMechanics::CreatureStats& stats = iteratedActor.getClass().getCreatureStats(iteratedActor);
            if (stats.isDead())
                continue;

            // An actor counts as following if AiFollow is the current AiPackage,
            // or there are only Combat and Wander packages before the AiFollow package
            for (const auto& package : stats.getAiSequence())
            {
                if (!func(actor, package))
                    break;
            }
        }
    }

    float getStuntedMagickaDuration(const MWWorld::Ptr& actor)
    {
        float remainingTime = 0.f;
        for (const auto& params : actor.getClass().getCreatureStats(actor).getActiveSpells())
        {
            for (const auto& effect : params.getEffects())
            {
                if (effect.mEffectId == ESM::MagicEffect::StuntedMagicka)
                {
                    if (effect.mDuration == -1.f)
                        return -1.f;
                    remainingTime = std::max(remainingTime, effect.mTimeLeft);
                }
            }
        }
        return remainingTime;
    }

    void soulTrap(const MWWorld::Ptr& creature)
    {
        const auto& stats = creature.getClass().getCreatureStats(creature);
        if (!stats.getMagicEffects().getOrDefault(ESM::MagicEffect::Soultrap).getMagnitude())
            return;
        const int creatureSoulValue = creature.get<ESM::Creature>()->mBase->mData.mSoul;
        if (creatureSoulValue == 0)
            return;
        MWBase::World* const world = MWBase::Environment::get().getWorld();
        static const float fSoulgemMult
            = world->getStore().get<ESM::GameSetting>().find("fSoulgemMult")->mValue.getFloat();
        for (const auto& params : stats.getActiveSpells())
        {
            for (const auto& effect : params.getEffects())
            {
                if (effect.mEffectId != ESM::MagicEffect::Soultrap || effect.mMagnitude <= 0.f)
                    continue;
                MWWorld::Ptr caster = MWBase::Environment::get().getWorldModel()->getPtr(params.getCaster());
                if (caster.isEmpty() || !caster.getClass().isActor())
                    continue;

                // Use the smallest soulgem that is large enough to hold the soul
                MWWorld::ContainerStore& container = caster.getClass().getContainerStore(caster);
                MWWorld::ContainerStoreIterator gem = container.end();
                float gemCapacity = std::numeric_limits<float>::max();
                for (auto it = container.begin(MWWorld::ContainerStore::Type_Miscellaneous); it != container.end();
                     ++it)
                {
                    if (it->getClass().isSoulGem(*it))
                    {
                        float thisGemCapacity = it->get<ESM::Miscellaneous>()->mBase->mData.mValue * fSoulgemMult;
                        if (thisGemCapacity >= creatureSoulValue && thisGemCapacity < gemCapacity
                            && it->getCellRef().getSoul().empty())
                        {
                            gem = it;
                            gemCapacity = thisGemCapacity;
                        }
                    }
                }

                if (gem == container.end())
                    continue;

                // Set the soul on just one of the gems, not the whole stack
                gem->getContainerStore()->unstack(*gem);
                gem->getCellRef().setSoul(creature.getCellRef().getRefId());

                // Restack the gem with other gems with the same soul
                gem->getContainerStore()->restack(*gem);

                if (caster == MWMechanics::getPlayer())
                    MWBase::Environment::get().getWindowManager()->messageBox("#{sSoultrapSuccess}");

                const ESM::Static* const fx
                    = world->getStore().get<ESM::Static>().search(ESM::RefId::stringRefId("VFX_Soul_Trap"));
                if (fx != nullptr)
                    world->spawnEffect(Misc::ResourceHelpers::correctMeshPath(fx->mModel.getNormalized()), "",
                        creature.getRefData().getPosition().asVec3());

                MWBase::Environment::get().getSoundManager()->playSound3D(
                    creature.getRefData().getPosition().asVec3(), ESM::RefId::stringRefId("conjuration hit"), 1.f, 1.f);
                return; // remove to get vanilla behaviour
            }
        }
    }

    void removeTemporaryEffects(const MWWorld::Ptr& ptr)
    {
        ptr.getClass().getCreatureStats(ptr).getActiveSpells().unloadActor(ptr);
    }

}

namespace MWMechanics
{
    // Separate path state: a Lua combat overhaul can remove the combat
    // package, change its target or hand navigation back on any frame.
    struct WoundedRetreat
    {
        AiCombat mNavigation{ getPlayer() };
        AiCombatStorage mStorage;
    };

    struct PostCombatPickup
    {
        AiCombat mNavigation{ getPlayer() };
        AiCombatStorage mStorage;
    };

    static constexpr float sUpdateHelloInterval = 0.25f; // How often (in seconds) can the greeting state update

    namespace
    {
        std::string_view attackTypeName(AttackType attackType)
        {
            switch (attackType)
            {
                case AttackType::NoAttack:
                case AttackType::Any:
                    return {};
                case AttackType::Chop:
                    return "chop";
                case AttackType::Slash:
                    return "slash";
                case AttackType::Thrust:
                    return "thrust";
            }
            throw std::logic_error("Invalid attack type value: " + std::to_string(static_cast<int>(attackType)));
        }

        float getTimeToDestination(const AiPackage& package, const osg::Vec3f& position, float speed, float duration,
            const osg::Vec3f& halfExtents)
        {
            const auto distanceToNextPathPoint
                = (package.getNextPathPoint(package.getDestination()) - position).length();
            return (distanceToNextPathPoint - package.getNextPathPointTolerance(speed, duration, halfExtents)) / speed;
        }

        void updateHeadTracking(
            const MWWorld::Ptr& ptr, const std::list<Actor>& actors, bool isPlayer, CharacterController& ctrl)
        {
            MWWorld::Ptr headTrackTarget;

            const MWMechanics::CreatureStats& stats = ptr.getClass().getCreatureStats(ptr);
            const bool firstPersonPlayer = isPlayer && MWBase::Environment::get().getWorld()->isFirstPerson();

            // 1. Unconsious actor can not track target
            // 2. Actors in combat and pursue mode do not bother to headtrack anyone except their target
            // 3. Player character does not use headtracking in the 1st-person view
            const auto& actorRefData = ptr.getRefData();
            if (!stats.getKnockedDown() && !firstPersonPlayer && actorRefData.getBaseNode() && ptr.isInCell())
            {
                const bool inCombatOrPursue = stats.getAiSequence().isInCombat() || stats.getAiSequence().isInPursuit();
                static const float fMaxHeadTrackDistance = MWBase::Environment::get()
                                                               .getESMStore()
                                                               ->get<ESM::GameSetting>()
                                                               .find("fMaxHeadTrackDistance")
                                                               ->mValue.getFloat();
                static const float fInteriorHeadTrackMult = MWBase::Environment::get()
                                                                .getESMStore()
                                                                ->get<ESM::GameSetting>()
                                                                .find("fInteriorHeadTrackMult")
                                                                ->mValue.getFloat();
                float maxDistance = fMaxHeadTrackDistance;
                const auto currentCell = ptr.getCell()->getCell();
                if (!currentCell->isExterior() && !(currentCell->isQuasiExterior()))
                    maxDistance *= fInteriorHeadTrackMult;

                const osg::Vec3f position(actorRefData.getPosition().asVec3());
                osg::Vec3f direction = actorRefData.getBaseNode()->getAttitude() * osg::Vec3f(0, 1, 0);
                direction.z() = 0;
                const float maxDistanceSquared = maxDistance * maxDistance;

                if (inCombatOrPursue)
                {
                    const auto target = stats.getAiSequence().getActivePackage().getTarget();
                    if (!target.isEmpty() && target.getClass().isActor()
                        && !target.getClass().getCreatureStats(target).isDead() && !isTargetMagicallyHidden(target)
                        && MWBase::Environment::get().getWorld()->getLOS(ptr, target)
                        && MWBase::Environment::get().getMechanicsManager()->awarenessCheck(target, ptr))
                        headTrackTarget = target;
                }
                else
                {
                    struct Candidate
                    {
                        float mDistanceSquared;
                        MWWorld::Ptr mTarget;
                    };
                    thread_local std::vector<Candidate> candidates;
                    candidates.clear();
                    struct ClearCandidates
                    {
                        std::vector<Candidate>& vec;
                        ~ClearCandidates() { vec.clear(); }
                    } clearCandidates{ candidates };
                    for (const Actor& otherActor : actors)
                    {
                        if (otherActor.isInvalid())
                            continue;
                        const MWWorld::Ptr& target = otherActor.getPtr();
                        if (target == ptr)
                            continue;
                        const osg::Vec3f delta = target.getRefData().getPosition().asVec3() - position;
                        const float distanceSquared = delta.length2();
                        if (distanceSquared > maxDistanceSquared || !(direction * delta > 0))
                            continue;
                        if (!target.getClass().isActor() || target.getClass().getCreatureStats(target).isDead()
                            || isTargetMagicallyHidden(target))
                            continue;
                        candidates.push_back({ distanceSquared, target });
                    }
                    std::stable_sort(candidates.begin(), candidates.end(),
                        [](const Candidate& a, const Candidate& b) { return a.mDistanceSquared < b.mDistanceSquared; });
                    const auto world = MWBase::Environment::get().getWorld();
                    const auto mechanics = MWBase::Environment::get().getMechanicsManager();
                    for (const Candidate& candidate : candidates)
                    {
                        if (world->getLOS(ptr, candidate.mTarget) && mechanics->awarenessCheck(candidate.mTarget, ptr))
                        {
                            headTrackTarget = candidate.mTarget;
                            break;
                        }
                    }
                }
            }

            ctrl.setHeadTrackTarget(headTrackTarget);
        }

        void updateLuaControls(const MWWorld::Ptr& ptr, bool isPlayer, MWBase::LuaManager::ActorControls& controls,
            int externalControlLock = 0)
        {
            Movement& mov = ptr.getClass().getMovementSettings(ptr);
            CreatureStats& stats = ptr.getClass().getCreatureStats(ptr);
            const float speedFactor = isPlayer ? 1.f : mov.mSpeedFactor;
            const osg::Vec2f movement = osg::Vec2f(mov.mPosition[0], mov.mPosition[1]) * speedFactor;
            const float rotationX = mov.mRotation[0];
            const float rotationZ = mov.mRotation[2];
            const bool jump = mov.mPosition[2] == 1;
            const bool runFlag = stats.getMovementFlag(MWMechanics::CreatureStats::Flag_Run);
            const bool sneakFlag = stats.getMovementFlag(MWMechanics::CreatureStats::Flag_Sneak);
            const bool attackingOrSpell = stats.getAttackingOrSpell();
            if (controls.mChanged)
            {
                if (externalControlLock < 2)
                {
                    mov.mPosition[0] = controls.mSideMovement;
                    mov.mPosition[1] = controls.mMovement;
                    if (controls.mJump)
                        mov.mPosition[2] = 1;
                    mov.mRotation[0] = controls.mPitchChange;
                    mov.mRotation[1] = 0;
                    mov.mRotation[2] = controls.mYawChange;
                    mov.mSpeedFactor = osg::Vec2(controls.mMovement, controls.mSideMovement).length();
                    stats.setMovementFlag(MWMechanics::CreatureStats::Flag_Run, controls.mRun);
                    stats.setMovementFlag(MWMechanics::CreatureStats::Flag_Sneak, controls.mSneak);
                }

                if (externalControlLock == 0)
                {
                    stats.setAttackingOrSpell(controls.mUse != AttackType::NoAttack);
                    stats.setAttackType(attackTypeName(controls.mUse));
                }
                else if (externalControlLock < 3 || !stats.mBrutalBlindCombatActive)
                {
                    stats.setAttackingOrSpell(false);
                }

                controls.mChanged = false;
            }
            // For the player we don't need to copy these values to Lua because mwinput doesn't change them.
            // All handling of these player controls was moved from C++ to a built-in Lua script.
            if (!isPlayer)
            {
                controls.mSideMovement = movement.x();
                controls.mMovement = movement.y();
                controls.mJump = jump;
                controls.mRun = runFlag;
                controls.mSneak = sneakFlag;
                if (!attackingOrSpell)
                    controls.mUse = AttackType::NoAttack;
                else if (controls.mUse == AttackType::NoAttack)
                    controls.mUse = AttackType::Any;
            }
            // For the player these controls are still handled by mwinput, so we need to update the values.
            controls.mPitchChange = rotationX;
            controls.mYawChange = rotationZ;
        }
    }

    void Actors::updateActor(const MWWorld::Ptr& ptr, float duration, bool deferFatigue) const
    {
        auto& stats = ptr.getClass().getCreatureStats(ptr);
        if (!stats.isDead() && stats.mBrutalDeferredOnStrikeKill && !stats.mBrutalAdrenalineFinisherVictim)
        {
            // Allow one full frame for Lua HitAction to consume the deferred
            // instant on-strike kill before finalizing it as a safety net.
            if (stats.mBrutalDeferredOnStrikeTicks > 1)
                --stats.mBrutalDeferredOnStrikeTicks;
            else
            {
                stats.mBrutalDeferredOnStrikeKill = false;
                stats.mBrutalDeferredOnStrikeTicks = 0;
                stats.mBrutalDeferredOnStrikeHealth = 0.f;
                const MWWorld::Ptr attacker = std::exchange(stats.mBrutalDeferredOnStrikeAttacker, {}).ptrOrEmpty();
                auto health = stats.getHealth();
                health.setCurrent(0.f);
                stats.setHealth(health);
                attributeLethalMagicKill(ptr, attacker, true);
                // Creatures without a local combat script have no HitAction to
                // attach its melee launch. The deferred kill still needs a
                // native ragdoll after the same two-frame safety interval.
                osg::Vec3f forward(0.f, 1.f, 0.f);
                if (!attacker.isEmpty())
                {
                    const osg::Vec3f delta = ptr.getRefData().getPosition().asVec3()
                        - attacker.getRefData().getPosition().asVec3();
                    forward.set(delta.x(), delta.y(), 0.f);
                    if (forward.normalize() < 1e-3f)
                        forward.set(0.f, 1.f, 0.f);
                }
                startMagicLethalRagdoll(ptr, forward * 180.f + osg::Vec3f(0.f, 0.f, 60.f),
                    getMeleeTorsoPosition(ptr));
                return;
            }
        }
        stats.updateAwareness(duration);
        // magic effects
        adjustMagicEffects(ptr, duration);

        if (!deferFatigue)
            updateFatigue(ptr, duration, false);
    }

    void Actors::playIdleDialogue(const MWWorld::Ptr& actor) const
    {
        if (!actor.getClass().isActor() || actor == getPlayer()
            || MWBase::Environment::get().getSoundManager()->sayActive(actor))
            return;

        const CreatureStats& stats = actor.getClass().getCreatureStats(actor);
        if (stats.getAiSetting(AiSetting::Hello).getModified() == 0)
            return;

        const MWMechanics::AiSequence& seq = stats.getAiSequence();
        if (seq.isInCombat() || seq.hasPackage(AiPackageTypeId::Follow) || seq.hasPackage(AiPackageTypeId::Escort))
            return;

        const osg::Vec3f playerPos(getPlayer().getRefData().getPosition().asVec3());
        const osg::Vec3f actorPos(actor.getRefData().getPosition().asVec3());
        MWBase::World* const world = MWBase::Environment::get().getWorld();
        if (world->isSwimming(actor) || (playerPos - actorPos).length2() >= 3000 * 3000)
            return;

        // Our implementation is not FPS-dependent unlike Morrowind's so it needs to be recalibrated.
        // We chose to use the chance MW would have when run at 60 FPS with the default value of the GMST.
        const float delta = MWBase::Environment::get().getFrameDuration() * 6.f;
        static const float fVoiceIdleOdds
            = world->getStore().get<ESM::GameSetting>().find("fVoiceIdleOdds")->mValue.getFloat();
        if (Misc::Rng::rollProbability(world->getPrng()) * 10000.f < fVoiceIdleOdds * delta
            && world->getLOS(getPlayer(), actor))
            MWBase::Environment::get().getDialogueManager()->say(actor, ESM::RefId::stringRefId("idle"));
    }

    void Actors::updateMovementSpeed(const MWWorld::Ptr& actor) const
    {
        if (Settings::game().mSmoothMovement)
            return;

        const auto& actorClass = actor.getClass();
        const CreatureStats& stats = actorClass.getCreatureStats(actor);
        const MWMechanics::AiSequence& seq = stats.getAiSequence();

        if (!seq.isEmpty() && seq.getActivePackage().useVariableSpeed())
        {
            const osg::Vec3f targetPos = seq.getActivePackage().getDestination();
            const osg::Vec3f actorPos = actor.getRefData().getPosition().asVec3();
            const float distance = (targetPos - actorPos).length();

            constexpr float decelerateDist = 512.f;
            if (distance < decelerateDist)
            {
                const float speedCoef = std::max(0.7f, 0.2f + 0.8f * distance / decelerateDist);
                auto& movement = actorClass.getMovementSettings(actor);
                movement.mPosition[0] *= speedCoef;
                movement.mPosition[1] *= speedCoef;
            }
        }
    }

    void Actors::updateGreetingState(const MWWorld::Ptr& actor, Actor& actorState, bool turnOnly)
    {
        const auto& actorClass = actor.getClass();
        if (!actorClass.isActor() || actor == getPlayer())
            return;

        const CreatureStats& actorStats = actorClass.getCreatureStats(actor);
        const MWMechanics::AiSequence& seq = actorStats.getAiSequence();
        const auto packageId = seq.getTypeId();

        if (seq.isInCombat() || MWBase::Environment::get().getWorld()->isSwimming(actor)
            || (packageId != AiPackageTypeId::Wander && packageId != AiPackageTypeId::Travel
                && packageId != AiPackageTypeId::None))
        {
            actorState.setTurningToPlayer(false);
            actorState.setGreetingTimer(0);
            actorState.setGreetingState(GreetingState::None);
            return;
        }

        // Morrowind plays idle2 non-stop when the actor is greeting the player.
        // It should finish naturally when the greeting ends.
        GreetingState greetingState = actorState.getGreetingState();
        if (greetingState == GreetingState::InProgress && !checkAnimationPlaying(actor, "idle2"))
            playAnimationGroup(actor, "idle2", 0, 1);

        if (Settings::game().mBrutalEnabled && greetingState == GreetingState::InProgress)
        {
            const MWWorld::Ptr player = getPlayer();
            const osg::Vec3f dir = player.getRefData().getPosition().asVec3() - actor.getRefData().getPosition().asVec3();
            if (dir.x() * dir.x() + dir.y() * dir.y() > 1e-4f)
            {
                const float angle = std::atan2(dir.x(), dir.y());
                if (actorState.isTurningToPlayer())
                {
                    actorState.setAngleToPlayer(angle);
                }
                else if (!actorStats.getMovementFlag(CreatureStats::Flag_ForceJump)
                    && !actorStats.getMovementFlag(CreatureStats::Flag_ForceSneak))
                {
                    const double deltaAngle = Misc::normalizeAngle(angle - actor.getRefData().getPosition().rot[2]);
                    const double startThreshold = Settings::game().mSmoothMovement
                        ? osg::DegreesToRadians(60.0)
                        : osg::DegreesToRadians(12.0);
                    if (std::abs(deltaAngle) > startThreshold)
                    {
                        actorState.setAngleToPlayer(angle);
                        actorState.setTurningToPlayer(true);
                    }
                }
            }
        }

        if (actorState.isTurningToPlayer())
        {
            if (!Settings::game().mBrutalEnabled)
            {
                // Reduce the turning animation glitch by using a *HUGE* value of
                // epsilon...  TODO: a proper fix might be in either the physics or the
                // animation subsystem
                if (zTurn(actor, actorState.getAngleToPlayer(), osg::DegreesToRadians(5.f)))
                {
                    actorState.setTurningToPlayer(false);
                }
            }
            else
            {
                const float currentYaw = actor.getRefData().getPosition().rot[2];
                const float diff = static_cast<float>(Misc::normalizeAngle(actorState.getAngleToPlayer() - currentYaw));
                const float absDiff = std::abs(diff);
                if (absDiff < osg::DegreesToRadians(3.f))
                {
                    actorState.setTurningToPlayer(false);
                }
                else
                {
                    const float dt = MWBase::Environment::get().getFrameDuration();
                    const float speedScale = std::clamp(absDiff / osg::DegreesToRadians(35.f), 0.35f, 1.f);
                    const float limit = osg::DegreesToRadians(220.f) * speedScale * dt;
                    auto& movement = actor.getClass().getMovementSettings(actor);
                    movement.mRotation[2] = absDiff > limit ? osg::sign(diff) * limit : diff;
                }
            }
        }

        if (turnOnly)
            return;

        // Play a random voice greeting if the player gets too close
        const auto& gmst = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
        static const int iGreetDistanceMultiplier = gmst.find("iGreetDistanceMultiplier")->mValue.getInteger();
        static const int iGreetDuration = gmst.find("iGreetDuration")->mValue.getInteger();
        static const float fGreetDistanceReset = gmst.find("fGreetDistanceReset")->mValue.getFloat();

        const float helloDistance
            = static_cast<float>(actorStats.getAiSetting(AiSetting::Hello).getModified() * iGreetDistanceMultiplier);

        const MWWorld::Ptr player = getPlayer();
        const osg::Vec3f playerPos(player.getRefData().getPosition().asVec3());
        const osg::Vec3f actorPos(actor.getRefData().getPosition().asVec3());
        const osg::Vec3f dir = playerPos - actorPos;
        const float distSquared = dir.length2();

        int greetingTimer = actorState.getGreetingTimer();
        if (greetingState == GreetingState::None)
        {
            const CreatureStats& playerStats = player.getClass().getCreatureStats(player);
            if (distSquared <= helloDistance * helloDistance && !playerStats.isDead() && !actorStats.isParalyzed()
                && !isTargetMagicallyHidden(player) && MWBase::Environment::get().getWorld()->getLOS(player, actor)
                && MWBase::Environment::get().getMechanicsManager()->awarenessCheck(player, actor))
                greetingTimer++;

            constexpr int initialDelay = 2;
            if (greetingTimer >= initialDelay)
            {
                greetingState = GreetingState::InProgress;
                if (!MWBase::Environment::get().getDialogueManager()->say(actor, ESM::RefId::stringRefId("hello")))
                    greetingState = GreetingState::Done;
                greetingTimer = 0;
            }
        }

        if (greetingState == GreetingState::InProgress)
        {
            greetingTimer++;

            static const int greetDuration = static_cast<int>(iGreetDuration / sUpdateHelloInterval);
            if (greetingTimer <= greetDuration)
                turnActorToFacePlayer(actor, actorState, dir);
            else
            {
                greetingState = GreetingState::Done;
                greetingTimer = 0;
            }
        }

        if (greetingState != GreetingState::None && distSquared >= fGreetDistanceReset * fGreetDistanceReset)
        {
            greetingState = GreetingState::None;
            greetingTimer = 0;
        }

        actorState.setGreetingTimer(greetingTimer);
        actorState.setGreetingState(greetingState);
    }

    void Actors::turnActorToFacePlayer(const MWWorld::Ptr& actor, Actor& actorState, const osg::Vec3f& dir) const
    {
        const CreatureStats& stats = actor.getClass().getCreatureStats(actor);
        if (stats.getMovementFlag(CreatureStats::Flag_ForceJump)
            || stats.getMovementFlag(CreatureStats::Flag_ForceSneak))
            return;

        auto& movementSettings = actor.getClass().getMovementSettings(actor);
        movementSettings.mPosition[1] = 0;
        movementSettings.mPosition[0] = 0;

        if (!actorState.isTurningToPlayer())
        {
            float from = dir.x();
            float to = dir.y();
            float angle = std::atan2(from, to);
            actorState.setAngleToPlayer(angle);
            double deltaAngle = Misc::normalizeAngle(angle - actor.getRefData().getPosition().rot[2]);
            if (!Settings::game().mBrutalEnabled)
            {
                if (!Settings::game().mSmoothMovement || std::abs(deltaAngle) > osg::DegreesToRadians(60.0))
                    actorState.setTurningToPlayer(true);
            }
            else
            {
                const double startThreshold = Settings::game().mSmoothMovement
                    ? osg::DegreesToRadians(60.0)
                    : osg::DegreesToRadians(12.0);
                if (std::abs(deltaAngle) > startThreshold)
                    actorState.setTurningToPlayer(true);
            }
        }
    }

    void Actors::stopCombat(const MWWorld::Ptr& ptr) const
    {
        auto& ai = ptr.getClass().getCreatureStats(ptr).getAiSequence();
        std::vector<MWWorld::Ptr> targets;
        if (ai.getCombatTargets(targets))
        {
            std::set<MWWorld::Ptr> allySet;
            getActorsSidingWith(ptr, allySet);
            std::vector<MWWorld::Ptr> allies(allySet.begin(), allySet.end());
            for (const auto& ally : allies)
                ally.getClass().getCreatureStats(ally).getAiSequence().stopCombat(targets);
            for (const auto& target : targets)
                target.getClass().getCreatureStats(target).getAiSequence().stopCombat(allies);
        }
    }

    void Actors::engageCombat(
        const MWWorld::Ptr& actor1, const MWWorld::Ptr& actor2, SidingCache& cachedAllies, bool againstPlayer) const
    {
        const osg::Vec3f actor1Pos(actor1.getRefData().getPosition().asVec3());
        const osg::Vec3f actor2Pos(actor2.getRefData().getPosition().asVec3());
        const float sqrDist = (actor1Pos - actor2Pos).length2();
        const int actorsProcessingRange = Settings::game().mActorsProcessingRange;

        if (sqrDist > actorsProcessingRange * actorsProcessingRange)
            return;

        const CreatureStats& creatureStats2 = actor2.getClass().getCreatureStats(actor2);
        if (creatureStats2.isDead())
            return;

        CreatureStats& creatureStats1 = actor1.getClass().getCreatureStats(actor1);
        if (creatureStats1.isDead() || creatureStats1.getAiSequence().isInCombat(actor2))
            return;

        // If this is set to true, actor1 will start combat with actor2 if the awareness check at the end of the method
        // returns true
        bool aggressive = false;

        // Get actors allied with actor1. Includes those following or escorting actor1, actors following or escorting
        // those actors, (recursive) and any actor currently being followed or escorted by actor1
        const std::set<MWWorld::Ptr>& allies1 = cachedAllies.getActorsSidingWith(actor1);

        const auto mechanicsManager = MWBase::Environment::get().getMechanicsManager();
        const ESM::RefId calmEffect
            = actor1.getClass().isNpc() ? ESM::MagicEffect::CalmHumanoid : ESM::MagicEffect::CalmCreature;
        if (creatureStats1.getMagicEffects().getOrDefault(calmEffect).getMagnitude() <= 0.f)
        {
            // If an ally of actor1 has been attacked by actor2 or has attacked actor2, start combat between actor1 and
            // actor2
            for (const MWWorld::Ptr& ally : allies1)
            {
                if (creatureStats1.getAiSequence().isInCombat(ally))
                    continue;
                CreatureStats& allyStats = ally.getClass().getCreatureStats(ally);
                if (allyStats.isDead())
                    continue;

                ESM::RefNum allyHitNum = allyStats.getHitAttemptActor();
                if (allyHitNum.isSet() && actor2.getCellRef().getRefNum() == allyHitNum)
                {
                    if (againstPlayer)
                    {
                        const auto world = MWBase::Environment::get().getWorld();
                        const bool actor1Sees = world->getLOS(actor1, actor2)
                            && mechanicsManager->awarenessCheck(actor2, actor1, true);
                        const bool allySees = world->getLOS(ally, actor2)
                            && mechanicsManager->awarenessCheck(actor2, ally, true);
                        if (!actor1Sees && !allySees)
                            continue;
                    }
                    mechanicsManager->startCombat(actor1, actor2, &cachedAllies.getActorsSidingWith(actor2));
                    // Also set the same hit attempt actor. Otherwise, if fighting the player, they may stop combat
                    // if the player gets out of reach, while the ally would continue combat with the player
                    creatureStats1.setHitAttemptActor(allyHitNum);
                    return;
                }

                // If there's been no attack attempt yet but an ally of actor1 is in combat with actor2, become
                // aggressive to actor2
                if (allyStats.getAiSequence().isInCombat(actor2))
                    aggressive = true;
            }
        }

        MWWorld::Ptr player = MWMechanics::getPlayer();
        const std::set<MWWorld::Ptr>& playerAllies = cachedAllies.getActorsSidingWith(player);

        bool isPlayerFollowerOrEscorter = playerAllies.find(actor1) != playerAllies.end();

        // If actor2 and at least one actor2 are in combat with actor1, actor1 and its allies start combat with them
        // Doesn't apply for player followers/escorters
        if (!aggressive && !isPlayerFollowerOrEscorter)
        {
            // Check that actor2 is in combat with actor1
            if (creatureStats2.getAiSequence().isInCombat(actor1))
            {
                const std::set<MWWorld::Ptr>& allies2 = cachedAllies.getActorsSidingWith(actor2);
                // Check that an ally of actor2 is also in combat with actor1
                for (const MWWorld::Ptr& ally2 : allies2)
                {
                    if (ally2 == actor2)
                        continue;
                    CreatureStats& allyStats = ally2.getClass().getCreatureStats(ally2);
                    if (!allyStats.isDead() && allyStats.getAiSequence().isInCombat(actor1))
                    {
                        mechanicsManager->startCombat(actor1, actor2, &allies2);
                        // Also have actor1's allies start combat
                        for (const MWWorld::Ptr& ally1 : allies1)
                            if (ally1 != player)
                                mechanicsManager->startCombat(ally1, actor2, &allies2);
                        return;
                    }
                }
            }
        }

        if (isTargetMagicallyHidden(actor2))
            return;

        // Stop here if target is unreachable
        if (!canFight(actor1, actor2))
            return;

        // If set in the settings file, player followers and escorters will become aggressive toward enemies in combat
        // with them or the player
        if (!aggressive && isPlayerFollowerOrEscorter && Settings::game().mFollowersAttackOnSight)
        {
            if (creatureStats2.getAiSequence().isInCombat(actor1))
                aggressive = true;
            else
            {
                for (const MWWorld::Ptr& ally : allies1)
                {
                    if (ally != actor1 && creatureStats2.getAiSequence().isInCombat(ally))
                    {
                        aggressive = true;
                        break;
                    }
                }
            }
        }

        // Do aggression check if actor2 is the player or a player follower or escorter
        if (!aggressive)
        {
            if (againstPlayer || playerAllies.find(actor2) != playerAllies.end())
            {
                // Player followers and escorters with high fight should not initiate combat with the player or with
                // other player followers or escorters
                if (!isPlayerFollowerOrEscorter)
                    aggressive = isAggressive(actor1, actor2);
            }
        }

        // Make guards go aggressive with hostile creatures and werewolves that are in combat
        const auto world = MWBase::Environment::get().getWorld();
        if (!aggressive && actor1.getClass().isClass(actor1, "Guard") && creatureStats2.getAiSequence().isInCombat())
        {
            // Check if the creature is too far
            static const float fAlarmRadius
                = world->getStore().get<ESM::GameSetting>().find("fAlarmRadius")->mValue.getFloat();
            if (sqrDist > fAlarmRadius * fAlarmRadius)
                return;

            // Check if the guard is under a calm spell
            if (creatureStats1.getMagicEffects().getOrDefault(ESM::MagicEffect::CalmHumanoid).getMagnitude() > 0)
                return;

            // Check if the target is immobile or under a calm spell
            if (!isAggressionCapable(actor2))
                return;

            // Check if the target is a werewolf or aggressive creature
            bool targetIsCreature = !actor2.getClass().isNpc();
            bool targetIsAggressiveCreature = targetIsCreature ? getFightTerm(actor2, player) >= 100
                                                               : actor2.getClass().getNpcStats(actor2).isWerewolf();
            if (targetIsAggressiveCreature)
            {
                bool followerOrEscorter = false;
                // ...unless the creature has allies
                if (targetIsCreature)
                {
                    for (const auto& package : creatureStats2.getAiSequence())
                    {
                        // The follow package must be first or have nothing but combat before it
                        if (package->sideWithTarget())
                        {
                            followerOrEscorter = true;
                            break;
                        }
                        else if (package->getTypeId() != MWMechanics::AiPackageTypeId::Combat)
                            break;
                    }
                }
                // Morrowind also checks "known werewolf" flag, but the player is never in combat
                // so this code is unreachable for the player
                if (!followerOrEscorter)
                    aggressive = true;
            }
        }

        // If any of the above conditions turned actor1 aggressive towards actor2, do an awareness check. If it passes,
        // start combat with actor2.
        if (aggressive)
        {
            const bool los = world->getLOS(actor1, actor2) && mechanicsManager->awarenessCheck(actor2, actor1);

            if (los)
                mechanicsManager->startCombat(actor1, actor2, &cachedAllies.getActorsSidingWith(actor2));
        }
    }

    void Actors::adjustMagicEffects(const MWWorld::Ptr& creature, float duration) const
    {
        CreatureStats& creatureStats = creature.getClass().getCreatureStats(creature);
        const bool wasDead = creatureStats.isDead();

        creatureStats.getActiveSpells().update(creature, duration);

        if (!wasDead && creatureStats.isDead())
        {
            // The actor was killed by a magic effect. Figure out if the player was responsible for it.
            const ActiveSpells& spells = creatureStats.getActiveSpells();
            const MWWorld::Ptr player = getPlayer();
            std::set<MWWorld::Ptr> playerFollowers;
            getActorsSidingWith(player, playerFollowers);

            for (const ActiveSpells::ActiveSpellParams& spell : spells)
            {
                bool actorKilled = false;

                MWWorld::Ptr caster = MWBase::Environment::get().getWorldModel()->getPtr(spell.getCaster());
                if (caster.isEmpty())
                    continue;
                for (const auto& effect : spell.getEffects())
                {
                    static const std::array<ESM::RefId, 7> damageEffects{
                        ESM::MagicEffect::FireDamage,
                        ESM::MagicEffect::ShockDamage,
                        ESM::MagicEffect::FrostDamage,
                        ESM::MagicEffect::Poison,
                        ESM::MagicEffect::SunDamage,
                        ESM::MagicEffect::DamageHealth,
                        ESM::MagicEffect::AbsorbHealth,
                    };

                    const bool isDamageEffect = std::find(damageEffects.begin(), damageEffects.end(), effect.mEffectId)
                        != damageEffects.end();

                    if (isDamageEffect)
                    {
                        if (caster.getClass().isNpc() && caster.getClass().getNpcStats(caster).isWerewolf())
                            caster.getClass().getNpcStats(caster).addWerewolfKill();
                        if (caster == player || playerFollowers.find(caster) != playerFollowers.end())
                        {
                            MWBase::Environment::get().getMechanicsManager()->actorKilled(creature, player);
                            actorKilled = true;
                            break;
                        }
                    }
                }

                if (actorKilled)
                    break;
            }
        }

        // updateSummons assumes the actor belongs to a cell.
        // This assumption isn't always valid for the player character.
        if (!creature.isInCell())
            return;

        if (!creatureStats.getSummonedCreatureMap().empty())
            updateSummons(creature, mTimerDisposeSummonsCorpses == 0.f);
    }

    void Actors::restoreDynamicStats(const MWWorld::Ptr& ptr, double hours, bool sleep) const
    {
        MWMechanics::CreatureStats& stats = ptr.getClass().getCreatureStats(ptr);
        if (stats.isDead())
            return;

        const MWWorld::Store<ESM::GameSetting>& settings
            = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();

        if (sleep)
        {
            const auto [health, magicka] = getRestorationPerHourOfSleep(ptr);

            DynamicStat<float> stat = stats.getHealth();
            stat.setCurrent(static_cast<float>(stat.getCurrent() + health * hours));
            stats.setHealth(stat);

            double restoreHours = hours;
            const bool stunted
                = stats.getMagicEffects().getOrDefault(ESM::MagicEffect::StuntedMagicka).getMagnitude() > 0;
            if (stunted)
            {
                // Stunted Magicka effect should be taken into account.
                float remainingTime = getStuntedMagickaDuration(ptr);

                // Take a maximum remaining duration of Stunted Magicka effects (-1 is a constant one) in game hours.
                if (remainingTime > 0)
                {
                    double timeScale = MWBase::Environment::get().getWorld()->getTimeManager()->getGameTimeScale();
                    if (timeScale == 0.0)
                        timeScale = 1;

                    restoreHours = std::max(0.0, hours - remainingTime * timeScale / 3600.f);
                }
                else if (remainingTime == -1)
                    restoreHours = 0;
            }

            if (restoreHours > 0)
            {
                stat = stats.getMagicka();
                stat.setCurrent(static_cast<float>(stat.getCurrent() + magicka * restoreHours));
                stats.setMagicka(stat);
            }
        }

        // Current fatigue can be above base value due to a fortify effect.
        // In that case stop here and don't try to restore.
        DynamicStat<float> fatigue = stats.getFatigue();
        if (fatigue.getCurrent() >= fatigue.getModified())
            return;

        // Restore fatigue
        static const float fFatigueReturnBase = settings.find("fFatigueReturnBase")->mValue.getFloat();
        static const float fFatigueReturnMult = settings.find("fFatigueReturnMult")->mValue.getFloat();
        static const float fEndFatigueMult = settings.find("fEndFatigueMult")->mValue.getFloat();

        const float endurance = stats.getAttribute(ESM::Attribute::Endurance).getModified();

        float normalizedEncumbrance = ptr.getClass().getNormalizedEncumbrance(ptr);
        if (normalizedEncumbrance > 1)
            normalizedEncumbrance = 1;

        const float x
            = (fFatigueReturnBase + fFatigueReturnMult * (1 - normalizedEncumbrance)) * (fEndFatigueMult * endurance);

        fatigue.setCurrent(static_cast<float>(fatigue.getCurrent() + 3600 * x * hours));
        stats.setFatigue(fatigue);
    }

    void Actors::updateFatigue(const MWWorld::Ptr& ptr, float duration, bool sprinting, bool attacksPaused) const
    {
        const auto& cls = ptr.getClass();
        CreatureStats& stats = cls.getCreatureStats(ptr);
        if (stats.isDead())
            return;

        syncBrutalFortifyFatigue(ptr);
        DynamicStat<float> fatigue = stats.getFatigue();
        const auto& game = Settings::game();
        const bool player = ptr == getPlayer();
        const bool sliding = player && stats.mBrutalSlidePhase != 0;
        const auto playerActor = player ? mIndex.find(ptr.mRef) : mIndex.end();
        const bool kicking = player && playerActor != mIndex.end()
            && playerActor->second->getCharacterController().isBrutalPlayerKicking();
        const bool bashing = player && playerActor != mIndex.end()
            && playerActor->second->getCharacterController().isBrutalPlayerBashing();
        const bool brutalStamina = game.mBrutalEnabled && game.mBrutalStamina;
        const bool brutalCombat = brutalStamina && game.mBrutalStaminaCombat;
        const bool brutalRegen = player && brutalStamina && game.mBrutalStaminaRegen;
        const bool npcBrutalStamina = !player && usesNpcMelee(ptr) && brutalStamina && game.mBrutalStaminaRegen
            && game.mDarkMessiahNpcCombat;
        const bool npcBrutalRegen = npcBrutalStamina && fatigue.getCurrent() >= 0.f;
        const bool brutalSprint = player && brutalKineticPlayerMovement()
            && (!brutalStamina || game.mBrutalStaminaSprint);
        const bool spendingSprintFatigue = sprinting && !sliding && brutalSprint
            && !MWBase::Environment::get().getWorld()->getGodModeState();

        float sustainedRestoreMag = 0.f;
        float burstRestoreMag = 0.f;
        if (brutalRegen || npcBrutalStamina)
        {
            for (const auto& spell : stats.getActiveSpells())
            {
                const bool temporary = spell.hasFlag(ESM::ActiveSpells::Flag_Temporary);
                for (const auto& effect : spell.getEffects())
                {
                    if (effect.mEffectId != ESM::MagicEffect::RestoreFatigue)
                        continue;
                    if (!(effect.mFlags & ESM::ActiveEffect::Flag_Applied)
                        || (effect.mFlags & ESM::ActiveEffect::Flag_Invalid))
                        continue;
                    if (effect.mMagnitude <= 0.f)
                        continue;
                    if (temporary && effect.mDuration == 0.f)
                        continue;
                    float weight = 1.f;
                    if (temporary)
                    {
                        if ((effect.mFlags & ESM::ActiveEffect::Flag_Remove) && effect.mTimeLeft <= 0.f)
                            continue;
                        if (duration > 0.f)
                            weight = std::clamp((effect.mTimeLeft + duration) / duration, 0.f, 1.f);
                    }
                    if (weight <= 0.f)
                        continue;
                    if (!temporary || effect.mDuration >= BrutalStamina::SustainedDurationThreshold)
                        sustainedRestoreMag += effect.mMagnitude * weight;
                    else
                        burstRestoreMag += effect.mMagnitude * weight;
                }
            }
        }
        const float burstRecovered = BrutalStamina::consumeBurstFraction(
            stats.mBrutalStamina, duration, burstRestoreMag, brutalRegen || npcBrutalStamina) * fatigue.getBase();
        const float delayScale = BrutalStamina::sustainedDelayMultiplier(sustainedRestoreMag);

        float recoveryDuration = duration;
        const double simNow = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
        if (brutalCombat || brutalRegen || npcBrutalStamina || (brutalStamina && brutalSprint))
        {
            const auto actor = mIndex.find(ptr.mRef);
            const bool attacking = !attacksPaused && actor != mIndex.end()
                && actor->second->getCharacterController().isBrutalMeleeAttackActive();
            const double now = simNow;
            if (npcBrutalStamina)
            {
                // Below zero keep OpenMW's recovery speed, but respect the existing combat pause.
                if (attacking && npcBrutalRegen)
                {
                    BrutalStamina::delayNpcRecovery(
                        stats.mBrutalStamina, now, BrutalStamina::NpcAttackRecoveryDelay, delayScale);
                    recoveryDuration = 0.f;
                }
                else
                    recoveryDuration = static_cast<float>(
                        std::clamp(now - stats.mBrutalStamina.mRecoveryUntil, 0., static_cast<double>(duration)));
            }
            else
            {
                const float gatedDuration
                    = BrutalStamina::recoveryDuration(stats.mBrutalStamina, attacking, now, duration, delayScale);
                const bool beingGrabReached = player && mPlayerGrab && mPlayerGrab->player == ptr
                    && !mPlayerGrab->holding && validGrabActor(mPlayerGrab->attacker)
                    && mPlayerGrab->attacker.getClass().getCreatureStats(mPlayerGrab->attacker).mBrutalGrab
                        == CreatureStats::GrabPhase::Reach;
                if (brutalRegen)
                {
                    recoveryDuration = beingGrabReached ? 0.f : gatedDuration;
                    if (sliding || kicking || bashing)
                    {
                        stats.mBrutalStamina.mRecoveryUntil = std::max(
                            stats.mBrutalStamina.mRecoveryUntil, now + BrutalStamina::RecoveryDelay * delayScale);
                        recoveryDuration = 0.f;
                    }
                }
                else if (beingGrabReached)
                    recoveryDuration = 0.f;
            }
            const bool godMode = player && MWBase::Environment::get().getWorld()->getGodModeState();
            if (player && (brutalCombat || brutalSprint) && !godMode)
                BrutalStamina::updateExhaustion(stats.mBrutalStamina, fatigue.getCurrent(), fatigue.getBase());
            else if ((!brutalCombat && !brutalSprint) || godMode)
            {
                stats.mBrutalStamina.mExhausted = stats.mBrutalStamina.mExhaustedStrike = false;
                stats.mBrutalStamina.mGrabAttempted = false;
            }
        }
        else
        {
            const double lastJumpAt = stats.mBrutalStamina.mLastJumpAt;
            auto pending = std::move(stats.mBrutalStamina.mInstantRestores);
            stats.mBrutalStamina = {};
            stats.mBrutalStamina.mLastJumpAt = lastJumpAt;
            stats.mBrutalStamina.mInstantRestores = std::move(pending);
        }

        // A fortify effect can raise current fatigue above its base value.
        if (!spendingSprintFatigue && fatigue.getCurrent() >= fatigue.getModified())
            return;

        const float athleticsBonus = (brutalSprint || brutalRegen)
            ? (std::clamp(cls.getSkill(ptr, ESM::Skill::Athletics), 0.f, 100.f) - 50.f) * (0.20f / 50.f)
            : 0.f;
        if (spendingSprintFatigue)
        {
            const float speed = stats.getAttribute(ESM::Attribute::Speed).getModified();
            const float cost = fatigue.getBase() * (1.f - athleticsBonus)
                * MWPhysics::PlayerKinetics::sprintFatigueMultiplier(speed) * duration / 6.f;
            if (fatigue.getCurrent() > 0.f)
            {
                fatigue.setCurrent(std::max(0.f, fatigue.getCurrent() - cost));
                stats.setFatigue(fatigue);
            }
            if (brutalStamina && (brutalRegen || brutalCombat || game.mBrutalStaminaSprint))
            {
                stats.mBrutalStamina.mRecoveryUntil
                    = std::max(stats.mBrutalStamina.mRecoveryUntil, simNow + BrutalStamina::RecoveryDelay * delayScale);
                if (brutalCombat || game.mBrutalStaminaSprint)
                    BrutalStamina::updateExhaustion(stats.mBrutalStamina, fatigue.getCurrent(), fatigue.getBase());
            }
            // Leave exhaustion visible until the sprint input controller selects a new gait.
            // Both sustained and tactical Restore Fatigue are strictly 0% while sprinting.
            return;
        }

        if ((sliding || kicking || bashing) && (brutalCombat || brutalRegen))
        {
            if (burstRecovered > 0.f)
            {
                fatigue.setCurrent(std::min(fatigue.getModified(), fatigue.getCurrent() + burstRecovered));
                stats.setFatigue(fatigue);
            }
            return;
        }

        const float regenFraction = game.mPlayerFatigueRegenFraction;
        if (regenFraction > 0.f && brutalRegen)
        {
            float naturalRecovered = 0.f;
            if (recoveryDuration > 0.f)
            {
                float guardMult = 1.f;
                if (stats.mBrutalBlockRequested && stats.mBrutalBlockRaised)
                {
                    const float blockSkill = std::clamp(cls.getSkill(ptr, ESM::Skill::Block), 0.f, 100.f);
                    guardMult = std::min(1.f,
                        0.25f + blockSkill / 600.f
                            + BrutalStamina::sustainedBlockRegenAdd(sustainedRestoreMag, false));
                }
                const float sustainedMult = BrutalStamina::sustainedRegenMultiplier(sustainedRestoreMag);
                naturalRecovered = regenFraction * (1.f + athleticsBonus) * sustainedMult * fatigue.getBase()
                    * recoveryDuration * guardMult;
            }
            const float totalRecovered = naturalRecovered + burstRecovered;
            if (totalRecovered > 0.f)
            {
                fatigue.setCurrent(std::min(fatigue.getModified(), fatigue.getCurrent() + totalRecovered));
                stats.setFatigue(fatigue);
            }
            return;
        }

        if (npcBrutalRegen)
        {
            float naturalRecovered = 0.f;
            if (recoveryDuration > 0.f)
            {
                float guardMult = 1.f;
                if (stats.mBrutalNpcGuardRequested && stats.mBrutalBlockRaised)
                {
                    guardMult = std::min(1.f,
                        BrutalStamina::npcGuardHoldRegenMultiplier(cls.getSkill(ptr, ESM::Skill::Block))
                            + BrutalStamina::sustainedBlockRegenAdd(sustainedRestoreMag, true));
                }
                const float sustainedMult = BrutalStamina::sustainedRegenMultiplier(sustainedRestoreMag);
                naturalRecovered = BrutalStamina::NpcRegenFraction * BrutalDifficulty::aiStaminaRegenScale()
                    * sustainedMult * fatigue.getBase() * recoveryDuration * guardMult;
            }
            const float totalRecovered = naturalRecovered + burstRecovered;
            if (totalRecovered > 0.f)
            {
                fatigue.setCurrent(std::min(fatigue.getModified(), fatigue.getCurrent() + totalRecovered));
                stats.setFatigue(fatigue);
            }
            return;
        }

        duration = recoveryDuration;
        float passiveRecovered = 0.f;
        if (duration > 0.f)
        {
            // Restore fatigue
            const float endurance = stats.getAttribute(ESM::Attribute::Endurance).getModified();
            const MWWorld::Store<ESM::GameSetting>& settings
                = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
            static const float fFatigueReturnBase = settings.find("fFatigueReturnBase")->mValue.getFloat();
            static const float fFatigueReturnMult = settings.find("fFatigueReturnMult")->mValue.getFloat();

            const float sustainedMult = (brutalRegen || npcBrutalStamina)
                ? BrutalStamina::sustainedRegenMultiplier(sustainedRestoreMag)
                : 1.f;
            const float x = (fFatigueReturnBase + fFatigueReturnMult * endurance) * sustainedMult;
            passiveRecovered = duration * x;
        }
        const float totalRecovered = passiveRecovered + burstRecovered;
        if (totalRecovered > 0.f)
        {
            fatigue.setCurrent(std::min(fatigue.getModified(), fatigue.getCurrent() + totalRecovered));
            stats.setFatigue(fatigue);
        }
    }

    bool Actors::isAttackPreparing(const MWWorld::Ptr& ptr) const
    {
        const auto it = mIndex.find(ptr.mRef);
        if (it == mIndex.end())
            return false;
        return it->second->getCharacterController().isAttackPreparing();
    }

    bool Actors::isRunning(const MWWorld::Ptr& ptr) const
    {
        const auto it = mIndex.find(ptr.mRef);
        if (it == mIndex.end())
            return false;
        return it->second->getCharacterController().isRunning();
    }

    bool Actors::isSneaking(const MWWorld::Ptr& ptr) const
    {
        const auto it = mIndex.find(ptr.mRef);
        if (it == mIndex.end())
            return false;
        return it->second->getCharacterController().isSneaking();
    }

    static void updateDrowning(const MWWorld::Ptr& ptr, float duration, bool isKnockedOut, bool isPlayer)
    {
        const auto& actorClass = ptr.getClass();
        NpcStats& stats = actorClass.getNpcStats(ptr);

        // When npc stats are just initialized, mTimeToStartDrowning == -1 and we should get value from GMST
        static const float fHoldBreathTime = MWBase::Environment::get()
                                                 .getESMStore()
                                                 ->get<ESM::GameSetting>()
                                                 .find("fHoldBreathTime")
                                                 ->mValue.getFloat();
        if (stats.getTimeToStartDrowning() == -1.f)
            stats.setTimeToStartDrowning(fHoldBreathTime);

        if (!isPlayer && stats.getTimeToStartDrowning() < fHoldBreathTime / 2)
        {
            AiSequence& seq = actorClass.getCreatureStats(ptr).getAiSequence();
            if (seq.getTypeId() != AiPackageTypeId::Breathe) // Only add it once
                seq.stack(AiBreathe(), ptr);
        }

        const MWBase::World* const world = MWBase::Environment::get().getWorld();
        const bool isUnderwater = world->isUnderwater(ptr.getCell(), ptr.getRefData().getPosition().asVec3());
        const bool walkingOnWater = world->isWalkingOnWater(ptr);
        const bool knockedOutUnderwater = isKnockedOut && (isUnderwater || walkingOnWater);
        if ((world->isSubmerged(ptr) || knockedOutUnderwater)
            && stats.getMagicEffects().getOrDefault(ESM::MagicEffect::WaterBreathing).getMagnitude() == 0)
        {
            float timeLeft = 0.0f;
            if (knockedOutUnderwater)
                stats.setTimeToStartDrowning(0);
            else
            {
                timeLeft = stats.getTimeToStartDrowning() - duration;
                if (timeLeft < 0.0f)
                    timeLeft = 0.0f;
                stats.setTimeToStartDrowning(timeLeft);
            }

            const bool godmode = isPlayer && world->getGodModeState();

            if (timeLeft == 0.0f && !godmode)
            {
                // If drowning, apply 3 points of damage per second
                static const float fSuffocationDamage
                    = world->getStore().get<ESM::GameSetting>().find("fSuffocationDamage")->mValue.getFloat();
                DynamicStat<float> health = stats.getHealth();
                const float damage = fSuffocationDamage * duration;
                health.setCurrent(health.getCurrent() - damage);
                stats.setHealth(health);

                // Play a drowning sound
                MWBase::SoundManager* sndmgr = MWBase::Environment::get().getSoundManager();
                auto soundDrown = ESM::RefId::stringRefId("drown");
                if (!sndmgr->getSoundPlaying(ptr, soundDrown))
                    sndmgr->playSound3D(ptr, soundDrown, 1.0f, 1.0f);

                if (isPlayer)
                    MWBase::Environment::get().getWindowManager()->activateHitOverlay(damage, false);
            }
        }
        else
            stats.setTimeToStartDrowning(fHoldBreathTime);
    }

    static void updateEquippedLight(const MWWorld::Ptr& ptr, float duration, bool mayEquip)
    {
        const bool isPlayer = (ptr == getPlayer());

        const auto& actorClass = ptr.getClass();
        auto& inventoryStore = actorClass.getInventoryStore(ptr);

        auto heldIter = inventoryStore.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);

        /**
         * Automatically equip NPCs torches at night and unequip them at day
         */
        if (!isPlayer)
        {
            auto torchIter = std::find_if(std::begin(inventoryStore), std::end(inventoryStore), [&](auto entry) {
                return entry.getType() == ESM::Light::sRecordId && entry.getClass().canBeEquipped(entry, ptr).first;
            });
            if (mayEquip)
            {
                if (torchIter != inventoryStore.end())
                {
                    if (!actorClass.getCreatureStats(ptr).getAiSequence().isInCombat())
                    {
                        // For non-hostile NPCs, unequip whatever is in the left slot in favor of a light.
                        if (heldIter != inventoryStore.end() && heldIter->getType() != ESM::Light::sRecordId)
                            inventoryStore.unequipItem(*heldIter);
                    }
                    else if (heldIter == inventoryStore.end() || heldIter->getType() == ESM::Light::sRecordId)
                    {
                        // For hostile NPCs, see if they have anything better to equip first
                        auto shield = inventoryStore.getPreferredShield();
                        if (shield != inventoryStore.end())
                            inventoryStore.equip(MWWorld::InventoryStore::Slot_CarriedLeft, shield);
                    }

                    heldIter = inventoryStore.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);

                    // If we have a torch and can equip it, then equip it now.
                    if (heldIter == inventoryStore.end())
                    {
                        inventoryStore.equip(MWWorld::InventoryStore::Slot_CarriedLeft, torchIter);
                    }
                }
            }
            else
            {
                if (heldIter != inventoryStore.end() && heldIter->getType() == ESM::Light::sRecordId)
                {
                    // At day, unequip lights and auto equip shields
                    auto shield = inventoryStore.getPreferredShield();
                    if (shield != inventoryStore.end())
                        inventoryStore.equip(MWWorld::InventoryStore::Slot_CarriedLeft, shield);
                    else
                        inventoryStore.unequipSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                }
            }
        }

        heldIter = inventoryStore.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);

        // If holding a light...
        const auto world = MWBase::Environment::get().getWorld();
        MWRender::Animation* anim = world->getAnimation(ptr);
        if (heldIter.getType() == MWWorld::ContainerStore::Type_Light && anim && anim->getCarriedLeftShown())
        {
            // Use time from the player's light
            if (isPlayer)
            {
                float timeRemaining = heldIter->getClass().getRemainingUsageTime(*heldIter);

                // -1 is infinite light source. Other negative values are treated as 0.
                if (timeRemaining != -1.0f)
                {
                    timeRemaining -= duration;
                    if (timeRemaining <= 0.f)
                    {
                        inventoryStore.remove(*heldIter, 1); // remove it
                        return;
                    }

                    heldIter->getClass().setRemainingUsageTime(*heldIter, timeRemaining);
                }
            }

            // Both NPC and player lights extinguish in water.
            if (world->isSwimming(ptr))
            {
                inventoryStore.remove(*heldIter, 1); // remove it

                // ...But, only the player makes a sound.
                if (isPlayer)
                    MWBase::Environment::get().getSoundManager()->playSound(
                        ESM::RefId::stringRefId("torch out"), 1.0, 1.0, MWSound::Type::Sfx, MWSound::PlayMode::NoEnv);
            }
        }
    }

    void Actors::updateBrutalAdrenalineArrest(
        const MWWorld::Ptr& guard, SidingCache& cachedAllies, AdrenalineArrestCache* arrestCache) const
    {
        const MWWorld::Ptr player = getPlayer();
        auto& stats = guard.getClass().getCreatureStats(guard);
        auto& sequence = stats.getAiSequence();
        const auto& playerStats = player.getClass().getNpcStats(player);
        const bool charged = Settings::game().mBrutalEnabled && playerStats.mBrutalAdrenalineEffectActive
            && !playerStats.isDead();
        if (stats.mBrutalAdrenalineArrestCombat)
        {
            if (!sequence.isInCombat(player))
            {
                stats.mBrutalAdrenalineArrestCombat = false;
                return;
            }
            if (charged)
                return;
            // The adrenaline has faded: the guard goes back to the arrest, unless the
            // bounty has meanwhile reached the level guards attack on sight.
            stats.mBrutalAdrenalineArrestCombat = false;
            const auto& gmst = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
            static const int cutoff = gmst.find("iCrimeThreshold")->mValue.getInteger();
            static const int multiplier = gmst.find("iCrimeThresholdMultiplier")->mValue.getInteger();
            const int bounty = playerStats.getBounty();
            if (bounty < cutoff * multiplier)
            {
                sequence.stopCombat({ player });
                if (stats.getHitAttemptActor() == player.getCellRef().getRefNum())
                    stats.setHitAttemptActor({});
                if (bounty > 0)
                    sequence.stack(AiPursue(player), guard);
            }
            return;
        }
        if (!charged || playerStats.inProtectedPairedAction() || !sequence.isInPursuit() || sequence.isInCombat(player))
            return;
        // A player charged with adrenaline who is already fighting someone else is not
        // stopped for a conversation: the pursuing guard joins the fight.
        bool fighting = false;
        if (arrestCache && arrestCache->mComputed)
        {
            fighting = arrestCache->mHasMultiple
                || (!arrestCache->mFirstFighter.isEmpty() && arrestCache->mFirstFighter != guard);
        }
        else
        {
            const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();
            const float range = static_cast<float>(Settings::game().mActorsProcessingRange);
            const float range2 = range * range;
            for (const Actor& otherActor : mActors)
            {
                if (otherActor.isInvalid())
                    continue;
                const MWWorld::Ptr& enemy = otherActor.getPtr();
                if (enemy == player)
                    continue;
                if ((enemy.getRefData().getPosition().asVec3() - playerPos).length2() > range2)
                    continue;
                const CreatureStats& enemyStats = enemy.getClass().getCreatureStats(enemy);
                if (enemyStats.isDead() || !enemyStats.getAiSequence().isInCombat(player))
                    continue;
                if (arrestCache)
                {
                    if (arrestCache->mFirstFighter.isEmpty())
                        arrestCache->mFirstFighter = enemy;
                    else if (arrestCache->mFirstFighter != enemy)
                    {
                        arrestCache->mHasMultiple = true;
                        break;
                    }
                }
                else if (enemy != guard)
                {
                    fighting = true;
                    break;
                }
            }
            if (arrestCache)
            {
                arrestCache->mComputed = true;
                fighting = arrestCache->mHasMultiple
                    || (!arrestCache->mFirstFighter.isEmpty() && arrestCache->mFirstFighter != guard);
            }
        }
        if (!fighting)
            return;
        sequence.stopPursuit();
        MWBase::Environment::get().getMechanicsManager()->startCombat(
            guard, player, &cachedAllies.getActorsSidingWith(player), true);
        if (arrestCache)
            arrestCache->mHasMultiple = true;
    }

    void Actors::updateCrimePursuit(
        const MWWorld::Ptr& ptr, float duration, SidingCache& cachedAllies, AdrenalineArrestCache* arrestCache) const
    {
        const MWWorld::Ptr player = getPlayer();
        if (ptr == player)
            return;

        const auto& actorClass = ptr.getClass();
        if (!actorClass.isNpc())
            return;

        // get stats of witness
        CreatureStats& creatureStats = ptr.getClass().getCreatureStats(ptr);
        NpcStats& npcStats = ptr.getClass().getNpcStats(ptr);

        const auto& playerClass = player.getClass();
        const auto& playerStats = playerClass.getNpcStats(player);
        if (playerStats.isWerewolf())
            return;

        const auto mechanicsManager = MWBase::Environment::get().getMechanicsManager();
        const auto world = MWBase::Environment::get().getWorld();

        const bool isGuard = actorClass.isClass(ptr, "Guard");
        if (isGuard && !creatureStats.getAiSequence().isInPursuit()
            && !creatureStats.getAiSequence().isInCombat()
            && creatureStats.getMagicEffects().getOrDefault(ESM::MagicEffect::CalmHumanoid).getMagnitude() == 0)
        {
            const MWWorld::ESMStore& esmStore = world->getStore();
            static const int cutoff = esmStore.get<ESM::GameSetting>().find("iCrimeThreshold")->mValue.getInteger();
            // Force dialogue on sight if bounty is greater than the cutoff
            // In vanilla morrowind, the greeting dialogue is scripted to either arrest the player (< 5000 bounty) or
            // attack (>= 5000 bounty)
            if (playerStats.getBounty() >= cutoff
                // TODO: do not run these two every frame. keep an Aware state for each actor and update it every 0.2 s
                // or so?
                && world->getLOS(ptr, player) && mechanicsManager->awarenessCheck(player, ptr))
            {
                static const int iCrimeThresholdMultiplier
                    = esmStore.get<ESM::GameSetting>().find("iCrimeThresholdMultiplier")->mValue.getInteger();
                if (playerStats.getBounty() >= cutoff * iCrimeThresholdMultiplier)
                {
                    ESM::RefNum playerNum = player.getCellRef().getRefNum();
                    mechanicsManager->startCombat(ptr, player, &cachedAllies.getActorsSidingWith(player));
                    // Stops the guard from quitting combat if player is unreachable
                    creatureStats.setHitAttemptActor(playerNum);
                }
                else
                    creatureStats.getAiSequence().stack(AiPursue(player), ptr);
                creatureStats.setAlarmed(true);
                npcStats.setCrimeId(world->getPlayer().getNewCrimeId());
            }
        }

        // A newly stacked pursuit can reach the player in this same update.
        if (isGuard && (Settings::game().mBrutalEnabled || creatureStats.mBrutalAdrenalineArrestCombat))
            updateBrutalAdrenalineArrest(ptr, cachedAllies, arrestCache);

        // if I was a witness to a crime
        if (npcStats.getCrimeId() != -1)
        {
            // if you've paid for your crimes and I haven't noticed
            if (npcStats.getCrimeId() <= world->getPlayer().getCrimeId())
            {
                // Calm witness down
                if (isGuard)
                    creatureStats.getAiSequence().stopPursuit();
                stopCombat(ptr);

                // Reset factors to attack
                creatureStats.setAttacked(false);
                creatureStats.setAlarmed(false);
                creatureStats.setAiSetting(AiSetting::Fight, ptr.getClass().getBaseFightRating(ptr));

                // Restore original disposition
                npcStats.setCrimeDispositionModifier(0);

                // Update witness crime id
                npcStats.setCrimeId(-1);
            }
        }
    }

    void Actors::addActor(const MWWorld::Ptr& ptr, bool updateImmediately)
    {
        removeActor(ptr, true);

        MWRender::Animation* anim = MWBase::Environment::get().getWorld()->getAnimation(ptr);
        if (!anim)
            return;
        const auto it = mActors.emplace(mActors.end(), ptr, *anim);
        it->initHeadTrackTimer(static_cast<float>(mNextHeadTrackSlot++ % 16) * (0.3f / 16.f));
        mIndex.emplace(ptr.mRef, it);

        if (updateImmediately)
            it->getCharacterController().update(0);

        // We should initially hide actors outside of processing range.
        // Note: since we update player after other actors, distance will be incorrect during teleportation.
        // Do not update visibility if player was teleported, so actors will be visible during teleportation frame.
        if (MWBase::Environment::get().getWorld()->getPlayer().wasTeleported())
            return;

        updateVisibility(ptr, it->getCharacterController());
    }

    void Actors::updateVisibility(const MWWorld::Ptr& ptr, CharacterController& ctrl,
        MWRender::Animation* cachedAnim) const
    {
        MWWorld::Ptr player = MWMechanics::getPlayer();
        if (ptr == player)
            return;

        const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();
        const float torsoDist = (playerPos - ptr.getRefData().getPosition().asVec3()).length();
        const int actorsProcessingRange = Settings::game().mActorsProcessingRange;
        auto* baseNode = ptr.getRefData().getBaseNode();
        MWRender::Animation* anim = cachedAnim ? cachedAnim : MWBase::Environment::get().getWorld()->getAnimation(ptr);
        if (anim && anim->isBakedInCorpseBatch())
        {
            if (torsoDist > actorsProcessingRange)
            {
                anim->setRagdollSleeping(false);
                if (baseNode)
                    baseNode->setNodeMask(0);
                return;
            }
            const float fade = MWWorld::actorFade(torsoDist, actorsProcessingRange);
            if (fade < 0.999f)
            {
                anim->setRagdollSleeping(false);
                if (baseNode)
                    baseNode->setNodeMask(MWRender::Mask_Actor);
                ctrl.setVisibility(fade);
            }
            return;
        }
        const auto fragmentDistances
            = MWBase::Environment::get().getWorld()->getDetachedFragmentDistances(ptr, playerPos);
        if (fragmentDistances.empty())
        {
            if (torsoDist > actorsProcessingRange)
            {
                if (baseNode)
                    baseNode->setNodeMask(0);
                return;
            }
            const float fade = MWWorld::actorFade(torsoDist, actorsProcessingRange);
            if (baseNode)
                baseNode->setNodeMask(MWRender::Mask_Actor);
            ctrl.setVisibility(fade);
            return;
        }

        const float torsoVisibility = MWWorld::actorFade(torsoDist, actorsProcessingRange);
        float maxVisibility = torsoVisibility;
        MWWorld::DetachedFragmentValues fragmentVisibilities;
        fragmentVisibilities.reserve(fragmentDistances.size());
        for (const auto& [frag, fdist] : fragmentDistances)
        {
            const float fvis = MWWorld::actorFade(fdist, actorsProcessingRange);
            maxVisibility = std::max(maxVisibility, fvis);
            fragmentVisibilities.push_back({ frag, fvis });
        }

        if (maxVisibility <= 0.f)
        {
            ctrl.setVisibility(1.f);
            if (baseNode)
                baseNode->setNodeMask(0);
            return;
        }

        if (baseNode)
            baseNode->setNodeMask(MWRender::Mask_Actor);
        ctrl.setDetachedVisibility(torsoVisibility, fragmentVisibilities);
    }

    void Actors::removeActor(const MWWorld::Ptr& ptr, bool keepActive)
    {
        if (mPlayerGrab && (mPlayerGrab->attacker == ptr || mPlayerGrab->player == ptr))
        {
            // A disappearing hand releases the player. A scene change must
            // detach the pair without spawning a body at the old location.
            const auto& player = mPlayerGrab->player;
            if (mPlayerGrab->attacker == ptr && !ptr.getRefData().isEnabled()
                && !player.getClass().getCreatureStats(player).wasTeleported())
                dropHeldPlayer();
            else
                finishPlayerGrab();
        }
        cancelSwordClinch(ptr, "removed");
        const auto iter = mIndex.find(ptr.mRef);
        if (iter != mIndex.end())
        {
            if (!keepActive)
                removeTemporaryEffects(iter->second->getPtr());
            iter->second->invalidate();
            mIndex.erase(iter);
        }
    }

    void Actors::castSpell(const MWWorld::Ptr& ptr, const ESM::RefId& spellId, bool scriptedSpell) const
    {
        const auto iter = mIndex.find(ptr.mRef);
        if (iter != mIndex.end())
            iter->second->getCharacterController().castSpell(spellId, scriptedSpell);
    }

    bool Actors::isActorDetected(const MWWorld::Ptr& actor, const MWWorld::Ptr& observer) const
    {
        if (!actor.getClass().isActor())
            return false;

        // If an observer is an actor, check if it detected the target actor
        if (!observer.isEmpty() && observer.getClass().isActor())
        {
            return MWBase::Environment::get().getWorld()->getLOS(observer, actor)
                && MWBase::Environment::get().getMechanicsManager()->awarenessCheck(actor, observer);
        }

        // Otherwise check if any actor in AI processing range sees the target actor
        std::vector<MWWorld::Ptr> neighbors;
        osg::Vec3f position(actor.getRefData().getPosition().asVec3());
        getObjectsInRange(position, static_cast<float>(Settings::game().mActorsProcessingRange), neighbors);
        for (const MWWorld::Ptr& neighbor : neighbors)
        {
            if (neighbor == actor)
                continue;

            const bool result = MWBase::Environment::get().getWorld()->getLOS(neighbor, actor)
                && MWBase::Environment::get().getMechanicsManager()->awarenessCheck(actor, neighbor);

            if (result)
                return true;
        }

        return false;
    }

    void Actors::updateActor(const MWWorld::Ptr& old, const MWWorld::Ptr& ptr)
    {
        if (mPlayerGrab)
        {
            if (mPlayerGrab->attacker == old)
                mPlayerGrab->attacker = ptr;
            if (mPlayerGrab->player == old)
                mPlayerGrab->player = ptr;
        }
        if (mSwordClinch)
        {
            if (mSwordClinch->player == old)
                mSwordClinch->player = ptr;
            if (mSwordClinch->opponent == old)
                mSwordClinch->opponent = ptr;
        }
        const auto iter = mIndex.find(old.mRef);
        if (iter != mIndex.end())
            iter->second->updatePtr(ptr);
    }

    void Actors::dropActors(const MWWorld::CellStore* cellStore, const MWWorld::Ptr& ignore)
    {
        if (mPlayerGrab
            && ((mPlayerGrab->player.isInCell() && mPlayerGrab->player.getCell() == cellStore)
                || (mPlayerGrab->attacker.isInCell() && mPlayerGrab->attacker.getCell() == cellStore)))
            finishPlayerGrab();
        if (mSwordClinch && ((mSwordClinch->player.isInCell() && mSwordClinch->player.getCell() == cellStore)
                || (mSwordClinch->opponent.isInCell() && mSwordClinch->opponent.getCell() == cellStore)))
            finishSwordClinch("cell_unloaded");
        for (Actor& actor : mActors)
        {
            if (!actor.isInvalid() && actor.getPtr().isInCell() && actor.getPtr().getCell() == cellStore
                && actor.getPtr() != ignore)
            {
                removeTemporaryEffects(actor.getPtr());
                mIndex.erase(actor.getPtr().mRef);
                actor.invalidate();
            }
        }
    }

    void Actors::predictAndAvoidCollisions(float duration) const
    {
        if (!MWBase::Environment::get().getMechanicsManager()->isAIActive())
            return;

        const float minGap = 10.f;
        const float maxDistForPartialAvoiding = 200.f;
        const float maxDistForStrictAvoiding = 100.f;
        const float maxTimeToCheck = 2.0f;
        const bool giveWayWhenIdle = Settings::game().mNPCsGiveWay;

        const MWWorld::Ptr player = getPlayer();
        const MWBase::World* const world = MWBase::Environment::get().getWorld();

        mCollisionCache.clear();
        mCollisionCache.reserve(mActors.size());
        for (const Actor& actor : mActors)
        {
            if (actor.isInvalid())
                continue;
            const MWWorld::Ptr& ptr = actor.getPtr();
            const MWWorld::Class& cls = ptr.getClass();
            if (ptr != player && cls.getCreatureStats(ptr).isDead())
                continue;
            const ESM::Position& pos = ptr.getRefData().getPosition();
            mCollisionCache.push_back({ ptr, cls.getMaxSpeed(ptr), pos.asVec3(), pos.rot[2], world->getHalfExtents(ptr),
                &cls.getMovementSettings(ptr) });
        }

        for (const CollisionCacheEntry& cached : mCollisionCache)
        {
            const MWWorld::Ptr& ptr = cached.mPtr;
            if (ptr == player)
                continue; // Don't interfere with player controls.

            const float maxSpeed = cached.mMaxSpeed;
            if (maxSpeed == 0.0)
                continue; // Can't move, so there is no sense to predict collisions.

            Movement& movement = *cached.mMovement;
            const osg::Vec2f origMovement(movement.mPosition[0], movement.mPosition[1]);
            const bool isMoving = origMovement.length2() > 0.01;
            if (movement.mPosition[1] < 0)
                continue; // Actors can not see others when move backward.

            // Moving NPCs always should avoid collisions.
            // Standing NPCs give way to moving ones if they are not in combat (or pursue) mode and either
            // follow player or have a AIWander package with non-empty wander area.
            bool shouldAvoidCollision = isMoving;
            bool shouldGiveWay = false;
            bool shouldTurnToApproachingActor = !isMoving;
            MWWorld::Ptr currentTarget; // Combat or pursue target (NPCs should not avoid collision with their targets).
            const auto& aiSequence = ptr.getClass().getCreatureStats(ptr).getAiSequence();
            if (!aiSequence.isEmpty())
            {
                const auto& package = aiSequence.getActivePackage();
                if (package.getTypeId() == AiPackageTypeId::Yield)
                    continue;
                if (package.getTypeId() == AiPackageTypeId::Follow)
                {
                    shouldAvoidCollision = true;
                }
                else if (package.getTypeId() == AiPackageTypeId::Wander && giveWayWhenIdle)
                {
                    if (!static_cast<const AiWander&>(package).isStationary())
                        shouldGiveWay = true;
                }
                else if (package.getTypeId() == AiPackageTypeId::Combat
                    || package.getTypeId() == AiPackageTypeId::Pursue)
                {
                    currentTarget = package.getTarget();
                    shouldAvoidCollision = isMoving;
                    shouldTurnToApproachingActor = false;
                }
            }

            if (!shouldAvoidCollision && !shouldGiveWay)
                continue;

            const osg::Vec2f baseSpeed = origMovement * maxSpeed;
            const osg::Vec3f& basePos = cached.mPos;
            const float baseRotZ = cached.mRotZ;
            const float baseSin = std::sin(baseRotZ);
            const float baseCos = std::cos(baseRotZ);
            const osg::Vec3f& halfExtents = cached.mHalfExtents;
            const float maxDistToCheck = isMoving ? maxDistForPartialAvoiding : maxDistForStrictAvoiding;
            const float maxDistSq = maxDistToCheck * maxDistToCheck;

            float timeToCheck = maxTimeToCheck;
            if (!shouldGiveWay && !aiSequence.isEmpty())
                timeToCheck = std::min(
                    timeToCheck, getTimeToDestination(**aiSequence.begin(), basePos, maxSpeed, duration, halfExtents));

            float timeToCollision = timeToCheck;
            osg::Vec2f movementCorrection(0, 0);
            float angleToApproachingActor = 0;

            // Iterate through all other actors and predict collisions.
            for (const CollisionCacheEntry& otherCached : mCollisionCache)
            {
                const MWWorld::Ptr& otherPtr = otherCached.mPtr;
                if (otherPtr == ptr || otherPtr == currentTarget)
                    continue;

                const osg::Vec3f& otherHalfExtents = otherCached.mHalfExtents;
                const osg::Vec3f deltaPos = otherCached.mPos - basePos;
                const float distSq = deltaPos.length2();

                // Ignore actors which are not close enough.
                if (distSq > maxDistSq)
                    continue;

                // Don't check for a collision if vertical distance is greater then the actor's height.
                if (deltaPos.z() > halfExtents.z() * 2 || deltaPos.z() < -otherHalfExtents.z() * 2)
                    continue;

                const osg::Vec2f relPos(
                    deltaPos.x() * baseCos - deltaPos.y() * baseSin, deltaPos.x() * baseSin + deltaPos.y() * baseCos);

                // Ignore actors which come from behind.
                if (relPos.y() < 0)
                    continue;

                const osg::Vec3f speed = otherCached.mMovement->asVec3() * otherCached.mMaxSpeed;
                const float rotZ = otherCached.mRotZ;
                const osg::Vec2f relSpeed
                    = Misc::rotateVec2f(osg::Vec2f(speed.x(), speed.y()), baseRotZ - rotZ) - baseSpeed;

                float collisionDist = minGap + halfExtents.x() + otherHalfExtents.x();
                collisionDist = std::min(collisionDist, relPos.length());
                if (collisionDist <= 1e-4f || maxSpeed <= 1e-4f)
                    continue;

                // Find the earliest `t` when |relPos + relSpeed * t| == collisionDist.
                const float vr = relPos.x() * relSpeed.x() + relPos.y() * relSpeed.y();
                const float v2 = relSpeed.length2();
                const float dh = vr * vr - v2 * (relPos.length2() - collisionDist * collisionDist);
                if (dh <= 0 || v2 == 0)
                    continue; // No solution; distance is always >= collisionDist.
                const float t = (-vr - std::sqrt(dh)) / v2;

                if (t < 0 || t > timeToCollision)
                    continue;

                // Check visibility and awareness last as it's expensive.
                if (!MWBase::Environment::get().getWorld()->getLOS(otherPtr, ptr))
                    continue;
                if (!MWBase::Environment::get().getMechanicsManager()->awarenessCheck(otherPtr, ptr))
                    continue;

                const float dist = std::sqrt(distSq);
                timeToCollision = t;
                angleToApproachingActor = std::atan2(deltaPos.x(), deltaPos.y());
                const osg::Vec2f posAtT = relPos + relSpeed * t;
                const float coef = (posAtT.x() * relSpeed.x() + posAtT.y() * relSpeed.y())
                    / (collisionDist * collisionDist * maxSpeed)
                    * std::clamp(
                        (maxDistForPartialAvoiding - dist) / (maxDistForPartialAvoiding - maxDistForStrictAvoiding),
                        0.f, 1.f);
                movementCorrection = posAtT * coef;
                if (otherPtr.getClass().getCreatureStats(otherPtr).isDead())
                    // In case of dead body still try to go around (it looks natural), but reduce the correction twice.
                    movementCorrection.y() *= 0.5f;
            }

            if (timeToCollision < timeToCheck)
            {
                // Try to evade the nearest collision.
                osg::Vec2f newMovement = origMovement + movementCorrection;
                // Step to the side rather than backward. Otherwise player will be able to push the NPC far away from
                // it's original location.
                newMovement.y() = std::max(newMovement.y(), 0.f);
                newMovement.normalize();
                if (isMoving)
                    newMovement *= origMovement.length(); // Keep the original speed.
                movement.mPosition[0] = newMovement.x();
                movement.mPosition[1] = newMovement.y();
                if (shouldTurnToApproachingActor)
                    zTurn(ptr, angleToApproachingActor);
            }
        }
    }

    void Actors::updatePeacefulYield(float duration)
    {
        if (!Settings::game().mBrutalEnabled)
        {
            mPushYieldTime = 0.f;
            mPushYieldTarget = {};
            return;
        }
        if (duration <= 0.f || !MWBase::Environment::get().getMechanicsManager()->isAIActive())
            return;

        const MWWorld::Ptr player = getPlayer();
        if (player.isEmpty() || !player.isInCell())
            return;

        const MWBase::World* world = MWBase::Environment::get().getWorld();
        const CreatureStats& playerStats = player.getClass().getCreatureStats(player);
        if (playerStats.isDead() || playerStats.getKnockedDown() || playerStats.isParalyzed()
            || playerStats.mBrutalSliding || playerStats.inPairedAnimation()
            || world->isSwimming(player) || world->isFlying(player))
        {
            mPushYieldTime = 0.f;
            mPushYieldTarget = {};
            return;
        }

        const Movement& playerMove = player.getClass().getMovementSettings(player);
        osg::Vec2f localWish(playerMove.mPosition[0], playerMove.mPosition[1]);
        if (localWish.length2() <= 0.01f)
        {
            mPushYieldTime = std::max(0.f, mPushYieldTime - duration * 2.5f);
            if (mPushYieldTime <= 0.f)
                mPushYieldTarget = {};
            return;
        }
        localWish.normalize();
        const ESM::Position playerEsmPos = player.getRefData().getPosition();
        const osg::Vec3f playerPos = playerEsmPos.asVec3();
        const osg::Vec2f worldWish2 = Misc::rotateVec2f(localWish, -playerEsmPos.rot[2]);
        const osg::Vec3f wishDir(worldWish2.x(), worldWish2.y(), 0.f);

        MWWorld::Ptr blockingNpc;
        osg::Vec3f pushDir = wishDir;

        if (playerStats.mActorPushTarget.isSet() && playerStats.mActorPushSpeed > 1.f)
        {
            const MWWorld::Ptr candidate
                = MWBase::Environment::get().getWorldModel()->getPtr(playerStats.mActorPushTarget);
            if (AiYield::canNpcYield(candidate, player))
            {
                blockingNpc = candidate;
                osg::Vec3f physicsDir(playerStats.mActorPushDir.x(), playerStats.mActorPushDir.y(), 0.f);
                if (physicsDir.normalize() > 0.01f)
                    pushDir = physicsDir;
            }
        }

        if (blockingNpc.isEmpty())
        {
            float bestDist2 = 52.f * 52.f;
            for (const Actor& actor : mActors)
            {
                if (actor.isInvalid())
                    continue;
                const MWWorld::Ptr& ptr = actor.getPtr();
                if (ptr == player)
                    continue;
                const osg::Vec3f delta = ptr.getRefData().getPosition().asVec3() - playerPos;
                if (std::abs(delta.z()) > 90.f)
                    continue;
                const float dist2 = delta.x() * delta.x() + delta.y() * delta.y();
                if (dist2 >= bestDist2 || dist2 < 1.f)
                    continue;
                osg::Vec3f toNpc(delta.x(), delta.y(), 0.f);
                toNpc.normalize();
                if (toNpc * wishDir < 0.55f)
                    continue;
                if (!AiYield::canNpcYield(ptr, player))
                    continue;
                bestDist2 = dist2;
                blockingNpc = ptr;
                pushDir = toNpc;
            }
        }

        if (blockingNpc.isEmpty())
        {
            mPushYieldTime = std::max(0.f, mPushYieldTime - duration * 2.5f);
            if (mPushYieldTime <= 0.f)
                mPushYieldTarget = {};
            return;
        }

        const ESM::RefNum targetRef = blockingNpc.getCellRef().getRefNum();
        if (targetRef == mPushYieldTarget)
            mPushYieldTime += duration;
        else
        {
            mPushYieldTarget = targetRef;
            mPushYieldTime = duration;
        }
        mPushYieldDir = pushDir;

        constexpr float kPushTriggerTime = 0.25f;
        if (mPushYieldTime >= kPushTriggerTime)
        {
            AiSequence& seq = blockingNpc.getClass().getCreatureStats(blockingNpc).getAiSequence();
            if (seq.getTypeId() == AiPackageTypeId::Yield)
            {
                static_cast<AiYield*>(seq.begin()->get())->notifyPush(mPushYieldDir);
            }
            else if (!seq.hasPackage(AiPackageTypeId::Yield))
            {
                const ESM::Position npcPos = blockingNpc.getRefData().getPosition();
                const bool returnToPost = AiYield::shouldReturnToPost(blockingNpc);
                seq.stack(AiYield(mPushYieldDir, returnToPost, npcPos.asVec3(), npcPos.rot[2], 0), blockingNpc);
            }
            mPushYieldTime = 0.12f;
        }
    }

    void Actors::updatePeacefulSqueezePose(float duration) const
    {
        if (!Settings::game().mBrutalEnabled || duration <= 0.f)
            return;

        const MWWorld::Ptr player = getPlayer();
        if (player.isEmpty() || !player.isInCell())
            return;

        const MWBase::World* world = MWBase::Environment::get().getWorld();
        CreatureStats& playerStats = player.getClass().getCreatureStats(player);
        const ESM::Position playerEsmPos = player.getRefData().getPosition();
        const osg::Vec3f playerPos = playerEsmPos.asVec3();
        const float playerYaw = playerEsmPos.rot[2];

        const bool playerEligible = !playerStats.isDead() && !playerStats.getKnockedDown()
            && !playerStats.mBrutalSliding && !playerStats.mBrutalSlideLow
            && !playerStats.inPairedAnimation() && !world->isSwimming(player) && !world->isFlying(player);

        constexpr float kStartDist = 58.f;
        constexpr float kFullDist = 40.f;
        const float kMaxNpcYaw = osg::DegreesToRadians(18.f);
        const float kMaxPlayerYaw = osg::DegreesToRadians(14.f);
        const float damp = 1.f - std::exp(-9.f * duration);

        auto smoothstep = [](float edge0, float edge1, float x) {
            const float t = std::clamp((x - edge0) / (edge1 - edge0), 0.f, 1.f);
            return t * t * (3.f - 2.f * t);
        };

        float playerTargetYaw = 0.f;
        float closestNpcDist = kStartDist;

        for (const Actor& actor : mActors)
        {
            if (actor.isInvalid())
                continue;
            const MWWorld::Ptr& ptr = actor.getPtr();
            if (ptr == player)
                continue;

            CreatureStats& stats = ptr.getClass().getCreatureStats(ptr);
            float npcTargetYaw = 0.f;

            if (playerEligible && ptr.isInCell() && ptr.getCell() == player.getCell()
                && ptr.getClass().isNpc() && !stats.isDead() && !stats.getKnockedDown()
                && !stats.inPairedAnimation() && stats.getDrawState() == DrawState::Nothing
                && !stats.getAiSequence().isInCombat()
                && !stats.getAiSequence().hasPackage(AiPackageTypeId::Pursue)
                && !world->isSwimming(ptr) && !world->isFlying(ptr))
            {
                const ESM::Position npcEsmPos = ptr.getRefData().getPosition();
                const osg::Vec3f delta = playerPos - npcEsmPos.asVec3();
                if (std::abs(delta.z()) < 105.f)
                {
                    const float distXY = std::hypot(delta.x(), delta.y());
                    if (distXY < kStartDist && distXY > 1.f)
                    {
                        const float alpha = smoothstep(kStartDist, kFullDist, distXY);
                        const osg::Vec2f toPlayerLocal
                            = Misc::rotateVec2f(osg::Vec2f(delta.x(), delta.y()), npcEsmPos.rot[2]);
                        const float sideFactor = -std::clamp(toPlayerLocal.x() / 16.f, -1.f, 1.f);
                        npcTargetYaw = sideFactor * alpha * kMaxNpcYaw;

                        if (distXY < closestNpcDist)
                        {
                            closestNpcDist = distXY;
                            const osg::Vec2f toNpcLocal
                                = Misc::rotateVec2f(osg::Vec2f(-delta.x(), -delta.y()), playerYaw);
                            const float playerSideFactor = -std::clamp(toNpcLocal.x() / 16.f, -1.f, 1.f);
                            playerTargetYaw = playerSideFactor * alpha * kMaxPlayerYaw;
                        }
                    }
                }
            }

            stats.mBrutalSqueezeYaw += (npcTargetYaw - stats.mBrutalSqueezeYaw) * damp;
            if (std::abs(stats.mBrutalSqueezeYaw) < 0.0005f && npcTargetYaw == 0.f)
                stats.mBrutalSqueezeYaw = 0.f;
        }

        if (!playerEligible || playerStats.getDrawState() != DrawState::Nothing)
            playerTargetYaw = 0.f;
        playerStats.mBrutalSqueezeYaw += (playerTargetYaw - playerStats.mBrutalSqueezeYaw) * damp;
        if (std::abs(playerStats.mBrutalSqueezeYaw) < 0.0005f && playerTargetYaw == 0.f)
            playerStats.mBrutalSqueezeYaw = 0.f;
    }

    void Actors::update(float duration, bool paused)
    {
        updateSwordClinch(duration, paused);
        if (!paused)
        {
            updatePlayerGrab(duration);
            const float updateEquippedLightInterval = 1.0f;

            if (mTimerUpdateHello >= sUpdateHelloInterval)
                mTimerUpdateHello = 0;

            if (mTimerDisposeSummonsCorpses >= 0.2f)
                mTimerDisposeSummonsCorpses = 0;

            if (mTimerUpdateEquippedLight >= updateEquippedLightInterval)
                mTimerUpdateEquippedLight = 0;

            // show torches only when there are darkness and no precipitations
            MWBase::World* const world = MWBase::Environment::get().getWorld();
            const bool showTorches = world->useTorches();

            const MWWorld::Ptr player = getPlayer();
            const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();

            /// \todo move update logic to Actor class where appropriate

            SidingCache cachedAllies{ *this, true }; // will be filled as engageCombat iterates
            AdrenalineArrestCache arrestCache;

            const bool aiActive = MWBase::Environment::get().getMechanicsManager()->isAIActive();
            const ESM::RefNum attackedByPlayerNum = player.getClass().getCreatureStats(player).getHitAttemptActor();
            if (attackedByPlayerNum.isSet())
            {
                const MWWorld::Ptr playerHitAttemptActor
                    = MWBase::Environment::get().getWorldModel()->getPtr(attackedByPlayerNum);

                if (!playerHitAttemptActor.isInCell())
                    player.getClass().getCreatureStats(player).setHitAttemptActor({});
            }
            const int actorsProcessingRange = Settings::game().mActorsProcessingRange;
            const auto& game = Settings::game();
            const bool deferCombatFatigue = game.mBrutalEnabled && game.mBrutalStamina
                && (game.mBrutalStaminaCombat || game.mBrutalStaminaRegen || game.mBrutalStaminaSprint);
            const bool deferPlayerFatigue = deferCombatFatigue
                || (brutalKineticPlayerMovement() && !game.mBrutalStamina);

            // AI and magic effects update
            for (Actor& actor : mActors)
            {
                if (actor.isInvalid())
                    continue;
                const bool isPlayer = actor.getPtr() == player;
                CharacterController& ctrl = actor.getCharacterController();
                MWBase::LuaManager::ActorControls* luaControls
                    = MWBase::Environment::get().getLuaManager()->getActorControls(actor.getPtr());

                const float distSqr = (playerPos - actor.getPtr().getRefData().getPosition().asVec3()).length2();
                // AI processing is only done within given distance to the player.
                const bool inProcessingRange = distSqr <= actorsProcessingRange * actorsProcessingRange;

                // If dead or no longer in combat, no longer store any actors who attempted to hit us. Also remove for
                // the player.
                if (!isPlayer
                    && (actor.getPtr().getClass().getCreatureStats(actor.getPtr()).isDead()
                        || !actor.getPtr().getClass().getCreatureStats(actor.getPtr()).getAiSequence().isInCombat()
                        || !inProcessingRange))
                {
                    auto& inactiveStats = actor.getPtr().getClass().getCreatureStats(actor.getPtr());
                    if (inactiveStats.mBrutalBlindCombatActive)
                    {
                        inactiveStats.mBrutalBlindCombatActive = false;
                        inactiveStats.setAttackingOrSpell(false);
                    }
                    inactiveStats.mBrutalHasLastKnownPlayerPos = false;
                    inactiveStats.mBrutalLastHitFromPlayerAt = -1e9;
                    inactiveStats.mBrutalLastHitPlayerAt = -1e9;
                    inactiveStats.setHitAttemptActor({});
                    ESM::RefNum playerHitNum = player.getClass().getCreatureStats(player).getHitAttemptActor();
                    if (playerHitNum.isSet() && playerHitNum == actor.getPtr().getCellRef().getRefNum())
                        player.getClass().getCreatureStats(player).setHitAttemptActor({});
                }

                const Misc::TimerStatus engageCombatTimerStatus = actor.updateEngageCombatTimer(duration);

                // For dead actors we need to update looping spell particles
                auto& actorStats = actor.getPtr().getClass().getCreatureStats(actor.getPtr());
                if (actor.mWoundedRetreat && (actorStats.isDead() || !actorStats.mWristWound.active()))
                    actor.mWoundedRetreat.reset();
                if (actor.mBrutalPostCombatPickup
                    && (actorStats.isDead() || actorStats.getAiSequence().isInCombat()
                        || !Settings::game().mBrutalNpcWeaponPickup))
                {
                    actor.mBrutalPostCombatPickup->mNavigation.cancelBrutalPostCombatPickup(
                        actor.getPtr(), actor.mBrutalPostCombatPickup->mStorage);
                    actor.mBrutalPostCombatPickup.reset();
                }
                if (actorStats.isDead())
                {
                    actorStats.mBrutalExternalControlLock = 0;
                    // They can be added during the death animation
                    if (!actor.getPtr().getClass().getCreatureStats(actor.getPtr()).isDeathAnimationFinished())
                        adjustMagicEffects(actor.getPtr(), duration);
                    ctrl.updateContinuousVfx();
                }
                else
                {
                    MWWorld::Scene* worldScene = MWBase::Environment::get().getWorldScene();
                    const bool cellChanged = worldScene->hasCellChanged();
                    const MWWorld::Ptr actorPtr = actor.getPtr(); // make a copy of the map key to avoid it being
                                                                  // invalidated when the player teleports
                    updateActor(actorPtr, duration, isPlayer ? deferPlayerFatigue : deferCombatFatigue);

                    // Looping magic VFX update
                    // Note: we need to do this before any of the animations are updated.
                    // Reaching the text keys may trigger Hit / Spellcast (and as such, particles),
                    // so updating VFX immediately after that would just remove the particle effects instantly.
                    // There needs to be a magic effect update in between.
                    ctrl.updateContinuousVfx();

                    if (!cellChanged && worldScene->hasCellChanged())
                    {
                        return; // for now abort update of the old cell when cell changes by teleportation magic effect
                                // a better solution might be to apply cell changes at the end of the frame
                    }
                    int externalControlLock = 0;
                    if (!isPlayer)
                    {
                        auto& npcStats = actorStats;
                        npcStats.mBrutalBlindCombatActive = false;
                        npcStats.mBrutalFullBodyRecovery = ctrl.isFullBodyRecovery();
                        if (npcStats.inPairedAnimation() || !npcStats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
                            || npcStats.mBrutalBackstabVictim || npcStats.mBrutalGroundFinisherVictim
                            || npcStats.mBrutalAdrenalineFinisherVictim)
                            externalControlLock = 3;
                    }
                    const auto& wound = actorStats.mWristWound;
                    if (!isPlayer && wound.active() && !actorStats.isDead())
                    {
                        auto& victim = actorStats;
                        externalControlLock = 3;
                        victim.setAttackingOrSpell(false);
                        victim.setDrawState(DrawState::Nothing);
                        victim.setMovementFlag(CreatureStats::Flag_Run, false);
                        victim.setMovementFlag(CreatureStats::Flag_ForceRun, false);
                        victim.setMovementFlag(CreatureStats::Flag_Sneak, false);
                        ctrl.setHeadTrackTarget({});
                        auto& movement = actorPtr.getClass().getMovementSettings(actorPtr);
                        movement = {};
                        const double now = world->getTimeManager()->getSimulationTime();
                        if (now >= wound.mDeadline)
                        {
                            auto health = victim.getHealth();
                            health.setCurrent(0.f);
                            victim.setHealth(health);
                            const bool old = std::exchange(victim.mBrutalKillFromPowered, wound.mPowered);
                            MWBase::Environment::get().getMechanicsManager()->actorKilled(actorPtr, player);
                            victim.mBrutalKillFromPowered = old;
                        }
                        else if (now - wound.mStart >= 1.65 && inProcessingRange && isConscious(actorPtr)
                            && !victim.getKnockedDown() && !victim.isParalyzed())
                        {
                            if (!actor.mWoundedRetreat)
                                actor.mWoundedRetreat = std::make_shared<WoundedRetreat>();
                            auto& retreat = *actor.mWoundedRetreat;
                            auto& storage = retreat.mStorage;
                            if (storage.mCell != actorPtr.getCell())
                            {
                                storage.mCell = actorPtr.getCell();
                                storage.startFleeing();
                                storage.mBrutalFleeing = true;
                            }
                            retreat.mNavigation.updateFleeing(actorPtr, player, duration,
                                ctrl.getSupportedMovementDirections(), storage);
                        }
                    }
                    else if (aiActive && inProcessingRange)
                    {
                        if (!isPlayer && engageCombatTimerStatus == Misc::TimerStatus::Elapsed)
                        {
                            adjustCommandedActor(actor.getPtr());

                            for (const Actor& otherActor : mActors)
                            {
                                if (otherActor.isInvalid())
                                    continue;
                                if (otherActor.getPtr() == actor.getPtr())
                                    continue;
                                engageCombat(
                                    actor.getPtr(), otherActor.getPtr(), cachedAllies, otherActor.getPtr() == player);
                            }
                        }
                        if (actor.updateHeadTrackTimer(duration, 0.3f))
                            updateHeadTracking(actor.getPtr(), mActors, isPlayer, ctrl);

                        if (actor.getPtr().getClass().isNpc() && !isPlayer)
                            updateCrimePursuit(actor.getPtr(), duration, cachedAllies, &arrestCache);

                        if (!isPlayer)
                        {
                            CreatureStats& stats = actor.getPtr().getClass().getCreatureStats(actor.getPtr());
                            if (isConscious(actor.getPtr()) && !stats.inPairedAnimation()
                                && !stats.mBrutalBackstabVictim && !stats.mBrutalGroundFinisherVictim
                                && !stats.mBrutalAdrenalineFinisherVictim)
                            {
                                if (!(luaControls && luaControls->mDisableAI))
                                {
                                    bool recoveringOwnGear = false;
                                    if (!stats.getAiSequence().isInCombat() && Settings::game().mBrutalNpcWeaponPickup
                                        && (!stats.mBrutalDroppedGear.empty() || actor.mBrutalPostCombatPickup))
                                    {
                                        if (!actor.mBrutalPostCombatPickup)
                                            actor.mBrutalPostCombatPickup = std::make_shared<PostCombatPickup>();
                                        recoveringOwnGear = actor.mBrutalPostCombatPickup->mNavigation
                                            .updateBrutalPostCombatPickup(
                                                actor.getPtr(), ctrl, actor.mBrutalPostCombatPickup->mStorage, duration);
                                        if (!recoveringOwnGear && stats.mBrutalDroppedGear.empty())
                                            actor.mBrutalPostCombatPickup.reset();
                                    }
                                    if (!recoveringOwnGear)
                                    {
                                        stats.getAiSequence().execute(actor.getPtr(), ctrl, duration);
                                        updateGreetingState(actor.getPtr(), actor, mTimerUpdateHello > 0);
                                        playIdleDialogue(actor.getPtr());
                                    }
                                    updateMovementSpeed(actor.getPtr());
                                }
                                else
                                {
                                    if (actor.mBrutalPostCombatPickup)
                                    {
                                        actor.mBrutalPostCombatPickup->mNavigation.cancelBrutalPostCombatPickup(
                                            actor.getPtr(), actor.mBrutalPostCombatPickup->mStorage);
                                        actor.mBrutalPostCombatPickup.reset();
                                    }
                                    if (stats.getAiSequence().isInCombat())
                                    {
                                        externalControlLock = std::max(externalControlLock,
                                            stats.getAiSequence().executeBrutalExternalAI(
                                                actor.getPtr(), ctrl, duration, *luaControls));
                                    }
                                }
                            }
                        }
                    }
                    else if (aiActive && !isPlayer && isConscious(actor.getPtr())
                        && !actor.getPtr().getClass().getCreatureStats(actor.getPtr()).inPairedAnimation()
                        && !actor.getPtr().getClass().getCreatureStats(actor.getPtr()).mBrutalBackstabVictim
                        && !actor.getPtr().getClass().getCreatureStats(actor.getPtr()).mBrutalGroundFinisherVictim
                        && !actor.getPtr().getClass().getCreatureStats(actor.getPtr()).mBrutalAdrenalineFinisherVictim
                        && !(luaControls && luaControls->mDisableAI))
                    {
                        CreatureStats& stats = actor.getPtr().getClass().getCreatureStats(actor.getPtr());
                        stats.getAiSequence().execute(actor.getPtr(), ctrl, duration, /*outOfRange*/ true);
                    }

                    if (!isPlayer)
                    {
                        auto& stats = actor.getPtr().getClass().getCreatureStats(actor.getPtr());
                        // Keep Brutal full-body and guard ownership across external Lua combat/AI mods
                        // (e.g. Mercy: CAO, Take Cover, Fair Care, N'Garde), including when native AI is active.
                        if (ctrl.isBrutalNpcActionActive() || ctrl.isBrutalBowKicking() || ctrl.isBrutalPickingUp()
                            || ctrl.isApproaching() || stats.mBrutalGrab == CreatureStats::GrabPhase::Approach
                            || stats.inPairedAnimation() || stats.mBrutalGroundFinisherVictim
                            || stats.mBrutalAdrenalineFinisherVictim || stats.mBrutalBlindCombatActive)
                            externalControlLock = 3;
                        else if (stats.getKnockedDown() || stats.mBrutalFullBodyRecovery || stats.mBrutalGuardBreakRecoil)
                            externalControlLock = std::max(externalControlLock, 2);
                        else if (stats.mBrutalNpcGuardRequested
                            && !(luaControls && luaControls->mBrutalExternalAiSuppress))
                            externalControlLock = std::max(externalControlLock, stats.mBrutalMissileGuard ? 1 : 2);
                        stats.mBrutalExternalControlLock = externalControlLock;
                        stats.mBrutalExternalMeleeRange = luaControls && luaControls->mBrutalExternalAiManaged
                                && stats.getDrawState() == DrawState::Weapon
                            ? ctrl.getNpcMeleeReach() : 0.f;
                        stats.mBrutalExternalPlantedStrike = luaControls && luaControls->mBrutalExternalAiManaged
                            && stats.getDrawState() == DrawState::Weapon && ctrl.getNpcPairedReach() > 0.f
                            && ctrl.isBrutalMeleeAttackActive() && !ctrl.isBrutalNpcActionActive();
                    }

                    if (inProcessingRange && actor.getPtr().getClass().isNpc())
                    {
                        // We can not update drowning state for actors outside of AI distance - they can not resurface
                        // to breathe
                        updateDrowning(actor.getPtr(), duration, ctrl.isKnockedOut(), isPlayer);
                    }
                    if (!wound.active() && mTimerUpdateEquippedLight == 0
                        && actor.getPtr().getClass().hasInventoryStore(actor.getPtr()))
                        updateEquippedLight(actor.getPtr(), updateEquippedLightInterval, showTorches);

                    if (luaControls != nullptr && isConscious(actor.getPtr()))
                        updateLuaControls(actor.getPtr(), isPlayer, *luaControls, externalControlLock);
                }
            }

            if (Settings::game().mBrutalEnabled)
            {
                if (aiActive)
                    updatePeacefulYield(duration);
                updatePeacefulSqueezePose(duration);
            }
            else
            {
                mPushYieldTime = 0.f;
                mPushYieldTarget = {};
            }

            if (Settings::game().mNPCsAvoidCollisions)
                predictAndAvoidCollisions(duration);

            mTimerUpdateEquippedLight += duration;
            mTimerUpdateHello += duration;
            mTimerDisposeSummonsCorpses += duration;

            // Animation/movement update
            CharacterController* playerCharacter = nullptr;
            for (Actor& actor : mActors)
            {
                if (actor.isInvalid())
                    continue;
                const bool isPlayer = actor.getPtr() == player;
                CreatureStats& stats = actor.getPtr().getClass().getCreatureStats(actor.getPtr());
                // A detached part or an always-active AI package can only extend
                // the processing range. Most actors already qualify by position.
                bool inRange = isPlayer
                    || (playerPos - actor.getPtr().getRefData().getPosition().asVec3()).length() <= actorsProcessingRange;
                if (!inRange)
                    inRange = world->getMinDetachedFragmentDistance(actor.getPtr(), playerPos) <= actorsProcessingRange;
                if (!inRange && !stats.isDead() && !stats.getKnockedDown() && !stats.isParalyzed())
                {
                    MWMechanics::AiSequence& seq = stats.getAiSequence();
                    inRange = !seq.isEmpty() && seq.getActivePackage().alwaysActive();
                }
                // Keep skeleton bone transforms updated off-screen while an actor is actively mid-swing
                // (fixes off-screen / behind-the-player / >2048u NPC swept melee hits with zero idle overhead).
                bool activeSweep = false;
                if (!isPlayer && inRange && Settings::game().mBrutalEnabled && Settings::game().mBrutalMeleeGeometry
                    && !stats.isDead() && stats.getDrawState() == DrawState::Weapon)
                {
                    if (const auto* weapAnim
                        = dynamic_cast<const MWRender::WeaponActorAnimation*>(world->getAnimation(actor.getPtr())))
                        activeSweep = weapAnim->hasActiveWeaponSweep();
                }
                const int activeFlag = (isPlayer || activeSweep) ? 2 : 1; // Can be changed back to '2' to keep updating
                                                                          // bounding boxes off screen
                const int active = inRange ? activeFlag : 0;

                CharacterController& ctrl = actor.getCharacterController();
                ctrl.setActive(active);

                if (!inRange)
                {
                    // Suspended animation must not suspend ordinary recovery.
                    if (deferCombatFatigue)
                        updateFatigue(actor.getPtr(), duration, false, true);
                    if (auto* anim = world->getAnimation(actor.getPtr()); anim && anim->isBakedInCorpseBatch())
                        anim->setRagdollSleeping(false);
                    if (auto* baseNode = actor.getPtr().getRefData().getBaseNode())
                        baseNode->setNodeMask(0);
                    world->setActorActive(actor.getPtr(), false);
                    continue;
                }

                world->setActorActive(actor.getPtr(), true);

                const bool isDead = stats.isDead();
                if (!isDead && stats.isParalyzed())
                    ctrl.skipAnim();

                // Handle player last, in case a cell transition occurs by casting a teleportation spell
                // (would invalidate the iterator)
                if (isPlayer)
                {
                    playerCharacter = &ctrl;
                    continue;
                }

                MWRender::Animation* anim = world->getAnimation(actor.getPtr());
                if (!anim || !anim->isBakedInCorpseBatch())
                    if (auto* baseNode = actor.getPtr().getRefData().getBaseNode())
                        baseNode->setNodeMask(MWRender::Mask_Actor);
                if (!anim || !anim->isBakedInCorpseBatch() || !isDead || !stats.isDeathAnimationFinished())
                    world->setActorCollisionMode(actor.getPtr(), true, !stats.isDeathAnimationFinished());

                if (!actor.getPositionAdjusted())
                {
                    actor.getPtr().getClass().adjustPosition(actor.getPtr(), false);
                    actor.setPositionAdjusted(true);
                }

                ctrl.update(duration);
                if (deferCombatFatigue && !isDead)
                    updateFatigue(actor.getPtr(), duration, false);

                updateVisibility(actor.getPtr(), ctrl, anim);
            }

            if (playerCharacter)
            {
                MWBase::Environment::get().getWorld()->applyDeferredPreviewRotationToPlayer(duration);
                playerCharacter->update(duration);
                if (deferPlayerFatigue)
                    updateFatigue(player, duration,
                        playerCharacter->isBrutalSprinting() || playerCharacter->isBrutalCrouchSprinting());
                playerCharacter->setVisibility(1.f);
                MWBase::LuaManager::ActorControls* luaControls
                    = MWBase::Environment::get().getLuaManager()->getActorControls(player);
                if (luaControls && player.getClass().getMovementSettings(player).mPosition[2] < 1)
                    luaControls->mJump = false;
            }

            for (auto it = mActors.begin(); it != mActors.end();)
            {
                if (it->isInvalid())
                {
                    it = mActors.erase(it);
                    continue;
                }
                const Actor& actor = *it;
                it++;
                const MWWorld::Class& cls = actor.getPtr().getClass();
                CreatureStats& stats = cls.getCreatureStats(actor.getPtr());

                // KnockedOutOneFrameLogic
                // Used for "OnKnockedOut" command
                // Put here to ensure that it's run for PRECISELY one frame.
                if (stats.getKnockedDown() && !stats.getKnockedDownOneFrame() && !stats.getKnockedDownOverOneFrame())
                { // Start it for one frame if necessary
                    stats.setKnockedDownOneFrame(true);
                }
                else if (stats.getKnockedDownOneFrame() && !stats.getKnockedDownOverOneFrame())
                { // Turn off KnockedOutOneframe
                    stats.setKnockedDownOneFrame(false);
                    stats.setKnockedDownOverOneFrame(true);
                }
            }

            killDeadActors();
            updateSneaking(playerCharacter, duration, cachedAllies);
        }
    }

    void Actors::notifyDied(const MWWorld::Ptr& actor)
    {
        actor.getClass().getCreatureStats(actor).notifyDied();

        ++mDeathCount[actor.getCellRef().getRefId()];

        MWBase::Environment::get().getLuaManager()->actorDied(actor);
    }

    void Actors::resurrect(const MWWorld::Ptr& ptr) const
    {
        const auto iter = mIndex.find(ptr.mRef);
        if (iter != mIndex.end())
        {
            if (iter->second->getCharacterController().isDead())
            {
                // Actor has been resurrected. Notify the CharacterController and re-enable collision.
                MWBase::Environment::get().getWorld()->enableActorCollision(iter->second->getPtr(), true);
                iter->second->getCharacterController().resurrect();
            }
        }
    }

    void Actors::killDeadActors()
    {
        for (Actor& actor : mActors)
        {
            if (actor.isInvalid())
                continue;
            const MWWorld::Class& cls = actor.getPtr().getClass();
            CreatureStats& stats = cls.getCreatureStats(actor.getPtr());

            if (!stats.isDead())
                continue;

            if (stats.isDeathAnimationFinished() && stats.mBrutalDeferredDeathVoiceTicks == 0
                && actor.getCharacterController().isDead())
                continue;

            if (stats.mBrutalDeferredDeathVoiceTicks > 0)
            {
                if (--stats.mBrutalDeferredDeathVoiceTicks == 0)
                    MWBase::Environment::get().getDialogueManager()->say(
                        actor.getPtr(), ESM::RefId::stringRefId("hit"),
                        Settings::game().mBrutalEnabled && Settings::game().mBrutalDeathVoiceInterrupt);
            }

            MWBase::Environment::get().getWorld()->removeActorPath(actor.getPtr());
            CharacterController::KillResult killResult = actor.getCharacterController().kill();
            if (killResult == CharacterController::Result_DeathAnimStarted)
            {
                const bool interruptVoice
                    = Settings::game().mBrutalEnabled && Settings::game().mBrutalDeathVoiceInterrupt;
                if (interruptVoice)
                    MWBase::Environment::get().getSoundManager()->stopSay(actor.getPtr());

                // Play dying words
                // Note: It's not known whether the soundgen tags scream, roar, and moan are reliable
                // for NPCs since some of the npc death animation files are missing them.
                if (!stats.mBrutalSilentBackstab && !stats.mBrutalSuppressDeathCry)
                {
                    const bool deferForDecap = interruptVoice && actor.getPtr().getClass().isNpc()
                        && actor.getPtr() != getPlayer() && Settings::game().mBrutalDismemberment
                        && Settings::game().mBrutalRagdoll;
                    if (deferForDecap)
                        stats.mBrutalDeferredDeathVoiceTicks = 2;
                    else
                        MWBase::Environment::get().getDialogueManager()->say(
                            actor.getPtr(), ESM::RefId::stringRefId("hit"), interruptVoice);
                }
                else
                {
                    stats.mBrutalSilentBackstab = false;
                    stats.mBrutalSuppressDeathCry = false;
                    stats.mBrutalBackstabTarget = {};
                    stats.mBrutalDeferredDeathVoiceTicks = 0;
                }

                // Apply soultrap
                if (actor.getPtr().getType() == ESM::Creature::sRecordId)
                    soulTrap(actor.getPtr());

                if (cls.isEssential(actor.getPtr()))
                    MWBase::Environment::get().getWindowManager()->messageBox("#{sKilledEssential}");
            }
            else if (killResult == CharacterController::Result_DeathAnimJustFinished)
            {
                const bool isPlayer = actor.getPtr() == getPlayer();
                notifyDied(actor.getPtr());

                // Reset magic effects and recalculate derived effects
                // One case where we need this is to make sure bound items are removed upon death
                const float vampirism
                    = stats.getMagicEffects().getOrDefault(ESM::MagicEffect::Vampirism).getMagnitude();
                stats.getActiveSpells().clear(actor.getPtr());
                // Make sure spell effects are removed
                purgeSpellEffects(actor.getPtr().getCellRef().getRefNum());

                stats.getMagicEffects().add(EffectKey(ESM::MagicEffect::Vampirism), vampirism);

                if (isPlayer)
                {
                    const auto state = MWBase::Environment::get().getStateManager();
                    // The classic death path ends the game at the start of the animation.
                    if (state->getState() == MWBase::StateManager::State_Ended)
                        state->askLoadRecent();
                }
                else
                {
                    // NPC death animation is over, disable actor collision
                    MWBase::Environment::get().getWorld()->enableActorCollision(actor.getPtr(), false);
                }
            }
        }
    }

    void Actors::cleanupSummonedCreature(ESM::RefNum creature) const
    {
        const MWWorld::Ptr ptr = MWBase::Environment::get().getWorldModel()->getPtr(creature);
        if (!ptr.isEmpty())
        {
            osg::Vec3f fxPos = ptr.getRefData().getPosition().asVec3();
            const auto dynamics = MWBase::Environment::get().getWorld()->getNpcRagdollDynamics(ptr);
            if (!dynamics.empty())
                fxPos = dynamics[0];
            MWBase::Environment::get().getWorld()->deleteObject(ptr);

            const ESM::Static* fx = MWBase::Environment::get().getESMStore()->get<ESM::Static>().search(
                ESM::RefId::stringRefId("VFX_Summon_End"));
            if (fx)
                MWBase::Environment::get().getWorld()->spawnEffect(
                    Misc::ResourceHelpers::correctMeshPath(fx->mModel.getNormalized()), "", fxPos);

            // Remove the summoned creature's summoned creatures as well.
            // Move out and clear first so cyclic summon chains cannot recurse infinitely.
            auto& creatureMap = ptr.getClass().getCreatureStats(ptr).getSummonedCreatureMap();
            auto children = std::move(creatureMap);
            creatureMap.clear();
            for (const auto& [_, refNum] : children)
                if (refNum != creature)
                    cleanupSummonedCreature(refNum);
        }

        purgeSpellEffects(creature);
    }

    bool Actors::isSummonedCreature(const MWWorld::Ptr& ptr) const
    {
        if (ptr.isEmpty() || ptr.getType() != ESM::Creature::sRecordId)
            return false;
        const ESM::RefNum refNum = ptr.getCellRef().getRefNum();
        if (!refNum.isSet())
            return false;
        for (const Actor& actor : mActors)
        {
            if (actor.isInvalid())
                continue;
            const auto& summons = actor.getPtr().getClass().getCreatureStats(actor.getPtr()).getSummonedCreatureMap();
            for (const auto& [_, summonedRef] : summons)
                if (summonedRef == refNum)
                    return true;
        }
        return false;
    }

    void Actors::purgeSpellEffects(ESM::RefNum creature) const
    {
        for (const Actor& actor : mActors)
        {
            if (actor.isInvalid())
                continue;
            MWMechanics::ActiveSpells& spells
                = actor.getPtr().getClass().getCreatureStats(actor.getPtr()).getActiveSpells();
            spells.purge(actor.getPtr(), creature);
        }
    }

    void Actors::rest(double hours, bool sleep) const
    {
        float duration = static_cast<float>(hours * 3600);
        const float timeScale = MWBase::Environment::get().getWorld()->getTimeManager()->getGameTimeScale();
        if (timeScale != 0.f)
            duration /= timeScale;

        const MWWorld::Ptr player = MWBase::Environment::get().getWorld()->getPlayerPtr();
        const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();
        const int actorsProcessingRange = Settings::game().mActorsProcessingRange;

        for (const Actor& actor : mActors)
        {
            if (actor.isInvalid())
                continue;
            if (actor.getPtr().getClass().getCreatureStats(actor.getPtr()).isDead())
            {
                adjustMagicEffects(actor.getPtr(), duration);
                continue;
            }

            if (!sleep || actor.getPtr() == player)
                restoreDynamicStats(actor.getPtr(), hours, sleep);

            if ((!actor.getPtr().getRefData().getBaseNode())
                || (playerPos - actor.getPtr().getRefData().getPosition().asVec3()).length2()
                    > actorsProcessingRange * actorsProcessingRange)
                continue;

            // Get rid of effects pending removal so they are not applied when resting
            updateMagicEffects(actor.getPtr());

            adjustMagicEffects(actor.getPtr(), duration);

            MWRender::Animation* animation = MWBase::Environment::get().getWorld()->getAnimation(actor.getPtr());
            if (animation)
            {
                animation->removeEffects();
                MWBase::Environment::get().getWorld()->applyLoopingParticles(actor.getPtr());
            }
        }

        fastForwardAi();
    }

    void Actors::updateSneaking(CharacterController* ctrl, float duration, SidingCache& cachedAllies)
    {
        const auto windowManager = MWBase::Environment::get().getWindowManager();
        if (!ctrl)
        {
            windowManager->setSneakVisibility(false);
            return;
        }

        const MWWorld::Ptr player = getPlayer();
        const auto mechanicsManager = MWBase::Environment::get().getMechanicsManager();

        const bool crouched = mechanicsManager->isSneaking(player);
        const auto& playerEffects = player.getClass().getCreatureStats(player).getMagicEffects();
        const bool magicStealth = playerEffects.getOrDefault(ESM::MagicEffect::Invisibility).getMagnitude() > 0.f
            || playerEffects.getOrDefault(ESM::MagicEffect::Chameleon).getMagnitude() >= 50.f;

        if (!crouched && !magicStealth)
        {
            mSneakSkillTimer = 0.f;
            windowManager->setSneakVisibility(false);
            return;
        }

        const auto world = MWBase::Environment::get().getWorld();
        const MWWorld::Store<ESM::GameSetting>& gmst = world->getStore().get<ESM::GameSetting>();
        static const float fSneakUseDist = gmst.find("fSneakUseDist")->mValue.getFloat();
        static const float fSneakUseDelay = gmst.find("fSneakUseDelay")->mValue.getFloat();

        if (mSneakTimer >= fSneakUseDelay)
            mSneakTimer = 0.f;

        if (!crouched && mSneakTimer > 0.f)
        {
            mSneakSkillTimer = 0.f;
            mSneakTimer += duration;
            return;
        }

        // Set when an NPC is within line of sight and distance, but is still unaware. Used for skill progress.
        bool avoidedNotice = false;
        bool detected = false;

        const osg::Vec3f position(player.getRefData().getPosition().asVec3());
        const float radius = std::min(fSneakUseDist, static_cast<float>(Settings::game().mActorsProcessingRange));
        const float radiusSq = radius * radius;
        const std::set<MWWorld::Ptr>* sidingActors = nullptr;

        for (const Actor& actor : mActors)
        {
            if (actor.isInvalid())
                continue;
            const MWWorld::Ptr& observer = actor.getPtr();
            if (observer == player)
                continue;
            if ((observer.getRefData().getPosition().asVec3() - position).length2() > radiusSq)
                continue;
            if (observer.getClass().getCreatureStats(observer).isDead())
                continue;

            if (!sidingActors)
                sidingActors = &cachedAllies.getActorsSidingWith(player);
            if (sidingActors->find(observer) != sidingActors->cend())
                continue;

            if (!world->getLOS(player, observer))
                continue;

            if (mechanicsManager->awarenessCheck(player, observer))
            {
                detected = true;
                avoidedNotice = false;
                break;
            }

            avoidedNotice = true;
        }

        // Sneaking time accumulates only while actually crouching (not passively standing in Chameleon).
        if (crouched)
        {
            mSneakSkillTimer = detected ? 0.f : mSneakSkillTimer + duration;
            if (avoidedNotice && mSneakSkillTimer > fSneakUseDelay)
            {
                mSneakSkillTimer -= fSneakUseDelay;
                player.getClass().skillUsageSucceeded(player, ESM::Skill::Sneak, ESM::Skill::Sneak_AvoidNotice);
            }
        }
        else
            mSneakSkillTimer = 0.f;

        if (mSneakTimer == 0.f)
            windowManager->setSneakVisibility(!detected);

        mSneakTimer += duration;
    }

    int Actors::getHoursToRest(const MWWorld::Ptr& ptr) const
    {
        const auto [healthPerHour, magickaPerHour] = getRestorationPerHourOfSleep(ptr);

        CreatureStats& stats = ptr.getClass().getCreatureStats(ptr);
        const bool stunted = stats.getMagicEffects().getOrDefault(ESM::MagicEffect::StuntedMagicka).getMagnitude() > 0;

        const float healthHours = healthPerHour > 0
            ? (stats.getHealth().getModified() - stats.getHealth().getCurrent()) / healthPerHour
            : 1.0f;
        const float magickaHours = magickaPerHour > 0 && !stunted
            ? (stats.getMagicka().getModified() - stats.getMagicka().getCurrent()) / magickaPerHour
            : 1.0f;

        return static_cast<int>(std::ceil(std::max(1.f, std::max(healthHours, magickaHours))));
    }

    int Actors::countDeaths(const ESM::RefId& id) const
    {
        const auto iter = mDeathCount.find(id);
        if (iter != mDeathCount.end())
            return iter->second;
        return 0;
    }

    bool Actors::staggerActor(const MWWorld::Ptr& ptr, std::string_view group) const
    {
        const auto iter = mIndex.find(ptr.mRef);
        return iter != mIndex.end() && iter->second->getCharacterController().stagger(group);
    }

    bool Actors::tryStartBrutalNpcCounterAction(
        const MWWorld::Ptr& npc, const MWWorld::Ptr& target, BrutalNpcAction action, float targetContact) const
    {
        const auto iter = mIndex.find(npc.mRef);
        if (iter == mIndex.end()
            || !iter->second->getCharacterController().startBrutalNpcAction(
                action, target, BrutalNpcCombat::Intent::AdrenalineCounter, nullptr, false, targetContact))
            return false;
        npc.getClass().getCreatureStats(npc).mBrutalExternalControlLock = 3;
        return true;
    }

    bool Actors::tryRaiseBrutalNpcGuard(
        const MWWorld::Ptr& npc, double duration, bool missile, bool adrenalineClash) const
    {
        const auto iter = mIndex.find(npc.mRef);
        return iter != mIndex.end()
            && iter->second->getCharacterController().tryRaiseBrutalNpcGuard(duration, missile, adrenalineClash);
    }

    bool Actors::tryForceBrutalNpcMove(
        const MWWorld::Ptr& npc, const MWWorld::Ptr& target, std::string_view move, std::string& reason)
    {
        reason.clear();
        if (npc.isEmpty() || target.isEmpty() || npc == target || !npc.getClass().isActor())
        {
            reason = "target is not an enemy actor";
            return false;
        }
        const auto iter = mIndex.find(npc.mRef);
        if (iter == mIndex.end())
        {
            reason = "actor is not active";
            return false;
        }
        const auto& game = Settings::game();
        if (!game.mBrutalEnabled || !game.mDarkMessiahNpcCombat || game.mBrutalClassicNpcAnimations
            || !game.mUseAdditionalAnimSources)
        {
            reason = "Dark Messiah NPC combat is disabled in settings";
            return false;
        }
        if (move == "grab")
            return tryForcePlayerGrab(npc, target, reason);

        auto& ctrl = iter->second->getCharacterController();
        auto& stats = npc.getClass().getCreatureStats(npc);
        const auto world = MWBase::Environment::get().getWorld();
        if (stats.isDead() || stats.isParalyzed() || stats.getKnockedDown() || ctrl.isDead() || ctrl.isKnockedDown()
            || ctrl.isKnockedOut())
        {
            reason = "actor is dead or incapacitated";
            return false;
        }
        if (!world->isOnGround(npc) || world->isSwimming(npc) || world->isFlying(npc))
        {
            reason = "actor must be standing on ground";
            return false;
        }
        const bool shove = move == "shove" || move == "shoulder";
        if (!ctrl.usesNpcMeleeRig()
            && !(ctrl.usesCreatureSpecials() && (move == "jump" || move == "kick" || move == "bash" || shove)))
        {
            reason = "actor's rig does not support this Dark Messiah combat move";
            return false;
        }

        MWWorld::Ptr existingTarget;
        auto& ai = stats.getAiSequence();
        if (!ai.getCombatTarget(existingTarget) || existingTarget != target)
            ai.stack(AiCombat(target), npc);

        if (stats.getDrawState() != DrawState::Weapon
            && !(move == "shove" && stats.getDrawState() == DrawState::Spell))
        {
            stats.setDrawState(DrawState::Weapon);
            reason = "weapon not drawn yet";
            return false;
        }

        const auto delta = target.getRefData().getPosition().asVec3() - npc.getRefData().getPosition().asVec3();
        const float horizDist = std::hypot(delta.x(), delta.y());
        if (horizDist > 1e-3f)
            world->rotateObject(npc, { 0.f, 0.f, std::atan2(delta.x(), delta.y()) });

        const ESM::Weapon* meleeWeapon = nullptr;
        if (npc.getClass().hasInventoryStore(npc))
        {
            auto& inv = npc.getClass().getInventoryStore(npc);
            const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (right != inv.end() && right->getType() == ESM::Weapon::sRecordId)
            {
                const auto* w = right->get<ESM::Weapon>()->mBase;
                const auto* wt = getWeaponType(w->mData.mType);
                if (wt && wt->mWeaponClass == ESM::WeaponType::Melee)
                    meleeWeapon = w;
            }
        }

        if (move == "jump")
        {
            if (!meleeWeapon)
            {
                reason = "jump attack requires a melee weapon";
                return false;
            }
            if (meleeWeapon->mData.mType == ESM::WeaponType::SpearTwoWide)
            {
                reason = "spears do not support jump attacks";
                return false;
            }
            if (!ctrl.hasBrutalNpcAction(BrutalNpcAction::AttackJump))
            {
                reason = "actor has no brutal_npc_attack_jump animation";
                return false;
            }
            if (horizDist > NpcApproach::MaxDistance)
            {
                reason = "still too far away to jump (" + std::to_string(static_cast<int>(std::round(horizDist)))
                    + " units)";
                return false;
            }
            if (delta.z() > 48.f)
            {
                reason = "target is too high above actor";
                return false;
            }
            if (!world->isOnGround(target) || world->isSwimming(target) || world->isFlying(target))
            {
                reason = "target must be standing on ground";
                return false;
            }
            const float reach = std::max(72.f, meleeWeapon->mData.mReach * 100.f);
            const auto plan = NpcApproach::plan(npc, target, 0.f, false, reach, 0.f, NpcApproach::Leap::Forced);
            if (!plan.jump())
            {
                reason = "no clear jump arc, ceiling clearance, or solid landing floor";
                return false;
            }
            if (!ctrl.startNpcApproach(plan, target, 0.f, true))
            {
                reason = "actor busy or could not start jump attack";
                return false;
            }
            const double simNow = world->getTimeManager()->getSimulationTime();
            target.getClass().getCreatureStats(target).mBrutalLeapReservedUntil
                = simNow + std::max(1.9f, plan.flight + .8f);
            return true;
        }

        if (shove)
        {
            const auto action = move == "shove" ? BrutalNpcAction::Shove : BrutalNpcAction::ShoulderBash;
            if (ctrl.startBrutalNpcAction(action, target, BrutalNpcCombat::Intent::Ordinary, nullptr, true))
                return true;
            reason = "actor busy or incompatible stance, equipment, strength or animation";
            return false;
        }

        if (move == "kick")
        {
            if (!ctrl.hasBrutalNpcAction(BrutalNpcAction::MeleeKick))
            {
                reason = "actor has no brutal_npc_kick animation";
                return false;
            }
            if (!ctrl.startBrutalNpcAction(BrutalNpcAction::MeleeKick, target, BrutalNpcCombat::Intent::Ordinary, nullptr, true))
            {
                reason = "could not start kick (actor busy or incompatible weapon state)";
                return false;
            }
            return true;
        }

        if (move == "bash")
        {
            bool hasShield = false;
            if (npc.getClass().hasInventoryStore(npc))
            {
                const auto& inv = npc.getClass().getInventoryStore(npc);
                const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                hasShield = left != inv.end() && left->getType() == ESM::Armor::sRecordId
                    && left->get<ESM::Armor>()->mBase->mData.mType == ESM::Armor::Shield;
            }
            const bool twoHanded = meleeWeapon && (getWeaponType(meleeWeapon->mData.mType)->mFlags & ESM::WeaponType::TwoHanded);
            if (!hasShield || twoHanded)
            {
                reason = twoHanded ? "shield bash requires a one-handed weapon with shield"
                                   : "actor has no shield equipped";
                return false;
            }
            if (!ctrl.hasBrutalNpcAction(BrutalNpcAction::ShieldBash))
            {
                reason = "actor has no brutal_npc_bash animation";
                return false;
            }
            if (!ctrl.startBrutalNpcAction(BrutalNpcAction::ShieldBash, target, BrutalNpcCombat::Intent::Ordinary, nullptr, true))
            {
                reason = "could not start shield bash (actor busy)";
                return false;
            }
            return true;
        }

        reason = "unknown move (use grab, jump, kick, bash, shove, or shoulder)";
        return false;
    }

    void Actors::cancelPlayerAttackForKick(const MWWorld::Ptr& player) const
    {
        const auto iter = mIndex.find(player.mRef);
        if (iter != mIndex.end())
            iter->second->getCharacterController().cancelAttackForKick();
    }

    void Actors::armBrutalPlayerKick(const MWWorld::Ptr& player,
        const MWBase::MechanicsManager::BrutalPlayerKickConfig& config) const
    {
        const auto iter = mIndex.find(player.mRef);
        if (iter != mIndex.end())
            iter->second->getCharacterController().armBrutalPlayerKick(config);
    }

    void Actors::cancelBrutalPlayerKick(const MWWorld::Ptr& player) const
    {
        const auto iter = mIndex.find(player.mRef);
        if (iter != mIndex.end())
            iter->second->getCharacterController().cancelBrutalPlayerKick();
    }

    void Actors::cancelBrutalActionsForFormChange(const MWWorld::Ptr& ptr)
    {
        if (mPlayerGrab && (mPlayerGrab->player == ptr || mPlayerGrab->attacker == ptr))
            dropHeldPlayer();
        const auto iter = mIndex.find(ptr.mRef);
        if (iter != mIndex.end())
            iter->second->getCharacterController().cancelBrutalActionsForFormChange();
    }

    void Actors::forceStateUpdate(const MWWorld::Ptr& ptr) const
    {
        const auto iter = mIndex.find(ptr.mRef);
        if (iter != mIndex.end())
            iter->second->getCharacterController().forceStateUpdate();
    }

    bool Actors::playAnimationGroup(
        const MWWorld::Ptr& ptr, std::string_view groupName, int mode, uint32_t number, bool scripted) const
    {
        const auto iter = mIndex.find(ptr.mRef);
        if (iter != mIndex.end())
        {
            return iter->second->getCharacterController().playGroup(groupName, mode, number, scripted);
        }
        else
        {
            Log(Debug::Warning) << "Warning: Actors::playAnimationGroup: Unable to find "
                                << ptr.getCellRef().getRefId();
            return false;
        }
    }

    bool Actors::playAnimationGroupLua(const MWWorld::Ptr& ptr, std::string_view groupName, uint32_t loops, float speed,
        std::string_view startKey, std::string_view stopKey, bool forceLoop)
    {
        const auto iter = mIndex.find(ptr.mRef);
        if (iter != mIndex.end())
            return iter->second->getCharacterController().playGroupLua(
                groupName, speed, startKey, stopKey, loops, forceLoop);
        return false;
    }

    void Actors::enableLuaAnimations(const MWWorld::Ptr& ptr, bool enable)
    {
        const auto iter = mIndex.find(ptr.mRef);
        if (iter != mIndex.end())
            iter->second->getCharacterController().enableLuaAnimations(enable);
    }

    void Actors::skipAnimation(const MWWorld::Ptr& ptr) const
    {
        const auto iter = mIndex.find(ptr.mRef);
        if (iter != mIndex.end())
            iter->second->getCharacterController().skipAnim();
    }

    bool Actors::checkAnimationPlaying(const MWWorld::Ptr& ptr, std::string_view groupName) const
    {
        const auto iter = mIndex.find(ptr.mRef);
        if (iter != mIndex.end())
            return iter->second->getCharacterController().isAnimPlaying(groupName);
        return false;
    }

    bool Actors::checkScriptedAnimationPlaying(const MWWorld::Ptr& ptr) const
    {
        const auto iter = mIndex.find(ptr.mRef);
        if (iter != mIndex.end())
            return iter->second->getCharacterController().isScriptedAnimPlaying();
        return false;
    }

    void Actors::persistAnimationStates() const
    {
        for (const Actor& actor : mActors)
        {
            if (!actor.isInvalid())
                actor.getCharacterController().persistAnimationState();
        }
    }

    void Actors::clearAnimationQueue(const MWWorld::Ptr& ptr, bool clearScripted)
    {
        const auto iter = mIndex.find(ptr.mRef);
        if (iter != mIndex.end())
            iter->second->getCharacterController().clearAnimQueue(clearScripted);
    }

    void Actors::getObjectsInRange(const osg::Vec3f& position, float radius, std::vector<MWWorld::Ptr>& out) const
    {
        for (const Actor& actor : mActors)
        {
            if (actor.isInvalid())
                continue;
            if ((actor.getPtr().getRefData().getPosition().asVec3() - position).length2() <= radius * radius)
                out.push_back(actor.getPtr());
        }
    }

    bool Actors::isAnyObjectInRange(const osg::Vec3f& position, float radius) const
    {
        for (const Actor& actor : mActors)
        {
            if (actor.isInvalid())
                continue;
            if ((actor.getPtr().getRefData().getPosition().asVec3() - position).length2() <= radius * radius)
                return true;
        }

        return false;
    }

    std::vector<MWWorld::Ptr> Actors::getActorsSidingWith(const MWWorld::Ptr& actorPtr, bool excludeInfighting) const
    {
        std::vector<MWWorld::Ptr> list;
        list.push_back(actorPtr);
        for (const Actor& actor : mActors)
        {
            if (actor.isInvalid())
                continue;
            const MWWorld::Ptr& iteratedActor = actor.getPtr();
            if (iteratedActor == getPlayer())
                continue;

            const bool sameActor = (iteratedActor == actorPtr);

            const CreatureStats& stats = iteratedActor.getClass().getCreatureStats(iteratedActor);
            if (stats.isDead())
                continue;

            // An actor counts as siding with this actor if Follow or Escort is the current AI package, or there are
            // only Wander packages before the Follow/Escort package Actors that are targeted by this actor's Follow or
            // Escort packages also side with them
            for (const auto& package : stats.getAiSequence())
            {
                if (excludeInfighting && !sameActor && package->getTypeId() == AiPackageTypeId::Combat
                    && package->targetIs(actorPtr))
                    break;
                if (package->sideWithTarget() && !package->getTarget().isEmpty())
                {
                    if (sameActor)
                    {
                        if (excludeInfighting)
                        {
                            MWWorld::Ptr ally = package->getTarget();
                            std::vector<MWWorld::Ptr> enemies;
                            if (ally.getClass().getCreatureStats(ally).getAiSequence().getCombatTargets(enemies)
                                && std::find(enemies.begin(), enemies.end(), actorPtr) != enemies.end())
                                break;
                            enemies.clear();
                            if (actorPtr.getClass().getCreatureStats(actorPtr).getAiSequence().getCombatTargets(enemies)
                                && std::find(enemies.begin(), enemies.end(), ally) != enemies.end())
                                break;
                        }
                        list.push_back(package->getTarget());
                    }
                    else if (package->targetIs(actorPtr))
                    {
                        list.push_back(iteratedActor);
                    }
                    break;
                }
                else if (package->getTypeId() > AiPackageTypeId::Wander
                    && package->getTypeId() <= AiPackageTypeId::Activate) // Don't count "fake" package types
                    break;
            }
        }
        return list;
    }

    std::vector<MWWorld::Ptr> Actors::getActorsFollowing(const MWWorld::Ptr& actorPtr) const
    {
        std::vector<MWWorld::Ptr> list;
        forEachFollowingPackage(
            mActors, actorPtr, getPlayer(), [&](const Actor& actor, const std::shared_ptr<AiPackage>& package) {
                if (package->followTargetThroughDoors() && package->targetIs(actorPtr))
                    list.push_back(actor.getPtr());
                else if (package->getTypeId() != AiPackageTypeId::Combat
                    && package->getTypeId() != AiPackageTypeId::Wander)
                    return false;
                return true;
            });
        return list;
    }

    void Actors::getActorsFollowing(const MWWorld::Ptr& actor, std::set<MWWorld::Ptr>& out) const
    {
        auto followers = getActorsFollowing(actor);
        for (const MWWorld::Ptr& follower : followers)
            if (out.insert(follower).second)
                getActorsFollowing(follower, out);
    }

    void Actors::getActorsSidingWith(
        const MWWorld::Ptr& actor, std::set<MWWorld::Ptr>& out, bool excludeInfighting) const
    {
        auto followers = getActorsSidingWith(actor, excludeInfighting);
        for (const MWWorld::Ptr& follower : followers)
            if (out.insert(follower).second && follower != actor)
                getActorsSidingWith(follower, out, excludeInfighting);
    }

    std::vector<int> Actors::getActorsFollowingIndices(const MWWorld::Ptr& actor) const
    {
        std::vector<int> list;
        forEachFollowingPackage(
            mActors, actor, getPlayer(), [&](const Actor&, const std::shared_ptr<AiPackage>& package) {
                if (package->followTargetThroughDoors() && package->targetIs(actor))
                {
                    list.push_back(static_cast<const AiFollow*>(package.get())->getFollowIndex());
                    return false;
                }
                else if (package->getTypeId() != AiPackageTypeId::Combat
                    && package->getTypeId() != AiPackageTypeId::Wander)
                    return false;
                return true;
            });
        return list;
    }

    std::map<int, MWWorld::Ptr> Actors::getActorsFollowingByIndex(const MWWorld::Ptr& actor) const
    {
        std::map<int, MWWorld::Ptr> map;
        forEachFollowingPackage(
            mActors, actor, getPlayer(), [&](const Actor& otherActor, const std::shared_ptr<AiPackage>& package) {
                if (package->followTargetThroughDoors() && package->targetIs(actor))
                {
                    const int index = static_cast<const AiFollow*>(package.get())->getFollowIndex();
                    map[index] = otherActor.getPtr();
                    return false;
                }
                else if (package->getTypeId() != AiPackageTypeId::Combat
                    && package->getTypeId() != AiPackageTypeId::Wander)
                    return false;
                return true;
            });
        return map;
    }

    std::vector<MWWorld::Ptr> Actors::getActorsFighting(const MWWorld::Ptr& actor) const
    {
        std::vector<MWWorld::Ptr> list;
        std::vector<MWWorld::Ptr> neighbors;
        const osg::Vec3f position(actor.getRefData().getPosition().asVec3());
        getObjectsInRange(position, static_cast<float>(Settings::game().mActorsProcessingRange), neighbors);
        for (const MWWorld::Ptr& neighbor : neighbors)
        {
            if (neighbor == actor)
                continue;

            const CreatureStats& stats = neighbor.getClass().getCreatureStats(neighbor);
            if (stats.isDead())
                continue;

            if (stats.getAiSequence().isInCombat(actor))
                list.push_back(neighbor);
        }
        return list;
    }

    std::vector<MWWorld::Ptr> Actors::getEnemiesNearby(const MWWorld::Ptr& actor) const
    {
        std::vector<MWWorld::Ptr> list;
        std::vector<MWWorld::Ptr> neighbors;
        osg::Vec3f position(actor.getRefData().getPosition().asVec3());
        getObjectsInRange(position, static_cast<float>(Settings::game().mActorsProcessingRange), neighbors);

        std::set<MWWorld::Ptr> followers;
        getActorsFollowing(actor, followers);
        for (const MWWorld::Ptr& neighbor : neighbors)
        {
            const CreatureStats& stats = neighbor.getClass().getCreatureStats(neighbor);
            if (stats.isDead() || neighbor == actor || neighbor.getClass().isPureWaterCreature(neighbor))
                continue;

            const bool isFollower = followers.find(neighbor) != followers.end();

            if (stats.getAiSequence().isInCombat(actor) || (MWMechanics::isAggressive(neighbor, actor) && !isFollower))
                list.push_back(neighbor);
        }
        return list;
    }

    void Actors::write(ESM::ESMWriter& writer, Loading::Listener& listener) const
    {
        writer.startRecord(ESM::REC_DCOU);
        for (const auto& [id, count] : mDeathCount)
        {
            writer.writeHNRefId("ID__", id);
            writer.writeHNT("COUN", count);
        }
        writer.endRecord(ESM::REC_DCOU);
    }

    void Actors::readRecord(ESM::ESMReader& reader, uint32_t type)
    {
        if (type == ESM::REC_DCOU)
        {
            while (reader.isNextSub("ID__"))
            {
                ESM::RefId id = reader.getRefId();
                int count;
                reader.getHNT(count, "COUN");
                if (MWBase::Environment::get().getESMStore()->find(id))
                    mDeathCount[id] = count;
            }
        }
    }

    void Actors::clear()
    {
        finishPlayerGrab();
        mNextGrabCheck = 0.;
        finishSwordClinch("loaded", false, false);
        AiCombat::clearBrutalPickupClaims();
        mSwordClinchUseHeld = false;
        mIndex.clear();
        mActors.clear();
        mCollisionCache.clear();
        mDeathCount.clear();
        mSneakSkillTimer = 0.f;
        mPushYieldTarget = {};
        mPushYieldTime = 0.f;
        mPushYieldDir = {};
    }

    void Actors::updateMagicEffects(const MWWorld::Ptr& ptr) const
    {
        adjustMagicEffects(ptr, 0.f);
    }

    bool Actors::isReadyToBlock(const MWWorld::Ptr& ptr) const
    {
        const auto it = mIndex.find(ptr.mRef);
        if (it == mIndex.end())
            return false;

        return it->second->getCharacterController().isReadyToBlock();
    }

    bool Actors::isCastingSpell(const MWWorld::Ptr& ptr) const
    {
        const auto it = mIndex.find(ptr.mRef);
        if (it == mIndex.end())
            return false;

        return it->second->getCharacterController().isCastingSpell();
    }

    bool Actors::isMeleeAttackActive(const MWWorld::Ptr& ptr) const
    {
        const auto it = mIndex.find(ptr.mRef);
        return it != mIndex.end() && it->second->getCharacterController().isBrutalMeleeAttackActive();
    }

    bool Actors::isMissileAttackActive(const MWWorld::Ptr& ptr) const
    {
        const auto it = mIndex.find(ptr.mRef);
        return it != mIndex.end() && it->second->getCharacterController().isMissileAttackActive();
    }

    bool Actors::isAttackingOrSpell(const MWWorld::Ptr& ptr) const
    {
        const auto it = mIndex.find(ptr.mRef);
        if (it == mIndex.end())
            return false;

        return it->second->getCharacterController().isAttackingOrSpell();
    }

    int Actors::getGreetingTimer(const MWWorld::Ptr& ptr) const
    {
        const auto it = mIndex.find(ptr.mRef);
        if (it == mIndex.end())
            return 0;

        return it->second->getGreetingTimer();
    }

    float Actors::getAngleToPlayer(const MWWorld::Ptr& ptr) const
    {
        const auto it = mIndex.find(ptr.mRef);
        if (it == mIndex.end())
            return 0.f;

        return it->second->getAngleToPlayer();
    }

    GreetingState Actors::getGreetingState(const MWWorld::Ptr& ptr) const
    {
        const auto it = mIndex.find(ptr.mRef);
        if (it == mIndex.end())
            return GreetingState::None;

        return it->second->getGreetingState();
    }

    void Actors::fastForwardAi() const
    {
        if (!MWBase::Environment::get().getMechanicsManager()->isAIActive())
            return;

        for (const Actor& actor : mActors)
        {
            if (actor.isInvalid())
                continue;
            const MWWorld::Ptr ptr = actor.getPtr();
            if (ptr == getPlayer() || !isConscious(ptr) || ptr.getClass().getCreatureStats(ptr).isParalyzed())
                continue;
            MWMechanics::AiSequence& seq = ptr.getClass().getCreatureStats(ptr).getAiSequence();
            seq.fastForward(ptr);
        }
    }

    const std::set<MWWorld::Ptr>& SidingCache::getActorsSidingWith(const MWWorld::Ptr& actor)
    {
        // If we have already found actor's allies, use the cache
        const auto search = mCache.find(actor);
        if (search != mCache.end())
            return search->second;
        std::set<MWWorld::Ptr>& out = mCache[actor];
        for (const MWWorld::Ptr& follower : mActors.getActorsSidingWith(actor, mExcludeInfighting))
        {
            if (out.insert(follower).second && follower != actor)
            {
                const auto& allies = getActorsSidingWith(follower);
                out.insert(allies.begin(), allies.end());
            }
        }

        // Cache ptrs and their sets of allies
        for (const MWWorld::Ptr& iter : out)
        {
            if (iter == actor)
                continue;
            mCache[iter].insert(out.begin(), out.end());
        }
        return out;
    }
}
