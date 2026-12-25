#include "archertactics.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <vector>

#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/misc/rng.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/world.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/inventorystore.hpp"

#include "actorutil.hpp"
#include "aicombat.hpp"
#include "aicombataction.hpp"
#include "brutaloptions.hpp"
#include "character.hpp"
#include "combat.hpp"
#include "npcstats.hpp"
#include "weapontype.hpp"

namespace MWMechanics
{
    namespace
    {
        using namespace MWPhysics::Layers;
        constexpr int Solid = WORLD | HEIGHTMAP | DOOR | DYNAMIC_WORLD;
        constexpr float Arrival = 19.f;
        constexpr int MaxCoverQueries = 56;

        MWBase::World& world()
        {
            return *MWBase::Environment::get().getWorld();
        }

        double clockTime()
        {
            return world().getTimeManager()->getSimulationTime();
        }

        osg::Vec3f position(const MWWorld::Ptr& ptr)
        {
            return ptr.getRefData().getPosition().asVec3();
        }

        bool rangedThreat(const MWWorld::Ptr& target)
        {
            if (target.getClass().getCreatureStats(target).getDrawState() == DrawState::Spell)
                return true;
            if (!target.getClass().hasInventoryStore(target))
                return false;
            ESM::RefId type;
            getActiveWeapon(target, &type);
            return isWeaponType(type) && getWeaponType(type)->mWeaponClass != ESM::WeaponType::Melee;
        }

        // Check the whole short, direct corridor, including intermediate ground.
        // Leave routes around walls and longer journeys to the normal pathfinder.
        bool stepTo(const MWWorld::Ptr& actor, const osg::Vec3f& start, osg::Vec3f& end, int* queries = nullptr)
        {
            const auto* rays = world().getRayCasting();
            const int count = std::max(1, static_cast<int>(std::ceil((end - start).length() / 42.f)));
            osg::Vec3f prev = start;
            for (int i = 1; i <= count; ++i)
            {
                auto p = start + (end - start) * (float(i) / count);
                p.z() = prev.z();
                if (queries)
                    *queries += 1;
                const auto floor = rays->castRay(p + osg::Z_AXIS * 25.f, p - osg::Z_AXIS * 32.f, WORLD | HEIGHTMAP);
                if (!floor.mHit || floor.mHitNormal.z() < .68f || world().isUnderwater(actor.getCell(), floor.mHitPos))
                    return false;
                p = floor.mHitPos + osg::Z_AXIS * 5.f;
                if (queries)
                    *queries += 1;
                if (!rays->isActorPathClear(actor, prev + osg::Z_AXIS * 5.f, p))
                    return false;
                prev = floor.mHitPos;
            }
            end = prev;
            return true;
        }

        bool protectedFrom(
            const MWWorld::Ptr& actor, const MWWorld::Ptr& target, const osg::Vec3f& p, int* queries = nullptr)
        {
            const auto from = position(target) + osg::Z_AXIS * (world().getHalfExtents(target).z() * 1.7f);
            const auto to = p + osg::Z_AXIS * (world().getHalfExtents(actor).z() * 1.85f);
            // Trace outwards so the nearest shelter wins even if there is
            // another obstacle closer to the shooter.
            if (queries)
                *queries += 1;
            const auto hit = world().getRayCasting()->castRay(to, from, Solid);
            return hit.mHit && (to - hit.mHitPos).length() < 210.f;
        }

        bool clearShotInternal(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, const osg::Vec3f& origin,
            float strength, const osg::Vec3f& lead, int* queries)
        {
            const auto from = origin + osg::Z_AXIS * (world().getHalfExtents(actor).z() * 1.72f);
            const auto to = position(target) + lead + osg::Z_AXIS * (world().getHalfExtents(target).z() * 1.35f);
            ESM::RefId type;
            getActiveWeapon(actor, &type);
            const bool thrown = type == ESM::WeaponType::MarksmanThrown;
            const float speed = std::max(1.f, getProjectileLaunchSpeed(
                thrown, type == ESM::WeaponType::MarksmanCrossbow ? 1.f : strength));
            const float flight = (to - from).length() / speed;
            const float drop = MWMechanics::physicalProjectiles() ? .5f * getProjectileGravity() * flight * flight : 0.f;
            const int steps = std::clamp(static_cast<int>(std::ceil(std::sqrt(std::max(0.f, drop) / 4.f))), 1, 12);
            const std::array<MWWorld::ConstPtr, 2> ignore{ actor, target };
            auto prev = from;
            for (int i = 1; i <= steps; ++i)
            {
                const float t = float(i) / steps;
                const auto p = from + (to - from) * t + osg::Z_AXIS * (drop * t * (1.f - t));
                if (queries)
                    *queries += 1;
                if (world().getRayCasting()->castSphere(prev, p, 2.f, Solid | ACTOR, 0xff, ignore).mHit)
                    return false;
                prev = p;
            }
            return true;
        }

        // A snapshot lives for one planning tick. Claims belong to the combat
        // package and disappear with it, including on death, unload or AI takeover.
        struct Allies
        {
            struct Archer
            {
                osg::Vec3f mPosition;
                ESM::RefNum mId;
                const ArcherTactics* mPlan;
            };
            std::vector<Archer> mArchers;
            std::vector<osg::Vec3f> mShields;
            bool mMoving = false;
            bool mCovering = false;

            void clear()
            {
                mArchers.clear();
                mShields.clear();
                mMoving = false;
                mCovering = false;
            }

            void observe(const MWWorld::Ptr& actor, const MWWorld::Ptr& enemy, double now)
            {
                clear();
                thread_local std::vector<MWWorld::Ptr> neighbors;
                neighbors.clear();
                struct ClearNeighbors
                {
                    std::vector<MWWorld::Ptr>& vec;
                    ~ClearNeighbors() { vec.clear(); }
                } guard{ neighbors };
                MWBase::Environment::get().getMechanicsManager()->getActorsInRange(position(actor), 720.f, neighbors);
                for (const auto& other : neighbors)
                {
                    if (other == actor || other == enemy || !other.getClass().isNpc())
                        continue;
                    const auto& stats = other.getClass().getCreatureStats(other);
                    const auto& ai = stats.getAiSequence();
                    MWWorld::Ptr opponent;
                    if (stats.isDead() || stats.getKnockedDown() || stats.isParalyzed() || ai.isFleeing()
                        || stats.getDrawState() != DrawState::Weapon || !ai.getCombatTarget(opponent)
                        || opponent != enemy || ai.isInCombat(actor) || !world().getLOS(actor, other))
                        continue;
                    ESM::RefId type;
                    getActiveWeapon(other, &type);
                    if (!ArcherTactics::supports(type))
                    {
                        const auto& inv = other.getClass().getInventoryStore(other);
                        const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                        if (shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                            && shield->get<ESM::Armor>()->mBase->mData.mType == ESM::Armor::Shield)
                            mShields.push_back(position(other));
                        continue;
                    }
                    const auto* plan = ai.getArcherTactics();
                    const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(other);
                    if (!plan || !ArcherTactics::enabled(other) || (controls && controls->mBrutalTakeCover)
                        || plan->mTarget != enemy.getCellRef().getRefNum() || now - plan->mLastUpdate > .4)
                        continue;
                    mArchers.push_back({ position(other), other.getCellRef().getRefNum(), plan });
                    mMoving |= plan->mOwnsMovement && !plan->mCovering;
                    mCovering |= plan->mCovering;
                }
            }

            bool available(const osg::Vec3f& point, double now) const
            {
                for (const auto& ally : mArchers)
                {
                    const auto& plan = *ally.mPlan;
                    const auto near = [&](const osg::Vec3f& p) { return (p - point).length2() < 82.f * 82.f; };
                    if (near(ally.mPosition) || (plan.mOwnsMovement && near(plan.mDestination))
                        || (plan.mHasCover && (near(plan.mCover) || near(plan.mFiringPoint)))
                        || (plan.mFormationUntil > now && near(plan.mLane)))
                        return false;
                }
                return true;
            }

            bool behindShield(const MWWorld::Ptr& actor, const MWWorld::Ptr& enemy, const osg::Vec3f& forward,
                const osg::Vec3f& side, bool clear, double now, osg::Vec3f& destination) const
            {
                const auto pos = position(actor);
                float best = 240.f;
                int queries = 0;
                for (const auto& shield : mShields)
                {
                    if (queries >= MaxCoverQueries)
                        break;
                    const float along = forward * (shield - pos);
                    const float lateral = side * (shield - pos);
                    if (along < 60.f || along > 245.f || (clear && std::abs(lateral) < 110.f))
                        continue;
                    for (float offset : { -82.f, 82.f, -115.f, 115.f })
                    {
                        if (queries >= MaxCoverQueries)
                            break;
                        auto point = shield - forward * 108.f + side * offset;
                        const float travel = (point - pos).length();
                        if (travel < 48.f || travel >= best || !available(point, now))
                            continue;
                        if (!stepTo(actor, pos, point, &queries) || queries >= MaxCoverQueries
                            || !clearShotInternal(actor, enemy, point, .9f, {}, &queries))
                            continue;
                        best = travel;
                        destination = point;
                    }
                }
                return best < 240.f;
            }

            bool flank(const MWWorld::Ptr& actor, const MWWorld::Ptr& enemy, ArcherTactics& self, double now) const
            {
                if (mArchers.empty() || mMoving)
                    return false;
                const auto pos = position(actor);
                const auto id = actor.getCellRef().getRefNum();
                if (self.mFormationUntil <= now)
                {
                    // Share the original line of engagement even after the first
                    // archer moves. Recomputing a centroid each turn causes drift.
                    const ArcherTactics* leader = nullptr;
                    auto center = pos;
                    bool crowded = false;
                    for (const auto& ally : mArchers)
                    {
                        center += ally.mPosition;
                        crowded |= (pos - ally.mPosition).length2() < 275.f * 275.f;
                        if (ally.mPlan->mFormationUntil > now
                            && (!leader || ally.mPlan->mFormationUntil > leader->mFormationUntil))
                            leader = ally.mPlan;
                    }
                    if (!crowded && !leader)
                        return false;
                    center = leader ? leader->mFormationOrigin : center / float(mArchers.size() + 1);
                    auto forward = position(enemy) - center;
                    forward.z() = 0.f;
                    const float radius = forward.normalize();
                    if (radius < 260.f)
                        return false;
                    const auto side = forward ^ osg::Z_AXIS;
                    // Preserve lateral order so assigned arcs don't cross. Use
                    // reference number for a stable order in a single file.
                    int rank = 0;
                    for (const auto& ally : mArchers)
                    {
                        const float lateral = side * (ally.mPosition - pos);
                        if (lateral < -1.f || (std::abs(lateral) <= 1.f && ally.mId < id))
                            ++rank;
                    }
                    const float slot = 2.f * rank / float(mArchers.size()) - 1.f;
                    const float width = std::min(radius * .62f, 224.f + 64.f * (mArchers.size() - 1));
                    const float offset = slot * width;
                    // Break synchronized volleys. Only the later archer
                    // waits for a draw, and only briefly if it never comes.
                    if (std::any_of(mArchers.begin(), mArchers.end(), [&](const auto& ally) { return ally.mId < id; }))
                        self.mWaitForCover = now + .95;
                    self.mFormationOrigin = center;
                    self.mFormationUntil = leader ? leader->mFormationUntil : now + 9.;
                    self.mLane
                        = center + side * offset + forward * (radius - std::sqrt(radius * radius - offset * offset));
                }

                // Start crossing only during the early part of a partner's draw.
                // A failed or interrupted draw never locks another NPC's attack.
                if (!mCovering)
                    return false;
                auto delta = self.mLane - pos;
                delta.z() = 0.f;
                const float distance = delta.normalize();
                if (distance < 55.f)
                    return false;
                int queries = 0;
                for (float fraction : { 1.f, .68f, .4f })
                {
                    if (queries >= MaxCoverQueries)
                        break;
                    auto point = pos + delta * (std::min(distance, 215.f) * fraction);
                    if ((point - pos).length() < 42.f || !available(point, now)
                        || !stepTo(actor, pos, point, &queries) || queries >= MaxCoverQueries
                        || !clearShotInternal(actor, enemy, point, .9f, {}, &queries))
                        continue;
                    self.mDestination = point;
                    return true;
                }
                return false;
            }
        };

        float marksmanFraction(const MWWorld::Ptr& actor)
        {
            return std::clamp(actor.getClass().getSkill(actor, ESM::Skill::Marksman) / 100.f, 0.f, 1.f);
        }

        float fatigueFraction(const MWWorld::Ptr& actor)
        {
            const auto& fatigue = actor.getClass().getCreatureStats(actor).getFatigue();
            return std::clamp(fatigue.getCurrent() / std::max(1.f, fatigue.getModified()), 0.f, 1.f);
        }
    }

    bool ArcherTactics::supports(const ESM::RefId& type)
    {
        return type == ESM::WeaponType::MarksmanBow || type == ESM::WeaponType::MarksmanCrossbow
            || type == ESM::WeaponType::MarksmanThrown;
    }

    bool ArcherTactics::enabled(const MWWorld::Ptr& actor)
    {
        if (!Settings::game().mDarkMessiahNpcCombat || !Settings::game().mBrutalEnabled || !actor.getClass().isNpc()
            || actor == getPlayer() || actor.getClass().getNpcStats(actor).isWerewolf())
            return false;
        const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(actor);
        return !controls
            || (!controls->mDisableAI && !controls->mBrutalExternalAiBlockNative && !controls->mBrutalExternalAiSuppress
                && !controls->mBrutalExternalRanged && !controls->mChanged);
    }

    float ArcherTactics::skill(const MWWorld::Ptr& actor)
    {
        return marksmanFraction(actor) * (.55f + .45f * fatigueFraction(actor));
    }

    void ArcherTactics::beginDraw(const MWWorld::Ptr& actor)
    {
        // A uniform radius favours the centre. Sample once per draw so that
        // tracking, turning and checking a firing lane all use the same miss.
        const float inexperience = 1.f - marksmanFraction(actor);
        const float exhaustion = 1.f - fatigueFraction(actor);
        const float degrees = .12f + 2.8f * inexperience * inexperience + 1.4f * exhaustion * exhaustion;
        auto& rng = world().getPrng();
        const float angle = 2.f * std::numbers::pi_v<float> * Misc::Rng::rollProbability(rng);
        const float radius = std::tan(osg::DegreesToRadians(degrees)) * Misc::Rng::rollProbability(rng);
        mShotSlope.set(radius * std::cos(angle), .65f * radius * std::sin(angle));
    }

    void ArcherTactics::adjustAim(osg::Vec3f& aim, const osg::Vec3f& toTarget, bool drawing)
    {
        // Preserve the ballistic elevation in the aim vector. The obstruction
        // check reconstructs the arc itself, so only pass it the extra offset.
        mAimOffset = aim - toTarget;
        mAimOffset.z() = 0.f;
        if (!drawing)
            return;
        auto right = aim ^ osg::Z_AXIS;
        if (right.normalize() == 0.f)
            return;
        const auto error = right * (aim.length() * mShotSlope.x()) + (right ^ aim) * mShotSlope.y();
        aim += error;
        mAimOffset += error;
    }

    void ArcherTactics::observeGap(const MWWorld::Ptr& enemy, float gap, double now)
    {
        // Estimate contact only from successive observations of the same
        // visible opponent. Discard discontinuities such as teleportation.
        const double elapsed = now - mGapSample;
        const bool changed = mPressureTarget != enemy.getCellRef().getRefNum();
        if (changed || elapsed > 1. || elapsed < 0.)
        {
            mCloseSince = -1.;
            mClosingSpeed = 0.f;
            if (changed)
                mKeepBladeUntil = 0.;
        }
        else if (elapsed < .08)
            return;
        else
        {
            const float speed = (mPreviousGap - gap) / elapsed;
            mClosingSpeed = std::abs(speed) < 650.f ? .35f * mClosingSpeed + .65f * speed : 0.f;
        }
        mGapSample = now;
        mPreviousGap = gap;
        mPressureTarget = enemy.getCellRef().getRefNum();
        if (gap > 145.f)
            mCloseSince = -1.;
        else if (mCloseSince < 0.)
            mCloseSince = now;
    }

    bool ArcherTactics::preferBlade(const MWWorld::Ptr& actor, const MWWorld::Ptr& enemy)
    {
        if (!enabled(actor))
            return false;
        const auto now = clockTime();
        const float gap = getDistanceToBounds(actor, enemy);
        observeGap(enemy, gap, now);
        const bool closing = gap < 225.f && mClosingSpeed > 75.f && gap - mClosingSpeed * .65f < 58.f
            && !rangedThreat(enemy) && world().getLOS(actor, enemy);
        // A brief opening after a kick isn't enough to put the blade away.
        // Selection is only reconsidered between attacks, never during release.
        if (mKeepBladeUntil == 0. && (gap < 58.f || closing || (mCloseSince >= 0. && now - mCloseSince > .85)))
            mKeepBladeUntil = now + 1.8;
        if (mKeepBladeUntil > 0. && now >= mKeepBladeUntil && gap > 265.f && world().getLOS(actor, enemy)
            && clearShot(actor, enemy, position(actor), .9f))
            mKeepBladeUntil = 0.;
        return mKeepBladeUntil > 0.;
    }

    bool ArcherTactics::clearShot(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, const osg::Vec3f& origin,
        float strength, const osg::Vec3f& lead)
    {
        return clearShotInternal(actor, target, origin, strength, lead, nullptr);
    }

    void ArcherTactics::resetMovement(AiCombatStorage& storage)
    {
        if (mOwnsMovement)
            storage.mMovement.mPosition[0] = storage.mMovement.mPosition[1] = 0.f;
        mPhase = Phase::Free;
        mOwnsMovement = mHasCover = mHoldFire = mThreat = mPeekShot = false;
        mNextPlan = mProgressAt = mFormationUntil = mWaitForCover = 0.;
        mCovering = false;
        mLastUpdate = mLastAim = -1.;
        mAimOffset = {};
        mCloseRangeUntil = 0.;
    }

    bool ArcherTactics::update(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, AiCombatStorage& storage,
        CharacterController& controller)
    {
        const auto* weapon = storage.mCurrentAction ? storage.mCurrentAction->getWeapon() : nullptr;
        auto& stats = actor.getClass().getCreatureStats(actor);
        if (!weapon || !supports(weapon->mData.mType) || !enabled(actor) || stats.getKnockedDown()
            || stats.isParalyzed() || stats.getHitRecovery() || controller.isScriptedAnimPlaying()
            || world().isSwimming(actor) || !world().isOnGround(actor) || world().isFlying(actor)
            || isTargetMagicallyHidden(target))
        {
            if (mPhase == Phase::Search)
                controller.updateRangedSearch(false);
            if (mLastUpdate >= 0. || mOwnsMovement || mHoldFire)
                resetMovement(storage);
            return false;
        }
        const auto now = clockTime();
        if (mTarget != target.getCellRef().getRefNum() || now - mLastUpdate > 1.)
        {
            if (mPhase == Phase::Search)
                controller.updateRangedSearch(false);
            resetMovement(storage);
            if (mTarget != target.getCellRef().getRefNum())
                mNextCover = mNextFlank = mNextRetreat = mSuppressRetreatUntil = 0.;
            mTarget = target.getCellRef().getRefNum();
            mLastSight = -100.;
        }
        const auto pos = position(actor);
        // A target or ally can cross the arc during the draw. Cancel
        // before entering the release animation, without consuming ammo.
        const bool release = storage.mAttack && controller.calculateWindUp() >= storage.mStrength;
        const bool visible = release ? world().getLOS(actor, target) : storage.mLOS;
        const auto enemy = position(target);
        // Keep turning through the draw. Only an AI reaction can change the
        // lead, so a last-moment change of direction can still dodge the shot.
        if (mLastAim < 0. || now - mLastAim > .6)
            mAimOffset = {};
        else if (visible && (storage.mAttack || controller.isMissileAttackActive()))
        {
            const auto aim = enemy - pos + mAimOffset;
            storage.mMovement.mRotation[2] = std::atan2(aim.x(), aim.y());
        }
        if (release && (!visible || !clearShot(actor, target, pos, storage.mStrength, mAimOffset)))
        {
            controller.cancelMissileWindup();
            storage.stopAttack();
            resetMovement(storage);
            mNextCover = now;
            mNextFlank = now;
        }
        auto forward = enemy - pos;
        forward.z() = 0;
        const float distance = forward.normalize();
        const auto side = forward ^ osg::Z_AXIS;
        const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(actor);
        const bool takeCover = controls && controls->mBrutalTakeCover;
        if (takeCover && (mPhase != Phase::Free || mFormationUntil > 0.))
        {
            if (mPhase == Phase::Search)
                controller.updateRangedSearch(false);
            resetMovement(storage);
        }
        const float gap = getDistanceToBounds(actor, target);
        mLastUpdate = now;
        mCovering = !takeCover && storage.mAttack && visible && !mHoldFire && mPhase == Phase::Free
            && controller.calculateWindUp() < .4f;
        if (visible)
        {
            observeGap(target, gap, now);
            mLastSight = now;
            // A cached LOS may be one AI tick behind a retreat around a corner.
            if ((enemy - mLastSeen).length2() < 45.f * 45.f || world().getLOS(actor, target))
                mLastSeen = enemy;
        }

        if (mPhase == Phase::Search && (visible || now >= mUntil))
        {
            controller.updateRangedSearch(false);
            mPhase = Phase::Free;
        }
        if (now >= mNextPlan)
        {
            const float ability = skill(actor);
            mNextPlan = now + .28 - .13 * ability;
            const bool ranged = rangedThreat(target);
            const bool clear = visible && clearShot(actor, target, pos, storage.mAttack ? storage.mStrength : .9f);
            // Drop a compromised hiding place when the enemy rounds the corner.
            if (mHasCover && visible && mPhase != Phase::Peek && !protectedFrom(actor, target, mCover))
            {
                mHasCover = false;
                mPhase = Phase::Free;
                mNextCover = now + .6;
            }
            const bool attacking = target.getClass().getCreatureStats(target).getAttackingOrSpell();
            const bool threat = !takeCover && visible
                && (ranged ? gap > 160.f
                            && (attacking
                                || MWBase::Environment::get().getMechanicsManager()->isMissileAttackActive(target))
                            && aimsMissileAt(target, actor)
                           : gap < 150.f && attacking);
            if (threat && !mThreat)
                mReactAt = now + .32 - .19 * ability;
            mThreat = threat;

            if (threat && now >= mReactAt && now >= mNextDodge && fatigueFraction(actor) > .18f && mPhase == Phase::Free
                && !storage.mAttack && controller.readyToStartAttack())
            {
                auto& rng = MWBase::Environment::get().getWorld()->getPrng();
                mNextDodge = now + 3.8 - ability;
                if (Misc::Rng::rollProbability(rng) < .3f + .55f * ability)
                {
                    const float first = Misc::Rng::rollProbability(rng) < .5f ? -1.f : 1.f;
                    for (float sign : { first, -first })
                    {
                        const auto yaw = actor.getRefData().getPosition().rot[2];
                        auto dest = pos + osg::Vec3f(std::cos(yaw), -std::sin(yaw), 0.f) * (sign * 92.f);
                        if (stepTo(actor, pos, dest)
                            && controller.startBrutalNpcAction(
                                sign < 0 ? BrutalNpcAction::DodgeLeft : BrutalNpcAction::DodgeRight, target))
                        {
                            storage.stopAttack();
                            resetMovement(storage);
                            return true;
                        }
                    }
                }
            }

            thread_local Allies allies;
            allies.clear();
            struct ClearAllies
            {
                Allies& ref;
                ~ClearAllies() { ref.clear(); }
            } alliesGuard{ allies };
            if (!takeCover && visible && gap > 155.f && distance < storage.mAttackRange && !storage.mAttack
                && mPhase == Phase::Free
                && ((gap > 270.f && now >= mNextFlank) || ((!clear || ranged) && now >= mNextCover)))
                allies.observe(actor, target, now);

            // Escape the reachable melee arc, including diagonal routes. Do
            // not kite indefinitely or abandon a nearly completed draw.
            if (!takeCover && !ranged && visible && gap < 165.f && now >= mNextRetreat && now >= mSuppressRetreatUntil
                && (!storage.mAttack || controller.calculateWindUp() < .7f))
            {
                const bool repeated = mNextRetreat > 0. && now - mNextRetreat < 2.;
                mNextRetreat = now + 2.35;
                float best = -1.e6f;
                int queries = 0;
                for (float angle : { -.78f, .78f, 0.f, -1.55f, 1.55f })
                {
                    if (queries >= MaxCoverQueries)
                        break;
                    auto point = pos + (side * std::sin(angle) - forward * std::cos(angle)) * 138.f;
                    if ((point - enemy).length() < distance + 36.f || !stepTo(actor, pos, point, &queries))
                        continue;
                    const bool hasClearShot = queries < MaxCoverQueries
                        && clearShotInternal(actor, target, point, .8f, {}, &queries);
                    const float score = (point - enemy).length() + 55.f * std::abs(std::sin(angle))
                        + (hasClearShot ? 120.f : 0.f);
                    if (score > best)
                    {
                        best = score;
                        mDestination = point;
                        mUntil = now + 1.45;
                        mPhase = Phase::Retreat;
                        if (repeated)
                            mSuppressRetreatUntil = now + 6.;
                        mHasCover = false;
                    }
                }
            }

            // Look for a pair of connected points, one shielded and one
            // with a clear arc. A hidden point alone is a dead end.
            if (!takeCover && visible && mPhase == Phase::Free && !storage.mAttack && gap > 155.f && (!clear || ranged)
                && now >= mNextCover && distance < storage.mAttackRange && (!clear || !allies.mMoving))
            {
                mNextCover = now + 1.15;
                float best = -1.e6f;
                int queries = 0;
                bool negBlocked = false;
                bool posBlocked = false;
                bool hasNeg95 = false;
                bool hasPos95 = false;
                osg::Vec3f spotNeg95;
                osg::Vec3f spotPos95;
                for (float offset : { 0.f, -95.f, 95.f, -185.f, 185.f })
                {
                    if (queries >= MaxCoverQueries)
                        break;
                    if (offset < -100.f && negBlocked)
                        continue;
                    if (offset > 100.f && posBlocked)
                        continue;
                    const float maxOuterClimb = std::ceil(std::abs(offset) / 42.f) * 25.f + (ranged ? 100.f : 0.f);
                    const float maxOuterScore = (ranged ? 300.f : 0.f) - std::abs(offset)
                        - (ranged ? .55f * 92.f : 0.f) + .5f * maxOuterClimb;
                    if (maxOuterScore <= best)
                        continue;

                    osg::Vec3f spot = pos + side * offset;
                    if (!allies.available(spot, now))
                        continue;
                    if (offset != 0.f)
                    {
                        osg::Vec3f stepStart = pos;
                        if (offset < -100.f && hasNeg95)
                        {
                            stepStart = spotNeg95;
                            spot = spotNeg95 + side * (offset + 95.f);
                        }
                        else if (offset > 100.f && hasPos95)
                        {
                            stepStart = spotPos95;
                            spot = spotPos95 + side * (offset - 95.f);
                        }
                        if (!stepTo(actor, stepStart, spot, &queries))
                        {
                            if (offset < 0.f)
                                negBlocked = true;
                            else
                                posBlocked = true;
                            continue;
                        }
                        if (offset == -95.f)
                        {
                            spotNeg95 = spot;
                            hasNeg95 = true;
                        }
                        else if (offset == 95.f)
                        {
                            spotPos95 = spot;
                            hasPos95 = true;
                        }
                        if (!allies.available(spot, now))
                            continue;
                    }

                    const bool sheltered = ranged && protectedFrom(actor, target, spot, &queries);
                    if (!sheltered)
                    {
                        // pos itself was already tested as `clear`; skip redundant re-check.
                        if (clear || offset == 0.f || queries >= MaxCoverQueries)
                            continue;
                        const float score = -std::abs(offset) + .5f * (spot.z() - pos.z())
                            - .12f * std::abs((enemy - spot).length() - 600.f);
                        if (score <= best || !clearShotInternal(actor, target, spot, .9f, {}, &queries))
                            continue;
                        best = score;
                        mCover = spot;
                        mFiringPoint = spot;
                        mHasCover = false;
                        continue;
                    }

                    // Step back toward `pos` first when offset != 0, as that edge is most likely open.
                    const std::array<float, 4> steps = offset < 0.f
                        ? std::array<float, 4>{ 92.f, -92.f, 165.f, -165.f }
                        : std::array<float, 4>{ -92.f, 92.f, -165.f, 165.f };
                    bool stepNegBlocked = false;
                    bool stepPosBlocked = false;
                    bool hasStepNeg92 = false;
                    bool hasStepPos92 = false;
                    osg::Vec3f stepNeg92;
                    osg::Vec3f stepPos92;
                    for (float step : steps)
                    {
                        if (queries >= MaxCoverQueries)
                            break;
                        if (step < -100.f && stepNegBlocked)
                            continue;
                        if (step > 100.f && stepPosBlocked)
                            continue;
                        const float maxStepClimb = std::ceil(std::abs(step) / 42.f) * 25.f;
                        const float maxScore = 300.f - std::abs(offset) - .55f * std::abs(step)
                            + .5f * (spot.z() - pos.z() + maxStepClimb);
                        if (maxScore <= best)
                            continue;

                        osg::Vec3f firing = spot + side * step;
                        if (!allies.available(firing, now))
                            continue;
                        osg::Vec3f stepStart = spot;
                        if (step < -100.f && hasStepNeg92)
                        {
                            stepStart = stepNeg92;
                            firing = stepNeg92 + side * (step + 92.f);
                        }
                        else if (step > 100.f && hasStepPos92)
                        {
                            stepStart = stepPos92;
                            firing = stepPos92 + side * (step - 92.f);
                        }
                        if (!stepTo(actor, stepStart, firing, &queries))
                        {
                            if (step < 0.f)
                                stepNegBlocked = true;
                            else
                                stepPosBlocked = true;
                            continue;
                        }
                        if (step == -92.f)
                        {
                            stepNeg92 = firing;
                            hasStepNeg92 = true;
                        }
                        else if (step == 92.f)
                        {
                            stepPos92 = firing;
                            hasStepPos92 = true;
                        }
                        if (!allies.available(firing, now))
                            continue;
                        const float score = 300.f - std::abs(offset) - .55f * std::abs(step)
                            + .5f * (firing.z() - pos.z()) - .12f * std::abs((enemy - firing).length() - 600.f);
                        if (score <= best || !clearShotInternal(actor, target, firing, .9f, {}, &queries))
                            continue;
                        best = score;
                        mCover = spot;
                        mFiringPoint = firing;
                        mHasCover = true;
                    }
                }
                if (best > -1.e6f)
                {
                    mPhase = Phase::Move;
                    mDestination = mHasCover ? mCover : mFiringPoint;
                    mUntil = now + 2.;
                }
            }
            if (!takeCover && visible && mPhase == Phase::Free && !storage.mAttack && gap > 270.f
                && distance < storage.mAttackRange && now >= mNextFlank)
            {
                mNextFlank = now + (allies.mArchers.empty() ? .65 : .15);
                const bool shield = (!clear || !allies.mMoving)
                    && allies.behindShield(actor, target, forward, side, clear, now, mDestination);
                if (shield || allies.flank(actor, target, *this, now))
                {
                    mWaitForCover = 0.;
                    mPhase = Phase::Flank;
                    mHasCover = false;
                    mUntil = now + 2.25;
                    mNextFlank = now + (shield ? 5. : 2.);
                }
            }
            if (!takeCover && !visible && mPhase == Phase::Free && now - mLastSight < 1.6 && !storage.mAttack
                && (pos - mLastSeen).length() < 520.f)
            {
                mPhase = Phase::Search;
                mLastSight = -100.;
                mDestination = mLastSeen;
                mUntil = now + .95;
                controller.updateRangedSearch(true);
            }
            mHoldFire = !takeCover && (!clear || (now < mWaitForCover && gap > 270.f));
        }

        if (mPhase == Phase::Peek && storage.mAttack)
            mPeekShot = true;
        if (mPeekShot && !storage.mAttack && controller.readyToPrepareAttack())
        {
            mPeekShot = false;
            mHasCover = !takeCover && gap > 155.f && rangedThreat(target) && protectedFrom(actor, target, mCover)
                && stepTo(actor, pos, mCover) && clearShot(actor, target, mFiringPoint, .9f);
            mPhase = mHasCover ? Phase::Move : Phase::Free;
            mDestination = mCover;
            mUntil = now + 2.;
            mNextCover = now;
        }
        if (mPhase != Phase::Free && now >= mUntil && !mPeekShot)
        {
            mHasCover = false;
            mPhase = Phase::Free;
            mNextCover = now + 2.;
        }
        if (mPhase == Phase::Move && (pos - mDestination).length() < Arrival)
        {
            mPhase = mHasCover ? Phase::Hide : Phase::Free;
            mHoldUntil = now + .42;
            mUntil = now + 1.;
            storage.mUpdateLOSTimer = 0.f;
        }
        if (mPhase == Phase::Hide && now >= mHoldUntil)
        {
            mPhase = Phase::Peek;
            mDestination = mFiringPoint;
            mUntil = now + 3.5;
        }
        const bool arrived = (pos - mDestination).length() < Arrival;
        if ((mPhase == Phase::Retreat || mPhase == Phase::Flank) && arrived)
            mPhase = Phase::Free;
        // A door can close or a body can block the passage after planning.
        // Yield to navigation promptly and avoid retrying the same blocked route.
        if (arrived || mPhase == Phase::Free || mPhase == Phase::Search || mPhase == Phase::Hide || mPeekShot)
            mProgressAt = 0.;
        else if (mProgressAt == 0. || (mProgressPoint - mDestination).length() - (pos - mDestination).length() > 8.f)
        {
            mProgressPoint = pos;
            mProgressAt = now;
        }
        else if (now - mProgressAt > .55)
        {
            mNextCover = mNextFlank = now + 2.5;
            resetMovement(storage);
            return false;
        }
        if (mPhase == Phase::Peek && arrived && !visible && storage.mUpdateLOSTimer > .12f)
            storage.mUpdateLOSTimer = .12f;
        if (mPhase == Phase::Free)
        {
            if (mOwnsMovement)
                storage.mMovement.mPosition[0] = storage.mMovement.mPosition[1] = 0.f;
            mOwnsMovement = false;
            return false;
        }

        auto& motion = storage.mMovement;
        if (mPhase == Phase::Search)
        {
            const auto look = mLastSeen - pos;
            motion.mRotation[2] = std::atan2(look.x(), look.y());
        }
        motion.mPosition[0] = motion.mPosition[1] = 0.f;
        mOwnsMovement = true;
        if (mPhase != Phase::Retreat && !(mPhase == Phase::Peek && arrived))
            mHoldFire = true;
        if (!arrived && mPhase != Phase::Hide && mPhase != Phase::Search)
        {
            auto delta = mDestination - pos;
            delta.z() = 0.f;
            delta.normalize();
            const float yaw = motion.mRotation[2];
            motion.mPosition[0] = delta.x() * std::cos(yaw) - delta.y() * std::sin(yaw);
            motion.mPosition[1] = delta.x() * std::sin(yaw) + delta.y() * std::cos(yaw);
        }
        return true;
    }
}
