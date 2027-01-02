#include "aicombat.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <optional>

#include <components/detournavigator/navigatorutils.hpp>
#include <components/debug/debuglog.hpp>
#include <components/esm3/aisequence.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/misc/coordinateconverter.hpp>
#include <components/misc/mathutil.hpp>
#include <components/misc/pathgridutils.hpp>
#include <components/misc/rng.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include "../mwphysics/projectile.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwrender/animation.hpp"

#include "../mwworld/class.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/inventorystore.hpp"
#include "../mwworld/worldmodel.hpp"

#include "../mwbase/dialoguemanager.hpp"
#include "../mwbase/environment.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/world.hpp"

#include "actorutil.hpp"

#include "aicombataction.hpp"
#include "brutaloptions.hpp"
#include "character.hpp"
#include "combat.hpp"
#include "creaturestats.hpp"
#include "difficultyscaling.hpp"
#include "movement.hpp"
#include "npcpairedcombat.hpp"
#include "npcstats.hpp"
#include "pathgrid.hpp"
#include "playergrab.hpp"
#include "spellpriority.hpp"
#include "steering.hpp"
#include "weaponpriority.hpp"
#include "weapontype.hpp"
#include <components/settings/values.hpp>

namespace
{

    // chooses an attack depending on probability to avoid uniformity
    std::string_view chooseBestAttack(const ESM::Weapon* weapon);

    osg::Vec3f AimDirToMovingTarget(const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
        const osg::Vec3f& vLastTargetPos, float duration, ESM::RefId weapType, float strength, bool archer);

    bool hitAttemptMatchesTarget(const MWWorld::Ptr& actor, const MWWorld::Ptr& target)
    {
        ESM::RefNum hitNum = actor.getClass().getCreatureStats(actor).getHitAttemptActor();
        return hitNum.isSet() && target.getCellRef().getRefNum() == hitNum;
    }

    void absorbBlindHitCues(const MWMechanics::CreatureStats& actorStats, double& handledHitFromAt,
        double& handledLandedAt, float& undetectedTimer, double simNow)
    {
        if (actorStats.mBrutalLastHitFromPlayerAt > handledHitFromAt)
        {
            const double age = simNow - actorStats.mBrutalLastHitFromPlayerAt;
            handledHitFromAt = actorStats.mBrutalLastHitFromPlayerAt;
            if (age <= 2.5)
                undetectedTimer = 0.f;
        }
        if (actorStats.mBrutalLastHitPlayerAt > handledLandedAt)
        {
            const double age = simNow - actorStats.mBrutalLastHitPlayerAt;
            handledLandedAt = actorStats.mBrutalLastHitPlayerAt;
            if (age <= 2.5)
                undetectedTimer = 0.f;
        }
    }
}

namespace MWMechanics
{
    bool aimsMissileAt(const MWWorld::Ptr& shooter, const MWWorld::Ptr& defender)
    {
        const auto world = MWBase::Environment::get().getWorld();
        const auto origin = getMeleeAim(shooter).first;
        const auto& rotation = shooter.getRefData().getPosition().rot;
        // Match WeaponAnimation::releaseArrow's world-space orientation.
        const osg::Quat orientation = osg::Quat(rotation[0], osg::Vec3f(-1, 0, 0))
            * osg::Quat(rotation[2], osg::Vec3f(0, 0, -1));
        const osg::Vec3f direction = orientation * osg::Vec3f(0, 1, 0);
        const auto position = defender.getRefData().getPosition().asVec3();
        const float yaw = defender.getRefData().getPosition().rot[2];
        const osg::Vec3f forward(std::sin(yaw), std::cos(yaw), 0.f);
        if ((origin - position) * forward <= 0.f)
            return false;
        const auto half = world->getHalfExtents(defender, true);
        const float radius = std::max(half.x(), half.y()) + 12.f;
        const osg::Vec3f minimum = position - osg::Vec3f(radius, radius, 8.f);
        const osg::Vec3f maximum = position + osg::Vec3f(radius, radius, half.z() * 2.f + 12.f);
        if (!BrutalMissileGuard::aimsAtBody(origin, direction, minimum, maximum))
            return false;
        // A nearer actor or solid cover can own the aim even though both
        // opponents fall on the same line. Recheck this ray without the AI's
        // slower general LOS cache.
        const auto center = position + osg::Vec3f(0, 0, half.z());
        const float distance = (center - origin) * direction;
        if (distance <= 0.f)
            return false;
        constexpr int mask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP
            | MWPhysics::Layers::DOOR | MWPhysics::Layers::ACTOR | MWPhysics::Layers::DYNAMIC_WORLD;
        const auto hit = world->getRayCasting()->castRay(origin, origin + direction * distance, { shooter }, {}, mask);
        return !hit.mHit || hit.mHitObject == defender;
    }

    namespace
    {
        // npc_guard.qct zones and timings, converted from DM inches to Morrowind units.
        constexpr float DmInch = 1.84265547703229f;
        constexpr float DmRedZone = 40.f * DmInch; // closer than this, the guard steps back
        constexpr float DmYellowZone = 120.f * DmInch;
        constexpr float DmDodgeDelay = 7.f;
        constexpr float DmDodgeChance = 0.5f; // base_dodge_chance, against an incoming attack
        constexpr float DmPreventiveDodgeChance = 0.2f;
        constexpr float DmDodgeDuration = 0.5f;
        constexpr float DmGuardChargeDelay = 4.f;
        constexpr float DmPursuitInset = 12.f;
        constexpr float DmPursuitGain = 4.f;

        float pursuitGap(const AiCombatStorage& storage);

        float rollEliteAttackCooldown(const MWWorld::Ptr& actor, const ESM::Weapon* weapon, bool berserk,
            float cadenceScale, Misc::Rng::Generator& prng)
        {
            const auto* wt = weapon ? getWeaponType(weapon->mData.mType) : nullptr;
            const float skill = (wt && !wt->mSkill.empty()) ? actor.getClass().getSkill(actor, wt->mSkill) : 0.f;
            const bool elite = skill >= 75.f;
            return (berserk
                ? (elite ? 0.65f : 0.85f) * Misc::Rng::rollClosedProbability(prng)
                : (elite ? (0.95f + 0.80f * Misc::Rng::rollClosedProbability(prng))
                         : (1.35f + 1.15f * Misc::Rng::rollClosedProbability(prng))))
                * cadenceScale;
        }

        float pursuitGap(const AiCombatStorage& storage)
        {
            const float gap = std::max(0.f, storage.mDmStrikeRange - DmPursuitInset);
            return storage.mDmClosingForGuardBreak ? std::min(gap, storage.mDmCloseTargetGap) : gap;
        }

        float pursuitSpeed(const AiCombatStorage& storage, float gap)
        {
            return storage.mDmTargetAwaySpeed + DmPursuitGain * (gap - pursuitGap(storage));
        }

        bool isWerewolfNpc(const MWWorld::Ptr& actor)
        {
            return actor.getClass().isNpc() && actor.getClass().getNpcStats(actor).isWerewolf();
        }

        bool darkMessiahMelee(const MWWorld::Ptr& actor, bool ranged)
        {
            return !ranged && usesNpcMelee(actor) && actor != getPlayer()
                && !isWerewolfNpc(actor) && Settings::game().mDarkMessiahNpcCombat;
        }

        bool isMeleeWeaponAction(const Action* action, bool ranged)
        {
            return !ranged && action && action->isAttackingOrSpell()
                && dynamic_cast<const ActionWeapon*>(action) != nullptr;
        }

        bool isUnarmedMeleeAction(const Action* action, bool ranged)
        {
            return isMeleeWeaponAction(action, ranged) && action->getWeapon() == nullptr;
        }

        bool isUnarmedDrawn(const MWWorld::Ptr& actor)
        {
            if (!actor.getClass().hasInventoryStore(actor)
                || actor.getClass().getCreatureStats(actor).getDrawState() != DrawState::Weapon)
                return false;
            ESM::RefId type;
            getActiveWeapon(actor, &type);
            return type == ESM::WeaponType::HandToHand;
        }

        bool prefersHandToHandOverWeapon(const MWWorld::Ptr& actor, const MWWorld::Ptr& item)
        {
            if (!actor.getClass().isNpc())
                return false;
            const float h2h = actor.getClass().getSkill(actor, ESM::Skill::HandToHand);
            if (h2h < 35.f)
                return false;
            const ESM::RefId skill = item.getClass().getEquipmentSkill(item);
            const float weaponSkill = skill.empty() ? 0.f : actor.getClass().getSkill(actor, skill);
            return h2h >= weaponSkill;
        }

        // ACT_GRAB_WEAPON. The NPC crouches at this horizontal distance from the item's origin
        // (the source hand lands about 22 units in front of the guard's root; a table blocks the
        // body farther out), gives an item up after these seconds and searches again at this interval.
        constexpr float BrutalPickupReach = 56.f;
        constexpr float BrutalPickupTableReach = 64.f;
        constexpr float BrutalPickupWeaponGiveUp = 8.f;
        constexpr float BrutalPickupShieldGiveUp = 4.f;
        constexpr float BrutalPickupRescan = .75f;
        constexpr float BrutalPickupSettled = .3f; // seconds the item must lie still before the crouch
        // The navmesh ends short of an item whose own collision cuts it, or at a table's edge. The NPC
        // then walks straight at the item; blocked for this long within this much more than its
        // reach, it crouches or leans from there.
        constexpr float BrutalPickupStalled = .4f;
        constexpr float BrutalPickupStretch = 50.f;

        // Two NPCs never run for one item: item -> (claiming actor, claim expiry).
        std::map<ESM::RefNum, std::pair<ESM::RefNum, double>> sBrutalPickupClaims;

        bool isTwoHanded(const MWWorld::ConstPtr& weapon)
        {
            return weapon.getType() == ESM::Weapon::sRecordId
                && getWeaponType(weapon.get<ESM::Weapon>()->mBase->mData.mType)->mFlags & ESM::WeaponType::TwoHanded;
        }

        bool isShield(const MWWorld::ConstPtr& item)
        {
            return item.getType() == ESM::Armor::sRecordId
                && item.get<ESM::Armor>()->mBase->mData.mType == ESM::Armor::Shield;
        }

        bool hasUsableWeapon(const MWWorld::Ptr& actor, const MWWorld::Ptr& target)
        {
            if (!actor.getClass().hasInventoryStore(actor))
                return false;
            auto& inventory = actor.getClass().getInventoryStore(actor);
            // Avoid scanning the inventory for ammunition when a melee
            // weapon already suffices. Ratings depend on the current opponent.
            std::optional<float> arrows, bolts;
            for (auto it = inventory.begin(MWWorld::ContainerStore::Type_Weapon); it != inventory.end(); ++it)
            {
                const auto ammo = getWeaponType(it->get<ESM::Weapon>()->mBase->mData.mType)->mAmmoType;
                if (ammo == ESM::WeaponType::Arrow && !arrows)
                    arrows = rateAmmo(actor, target, ammo);
                if (ammo == ESM::WeaponType::Bolt && !bolts)
                    bolts = rateAmmo(actor, target, ammo);
                if (rateWeapon(*it, actor, target, {}, arrows.value_or(0.f), bolts.value_or(0.f)) > 0.f)
                    return true;
            }
            return false;
        }

        bool hasMeleeDrawn(const MWWorld::Ptr& target)
        {
            if (!target.getClass().hasInventoryStore(target)
                || target.getClass().getCreatureStats(target).getDrawState() != DrawState::Weapon)
                return false;
            ESM::RefId type;
            getActiveWeapon(target, &type);
            return type != ESM::WeaponType::PickProbe && getWeaponType(type)->mWeaponClass == ESM::WeaponType::Melee;
        }

        bool targetAttackActive(const MWWorld::Ptr& target)
        {
            // Rejected Use input is not a melee attack. Keep the existing
            // ranged/spell threat rules outside this melee change.
            return hasMeleeDrawn(target)
                ? MWBase::Environment::get().getMechanicsManager()->isMeleeAttackActive(target)
                : target.getClass().getCreatureStats(target).getAttackingOrSpell();
        }

        bool hasMissileDrawn(const MWWorld::Ptr& target)
        {
            if (!target.getClass().hasInventoryStore(target)
                || target.getClass().getCreatureStats(target).getDrawState() != DrawState::Weapon)
                return false;
            const auto& inventory = target.getClass().getInventoryStore(target);
            const auto weapon = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (weapon == inventory.end() || weapon->getType() != ESM::Weapon::sRecordId)
                return false;
            const auto weaponClass = getWeaponType(weapon->get<ESM::Weapon>()->mBase->mData.mType)->mWeaponClass;
            return weaponClass == ESM::WeaponType::Ranged || weaponClass == ESM::WeaponType::Thrown;
        }

        bool carriesShield(const MWWorld::Ptr& actor)
        {
            if (!actor.getClass().hasInventoryStore(actor))
                return false;
            const auto& inventory = actor.getClass().getInventoryStore(actor);
            const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            const auto right = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            // Shields are hidden and unusable during Hand-to-Hand combat.
            return left != inventory.end() && isShield(*left)
                && right != inventory.end() && right->getType() == ESM::Weapon::sRecordId;
        }

        bool isOneHandedMeleeWeapon(const ESM::Weapon* weapon)
        {
            if (!weapon)
                return false;
            const auto* wt = getWeaponType(weapon->mData.mType);
            return wt->mWeaponClass == ESM::WeaponType::Melee && (wt->mFlags & ESM::WeaponType::TwoHanded) == 0;
        }

        bool isMeleeWeapon(const ESM::Weapon* weapon)
        {
            if (!weapon)
                return false;
            const auto* wt = getWeaponType(weapon->mData.mType);
            return wt && wt->mWeaponClass == ESM::WeaponType::Melee;
        }

        bool isCreatureSpecialBoss(const MWWorld::Ptr& actor)
        {
            const auto& stats = actor.getClass().getCreatureStats(actor);
            return stats.getLevel() >= 25 || stats.getHealth().getBase() >= 450.f;
        }

        float npcDodgeSkillScale(const MWWorld::Ptr& actor)
        {
            if (!usesNpcMelee(actor))
                return 1.f;
            const auto& stats = actor.getClass().getCreatureStats(actor);
            const float agility = stats.getAttribute(ESM::Attribute::Agility).getModified();
            const float athletics = static_cast<float>(actor.getClass().getSkill(actor, ESM::Skill::Athletics));
            const float acrobatics = static_cast<float>(actor.getClass().getSkill(actor, ESM::Skill::Acrobatics));
            const float avg = 0.6f * agility + 0.2f * athletics + 0.2f * acrobatics;
            return std::clamp(0.55f + (avg / 50.f) * 0.45f, 0.60f, 1.40f);
        }

        bool isTargetKicking(const MWWorld::Ptr& target, bool* inWindup = nullptr)
        {
            if (target != getPlayer() && !usesNpcMelee(target))
                return false;
            const auto* anim = MWBase::Environment::get().getWorld()->getAnimation(target);
            if (!anim)
                return false;
            // The axe follow-up is a separate attack. Do not keep
            // defending against a kick once the support hand regrips.
            if (anim->isPlaying("brutal_npc_kick_swing")
                && anim->getCurrentTime("brutal_npc_kick_swing")
                    < anim->getTextKeyTime("brutal_npc_kick_swing", "grip support"))
            {
                if (inWindup)
                    *inWindup = anim->getCurrentTime("brutal_npc_kick_swing") <= .24f;
                return true;
            }
            for (const char* g : { "brutal_kick", "brutal_kick1h", "brutal_kick1h_low",
                     "brutal_npc_shove", "brutal_npc_shove_armed", "brutal_npc_shoulder_bash",
                     "brutal_npc_kick", "brutal_npc_bow_kick", "brutal_npc_crossbow_kick" })
            {
                if (anim->isPlaying(g))
                {
                    if (inWindup)
                        *inWindup = anim->getCurrentTime(g) <= 0.24f;
                    return true;
                }
            }
            return false;
        }

        bool canNpcDodgeInDirection(const MWWorld::Ptr& actor, const osg::Vec3f& localDir, float distance)
        {
            const auto world = MWBase::Environment::get().getWorld();
            if (!world->isOnGround(actor) || world->isSwimming(actor) || world->isFlying(actor)
                || world->isUnderwater(MWWorld::ConstPtr(actor), 0.5f) || !actor.getRefData().getBaseNode())
                return false;
            osg::Vec3f dir = actor.getRefData().getBaseNode()->getAttitude() * localDir;
            dir.z() = 0.f;
            if (dir.normalize() < 0.001f)
                return false;
            const osg::Vec3f half = world->getHalfExtents(actor);
            const float radius = std::max(half.x(), half.y());
            const osg::Vec3f pos = actor.getRefData().getPosition().asVec3();
            const osg::Vec3f source = pos + osg::Vec3f(0.f, 0.f, 0.75f * half.z());
            const auto* rays = world->getRayCasting();
            constexpr int solidWallMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR
                | MWPhysics::Layers::ACTOR;
            constexpr int floorMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP
                | MWPhysics::Layers::DOOR;
            const osg::Vec3f dest = source + dir * (radius + distance + 14.f);
            if (rays->castRay(source, dest, { actor }, {}, solidWallMask).mHit)
                return false;
            // Allow modest walkable uphill terrain slopes when dodging instead of
            // letting a horizontal HeightMap ray reject every uphill sidestep.
            const osg::Vec3f slopeDest = dest + osg::Vec3f(0.f, 0.f, 52.f);
            if (rays->castRay(source, slopeDest, { actor }, {}, MWPhysics::Layers::HEIGHTMAP).mHit)
                return false;
            const osg::Vec3f endFoot = source + dir * (radius + distance);
            if (!rays->castRay(endFoot, endFoot - osg::Vec3f(0.f, 0.f, 0.75f * half.z() + 96.f), floorMask).mHit)
                return false;
            if (distance > 70.f)
            {
                const osg::Vec3f midFoot = source + dir * (radius + distance * 0.5f);
                if (!rays->castRay(midFoot, midFoot - osg::Vec3f(0.f, 0.f, 0.75f * half.z() + 96.f), floorMask).mHit)
                    return false;
            }
            return true;
        }

        bool anotherNpcKicking(const MWWorld::Ptr& target, double now)
        {
            return target == getPlayer()
                && target.getClass().getCreatureStats(target).mBrutalNpcCombat.kickInProgress(now);
        }

        bool tryStartBrutalNpcDodge(const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
            CharacterController& characterController, bool berserk, bool kickThreat, bool allowBackstep,
            BrutalNpcCombat::Intent intent = BrutalNpcCombat::Intent::Ordinary)
        {
            if (isBrutalWoundedNpc(actor) && (intent == BrutalNpcCombat::Intent::Ordinary
                    || actor.getClass().getCreatureStats(actor).mBrutalNpcCombat.mWoundedEscapeUsed))
                return false;
            ESM::RefId activeType;
            getActiveWeapon(actor, &activeType);
            const auto* activeWt = getWeaponType(activeType);
            const bool oneHanded = hasMeleeDrawn(actor) && (activeWt->mFlags & ESM::WeaponType::TwoHanded) == 0;
            const float skillScale = npcDodgeSkillScale(actor);
            const bool paired = characterController.hasPairedNpcAction(BrutalNpcAction::DodgeStrikeRight)
                && (activeType == ESM::WeaponType::SpearTwoWide || NpcPairedCombat::hasSwingRoom(actor));
            const bool allowStrike = (oneHanded || paired) && intent != BrutalNpcCombat::Intent::Recovery
                && !actor.getClass().getCreatureStats(actor).mBrutalNpcCombat.mRecovering
                && characterController.readyToStartAttack()
                && (berserk || skillScale >= 1.05f || (kickThreat
                    && Misc::Rng::rollClosedProbability(MWBase::Environment::get().getWorld()->getPrng()) < .20f));

            struct Candidate
            {
                BrutalNpcAction action;
                float weight;
            };
            std::array<Candidate, 5> candidates;
            std::size_t count = 0;
            if (canNpcDodgeInDirection(actor, osg::Vec3f(-1.f, 0.f, 0.f), 86.f))
            {
                if (characterController.hasBrutalNpcAction(BrutalNpcAction::DodgeLeft))
                    candidates[count++] = { BrutalNpcAction::DodgeLeft, kickThreat ? 1.5f : 1.0f };
                if (allowStrike && characterController.hasBrutalNpcAction(BrutalNpcAction::DodgeStrikeLeft)
                    && canNpcDodgeInDirection(actor, osg::Vec3f(-0.75f, 0.65f, 0.f), 86.f))
                    candidates[count++] = { BrutalNpcAction::DodgeStrikeLeft, kickThreat ? 0.9f : 0.75f };
            }
            if (canNpcDodgeInDirection(actor, osg::Vec3f(1.f, 0.f, 0.f), 86.f))
            {
                if (characterController.hasBrutalNpcAction(BrutalNpcAction::DodgeRight))
                    candidates[count++] = { BrutalNpcAction::DodgeRight, kickThreat ? 1.5f : 1.0f };
                if (allowStrike && characterController.hasBrutalNpcAction(BrutalNpcAction::DodgeStrikeRight)
                    && canNpcDodgeInDirection(actor, osg::Vec3f(0.75f, 0.65f, 0.f), 86.f))
                    candidates[count++] = { BrutalNpcAction::DodgeStrikeRight, kickThreat ? 0.9f : 0.75f };
            }
            if (allowBackstep && target == getPlayer() && !isBrutalWoundedNpc(actor)
                && getBrutalStrongEnemyTier(actor, target) > 0.f)
            {
                const osg::Vec3f away
                    = actor.getRefData().getPosition().asVec3() - target.getRefData().getPosition().asVec3();
                if (MWBase::Environment::get().getWorld()->getNpcKickHazardBehind(actor, away) >= 1)
                    allowBackstep = false;
            }
            if (allowBackstep)
            {
                if (!kickThreat && canNpcDodgeInDirection(actor, osg::Vec3f(0.f, -1.f, 0.f), 124.f)
                    && characterController.hasBrutalNpcAction(BrutalNpcAction::DodgeBackMedium))
                    candidates[count++] = { BrutalNpcAction::DodgeBackMedium, 0.85f };
                else if (canNpcDodgeInDirection(actor, osg::Vec3f(0.f, -1.f, 0.f), 74.f)
                    && characterController.hasBrutalNpcAction(BrutalNpcAction::DodgeBackSmall))
                    candidates[count++] = { BrutalNpcAction::DodgeBackSmall, 0.85f };
            }
            if (count == 0)
                return false;
            const auto group = characterController.getBrutalNpcGroup(target);
            float total = 0.f;
            for (std::size_t i = 0; i < count; ++i)
            {
                candidates[i].weight *= group.weight(candidates[i].action);
                total += candidates[i].weight;
            }
            float roll = Misc::Rng::rollClosedProbability(MWBase::Environment::get().getWorld()->getPrng()) * total;
            BrutalNpcAction chosen = candidates[count - 1].action;
            for (std::size_t i = 0; i < count; ++i)
            {
                roll -= candidates[i].weight;
                if (roll <= 0.f)
                {
                    chosen = candidates[i].action;
                    break;
                }
            }
            if (characterController.startBrutalNpcAction(chosen, target, intent, &group))
                return true;
            // A dodge-strike can cost more stamina than the plain escape.
            // Only retry a direction already cleared by the same floor checks.
            if (group.count < 2 || (chosen != BrutalNpcAction::DodgeStrikeLeft
                    && chosen != BrutalNpcAction::DodgeStrikeRight))
                return false;
            const auto escape = chosen == BrutalNpcAction::DodgeStrikeLeft
                ? BrutalNpcAction::DodgeLeft : BrutalNpcAction::DodgeRight;
            return characterController.startBrutalNpcAction(escape, target, intent, &group);
        }

        // True when the attacker is looking directly toward a defender who is facing them.
        bool aimsMeleeAt(const MWWorld::Ptr& attacker, const MWWorld::Ptr& defender)
        {
            osg::Vec3f toDefender = defender.getRefData().getPosition().asVec3()
                - attacker.getRefData().getPosition().asVec3();
            toDefender.z() = 0.f;
            if (toDefender.normalize() < 1e-3f)
                return true;
            const float attackerYaw = attacker.getRefData().getPosition().rot[2];
            const osg::Vec3f attackerForward(std::sin(attackerYaw), std::cos(attackerYaw), 0.f);
            if (toDefender * attackerForward < 0.819f) // ~35 deg half-cone
                return false;
            const float defenderYaw = defender.getRefData().getPosition().rot[2];
            const osg::Vec3f defenderForward(std::sin(defenderYaw), std::cos(defenderYaw), 0.f);
            return (-toDefender) * defenderForward >= 0.25f;
        }

        bool hasShield(const MWWorld::Ptr& actor)
        {
            if (!actor.getClass().hasInventoryStore(actor))
                return false;
            auto& inventory = actor.getClass().getInventoryStore(actor);
            for (auto it = inventory.begin(MWWorld::ContainerStore::Type_Armor); it != inventory.end(); ++it)
                if (isShield(*it) && it->getClass().getItemHealth(*it) > 0)
                    return true;
            return false;
        }

        bool holdsTwoHanded(const MWWorld::Ptr& actor)
        {
            if (!actor.getClass().hasInventoryStore(actor))
                return false;
            auto& inventory = actor.getClass().getInventoryStore(actor);
            const auto right = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            return right != inventory.end() && isTwoHanded(*right);
        }

        // A loose weapon (melee, thrown, bow or crossbow) or a shield the NPC may take, whoever owns
        // it: one fighting for its life does not ask. Foreign items with a script a quest may rely on
        // stay, whereas an NPC's own dropped scripted weapon/shield is always eligible.
        bool isBrutalPickupCandidate(const MWWorld::Ptr& item, bool shield, bool allowScripted = false)
        {
            if (shield ? !isShield(item) : item.getType() != ESM::Weapon::sRecordId)
                return false;
            if (!shield)
            {
                const auto weaponClass = getWeaponType(item.get<ESM::Weapon>()->mBase->mData.mType)->mWeaponClass;
                if (weaponClass == ESM::WeaponType::Ammo)
                    return false;
            }
            return (!item.getClass().hasItemHealth(item) || item.getClass().getItemHealth(item) > 0)
                && (allowScripted || item.getClass().getScript(item).empty());
        }

        bool isBrutalPickupInWorld(const MWWorld::Ptr& item)
        {
            return !item.isEmpty() && item.isInCell() && item.getCellRef().getCount() > 0
                && item.getRefData().isEnabled() && item.getRefData().getBaseNode();
        }

        bool isBrutalPickupPresent(const MWWorld::Ptr& item)
        {
            return isBrutalPickupInWorld(item) && MWBase::Environment::get().getWorld()->getHeldObject() != item;
        }

        bool sameBrutalPickupWorldSpace(const MWWorld::Ptr& actor, const MWWorld::Ptr& item)
        {
            const auto* actorCell = actor.getCell();
            const auto* itemCell = item.getCell();
            return actorCell && itemCell
                && (actorCell == itemCell
                    || (actorCell->isExterior() && itemCell->isExterior()
                        && actorCell->getCell()->getWorldSpace() == itemCell->getCell()->getWorldSpace()));
        }

        // Weapons are ranked as the AI ranks its own inventory (damage, condition, enchantment and the
        // NPC's skill with the type), a little less the farther they lie; shields by distance only.
        MWWorld::Ptr findBrutalPickup(const MWWorld::Ptr& actor, const MWWorld::Ptr& enemy, bool shield, double now,
            std::vector<AiCombatStorage::PickupRejection>& rejected)
        {
            const float radius = shield ? Settings::game().mBrutalNpcShieldPickupRadius.get()
                                        : Settings::game().mBrutalNpcWeaponPickupRadius.get();
            if (radius <= 0.f)
                return {};
            const osg::Vec3f origin = actor.getRefData().getPosition().asVec3();
            std::vector<MWWorld::Ptr> items;
            const auto world = MWBase::Environment::get().getWorld();
            world->getLooseEquipmentInRange(origin, radius, items);
            for (auto it = sBrutalPickupClaims.begin(); it != sBrutalPickupClaims.end();)
                it = it->second.second < now ? sBrutalPickupClaims.erase(it) : std::next(it);
            const MWWorld::WorldModel* model = MWBase::Environment::get().getWorldModel();
            std::erase_if(rejected, [&](const auto& entry) {
                const auto item = model->getPtr(entry.item);
                return now >= entry.retryAt || !isBrutalPickupPresent(item)
                    || (world->getLooseEquipmentPosition(item) - entry.position).length2() > 24.f * 24.f;
            });
            const ESM::RefNum self = actor.getCellRef().getRefNum();
            const auto& stats = actor.getClass().getCreatureStats(actor);
            auto& inventory = actor.getClass().getInventoryStore(actor);
            const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            const bool shieldInHand = left != inventory.end() && isShield(*left);
            std::optional<float> arrows, bolts;
            MWWorld::Ptr best;
            float bestScore = -std::numeric_limits<float>::max();
            for (const MWWorld::Ptr& item : items)
            {
                const ESM::RefNum number = item.getCellRef().getRefNum();
                const bool isOwn = number.isSet() && stats.isBrutalOwnDroppedGear(number);
                if (!isBrutalPickupPresent(item) || !isBrutalPickupCandidate(item, shield, isOwn))
                    continue;
                if (number.isSet())
                {
                    if (std::any_of(rejected.begin(), rejected.end(),
                            [&](const auto& entry) { return entry.item == number; }))
                        continue;
                    const auto claim = sBrutalPickupClaims.find(number);
                    if (claim != sBrutalPickupClaims.end() && claim->second.first != self)
                        continue;
                }
                osg::Vec3f offset = world->getLooseEquipmentPosition(item) - origin;
                if (!canReachBrutalPickupHeight(offset.z()))
                    continue;
                offset.z() = 0.f;
                const float nearness = 1.f - .5f * std::min(offset.length() / radius, 1.f);
                float score = -offset.length() + (isOwn ? 120.f : 0.f);
                if (!shield)
                {
                    if (!isOwn && prefersHandToHandOverWeapon(actor, item))
                        continue;
                    const auto ammo = getWeaponType(item.get<ESM::Weapon>()->mBase->mData.mType)->mAmmoType;
                    if (ammo == ESM::WeaponType::Arrow && !arrows)
                        arrows = rateAmmo(actor, enemy, ammo);
                    if (ammo == ESM::WeaponType::Bolt && !bolts)
                        bolts = rateAmmo(actor, enemy, ammo);
                    // With a shield still on its arm the NPC prefers a one-handed weapon.
                    const float rating = rateWeapon(item, actor, enemy, {}, arrows.value_or(0.f), bolts.value_or(0.f));
                    if (rating <= 0.f)
                        continue;
                    score = rating * nearness * (shieldInHand && isTwoHanded(item) ? .5f : 1.f)
                        * (isOwn ? 1.25f : 1.f);
                }
                if (score > bestScore)
                {
                    bestScore = score;
                    best = item;
                }
            }
            return best;
        }

        void stopMovementForBrutalAction(const MWWorld::Ptr& actor)
        {
            auto& movement = actor.getClass().getMovementSettings(actor);
            movement.mPosition[0] = movement.mPosition[1] = movement.mPosition[2] = 0.f;
        }
    }

    AiCombat::AiCombat(const MWWorld::Ptr& actor)
    {
        mTargetActor = actor.getCellRef().getRefNum();
    }

    AiCombat::AiCombat(const ESM::AiSequence::AiCombat* combat)
    {
        mTargetActor = combat->mTargetActor;
    }

    void AiCombat::init() {}

    void AiCombat::clearBrutalPickupClaims()
    {
        sBrutalPickupClaims.clear();
    }

    /*
     * Current AiCombat movement states (as of 0.29.0), ignoring the details of the
     * attack states such as CombatMove, Strike and ReadyToAttack:
     *
     *    +----(within strike range)----->attack--(beyond strike range)-->follow
     *    |                                 | ^                            | |
     *    |                                 | |                            | |
     *  pursue<---(beyond follow range)-----+ +----(within strike range)---+ |
     *    ^                                                                  |
     *    |                                                                  |
     *    +-------------------------(beyond follow range)--------------------+
     *
     *
     * Below diagram is high level only, the code detail is a little different
     * (but including those detail will just complicate the diagram w/o adding much)
     *
     *    +----------(same)-------------->attack---------(same)---------->follow
     *    |                                 |^^                            |||
     *    |                                 |||                            |||
     *    |       +--(same)-----------------+|+----------(same)------------+||
     *    |       |                          |                              ||
     *    |       |                          | (in range)                   ||
     *    |   <---+         (too far)        |                              ||
     *  pursue<-------------------------[door open]<-----+                  ||
     *    ^^^                                            |                  ||
     *    |||                                            |                  ||
     *    ||+----------evade-----+                       |                  ||
     *    ||                     |    [closed door]      |                  ||
     *    |+----> maybe stuck, check --------------> back up, check door    ||
     *    |         ^   |   ^                          |   ^                ||
     *    |         |   |   |                          |   |                ||
     *    |         |   +---+                          +---+                ||
     *    |         +-------------------------------------------------------+|
     *    |                                                                  |
     *    +---------------------------(same)---------------------------------+
     *
     * FIXME:
     *
     * The new scheme is way too complicated, should really be implemented as a
     * proper state machine.
     *
     * TODO:
     *
     * Use the observer pattern to coordinate attacks, provide intelligence on
     * whether the target was hit, etc.
     */

    MWWorld::Ptr AiCombat::getTarget() const
    {
        const MWWorld::Ptr target = AiPackage::getTarget();
        if (!target.isEmpty() && !target.getClass().isActor())
            return {};
        return target;
    }

    // Aim for arm's reach instead of stopping at the weapon's normal attack range.
    void AiCombat::approachPlayerGrab(const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
        CharacterController& characterController, AiCombatStorage& storage, float duration)
    {
        auto& actorStats = actor.getClass().getCreatureStats(actor);
        storage.stopAttack();
        storage.mReadyToAttack = false;
        storage.mActionCooldown -= duration;
        actorStats.setAttackingOrSpell(false);
        const auto world = MWBase::Environment::get().getWorld();
        const auto dest = target.getRefData().getPosition().asVec3();
        const float arm = BrutalGrab::armLength(world->getHalfExtents(actor, true).z());
        actorStats.setMovementFlag(CreatureStats::Flag_Run,
            (dest - actor.getRefData().getPosition().asVec3()).length() > 1.45f * arm);
        pathTo(actor, dest, duration, characterController.getSupportedMovementDirections(), arm * 0.95f);
    }

    namespace
    {
        void resetPursuit(AiCombatStorage& storage)
        {
            storage.mDmPursuing = storage.mDmTargetWithdrawing = storage.mDmHaveTargetPosition = false;
            storage.mDmTargetAwaySpeed = storage.mDmTargetSpeed = storage.mDmActorTowardSpeed = 0.f;
            storage.mDmRetreatPursuit = 0.f;
        }

        // A temporary weapon commitment should not turn into a long chase.
        // Keep the new firing lane through the next decision tick. A blocked
        // lane, a new target or a different weapon immediately ends the wait.
        bool waitingForRangedWeapon(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, const AiCombatStorage& storage, double now)
        {
            const auto& archer = storage.mArcher;
            if (archer.mKeepBladeUntil <= 0. || now > archer.mKeepBladeUntil + .5 || !storage.mLOS
                || storage.mUseCustomDestination || archer.mPressureTarget != target.getCellRef().getRefNum()
                || getDistanceToBounds(actor, target) <= 265.f || !ArcherTactics::enabled(actor)
                || isTargetMagicallyHidden(target))
                return false;
            auto& inv = actor.getClass().getInventoryStore(actor);
            const auto equipped = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            return equipped != inv.end() && storage.mCurrentAction && storage.mCurrentAction->isBackupWeapon(*equipped)
                && ArcherTactics::clearShot(actor, target, actor.getRefData().getPosition().asVec3(), .9f);
        }

        // Both controllers need target velocity for a leap or lunge. Only native AI
        // should adjust ordinary running, stopping distance and attack readiness.
        void observePursuit(
            const MWWorld::Ptr& actor, const MWWorld::Ptr& target, AiCombatStorage& storage, float duration)
        {
            const osg::Vec3f targetPos = target.getRefData().getPosition().asVec3();
            const osg::Vec3f actorPos = actor.getRefData().getPosition().asVec3();
            osg::Vec3f toward = targetPos - actorPos;
            toward.z() = 0.f;
            toward.normalize();
            if (storage.mDmHaveTargetPosition && duration > 0.f)
            {
                osg::Vec3f step = targetPos - storage.mDmPreviousTargetPosition;
                step.z() = 0.f;
                // A teleport is not a velocity sample. Smooth physics-tick quantization
                // and use separate enter/leave speeds to avoid run/walk chatter.
                const bool moved = step.length() < std::max(128.f, 2000.f * duration);
                const float away = moved ? (step * toward) / duration : 0.f;
                const float speed = moved ? step.length() / duration : 0.f;
                osg::Vec3f actorStep = actorPos - storage.mDmPreviousActorPosition;
                actorStep.z() = 0.f;
                const float approach
                    = actorStep.length() < std::max(128.f, 2000.f * duration) ? (actorStep * toward) / duration : 0.f;
                const float blend = std::min(1.f, duration / .12f);
                storage.mDmTargetAwaySpeed += blend * (away - storage.mDmTargetAwaySpeed);
                storage.mDmTargetSpeed += blend * (speed - storage.mDmTargetSpeed);
                storage.mDmActorTowardSpeed += blend * (approach - storage.mDmActorTowardSpeed);
            }
            storage.mDmHaveTargetPosition = true;
            storage.mDmPreviousTargetPosition = targetPos;
            storage.mDmPreviousActorPosition = actorPos;
            // Circling has a small outward component too. Reserve the deeper entry
            // margin for movement primarily away from the attacker, not a lateral dodge.
            storage.mDmTargetWithdrawing = storage.mDmTargetAwaySpeed > std::max(storage.mDmTargetWithdrawing ? 10.f : 30.f,
                                               storage.mDmTargetSpeed * (storage.mDmTargetWithdrawing ? .4f : .6f));
            storage.mDmRetreatPursuit = storage.mDmTargetWithdrawing
                ? std::min(4.f, storage.mDmRetreatPursuit + duration)
                : std::max(0.f, storage.mDmRetreatPursuit - duration * 3.f);
            storage.mDmApproachProbe -= duration;
        }

        // Both native and external AI enter through the same range, space,
        // group and cooldown tests. A declined move leaves the normal attack
        // request intact, including a Lua controller's windup and release.
        bool tryPairedAttack(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, const ESM::Weapon* weapon,
            CharacterController& controller, AiCombatStorage& storage, float gap, bool kickReady, float cadence)
        {
            using A = BrutalNpcAction;
            if (!weapon || !controller.hasPairedNpcAction(A::WeaponCheck) || gap > storage.mAttackRange
                || storage.mDmSpecialCooldown > 0.f || !storage.mLOS || isTargetKicking(target))
                return false;
            // The first half-second of a planted swing covers about 20
            // units. Keep closing if the target is already pulling clear.
            if (storage.mDmTargetWithdrawing && gap + .5f * storage.mDmTargetAwaySpeed - 20.f > storage.mAttackRange)
                return false;
            auto& stats = actor.getClass().getCreatureStats(actor);
            const bool combatStamina = Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat;
            const float maxFat = std::max(1.f, stats.getFatigue().getBase());
            const bool lowRecoveryReserve = stats.mBrutalNpcCombat.mRecovering && combatStamina
                && stats.getFatigue().getCurrent() < maxFat * BrutalNpcCombat::RecoveryCounterReserve;
            if (lowRecoveryReserve || stats.mWristWound.active()
                || !aimsMeleeAt(actor, target))
                return false;
            const auto& type = weapon->mData.mType;
            const bool spear = type == ESM::WeaponType::SpearTwoWide;
            const bool heavy = type == ESM::WeaponType::BluntTwoClose;
            const bool close = gap <= 64.f;
            const bool breaker = storage.mDmGuardBreakerCooldown <= 0.f && target.getClass().isMobile(target);
            const bool pressure = storage.mDmTargetGuardTime > .65f || storage.mDmCounter.ready()
                || storage.mDmClosingForGuardBreak;
            auto& rng = MWBase::Environment::get().getWorld()->getPrng();
            const float odds = close && (pressure || spear || heavy) ? .78f
                : storage.mDmBerserk || pressure ? .62f : .42f;
            if (Misc::Rng::rollProbability(rng) >= odds)
                return false;

            const auto attackers = controller.getBrutalNpcGroup(target);
            struct Move
            {
                A action;
                int id;
                float weight;
            };
            std::array<Move, 5> choices;
            std::size_t count = 0;
            float total = 0.f;
            const auto offer = [&](A action, int id, float weight) {
                if (!controller.hasPairedNpcAction(action))
                    return;
                weight *= attackers.weight(action) * (storage.mDmLastMove == id ? .13f : 1.f);
                choices[count++] = { action, id, weight };
                total += weight;
            };
            if (breaker && close)
                offer(A::WeaponCheck, 11, pressure || heavy ? 2.8f : 1.65f);
            if (breaker && kickReady && gap < 77.f)
                offer(A::KickSwing, 13, pressure ? 3.2f : 1.4f);
            if (spear && gap < 65.f && gap + 46.f < storage.mAttackRange
                && canNpcDodgeInDirection(actor, { 0.f, -1.f, 0.f }, 48.f))
                offer(A::RetreatThrust, 12, 4.f);
            const bool wide = NpcPairedCombat::hasSwingRoom(actor);
            if (wide)
                offer(A::AttackRight, 4, close ? .58f : 1.25f);
            if (spear || wide)
                offer(A::AttackFast, 5, spear && close ? .35f : pressure ? 1.9f : 1.2f);
            if (!count)
                return false;
            float roll = Misc::Rng::rollProbability(rng) * total;
            const Move* picked = &choices[count - 1];
            for (std::size_t i = 0; i < count; ++i)
            {
                roll -= choices[i].weight;
                if (roll < 0.f)
                {
                    picked = &choices[i];
                    break;
                }
            }
            const auto move = picked->action;
            if (!controller.startBrutalNpcAction(move, target, BrutalNpcCombat::Intent::Ordinary, &attackers))
                return false;
            storage.mDmLastMove = picked->id;
            storage.mDmSpecialCooldown = (move == A::AttackFast || move == A::KickSwing ? 3.1f : 2.f) * cadence;
            if (move == A::KickSwing || move == A::WeaponCheck)
            {
                storage.mDmTargetGuardTime = 0.f;
                storage.mDmCloseInUntil = 0.;
                storage.mDmGuardBreakerCooldown = BrutalNpcCombat::CounterDelay * cadence;
                if (move == A::KickSwing)
                    storage.mDmMeleeKickCooldown = 3.2f * cadence;
            }
            storage.mAttackCooldown = (move == A::WeaponCheck ? .4f : storage.mDmBerserk ? .55f : 1.1f) * cadence;
            storage.stopAttack();
            storage.stopCombatMove();
            stats.setAttackingOrSpell(false);
            stopMovementForBrutalAction(actor);
            return true;
        }

        void clearGuardKindFlags(AiCombatStorage& storage)
        {
            storage.mDmMissileGuard = false;
            storage.mDmChargeGuard = false;
            storage.mDmKickGuard = false;
        }

        enum class BrutalMeleeSelection
        {
            None,
            WaitForCloseIn,
            StartedAction,
            PickedOneHand
        };

        struct BrutalMeleeDecision
        {
            BrutalMeleeSelection status = BrutalMeleeSelection::None;
            int pickedMove = 0;
            bool canUseGuardBreaker = false;
        };

        BrutalMeleeDecision trySelectBrutalMeleeAttack(const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
            const ESM::Weapon* weapon, CharacterController& characterController, AiCombatStorage& storage,
            float distToBounds, bool unarmed, bool specials, bool externalAI, bool allowPairedAttack)
        {
            BrutalMeleeDecision result;
            auto& prng = MWBase::Environment::get().getWorld()->getPrng();
            auto& stats = actor.getClass().getCreatureStats(actor);
            const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
            const float cadenceScale = (target == getPlayer()) ? BrutalDifficulty::aiAttackCadenceScale() : 1.f;
            const bool oneHanded = isOneHandedMeleeWeapon(weapon);
            const bool hasShield = oneHanded && carriesShield(actor);
            const bool canBash = hasShield && distToBounds <= 88.f
                && characterController.hasBrutalNpcAction(BrutalNpcAction::ShieldBash);
            const bool canKick = distToBounds <= 82.f && storage.mDmMeleeKickCooldown <= 0.f
                && !anotherNpcKicking(target, now)
                && characterController.hasBrutalNpcAction(BrutalNpcAction::MeleeKick);

            if (allowPairedAttack
                && tryPairedAttack(
                    actor, target, weapon, characterController, storage, distToBounds, canKick, cadenceScale))
            {
                result.status = BrutalMeleeSelection::StartedAction;
                return result;
            }

            result.canUseGuardBreaker = canBash || canKick;
            const int recentBlocked = (now - stats.mBrutalLastBlockedByTargetAt <= 10.0)
                ? stats.mBrutalBlockedByTarget : 0;
            const bool guardBreakNeeded = storage.mDmGuardBreakerCooldown <= 0.f
                && (storage.mDmTargetGuardTime >= 1.5f || recentBlocked >= 2);
            if (!externalAI)
            {
                const bool closingForCloseMove = storage.mDmClosingForGuardBreak
                    && (storage.mDmPursuing || specials) && !canBash && !canKick
                    && !(holdsTwoHanded(actor) && distToBounds <= 64.f)
                    && !anotherNpcKicking(target, now);
                // While stepping inside kick/bash/weapon-check reach, do not freeze at outer
                // weapon reach by starting another ordinary swing first.
                if ((guardBreakNeeded || now < storage.mDmCloseInUntil) && closingForCloseMove)
                {
                    result.status = BrutalMeleeSelection::WaitForCloseIn;
                    return result;
                }
            }

            const bool wantGuardBreak = guardBreakNeeded && result.canUseGuardBreaker;
            const bool canMixupKick = canKick && storage.mDmLastMove != 7;
            const bool wantCloseInPayoff = !externalAI && !wantGuardBreak && now < storage.mDmCloseInUntil
                && storage.mDmGuardBreakerCooldown <= 0.f && (canBash || canMixupKick)
                && distToBounds <= 78.f && Misc::Rng::rollClosedProbability(prng) < 0.72f;
            const bool wantSpamPunish = !wantGuardBreak && !wantCloseInPayoff
                && storage.mDmGuardBreakerCooldown <= 0.f && (canBash || canMixupKick)
                && distToBounds <= 66.f && stats.mBrutalFastPressure >= 2
                && (now - stats.mBrutalLastFastPressureAt <= 1.8)
                && Misc::Rng::rollClosedProbability(prng) < ((oneHanded || unarmed) ? 0.35f : 0.25f);
            const float mixupRange = unarmed ? (DmRedZone * 0.88f)
                : (oneHanded && !specials ? (DmRedZone * 0.82f) : 78.f);
            const float mixupOdds = unarmed ? 0.24f : (oneHanded && !specials ? 0.18f : 0.24f);
            const bool wantRedZoneMixup = !wantGuardBreak && !wantCloseInPayoff && !wantSpamPunish
                && storage.mDmGuardBreakerCooldown <= 0.f && (canBash || canMixupKick)
                && storage.mDmBerserk && distToBounds < mixupRange
                && Misc::Rng::rollClosedProbability(prng) < mixupOdds;

            const auto finishStartedAction = [&] {
                if (externalAI)
                {
                    storage.stopAttack();
                    stats.setAttackingOrSpell(false);
                    stopMovementForBrutalAction(actor);
                }
                result.status = BrutalMeleeSelection::StartedAction;
                return result;
            };

            if (wantGuardBreak || wantCloseInPayoff || wantSpamPunish || wantRedZoneMixup)
            {
                const bool kickAllowed = wantGuardBreak ? canKick : canMixupKick;
                BrutalNpcAction gb = BrutalNpcAction::None;
                int moveId = 0;
                if (canBash && kickAllowed)
                {
                    const float wBash = (storage.mDmLastMove == 6) ? 0.18f : 1.8f;
                    const float wKick = (storage.mDmLastMove == 7) ? 0.10f
                                                                   : (storage.mDmTargetGuardTime >= 2.0f ? 1.2f : 1.0f);
                    if (Misc::Rng::rollClosedProbability(prng) * (wBash + wKick) < wBash)
                    {
                        gb = BrutalNpcAction::ShieldBash;
                        moveId = 6;
                    }
                    else
                    {
                        gb = BrutalNpcAction::MeleeKick;
                        moveId = 7;
                    }
                }
                else if (canBash)
                {
                    gb = BrutalNpcAction::ShieldBash;
                    moveId = 6;
                }
                else if (kickAllowed)
                {
                    gb = BrutalNpcAction::MeleeKick;
                    moveId = 7;
                }
                if (gb != BrutalNpcAction::None && characterController.startBrutalNpcAction(gb, target))
                {
                    storage.mDmLastMove = moveId;
                    storage.mDmTargetGuardTime = 0.f;
                    storage.mDmCloseInUntil = 0.;
                    storage.mDmGuardBreakerCooldown = BrutalNpcCombat::CounterDelay * cadenceScale;
                    if (gb == BrutalNpcAction::MeleeKick)
                        storage.mDmMeleeKickCooldown = 3.2f * cadenceScale;
                    if (!externalAI)
                    {
                        // Short follow-up pause so the NPC capitalizes on the broken guard.
                        storage.mAttackCooldown = (wantGuardBreak ? 0.35f
                            : (unarmed ? (storage.mDmBerserk ? 0.35f : 0.75f)
                                       : (storage.mDmBerserk ? 0.45f : 1.25f))) * cadenceScale;
                    }
                    return finishStartedAction();
                }
            }

            // Exhausted target punish with shield Block_attack.
            if (oneHanded && storage.mDmCounter.ready() && hasShield && distToBounds <= 105.f
                && storage.mDmBlockAttackCooldown <= 0.f
                && characterController.hasBrutalNpcAction(BrutalNpcAction::BlockAttack)
                && Misc::Rng::rollClosedProbability(prng) < (storage.mDmLastMove == 8 ? 0.10f : 0.45f)
                && characterController.startBrutalNpcAction(BrutalNpcAction::BlockAttack, target))
            {
                storage.mDmLastMove = 8;
                storage.mDmBlockAttackCooldown = 4.5f * cadenceScale;
                if (!externalAI)
                    storage.mAttackCooldown = (storage.mDmBerserk ? 0.6f : 1.8f) * cadenceScale;
                return finishStartedAction();
            }

            // DM-style weighted 1H attack selection: 4 directions (top/left/bottom/right)
            // + 2-hit fast combo (boosted in Berserk & counter-punish), with 0.1x anti-repeat.
            const bool specialCooldownOk = !externalAI || storage.mDmSpecialCooldown <= 0.f;
            const bool hasRight = oneHanded && specialCooldownOk
                && characterController.hasBrutalNpcAction(BrutalNpcAction::AttackRight);
            const bool combatStamina = Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat;
            const float maxFat = std::max(1.f, stats.getFatigue().getBase());
            const float fastReserve = stats.mBrutalNpcCombat.mRecovering
                ? BrutalNpcCombat::RecoveryCounterReserve : 0.20f;
            const bool hasFast = oneHanded && specialCooldownOk
                && characterController.hasBrutalNpcAction(BrutalNpcAction::AttackFast)
                && distToBounds <= 95.f
                && (!combatStamina || stats.getFatigue().getCurrent() >= std::max(1.f, maxFat * fastReserve));
            if (hasRight || hasFast)
            {
                struct MoveOpt
                {
                    int id;
                    float weight;
                };
                std::array<MoveOpt, 5> opts{ {
                    { 1, 1.0f }, // chop (@attack_top)
                    { 2, 1.0f }, // slash (@attack_left)
                    { 3, 1.0f }, // thrust (@attack_bottom)
                    {},
                    {},
                } };
                std::size_t count = 3;
                if (hasRight)
                    opts[count++] = { 4, 1.0f };
                if (hasFast)
                    opts[count++] = { 5, (storage.mDmBerserk || storage.mDmCounter.ready()) ? 1.45f : 0.45f };
                float total = 0.f;
                for (std::size_t i = 0; i < count; ++i)
                {
                    if (opts[i].id == storage.mDmLastMove)
                        opts[i].weight *= 0.1f;
                    total += opts[i].weight;
                }
                float roll = Misc::Rng::rollClosedProbability(prng) * total;
                int picked = opts[count - 1].id;
                for (std::size_t i = 0; i < count; ++i)
                {
                    roll -= opts[i].weight;
                    if (roll <= 0.f)
                    {
                        picked = opts[i].id;
                        break;
                    }
                }
                if (picked == 4 || picked == 5)
                {
                    const BrutalNpcAction act = (picked == 4)
                        ? BrutalNpcAction::AttackRight : BrutalNpcAction::AttackFast;
                    if (characterController.startBrutalNpcAction(act, target))
                    {
                        storage.mDmLastMove = picked;
                        if (externalAI)
                        {
                            storage.mDmSpecialCooldown
                                = (act == BrutalNpcAction::AttackFast ? 2.2f : 1.0f) * cadenceScale;
                        }
                        else
                        {
                            storage.mAttackCooldown = (storage.mDmBerserk
                                ? 0.85f * Misc::Rng::rollClosedProbability(prng)
                                : 1.35f + 1.15f * Misc::Rng::rollClosedProbability(prng)) * cadenceScale;
                        }
                        return finishStartedAction();
                    }
                }
                else
                {
                    result.status = BrutalMeleeSelection::PickedOneHand;
                    result.pickedMove = picked;
                    return result;
                }
            }

            return result;
        }

        bool tryStartApproach(const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
            CharacterController& characterController, AiCombatStorage& storage, const ESM::Weapon* meleeWeapon,
            double simNow, bool advancing = true)
        {
            auto& actorStats = actor.getClass().getCreatureStats(actor);
            const bool spear = meleeWeapon && meleeWeapon->mData.mType == ESM::WeaponType::SpearTwoWide;
            if (!meleeWeapon || (spear && !characterController.hasPairedNpcAction(BrutalNpcAction::AttackLong))
                || !Settings::game().mBrutalEnabled || simNow < actorStats.mBrutalNextApproach
                || storage.mDmApproachProbe > 0.f || actorStats.mBrutalNpcGuardRequested
                || actorStats.mBrutalNpcCombat.mRecovering || storage.mCombatMove || actorStats.getAttackingOrSpell()
                || isBrutalWoundedNpc(actor) || isTargetKicking(target))
                return false;

            storage.mDmApproachProbe = .16f;
            auto& receiver = target.getClass().getCreatureStats(target);
            if (receiver.mBrutalLeapReservedUntil > simNow || receiver.inPairedAnimation()
                || receiver.getKnockedDown() || receiver.mBrutalFullBodyRecovery)
                return false;

            auto& rng = MWBase::Environment::get().getWorld()->getPrng();
            // A fast pursuer can cross the entire entry window during a
            // heavy windup. Let the paired set step into a sustained retreat
            // earlier, without introducing extra jumps or bypassing the
            // corridor, landing, stamina or group reservation checks.
            const bool earlyLunge = storage.mDmTargetWithdrawing && storage.mDmTargetAwaySpeed > 60.f
                && storage.mDmRetreatPursuit >= .45f && storage.mDmRetreatPursuit < 1.25f
                && characterController.hasPairedNpcAction(BrutalNpcAction::AttackLong);
            const bool chase = earlyLunge || (storage.mDmRetreatPursuit >= 1.25f && storage.mDmTargetAwaySpeed > 24.f);
            const bool specialBoss = characterController.usesCreatureSpecials() && isCreatureSpecialBoss(actor);
            const float gap = getDistanceToBounds(actor, target);
            // Open-ground leaps are primarily gap-closers; when already inside or within a
            // short step of melee reach, keep them rare so fighters don't spam jump attacks up close.
            const bool closeLeap = storage.mAttackRange > 0.f && gap <= storage.mAttackRange + 28.f;
            const float leapOdds = closeLeap
                ? (specialBoss ? .07f : .03f)
                : (specialBoss ? .75f : .45f);
            const bool openLeap = !spear && !chase && advancing && storage.mLOS
                && !isTargetMagicallyHidden(target)
                && NpcApproach::canOpenGroundLeap(actor, *meleeWeapon)
                && Misc::Rng::rollProbability(rng) < leapOdds;
            const float roll = chase ? Misc::Rng::rollProbability(rng) : 0.f;
            const auto plan = NpcApproach::plan(actor, target, storage.mDmTargetAwaySpeed,
                chase, storage.mAttackRange, spear || earlyLunge ? .26f + .74f * roll : roll,
                openLeap ? NpcApproach::Leap::OpenGround : NpcApproach::Leap::Situational);
            if (!plan.active() || (spear && plan.jump())
                || !characterController.startNpcApproach(plan, target, storage.mDmTargetAwaySpeed))
                return false;

            storage.stopAttack();
            stopMovementForBrutalAction(actor);
            zTurn(actor, getZAngleToDir(plan.direction));
            storage.mDmRetreatPursuit = 0.f;
            const bool closeOpenJump = plan.jump() && plan.openGround && closeLeap;
            actorStats.mBrutalNextApproach = simNow
                + (specialBoss ? ((closeOpenJump ? 8.5f : 4.5f) + 2.5f * Misc::Rng::rollProbability(rng))
                               : ((closeOpenJump ? 10.f : 5.5f) + 3.5f * Misc::Rng::rollProbability(rng)));
            // Cover windup, real flight, contact and a short margin.
            const float reserve = plan.jump() ? std::max(1.9f, plan.flight + .8f) : 1.f;
            receiver.mBrutalLeapReservedUntil = simNow + reserve;
            return true;
        }
    }

    bool AiCombat::execute(
        const MWWorld::Ptr& actor, CharacterController& characterController, AiState& state, float duration)
    {
        if (!actor.getClass().isActor())
            return true;

        // Get or create temporary storage
        AiCombatStorage& storage = state.get<AiCombatStorage>();

        auto& actorStats = actor.getClass().getCreatureStats(actor);
        const auto clearDefence = [&] {
            actorStats.mBrutalNpcGuardRequested = false;
            actorStats.mBrutalGuardBreakingAttack = false;
            actorStats.mBrutalFastPressure = 0;
            storage.mDmCounter = {};
            storage.mDmCounterTarget = {};
            storage.mDmMissile = {};
            clearGuardKindFlags(storage);
            storage.mDmMissileAimed = false;
            storage.mDmImmediateAttack = false;
            storage.publishCounterState(actor);
        };
        // No combat for dead creatures
        if (actorStats.isDead())
        {
            actorStats.mBrutalBlindCombatActive = false;
            actorStats.mBrutalAiFleeing = false;
            clearDefence();
            return true;
        }

        const MWWorld::Ptr target = getTarget(); // The target to follow

        // Stop if the target doesn't exist
        if (target.isEmpty() || !target.getCellRef().getCount() || !target.getRefData().isEnabled()
            || target.getClass().getCreatureStats(target).isDead() || !target.getRefData().getBaseNode())
        {
            actorStats.mBrutalBlindCombatActive = false;
            actorStats.mBrutalAiFleeing = false;
            clearDefence();
            return true;
        }

        if (actor == target) // This should never happen.
        {
            actorStats.mBrutalBlindCombatActive = false;
            actorStats.mBrutalAiFleeing = false;
            return true;
        }

        if (actorStats.mBrutalAuditGuardHold)
        {
            const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
            actorStats.setDrawState(DrawState::Weapon);
            actorStats.mBrutalNpcGuardRequested = true;
            actorStats.mBrutalGuardUntil = now + 2.0;
            actorStats.mBrutalGuardBrokenUntil = 0.0;
            actorStats.mBrutalGuardCooldownUntil = 0.0;
            actorStats.mBrutalGuardBlocks = 0;
            actorStats.mBrutalFastPressure = 0;
            actorStats.mBrutalHeavyPressure = 0;
            auto fat = actorStats.getFatigue();
            fat.setCurrent(fat.getModified());
            actorStats.setFatigue(fat);
            storage.stopAttack();
            actorStats.setAttackingOrSpell(false);
            stopMovementForBrutalAction(actor);
            const osg::Vec3f dir = target.getRefData().getPosition().asVec3()
                - actor.getRefData().getPosition().asVec3();
            zTurn(actor, getZAngleToDir(dir));
            return false;
        }

        // Recovery can happen while our own special/recoil owns the frame and skips ordinary AI.
        // That must end the previous exhaustion episode before a later one is considered.
        storage.mDmSpecialCooldown = std::max(0.f, storage.mDmSpecialCooldown - duration);
        storage.mDmCounter.observeTarget(isBrutalMeleeExhausted(target));

        // No actions for totally static creatures
        if (!actor.getClass().isMobile(actor))
        {
            storage.stopAttack();
            actorStats.setAttackingOrSpell(false);
            characterController.cancelNpcAttackWindup();
            storage.mFleeState = AiCombatStorage::FleeState_Idle;
            actorStats.mBrutalAiFleeing = false;
            return false;
        }

        // Paired animations own movement, stance and actions until they release this actor.
        if (actorStats.inPairedAnimation() || !actorStats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            || actorStats.mBrutalBackstabVictim || actorStats.mBrutalGroundFinisherVictim
            || actorStats.mBrutalAdrenalineFinisherVictim)
        {
            actorStats.mBrutalAiFleeing = false;
            clearDefence();
            storage.stopAttack();
            actorStats.setAttackingOrSpell(false);
            stopMovementForBrutalAction(actor);
            return false;
        }

        const auto* luaControls = MWBase::Environment::get().getLuaManager()->getActorControls(actor);
        const bool blockNativeActions = luaControls && luaControls->mBrutalExternalAiBlockNative;

        if (actorStats.mBrutalGrab == CreatureStats::GrabPhase::Approach && target == getPlayer())
        {
            clearDefence();
            approachPlayerGrab(actor, target, characterController, storage, duration);
            return false;
        }

        bool losUpdatedForPlayer = false;
        bool playerDetected = true;
        if (Settings::game().mBrutalEnabled && target == getPlayer())
        {
            updateLOS(actor, target, duration, storage);
            losUpdatedForPlayer = true;
            playerDetected = storage.mLOS
                && MWBase::Environment::get().getMechanicsManager()->awarenessCheck(target, actor, true);
        }

        if (characterController.isBrutalBowKicking()
            || (!blockNativeActions && !storage.isFleeing()
                && (!losUpdatedForPlayer || playerDetected)
                && !(luaControls && (luaControls->mBrutalExternalRanged
                    || (luaControls->mBrutalTakeCover && luaControls->mChanged)))
                && characterController.startBrutalRangedDefense(target)))
        {
            actorStats.mBrutalAiFleeing = false;
            clearDefence();
            storage.stopAttack();
            actorStats.setAttackingOrSpell(false);
            stopMovementForBrutalAction(actor);
            storage.mActionCooldown -= duration;
            return false;
        }

        if (characterController.isBrutalNpcActionActive())
        {
            actorStats.mBrutalAiFleeing = false;
            actorStats.mBrutalNpcCombat.mFreeIdle = 0.f;
            if (storage.mDmCounter.ready() && characterController.isBrutalNpcActionOffensive())
            {
                storage.mDmCounter.commit();
                actorStats.mBrutalFastPressure = 0;
                storage.publishCounterState(actor);
            }
            storage.stopAttack();
            actorStats.setAttackingOrSpell(false);
            stopMovementForBrutalAction(actor);
            // Keep yaw locked during the initial lateral/back dodge escape burst so
            // local X/Y displacement exits the attack cone cleanly; turn into the target afterwards.
            if (!characterController.isBrutalNpcDodgeEscapePhase() && !characterController.isLeapAirborne()
                && !(target == getPlayer() && isTargetMagicallyHidden(target)))
            {
                const osg::Vec3f dir = target.getRefData().getPosition().asVec3()
                    - actor.getRefData().getPosition().asVec3();
                zTurn(actor, getZAngleToDir(dir));
            }
            if (isTargetKicking(target) && getDistanceToBounds(actor, target) <= 165.f
                && actorStats.mBrutalNpcCombat.observeKick(target.getClass().getCreatureStats(target).mBrutalKickAttempt))
            {
                const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
                actorStats.mBrutalKicksTaken = now - actorStats.mBrutalLastKickTakenAt <= 20.
                    ? std::min(8, actorStats.mBrutalKicksTaken + 1) : 1;
                actorStats.mBrutalLastKickTakenAt = now;
            }
            storage.mDmDodgeCooldown = std::max(0.f, storage.mDmDodgeCooldown - duration);
            storage.mDmPreventiveTimer = std::max(0.f, storage.mDmPreventiveTimer - duration);
            storage.mDmBlockAttackCooldown = std::max(0.f, storage.mDmBlockAttackCooldown - duration);
            storage.mDmGuardBreakerCooldown = std::max(0.f, storage.mDmGuardBreakerCooldown - duration);
            storage.mDmMeleeKickCooldown = std::max(0.f, storage.mDmMeleeKickCooldown - duration);
            storage.mDmKickDodgeCooldown = std::max(0.f, storage.mDmKickDodgeCooldown - duration);
            storage.mDmChargeInterruptCooldown = std::max(0.f, storage.mDmChargeInterruptCooldown - duration);
            storage.mDmBackstepCooldown = std::max(0.f, storage.mDmBackstepCooldown - duration);
            storage.mActionCooldown -= duration;
            return false;
        }

        if (!blockNativeActions && updateBrutalPickup(actor, target, characterController, storage, duration))
        {
            actorStats.mBrutalBlindCombatActive = false;
            actorStats.mBrutalAiFleeing = false;
            clearDefence();
            storage.mDmTargetGuardTime = 0.f;
            storage.mActionCooldown -= duration;
            return false;
        }

        // Blind combat against hidden players (#7), mundane undetected search, and prolonged-undetection timeout (#11).
        bool blindTickedCooldown = false;
        if (losUpdatedForPlayer)
        {
            const auto world = MWBase::Environment::get().getWorld();
            const bool externalRangedBusy = luaControls
                && (luaControls->mBrutalExternalRanged || (luaControls->mBrutalTakeCover && luaControls->mChanged));
            const bool stealthAllowed = !blockNativeActions && !externalRangedBusy
                && !(luaControls && luaControls->mBrutalExternalAiSuppress)
                && !actorStats.isParalyzed() && !actorStats.getKnockedDown();
            if (playerDetected)
            {
                const double simNow = world->getTimeManager()->getSimulationTime();
                actorStats.mBrutalLastSawPlayerAt = simNow;
                actorStats.mBrutalLastKnownPlayerPos = target.getRefData().getPosition().asVec3();
                actorStats.mBrutalHasLastKnownPlayerPos = true;
                actorStats.mBrutalBlindCombatActive = false;
                storage.mBlind.mActive = false;
                storage.mBlind.mUndetectedTimer = 0.f;
                storage.mBlind.mFlurryTimer = 0.f;
                storage.mBlind.mSearchTimer = 0.f;
                storage.mBlind.mHandledHitFromAt = actorStats.mBrutalLastHitFromPlayerAt;
                storage.mBlind.mHandledLandedAt = actorStats.mBrutalLastHitPlayerAt;
            }
            else if (stealthAllowed && !storage.mBrutalFleeing)
            {
                const auto mech = MWBase::Environment::get().getMechanicsManager();
                const bool magicalConcealment = isTargetMagicallyHidden(target);
                const bool stealthConcealed = magicalConcealment || mech->isSneaking(target);
                if (stealthConcealed)
                {
                    clearDefence();
                    blindTickedCooldown = true;
                    const int blindRes = updateBlindCombat(
                        actor, target, characterController, storage, duration, magicalConcealment);
                    if (blindRes < 0)
                    {
                        finishCombatOnTimeout(actor, target, storage);
                        return true;
                    }
                    if (blindRes > 0)
                        return false;
                    if (storage.mCurrentAction && storage.mCurrentAction->isFleeing() && !storage.isFleeing())
                    {
                        storage.stopAttack();
                        actorStats.setAttackingOrSpell(false);
                        characterController.cancelNpcAttackWindup();
                        actorStats.setMovementFlag(CreatureStats::Flag_Run, true);
                        storage.startFleeing();
                        MWBase::Environment::get().getDialogueManager()->say(
                            actor, ESM::RefId::stringRefId("flee"));
                    }
                }
                else
                {
                    // Non-stealth LOS break (doorway/pillar/corner): let normal pathing chase around
                    // obstacles without freezing on !mBrutalHasLastKnownPlayerPos, while still timing out at 20s.
                    actorStats.mBrutalBlindCombatActive = false;
                    storage.mBlind.mActive = false;
                    const double simNow = world->getTimeManager()->getSimulationTime();
                    if (actorStats.mBrutalLastHitFromPlayerAt > storage.mBlind.mHandledHitFromAt)
                    {
                        const double age = simNow - actorStats.mBrutalLastHitFromPlayerAt;
                        storage.mBlind.mHandledHitFromAt = actorStats.mBrutalLastHitFromPlayerAt;
                        if (age <= 2.5)
                            storage.mBlind.mUndetectedTimer = 0.f;
                    }
                    if (actorStats.mBrutalLastHitPlayerAt > storage.mBlind.mHandledLandedAt)
                    {
                        const double age = simNow - actorStats.mBrutalLastHitPlayerAt;
                        storage.mBlind.mHandledLandedAt = actorStats.mBrutalLastHitPlayerAt;
                        if (age <= 2.5)
                            storage.mBlind.mUndetectedTimer = 0.f;
                    }
                    storage.mBlind.mUndetectedTimer += duration;
                    if (storage.mBlind.mUndetectedTimer >= 20.0f)
                    {
                        clearDefence();
                        finishCombatOnTimeout(actor, target, storage);
                        return true;
                    }
                }
            }
            else
            {
                actorStats.mBrutalBlindCombatActive = false;
                storage.mBlind.mActive = false;
                if (!storage.mBrutalFleeing && externalRangedBusy)
                {
                    absorbBlindHitCues(actorStats, storage.mBlind.mHandledHitFromAt, storage.mBlind.mHandledLandedAt,
                        storage.mBlind.mUndetectedTimer, world->getTimeManager()->getSimulationTime());
                    storage.mBlind.mUndetectedTimer = std::min(storage.mBlind.mUndetectedTimer + duration, 15.0f);
                }
            }
        }
        else
        {
            actorStats.mBrutalBlindCombatActive = false;
            storage.mBlind.mActive = false;
        }

        if (!storage.isFleeing())
        {
            bool brutalMelee = false;
            if (storage.mCurrentAction.get()) // need to wait to init action with its attack range
            {
                // Update every frame. UpdateLOS uses a timer, so the LOS check does not happen every frame.
                if (!losUpdatedForPlayer)
                    updateLOS(actor, target, duration, storage);
                float targetReachedTolerance
                    = storage.mLOS && !storage.mUseCustomDestination ? storage.mAttackRange : 0.0f;
                bool ranged = false;
                storage.mCurrentAction->getCombatRange(ranged);
                brutalMelee = darkMessiahMelee(actor, ranged)
                    && isMeleeWeaponAction(storage.mCurrentAction.get(), ranged);
                const bool hasBashClip = carriesShield(actor) && !holdsTwoHanded(actor)
                    && characterController.hasBrutalNpcAction(BrutalNpcAction::ShieldBash);
                const bool hasWeaponCheck = holdsTwoHanded(actor)
                    && characterController.hasPairedNpcAction(BrutalNpcAction::WeaponCheck);
                const bool hasKickClip = characterController.hasBrutalNpcAction(BrutalNpcAction::MeleeKick);
                const double simNow = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
                const int recentBlocked = (simNow - actorStats.mBrutalLastBlockedByTargetAt <= 10.0)
                    ? actorStats.mBrutalBlockedByTarget : 0;
                const bool breakerReady = storage.mDmGuardBreakerCooldown <= 0.f
                    && (hasBashClip || hasWeaponCheck
                        || (hasKickClip && storage.mDmMeleeKickCooldown <= 0.f
                            && !anotherNpcKicking(target, simNow)));
                const auto* weapon = storage.mCurrentAction->getWeapon();
                const bool specialApproach = characterController.canCreatureSpecialJump()
                    && isMeleeWeaponAction(storage.mCurrentAction.get(), ranged)
                    && isMeleeWeapon(weapon) && weapon->mData.mType != ESM::WeaponType::SpearTwoWide
                    && characterController.hasBrutalNpcAction(BrutalNpcAction::AttackJump);
                const bool specialCloseKick = characterController.canCreatureSpecialKick()
                    && isMeleeWeaponAction(storage.mCurrentAction.get(), ranged) && hasKickClip;
                const float currentGap = getDistanceToBounds(actor, target);
                const bool closeInEligible = (brutalMelee || specialApproach || specialCloseKick)
                    && !isBrutalWoundedNpc(actor) && breakerReady && storage.mLOS;
                const bool closeInMixupFighter = holdsTwoHanded(actor) || specialApproach
                    || (specialCloseKick && isCreatureSpecialBoss(actor));
                if (closeInEligible && closeInMixupFighter && currentGap > 58.f
                    && currentGap <= storage.mAttackRange + 45.f
                    && simNow >= storage.mDmCloseInCooldownUntil
                    && (storage.mDmBerserk || actorStats.mBrutalNpcCombat.pressured(simNow)))
                {
                    // Commit to stepping inside kick / weapon-check / bash reach rather
                    // than camping forever at outer claymore/sword reach.
                    storage.mDmCloseInUntil = simNow + 1.25;
                    storage.mDmCloseInCooldownUntil = simNow + 5.0;
                }
                else if (!closeInEligible || currentGap > storage.mAttackRange + 80.f)
                {
                    storage.mDmCloseInUntil = 0.;
                }
                const bool wantCloseGuardBreak = (storage.mDmTargetGuardTime >= 0.9f || recentBlocked >= 2)
                    && storage.mDmTargetGuardTime < 5.0f;
                const bool wantCloseMixup = simNow < storage.mDmCloseInUntil;
                storage.mDmClosingForGuardBreak = closeInEligible && (wantCloseGuardBreak || wantCloseMixup);
                storage.mDmCloseTargetGap = (hasWeaponCheck && !hasKickClip) ? 44.f
                    : (hasWeaponCheck ? 50.f : 56.f);
                // Near maximum range navigation alternates between running
                // and stopping every few frames. Finish an existing shot with
                // its ballistic pitch, then close enough for another draw.
                auto& plan = storage.mArcher;
                const bool tacticalShot = ranged && weapon && ArcherTactics::supports(weapon->mData.mType)
                    && targetReachedTolerance > 0.f && ArcherTactics::enabled(actor)
                    && !MWBase::Environment::get().getWorld()->isSwimming(actor);
                const bool finishShot = tacticalShot && (storage.mAttack || characterController.isMissileAttackActive());
                if (tacticalShot && !finishShot)
                {
                    const float gap = getDistanceToBounds(actor, target);
                    if (gap > storage.mAttackRange)
                        plan.mCloseRangeUntil = simNow + 4.;
                    if (gap < storage.mAttackRange * .75f || simNow >= plan.mCloseRangeUntil)
                        plan.mCloseRangeUntil = 0.;
                    if (plan.mCloseRangeUntil > 0.)
                    {
                        targetReachedTolerance *= .75f;
                        storage.mReadyToAttack = false;
                    }
                }
                else
                    plan.mCloseRangeUntil = 0.;
                const bool keepDistance = brutalMelee && waitingForRangedWeapon(actor, target, storage, simNow);
                // A custom rig retains native pathing and weapon attacks. Only
                // observe retreat and probe the same safe approach corridor.
                if ((!brutalMelee && !specialApproach) || keepDistance)
                    resetPursuit(storage);
                else
                {
                    observePursuit(actor, target, storage, duration);
                    if (brutalMelee)
                        updateBrutalPursuit(actor, target, storage);
                    const bool suppressed = luaControls && luaControls->mBrutalExternalAiSuppress;
                    if (!blockNativeActions && !suppressed && (brutalMelee || characterController.readyToStartAttack())
                        && tryStartApproach(actor, target, characterController, storage,
                            storage.mCurrentAction->getWeapon(), simNow))
                        return false;
                }
                if (keepDistance)
                {
                    storage.mReadyToAttack = false;
                    stopMovementForBrutalAction(actor);
                    zTurn(actor, getZAngleToDir(
                        target.getRefData().getPosition().asVec3() - actor.getRefData().getPosition().asVec3()));
                }
                else if (brutalMelee && targetReachedTolerance > 0.f)
                {
                    // pathTo measures root distance. Stop at the gap where
                    // pursuitSpeed reaches zero. A fixed inset would cut the
                    // stride on and off as a retreating target crosses it.
                    const MWBase::World* world = MWBase::Environment::get().getWorld();
                    float desiredGap = pursuitGap(storage);
                    if (storage.mDmPursuing && storage.mDmTargetWithdrawing)
                        desiredGap = std::max(0.f, desiredGap - storage.mDmTargetAwaySpeed / DmPursuitGain);
                    targetReachedTolerance
                        = desiredGap + world->getHalfExtents(actor).y() + world->getHalfExtents(target).y();
                }
                else if (specialApproach && storage.mDmClosingForGuardBreak && targetReachedTolerance > 0.f)
                {
                    const MWBase::World* world = MWBase::Environment::get().getWorld();
                    targetReachedTolerance = storage.mDmCloseTargetGap
                        + world->getHalfExtents(actor).y() + world->getHalfExtents(target).y();
                }
                const osg::Vec3f destination = storage.mUseCustomDestination
                    ? storage.mCustomDestination
                    : target.getRefData().getPosition().asVec3();
                const bool isTargetReached = finishShot || (!keepDistance
                    && pathTo(actor, destination, duration, characterController.getSupportedMovementDirections(),
                        targetReachedTolerance));
                if (isTargetReached && !brutalMelee)
                    storage.mReadyToAttack = true;
                // Pace fast special-rig bosses (e.g. Almalexia) when already close in melee
                // instead of turbo-sprinting right through the player between swings.
                if (specialApproach && !isTargetReached && !storage.mDmTargetWithdrawing
                    && !storage.mDmClosingForGuardBreak && currentGap <= 210.f)
                {
                    auto& movement = actor.getClass().getMovementSettings(actor);
                    movement.mPosition[0] *= 0.62f;
                    movement.mPosition[1] *= 0.62f;
                }
            }

            storage.updateCombatMove(duration);
            // Mercy can switch to native navigation for the recovery after
            // a counter. Its short attack pause must not tear down a guard
            // that just started. Surrender, casting, healing, hiding and retreat still cancel it.
            const bool suppressed = luaControls && luaControls->mBrutalExternalAiSuppress;
            const bool keepGuard = actorStats.mBrutalNpcGuardRequested && luaControls
                && luaControls->mBrutalExternalAiManaged && !suppressed;
            if ((!blockNativeActions && !suppressed) || keepGuard)
                storage.updateDarkMessiah(duration, actor, target, characterController);
            else
                clearDefence();
            // A missile guard covers the advance; it must not replace the navigator with a stationary wait.
            const bool meleeGuard = actorStats.mBrutalNpcGuardRequested && !storage.mDmMissileGuard;
            if (meleeGuard)
            {
                // A guard can start between attack decisions. Turning towards the
                // previous decision's heading sweeps both hands off the incoming ray.
                storage.mMovement.mRotation[2] = getZAngleToDir(
                    target.getRefData().getPosition().asVec3() - actor.getRefData().getPosition().asVec3());
            }
            const bool tacticalMove = meleeGuard || (brutalMelee && storage.mCombatMove);
            if (tacticalMove)
                storage.mDmPursuing = false;
            if (storage.mDmPursuing && (storage.mDmTargetWithdrawing || storage.mBrutalSpreadSide != 0.f)
                && storage.mLOS && !storage.mUseCustomDestination)
            {
                // Ease into the desired gap while following or circling. A full
                // forward step at the stopping boundary repeatedly interrupted
                // the lateral stride with tiny forward/backward steps.
                // Scale only the navigator's movement; never invent a shortcut.
                const float gap = getDistanceToBounds(actor, target);
                const float desiredSpeed = pursuitSpeed(storage, gap);
                const float factor
                    = std::clamp(desiredSpeed / std::max(1.f, actor.getClass().getMaxSpeed(actor)), 0.f, 1.f);
                auto& movement = actor.getClass().getMovementSettings(actor);
                movement.mPosition[0] *= factor;
                movement.mPosition[1] *= factor;
            }
            updateBrutalSpread(actor, target, storage, duration);
            storage.mRotateMove = false;
            const bool archerMove = storage.mArcher.update(actor, target, storage, characterController);
            if (archerMove && characterController.isBrutalNpcActionActive())
            {
                stopMovementForBrutalAction(actor);
                actorStats.setAttackingOrSpell(false);
                return false;
            }
            if ((storage.mReadyToAttack && !storage.mDmPursuing) || tacticalMove || archerMove)
                updateActorsMovement(actor, duration, storage);
            if (storage.mRotateMove && !archerMove)
                return false;
            storage.updateAttack(actor, characterController);
        }
        else
        {
            clearDefence();
            storage.stopAttack();
            actorStats.setAttackingOrSpell(false);
            characterController.cancelNpcAttackWindup();
            storage.mDmTargetGuardTime = 0.f;
            updateFleeing(actor, target, duration, characterController.getSupportedMovementDirections(), storage);
        }
        actorStats.mBrutalAiFleeing = storage.isFleeing() || storage.mBrutalFleeing;
        if (!blindTickedCooldown)
            storage.mActionCooldown -= duration;

        const bool reactionReady = storage.mReaction.update(duration) != Misc::TimerStatus::Waiting;
        if (!reactionReady && !storage.mDmImmediateAttack)
            return false;
        storage.mDmImmediateAttack = false;

        const bool finished = attack(actor, target, storage, characterController);
        actorStats.mBrutalAiFleeing = !finished && (storage.isFleeing() || storage.mBrutalFleeing);
        return finished;
    }

    int AiCombat::executeBrutalExternalAI(const MWWorld::Ptr& actor, CharacterController& characterController,
        AiState& state, float duration, const MWBase::LuaManager::ActorControls& luaControls)
    {
        AiCombatStorage& storage = state.get<AiCombatStorage>();
        if (storage.mArcher.mPhase == ArcherTactics::Phase::Search)
            characterController.updateRangedSearch(false);
        storage.mArcher.resetMovement(storage);
        auto& actorStats = actor.getClass().getCreatureStats(actor);
        const auto clearDefence = [&] {
            resetPursuit(storage);
            actorStats.mBrutalNpcGuardRequested = false;
            actorStats.mBrutalGuardBreakingAttack = false;
            actorStats.mBrutalFastPressure = 0;
            storage.mDmCounter = {};
            storage.mDmCounterTarget = {};
            storage.mDmMissile = {};
            clearGuardKindFlags(storage);
            storage.mDmMissileAimed = false;
            storage.mDmImmediateAttack = false;
            storage.publishCounterState(actor);
        };

        if (actorStats.isDead())
        {
            actorStats.mBrutalBlindCombatActive = false;
            clearDefence();
            cancelBrutalPickup(actor, storage);
            return 0;
        }

        const MWWorld::Ptr target = getTarget();
        if (target.isEmpty() || !target.getCellRef().getCount() || !target.getRefData().isEnabled()
            || target.getClass().getCreatureStats(target).isDead() || !target.getRefData().getBaseNode()
            || actor == target || !actor.getClass().isMobile(actor))
        {
            actorStats.mBrutalBlindCombatActive = false;
            clearDefence();
            cancelBrutalPickup(actor, storage);
            return 0;
        }

        storage.mDmCounter.observeTarget(isBrutalMeleeExhausted(target));
        storage.mDmSpecialCooldown = std::max(0.f, storage.mDmSpecialCooldown - duration);

        // Paired animations always own movement, facing and attacks regardless of external AI state.
        if (actorStats.inPairedAnimation() || !actorStats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            || actorStats.mBrutalBackstabVictim || actorStats.mBrutalGroundFinisherVictim
            || actorStats.mBrutalAdrenalineFinisherVictim)
        {
            clearDefence();
            cancelBrutalPickup(actor, storage);
            storage.stopAttack();
            actorStats.setAttackingOrSpell(false);
            stopMovementForBrutalAction(actor);
            return 3;
        }

        // Let already-running Brutal full-body actions finish cleanly under full lock.
        if (characterController.isBrutalBowKicking())
        {
            clearDefence();
            storage.stopAttack();
            actorStats.setAttackingOrSpell(false);
            stopMovementForBrutalAction(actor);
            return 3;
        }

        if (characterController.isBrutalNpcActionActive())
        {
            actorStats.mBrutalNpcCombat.mFreeIdle = 0.f;
            if (storage.mDmCounter.ready() && characterController.isBrutalNpcActionOffensive())
            {
                storage.mDmCounter.commit();
                actorStats.mBrutalFastPressure = 0;
                storage.publishCounterState(actor);
            }
            storage.stopAttack();
            actorStats.setAttackingOrSpell(false);
            stopMovementForBrutalAction(actor);
            if (!characterController.isBrutalNpcDodgeEscapePhase() && !characterController.isLeapAirborne()
                && !(target == getPlayer() && isTargetMagicallyHidden(target)))
            {
                const osg::Vec3f dir = target.getRefData().getPosition().asVec3()
                    - actor.getRefData().getPosition().asVec3();
                zTurn(actor, getZAngleToDir(dir));
            }
            if (isTargetKicking(target) && getDistanceToBounds(actor, target) <= 165.f
                && actorStats.mBrutalNpcCombat.observeKick(target.getClass().getCreatureStats(target).mBrutalKickAttempt))
            {
                const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
                actorStats.mBrutalKicksTaken = now - actorStats.mBrutalLastKickTakenAt <= 20.
                    ? std::min(8, actorStats.mBrutalKicksTaken + 1) : 1;
                actorStats.mBrutalLastKickTakenAt = now;
            }
            storage.mDmDodgeCooldown = std::max(0.f, storage.mDmDodgeCooldown - duration);
            storage.mDmPreventiveTimer = std::max(0.f, storage.mDmPreventiveTimer - duration);
            storage.mDmBlockAttackCooldown = std::max(0.f, storage.mDmBlockAttackCooldown - duration);
            storage.mDmGuardBreakerCooldown = std::max(0.f, storage.mDmGuardBreakerCooldown - duration);
            storage.mDmMeleeKickCooldown = std::max(0.f, storage.mDmMeleeKickCooldown - duration);
            storage.mDmKickDodgeCooldown = std::max(0.f, storage.mDmKickDodgeCooldown - duration);
            storage.mDmChargeInterruptCooldown = std::max(0.f, storage.mDmChargeInterruptCooldown - duration);
            storage.mDmBackstepCooldown = std::max(0.f, storage.mDmBackstepCooldown - duration);
            return 3;
        }

        if (characterController.isBrutalPickingUp())
        {
            if (luaControls.mBrutalExternalAiSuppress)
            {
                clearDefence();
                cancelBrutalPickup(actor, storage);
                return 0;
            }
            if (storage.mBrutalPickupItem.isSet())
            {
                const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
                if (storage.mBrutalPickupItem.isSet())
            sBrutalPickupClaims[storage.mBrutalPickupItem] = { actor.getCellRef().getRefNum(), now + 1.0 };
            }
            clearDefence();
            stopMovementForBrutalAction(actor);
            actorStats.setAttackingOrSpell(false);
            return 3;
        }

        // Stay dormant when the external AI is in a non-fighting routine (warning, surrender,
        // retreat, hiding, custom spellcast) or when the actor cannot act.
        if (luaControls.mBrutalExternalAiSuppress || actor == getPlayer()
            || actorStats.getMovementFlag(CreatureStats::Flag_Sneak) || characterController.isScriptedAnimPlaying()
            || actorStats.isParalyzed() || actorStats.getKnockedDown()
            || characterController.isKnockedDown() || characterController.isKnockedOut())
        {
            // Keep perception/undetection timer accurate during transient external routines
            // (e.g. a Mercy custom spell started right before the player hid) without interrupting them.
            if (Settings::game().mBrutalEnabled && luaControls.mBrutalExternalAiManaged && target == getPlayer()
                && !actorStats.isParalyzed() && !actorStats.getKnockedDown()
                && !characterController.isKnockedDown() && !characterController.isKnockedOut())
            {
                updateLOS(actor, target, duration, storage);
                const auto world = MWBase::Environment::get().getWorld();
                const auto mech = MWBase::Environment::get().getMechanicsManager();
                if (storage.mLOS && mech->awarenessCheck(target, actor, true))
                {
                    actorStats.mBrutalLastSawPlayerAt = world->getTimeManager()->getSimulationTime();
                    actorStats.mBrutalLastKnownPlayerPos = target.getRefData().getPosition().asVec3();
                    actorStats.mBrutalHasLastKnownPlayerPos = true;
                    storage.mBlind.mUndetectedTimer = 0.f;
                    storage.mBlind.mHandledHitFromAt = actorStats.mBrutalLastHitFromPlayerAt;
                    storage.mBlind.mHandledLandedAt = actorStats.mBrutalLastHitPlayerAt;
                }
                else
                {
                    absorbBlindHitCues(actorStats, storage.mBlind.mHandledHitFromAt, storage.mBlind.mHandledLandedAt,
                        storage.mBlind.mUndetectedTimer, world->getTimeManager()->getSimulationTime());
                    storage.mBlind.mUndetectedTimer = std::min(storage.mBlind.mUndetectedTimer + duration, 15.0f);
                }
            }
            actorStats.mBrutalBlindCombatActive = false;
            storage.mBlind.mActive = false;
            clearDefence();
            cancelBrutalPickup(actor, storage);
            return 0;
        }

        // Keep LOS, blind combat (#7), mundane undetected search, and prolonged-undetection timeout (#11)
        // active when an external combat AI (e.g. Mercy: CAO) drives combat via enableAI(false).
        // Never hijack locomotion on non-AI scripted actors whose AI was disabled without
        // an external AI manager, and yield whenever Mercy/Take Cover/Fair Care sets blockNative or ranged evasion.
        if (Settings::game().mBrutalEnabled && luaControls.mBrutalExternalAiManaged && target == getPlayer())
        {
            updateLOS(actor, target, duration, storage);
            const auto world = MWBase::Environment::get().getWorld();
            const auto mech = MWBase::Environment::get().getMechanicsManager();
            const bool detected = storage.mLOS && mech->awarenessCheck(target, actor, true);
            // Under Mercy/external AI, luaControls.mChanged is Mercy's normal per-frame combat input;
            // active Take Cover / external ranged ownership is signalled via mBrutalExternalRanged
            // and mBrutalExternalAiBlockNative.
            const bool externalRangedBusy = luaControls.mBrutalExternalRanged;
            if (detected)
            {
                const double simNow = world->getTimeManager()->getSimulationTime();
                actorStats.mBrutalLastSawPlayerAt = simNow;
                actorStats.mBrutalLastKnownPlayerPos = target.getRefData().getPosition().asVec3();
                actorStats.mBrutalHasLastKnownPlayerPos = true;
                actorStats.mBrutalBlindCombatActive = false;
                storage.mBlind.mActive = false;
                storage.mBlind.mUndetectedTimer = 0.f;
                storage.mBlind.mFlurryTimer = 0.f;
                storage.mBlind.mSearchTimer = 0.f;
                storage.mBlind.mHandledHitFromAt = actorStats.mBrutalLastHitFromPlayerAt;
                storage.mBlind.mHandledLandedAt = actorStats.mBrutalLastHitPlayerAt;
            }
            else if (!luaControls.mBrutalExternalAiBlockNative && !externalRangedBusy)
            {
                const bool magicalConcealment = isTargetMagicallyHidden(target);
                const bool stealthConcealed = magicalConcealment || mech->isSneaking(target);
                if (stealthConcealed)
                {
                    clearDefence();
                    cancelBrutalPickup(actor, storage);
                    const int blindRes = updateBlindCombat(
                        actor, target, characterController, storage, duration, magicalConcealment);
                    if (blindRes < 0)
                    {
                        finishCombatOnTimeout(actor, target, storage);
                        return -1;
                    }
                    if (blindRes > 0)
                        return 3;
                    return 0;
                }
                else
                {
                    // Non-stealth LOS break around a tree/pillar: keep Mercy in charge of pathing
                    // instead of pausing it with lock=3, while still advancing the 20s out-of-LOS timeout.
                    actorStats.mBrutalBlindCombatActive = false;
                    storage.mBlind.mActive = false;
                    const double simNow = world->getTimeManager()->getSimulationTime();
                    if (actorStats.mBrutalLastHitFromPlayerAt > storage.mBlind.mHandledHitFromAt)
                    {
                        const double age = simNow - actorStats.mBrutalLastHitFromPlayerAt;
                        storage.mBlind.mHandledHitFromAt = actorStats.mBrutalLastHitFromPlayerAt;
                        if (age <= 2.5)
                            storage.mBlind.mUndetectedTimer = 0.f;
                    }
                    if (actorStats.mBrutalLastHitPlayerAt > storage.mBlind.mHandledLandedAt)
                    {
                        const double age = simNow - actorStats.mBrutalLastHitPlayerAt;
                        storage.mBlind.mHandledLandedAt = actorStats.mBrutalLastHitPlayerAt;
                        if (age <= 2.5)
                            storage.mBlind.mUndetectedTimer = 0.f;
                    }
                    storage.mBlind.mUndetectedTimer += duration;
                    if (storage.mBlind.mUndetectedTimer >= 20.0f)
                    {
                        clearDefence();
                        cancelBrutalPickup(actor, storage);
                        finishCombatOnTimeout(actor, target, storage);
                        return -1;
                    }
                }
            }
            else
            {
                actorStats.mBrutalBlindCombatActive = false;
                storage.mBlind.mActive = false;
                if (storage.mAttack)
                    actorStats.setAttackingOrSpell(false);
                storage.stopAttack();
                clearDefence();
                absorbBlindHitCues(actorStats, storage.mBlind.mHandledHitFromAt, storage.mBlind.mHandledLandedAt,
                    storage.mBlind.mUndetectedTimer, world->getTimeManager()->getSimulationTime());
                storage.mBlind.mUndetectedTimer = std::min(storage.mBlind.mUndetectedTimer + duration, 15.0f);
                return 0;
            }
        }
        else
        {
            actorStats.mBrutalBlindCombatActive = false;
            storage.mBlind.mActive = false;
        }

        if (!usesNpcMelee(actor))
        {
            actorStats.mBrutalAiFleeing = false;
            clearDefence();
            cancelBrutalPickup(actor, storage);
            return 0;
        }

        // The external Lua AI owns retreat/surrender decisions. Clear any stale native flee
        // state left over from a brief vanilla fallback frame so pickup and active defense
        // never get stuck disabled for the rest of the fight.
        if (storage.isFleeing() || storage.mBrutalFleeing)
        {
            storage.stopFleeing();
            storage.mBrutalFleeing = false;
        }
        actorStats.mBrutalAiFleeing = false;

        if (actorStats.mBrutalGrab == CreatureStats::GrabPhase::Approach && target == getPlayer())
        {
            clearDefence();
            approachPlayerGrab(actor, target, characterController, storage, duration);
            return 3;
        }

        // Here Lua has actually disabled engine AI. An active Mercy fight
        // belongs to its controller until it hands the actor back.
        if (!luaControls.mBrutalExternalAiManaged && !luaControls.mBrutalExternalRanged
            && !luaControls.mBrutalExternalAiBlockNative
            && characterController.startBrutalRangedDefense(target))
        {
            clearDefence();
            storage.stopAttack();
            actorStats.setAttackingOrSpell(false);
            stopMovementForBrutalAction(actor);
            return 3;
        }

        if (!luaControls.mBrutalExternalAiBlockNative && actorStats.getDrawState() != DrawState::Spell
            && updateBrutalPickup(actor, target, characterController, storage, duration, /*externalAI*/ true))
        {
            clearDefence();
            storage.mDmTargetGuardTime = 0.f;
            return 3;
        }

        if (!Settings::game().mDarkMessiahNpcCombat || isWerewolfNpc(actor)
            || actorStats.getDrawState() != DrawState::Weapon || !actor.getClass().hasInventoryStore(actor))
        {
            clearDefence();
            return 0;
        }

        ESM::RefId weapType;
        const auto weaponSlot = getActiveWeapon(actor, &weapType);
        const auto& inv = actor.getClass().getInventoryStore(actor);
        const bool unarmed = weapType == ESM::WeaponType::HandToHand;
        if (!unarmed
            && (weaponSlot == inv.end() || !isWeaponType(weapType)
                || getWeaponType(weapType)->mWeaponClass != ESM::WeaponType::Melee
                || weaponSlot->getType() != ESM::Weapon::sRecordId))
        {
            clearDefence();
            return 0;
        }

        const MWWorld::Ptr weaponPtr = unarmed ? MWWorld::Ptr() : *weaponSlot;
        const ESM::Weapon* weapon = unarmed ? nullptr : weaponPtr.get<ESM::Weapon>()->mBase;
        bool ranged = false;
        storage.mAttackRange = ActionWeapon(weaponPtr).getCombatRange(ranged);
        if (const float reach = characterController.getNpcMeleeReach(); reach > 0.f)
            storage.mAttackRange = std::min(storage.mAttackRange, reach);
        if (ranged)
        {
            clearDefence();
            return 0;
        }

        if (!(Settings::game().mBrutalEnabled && luaControls.mBrutalExternalAiManaged && target == getPlayer()))
            updateLOS(actor, target, duration, storage);
        if (luaControls.mBrutalExternalAiManaged)
        {
            // A native sidestep timer would otherwise freeze when Lua takes over.
            storage.updateCombatMove(duration);
            observePursuit(actor, target, storage, duration);
            const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
            // A new melee command can arrive on the exact tick the blade
            // cooldown ends. Give the archer priority for its own substitution
            // while a lane is open. An actual swing, spell, recovery, scripted
            // weapon change or explicit mod lock must still run to completion.
            auto& archer = storage.mArcher;
            const bool backup = storage.mCurrentAction && storage.mCurrentAction->isBackupWeapon(weaponPtr);
            if (backup && archer.mKeepBladeUntil == 0. && getDistanceToBounds(actor, target) < 145.f)
            {
                archer.observeGap(target, getDistanceToBounds(actor, target), now);
                archer.mKeepBladeUntil = now + 1.8;
            }
            if (backup && archer.mKeepBladeUntil > 0. && archer.mPressureTarget == target.getCellRef().getRefNum()
                && !luaControls.mBrutalExternalAiBlockNative && !actorStats.getHitRecovery()
                && characterController.readyToPrepareAttack() && !isTargetMagicallyHidden(target)
                && storage.mLOS && getDistanceToBounds(actor, target) > 265.f
                && ArcherTactics::clearShot(actor, target, actor.getRefData().getPosition().asVec3(), .9f))
            {
                bool hold = now < archer.mKeepBladeUntil;
                if (!hold)
                {
                    archer.mKeepBladeUntil = 0.;
                    auto action = chooseNextAction(actor, target);
                    if (const auto* nextWeapon = action->getWeapon();
                        nextWeapon && ArcherTactics::supports(nextWeapon->mData.mType))
                    {
                        action->prepare(actor);
                        storage.mCurrentAction = std::move(action);
                        storage.mDmStrikeRange = 0.f;
                        hold = true;
                    }
                }
                if (hold)
                {
                    clearDefence();
                    storage.stopAttack();
                    actorStats.setAttackingOrSpell(false);
                    stopMovementForBrutalAction(actor);
                    zTurn(actor, getZAngleToDir(
                        target.getRefData().getPosition().asVec3() - actor.getRefData().getPosition().asVec3()));
                    return 2;
                }
            }
            // The post-action pause prevents another entry, but must not disable
            // reactive defence while the opponent is counterattacking.
            if (!luaControls.mBrutalExternalAiBlockNative
                && tryStartApproach(actor, target, characterController, storage, weapon, now,
                    /*advancing=*/luaControls.mMovement > 0.f))
                return 3;
        }
        storage.updateDarkMessiah(duration, actor, target, characterController, /*externalMelee*/ true);

        if (characterController.isBrutalNpcActionActive())
        {
            storage.stopAttack();
            actorStats.setAttackingOrSpell(false);
            stopMovementForBrutalAction(actor);
            return 3;
        }

        if (actorStats.mBrutalNpcGuardRequested)
        {
            storage.stopAttack();
            actorStats.setAttackingOrSpell(false);
            if (storage.mDmMissileGuard)
                return 1;
            stopMovementForBrutalAction(actor);
            const osg::Vec3f dir = target.getRefData().getPosition().asVec3()
                - actor.getRefData().getPosition().asVec3();
            zTurn(actor, getZAngleToDir(dir));
            return 2;
        }

        // Intercept external Lua AI melee swing requests inside true melee reach to inject
        // Dark Messiah guard breakers (ShieldBash/MeleeKick), BlockAttack punishes, and
        // 1H AttackRight/AttackFast variants without triggering on mid-range approach windups.
        const bool luaAttackRequested = luaControls.mChanged && luaControls.mUse != AttackType::NoAttack;
        if (luaAttackRequested && storage.mLOS && characterController.readyToStartAttack() && !isBrutalWoundedNpc(actor))
        {
            const float distToBounds = getDistanceToBounds(actor, target);
            if (distToBounds <= storage.mAttackRange)
            {
                const bool allowPaired
                    = luaControls.mBrutalExternalAiManaged && !luaControls.mBrutalExternalAiBlockNative;
                const auto decision = trySelectBrutalMeleeAttack(actor, target, weapon, characterController,
                    storage, distToBounds, unarmed, /*specials*/ false, /*externalAI*/ true, allowPaired);
                if (decision.status == BrutalMeleeSelection::StartedAction)
                    return 3;
                if (decision.status == BrutalMeleeSelection::PickedOneHand)
                {
                    storage.mDmLastMove = luaControls.mUse == AttackType::Chop ? 1
                        : (luaControls.mUse == AttackType::Slash ? 2
                            : (luaControls.mUse == AttackType::Thrust ? 3 : decision.pickedMove));
                }

                actorStats.mBrutalGuardBreakingAttack
                    = !unarmed && !decision.canUseGuardBreaker && storage.mDmTargetGuardTime >= DmGuardChargeDelay;
            }
        }

        return 0;
    }

    void AiCombat::updateBrutalPursuit(
        const MWWorld::Ptr& actor, const MWWorld::Ptr& target, AiCombatStorage& storage)
    {
        // Pursuit continues through the windup. Predict the gap opened by the
        // target relative to our actual approach, rather than a standing attacker.
        const float openingSpeed = std::max(0.f, storage.mDmTargetAwaySpeed - storage.mDmActorTowardSpeed);
        const float margin = storage.mDmTargetWithdrawing
            ? std::clamp(openingSpeed * storage.mDmTimeToHit + 8.f, 0.f, .65f * storage.mAttackRange)
            : 0.f;
        storage.mDmStrikeRange = storage.mAttackRange - margin;
        const float gap = getDistanceToBounds(actor, target);
        storage.mReadyToAttack = storage.mLOS && gap <= storage.mDmStrikeRange;
        const auto& stats = actor.getClass().getCreatureStats(actor);
        const bool canPursue = (!stats.mBrutalNpcGuardRequested || storage.mDmMissileGuard)
            && !storage.mCombatMove && !stats.getKnockedDown()
            && !stats.isParalyzed() && !stats.inPairedAnimation();
        // Keep the navigator in control until its existing inner stopping gap is
        // reached. Attack readiness above still uses the physical strike range.
        storage.mDmPursuing = canPursue && (storage.mDmTargetWithdrawing || gap > pursuitGap(storage));
        const bool wasRunning = stats.getMovementFlag(CreatureStats::Flag_Run);
        // A fast lateral target may stay near the range edge without ever
        // crossing the distance-only run threshold. Use its smoothed speed too.
        const bool targetOutpacesWalk
            = storage.mDmTargetSpeed > actor.getClass().getWalkSpeed(actor) * (wasRunning ? .9f : 1.1f);
        // Merely matching a retreater's speed at the outer reach leaves every
        // windup on that boundary. Run when walking cannot close the remaining
        // gap promptly, then settle to the target's speed at the inner gap.
        const float desiredSpeed = pursuitSpeed(storage, gap);
        const bool needsClosingRun = storage.mDmTargetWithdrawing
            && desiredSpeed > actor.getClass().getWalkSpeed(actor) * (wasRunning ? .9f : 1.05f);
        actor.getClass().getCreatureStats(actor).setMovementFlag(CreatureStats::Flag_Run,
            storage.mDmPursuing
                && (targetOutpacesWalk || needsClosingRun || gap > storage.mDmStrikeRange + (wasRunning ? 0.f : 12.f)));
    }

    namespace
    {
        constexpr float SpreadRadius = 600.f; // only fighters this close to the target take part
        constexpr float SpreadStartArc = 0.785398f; // 45 degrees
        constexpr float SpreadStopArc = 1.047198f; // 60 degrees
        constexpr float SpreadSpeed = .8f;

        // Which way (-1 left, 1 right, 0 stay) a melee fighter should drift around its target
        // so that it is not standing in the arc of an ally that holds the front. Allies closer
        // to the target keep their place; this actor moves away from them along the circle.
        float chooseBrutalSpreadSide(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float current)
        {
            const osg::Vec3f targetPos = target.getRefData().getPosition().asVec3();
            const osg::Vec3f actorPos = actor.getRefData().getPosition().asVec3();
            const osg::Vec2f mine(actorPos.x() - targetPos.x(), actorPos.y() - targetPos.y());
            const float myDistance = mine.length();
            if (myDistance > SpreadRadius || myDistance < 1.f)
                return 0.f;
            const float myAngle = std::atan2(mine.x(), mine.y());
            const unsigned myIndex = actor.getCellRef().getRefNum().mIndex;
            const float arc = current != 0.f ? SpreadStopArc : SpreadStartArc;
            float push = 0.f;
            bool crowded = false;
            thread_local std::vector<MWWorld::Ptr> nearby;
            nearby.clear();
            struct ClearNearby
            {
                std::vector<MWWorld::Ptr>& vec;
                ~ClearNearby() { vec.clear(); }
            } clearNearby{ nearby };
            MWBase::Environment::get().getMechanicsManager()->getActorsInRange(targetPos, SpreadRadius, nearby);
            for (const MWWorld::Ptr& ally : nearby)
            {
                if (ally == actor || ally == target)
                    continue;
                const auto& allyStats = ally.getClass().getCreatureStats(ally);
                if (allyStats.isDead() || !allyStats.getAiSequence().isInCombat(target))
                    continue;
                const osg::Vec3f allyPos = ally.getRefData().getPosition().asVec3();
                const osg::Vec2f theirs(allyPos.x() - targetPos.x(), allyPos.y() - targetPos.y());
                const float distance = theirs.length();
                if (distance > SpreadRadius || std::abs(allyPos.z() - targetPos.z()) > 200.f)
                    continue;
                const bool holdsFront = distance < myDistance - 15.f
                    || (std::abs(distance - myDistance) <= 15.f && ally.getCellRef().getRefNum().mIndex < myIndex);
                if (!holdsFront)
                    continue;
                const float delta = static_cast<float>(Misc::normalizeAngle(myAngle - std::atan2(theirs.x(), theirs.y())));
                if (std::abs(delta) >= arc)
                    continue;
                crowded = true;
                // Directly behind an ally: keep a chosen side, or pick one by identity.
                const float away = std::abs(delta) < osg::DegreesToRadians(3.f)
                    ? (current != 0.f ? -current : (myIndex % 2 ? 1.f : -1.f))
                    : (delta > 0.f ? 1.f : -1.f);
                push += away * (arc - std::abs(delta)) / arc;
            }
            if (!crowded || push == 0.f)
                return 0.f;
            // Increasing the angle around the target is a step to the fighter's left.
            const float side = push > 0.f ? -1.f : 1.f;
            // Only step where there is room and floor.
            const int mask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP
                | MWPhysics::Layers::DOOR | MWPhysics::Layers::ACTOR;
            const int floorMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP
                | MWPhysics::Layers::DOOR;
            const osg::Vec3f half = MWBase::Environment::get().getWorld()->getHalfExtents(actor);
            const osg::Vec2f facing = -mine / myDistance;
            const osg::Vec3f right(facing.y(), -facing.x(), 0.f);
            const osg::Vec3f source = actorPos + osg::Vec3f(0, 0, 0.75f * half.z());
            const osg::Vec3f beside = source + right * (side * (half.x() + 56.f));
            const auto* rays = MWBase::Environment::get().getWorld()->getRayCasting();
            if (rays->castRay(source, beside, std::vector<MWWorld::ConstPtr>{ actor }, {}, mask).mHit
                || !rays->castRay(beside, beside - osg::Vec3f(0, 0, 0.75f * half.z() + 96.f), floorMask).mHit)
                return 0.f;
            return side;
        }
    }

    // NPCs attacking one target fan out around it instead of queueing in one arc.
    void AiCombat::updateBrutalSpread(
        const MWWorld::Ptr& actor, const MWWorld::Ptr& target, AiCombatStorage& storage, float duration)
    {
        bool ranged = false;
        if (storage.mCurrentAction)
            storage.mCurrentAction->getCombatRange(ranged);
        const auto& stats = actor.getClass().getCreatureStats(actor);
        const bool allowed = Settings::game().mBrutalEnabled && storage.mCurrentAction
            && darkMessiahMelee(actor, ranged) && isMeleeWeaponAction(storage.mCurrentAction.get(), ranged)
            && !stats.mBrutalNpcGuardRequested && !storage.mCombatMove
            && !stats.getKnockedDown() && !storage.mUseCustomDestination;
        if (!allowed)
        {
            if (storage.mBrutalSpreading && !storage.mCombatMove)
                storage.mMovement.mPosition[0] = 0.f;
            storage.mBrutalSpreading = false;
            storage.mBrutalSpreadSide = 0.f;
            return;
        }
        storage.mBrutalSpreadTimer -= duration;
        if (storage.mBrutalSpreadTimer <= 0.f)
        {
            auto& prng = MWBase::Environment::get().getWorld()->getPrng();
            storage.mBrutalSpreadTimer = .25f + .15f * Misc::Rng::rollProbability(prng);
            storage.mBrutalSpreadSide = chooseBrutalSpreadSide(actor, target, storage.mBrutalSpreadSide);
        }
        const float side = storage.mBrutalSpreadSide * SpreadSpeed;
        if (storage.mReadyToAttack && !storage.mDmPursuing)
        {
            storage.mMovement.mPosition[0] = side;
            storage.mBrutalSpreading = side != 0.f;
        }
        else
        {
            if (storage.mBrutalSpreading)
                storage.mMovement.mPosition[0] = 0.f;
            storage.mBrutalSpreading = false;
            // Approaching: curve onto a free flank while the path still leads to the target.
            if (side != 0.f)
                actor.getClass().getMovementSettings(actor).mPosition[0] = side;
        }
    }

    void AiCombat::cancelBrutalPickup(const MWWorld::Ptr& actor, AiCombatStorage& storage)
    {
        auto& stats = actor.getClass().getCreatureStats(actor);
        const auto self = actor.getCellRef().getRefNum();
        if (storage.mBrutalPickupItem.isSet())
        {
            const auto claim = sBrutalPickupClaims.find(storage.mBrutalPickupItem);
            if (claim != sBrutalPickupClaims.end() && claim->second.first == self)
                sBrutalPickupClaims.erase(claim);
        }
        storage.mBrutalPickupItem = ESM::RefNum();
        storage.mBrutalPickupCrouching = false;
        stats.mBrutalPickupPhase = 0;
        stats.mBrutalPickupTarget = ESM::RefId();
    }

    void AiCombat::cancelBrutalPostCombatPickup(const MWWorld::Ptr& actor, AiCombatStorage& storage)
    {
        cancelBrutalPickup(actor, storage);
    }

    bool AiCombat::updateBrutalPostCombatPickup(const MWWorld::Ptr& actor, CharacterController& characterController,
        AiCombatStorage& storage, float duration)
    {
        constexpr float BrutalPostCombatPickupMaxDist = 2400.f;
        constexpr float BrutalPostCombatPickupGiveUp = 15.f;
        constexpr float BrutalPostCombatPickupStallGiveUp = 2.5f;

        auto& stats = actor.getClass().getCreatureStats(actor);
        const auto world = MWBase::Environment::get().getWorld();
        const double now = world->getTimeManager()->getSimulationTime();
        auto self = actor.getCellRef().getRefNum();
        const auto finish = [&] {
            cancelBrutalPickup(actor, storage);
            return false;
        };

        if (!Settings::game().mBrutalNpcWeaponPickup || !actor.getClass().isNpc() || actor == getPlayer()
            || actor.getClass().getNpcStats(actor).isWerewolf() || stats.isDead()
            || stats.getAiSequence().isInCombat())
            return finish();

        // Finish an in-progress crouch animation smoothly before handing back to follow/wander
        // (including a crouch for own dropped gear that started just before combat ended).
        if (storage.mBrutalPickupCrouching || characterController.isBrutalPickingUp())
        {
            if (characterController.isBrutalPickingUp())
            {
                if (storage.mBrutalPickupItem.isSet())
                    sBrutalPickupClaims[storage.mBrutalPickupItem] = { self, now + 1.0 };
                stopMovementForBrutalAction(actor);
                stats.setAttackingOrSpell(false);
                return true;
            }
            cancelBrutalPickup(actor, storage);
            return false;
        }

        if (stats.mBrutalDroppedGear.empty())
            return finish();

        // Wait out knockdown/standup/paralysis/hit recovery without forgetting own dropped gear.
        if (stats.getKnockedDown() || stats.isParalyzed() || characterController.isKnockedDown()
            || characterController.isKnockedOut() || characterController.isFullBodyRecovery()
            || characterController.isRecovery() || stats.inPairedAnimation()
            || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty() || characterController.isScriptedAnimPlaying())
            return finish();

        for (auto it = sBrutalPickupClaims.begin(); it != sBrutalPickupClaims.end();)
            it = it->second.second < now ? sBrutalPickupClaims.erase(it) : std::next(it);

        MWWorld::WorldModel* model = MWBase::Environment::get().getWorldModel();
        const osg::Vec3f actorPos = actor.getRefData().getPosition().asVec3();

        // Prune items that are gone, broken, in another interior/worldspace, or too far away.
        // Items temporarily held by the player (G grab) stay tracked without being wrestled away.
        std::erase_if(stats.mBrutalDroppedGear, [&](const CreatureStats::BrutalDroppedGear& entry) {
            if (!entry.mItem.isSet())
                return true;
            const MWWorld::Ptr ptr = model->getPtr(entry.mItem);
            if (!isBrutalPickupInWorld(ptr))
                return true;
            const bool shield = entry.mSlot == MWWorld::InventoryStore::Slot_CarriedLeft;
            if (!isBrutalPickupCandidate(ptr, shield, /*allowScripted*/ true))
                return true;
            if (!sameBrutalPickupWorldSpace(actor, ptr))
                return true;
            const float dist2 = (world->getLooseEquipmentPosition(ptr) - actorPos).length2();
            return dist2 > BrutalPostCombatPickupMaxDist * BrutalPostCombatPickupMaxDist;
        });

        if (stats.mBrutalDroppedGear.empty())
            return finish();

        MWWorld::Ptr item;
        if (storage.mBrutalPickupItem.isSet())
        {
            if (stats.isBrutalOwnDroppedGear(storage.mBrutalPickupItem))
            {
                item = model->getPtr(storage.mBrutalPickupItem);
                const auto claim = sBrutalPickupClaims.find(storage.mBrutalPickupItem);
                if (!isBrutalPickupPresent(item)
                    || (claim != sBrutalPickupClaims.end() && claim->second.first != self))
                {
                    cancelBrutalPickup(actor, storage);
                    item = MWWorld::Ptr();
                }
            }
            else
                cancelBrutalPickup(actor, storage);
        }

        if (item.isEmpty())
        {
            model->registerPtr(actor);
            self = actor.getCellRef().getRefNum();
            const CreatureStats::BrutalDroppedGear* bestEntry = nullptr;
            MWWorld::Ptr bestPtr;
            float bestDist2 = std::numeric_limits<float>::max();
            for (const auto& entry : stats.mBrutalDroppedGear)
            {
                const MWWorld::Ptr candidate = model->getPtr(entry.mItem);
                if (!isBrutalPickupPresent(candidate))
                    continue;
                const auto claim = sBrutalPickupClaims.find(entry.mItem);
                if (claim != sBrutalPickupClaims.end() && claim->second.first != self)
                    continue;
                const bool candidateWeapon = entry.mSlot == MWWorld::InventoryStore::Slot_CarriedRight;
                const bool bestWeapon = bestEntry && bestEntry->mSlot == MWWorld::InventoryStore::Slot_CarriedRight;
                const float dist2 = (world->getLooseEquipmentPosition(candidate) - actorPos).length2();
                if (!bestEntry || (candidateWeapon && !bestWeapon)
                    || (candidateWeapon == bestWeapon && dist2 < bestDist2))
                {
                    bestEntry = &entry;
                    bestPtr = candidate;
                    bestDist2 = dist2;
                }
            }
            if (bestPtr.isEmpty())
                return finish();
            item = bestPtr;
            storage.mBrutalPickupItem = bestEntry->mItem;
            storage.mBrutalPickupShield = bestEntry->mSlot == MWWorld::InventoryStore::Slot_CarriedLeft;
            storage.mBrutalPickupLastPos = world->getLooseEquipmentPosition(item);
            storage.mBrutalPickupStill = 0.f;
            storage.mBrutalPickupTime = 0.f;
            storage.mBrutalPickupStall = 0.f;
            storage.mBrutalPickupActorLast = actorPos;
            stats.mBrutalPickupTarget = item.getCellRef().getRefId();
            Log(Debug::Verbose) << "Brutal post-combat pickup: " << actor.getCellRef().getRefId()
                                << " returns for own " << item.getCellRef().getRefId() << " at "
                                << std::sqrt(bestDist2);
        }

        if (storage.mBrutalPickupItem.isSet())
            sBrutalPickupClaims[storage.mBrutalPickupItem] = { actor.getCellRef().getRefNum(), now + 1.0 };

        storage.mBrutalPickupTime += duration;
        if (storage.mBrutalPickupTime > BrutalPostCombatPickupGiveUp)
        {
            Log(Debug::Verbose) << "Brutal post-combat pickup: " << actor.getCellRef().getRefId()
                                << " gives up unreachable " << item.getCellRef().getRefId();
            stats.eraseBrutalDroppedGear(storage.mBrutalPickupItem);
            return finish();
        }

        const osg::Vec3f itemPos = world->getLooseEquipmentPosition(item);
        storage.mBrutalPickupStill
            = (itemPos - storage.mBrutalPickupLastPos).length() > 1.5f ? 0.f : storage.mBrutalPickupStill + duration;
        storage.mBrutalPickupLastPos = itemPos;

        stats.setAttackingOrSpell(false);
        const osg::Vec3f delta = itemPos - actorPos;
        const float dz = delta.z();
        const osg::Vec3f toItem(delta.x(), delta.y(), 0.f);
        const float horizDist = toItem.length();
        const bool actorSwimming = world->isSwimming(actor) || world->isUnderwater(MWWorld::ConstPtr(actor), 0.5f);
        const bool itemInWater = world->isUnderwater(MWWorld::ConstPtr(item), 0.1f);
        const bool waterPickupReady = ((actorSwimming && horizDist <= 105.f && std::abs(dz) <= 155.f
                                           && delta.length() <= 175.f)
            || (!actorSwimming && itemInWater && horizDist <= 95.f && dz >= -105.f && dz <= 45.f))
            && characterController.hasClearBrutalPickupLine(item);

        const bool table = dz > sBrutalPickupTableHeight;
        const float reach = (actorSwimming || itemInWater) ? 90.f : (table ? BrutalPickupTableReach : BrutalPickupReach);
        const bool landPickupReady
            = !actorSwimming && horizDist <= reach && characterController.hasClearBrutalPickupReach(item);

        bool stalledNearLand = false;
        if (!waterPickupReady && !landPickupReady)
        {
            stats.mBrutalPickupPhase = 1;
            stats.setMovementFlag(CreatureStats::Flag_Run, horizDist > reach + 55.f);
            if (pathTo(actor, itemPos, duration, characterController.getSupportedMovementDirections(), reach * .85f))
            {
                zTurn(actor, std::atan2(toItem.x(), toItem.y()));
                actor.getClass().getMovementSettings(actor).mPosition[1] = 1.f;
            }
            const float advanced = (actorPos - storage.mBrutalPickupActorLast).length();
            storage.mBrutalPickupStall = advanced < 25.f * duration ? storage.mBrutalPickupStall + duration : 0.f;
            storage.mBrutalPickupActorLast = actorPos;
            stalledNearLand = !actorSwimming && storage.mBrutalPickupStall >= BrutalPickupStalled
                && horizDist <= reach + BrutalPickupStretch && characterController.hasClearBrutalPickupReach(item);
            if (!stalledNearLand)
            {
                if (storage.mBrutalPickupStall >= BrutalPostCombatPickupStallGiveUp)
                {
                    Log(Debug::Verbose) << "Brutal post-combat pickup: " << actor.getCellRef().getRefId()
                                        << " stalled reaching " << item.getCellRef().getRefId();
                    stats.eraseBrutalDroppedGear(storage.mBrutalPickupItem);
                    return finish();
                }
                return true;
            }
        }

        stopMovementForBrutalAction(actor);
        storage.mBrutalPickupStall = 0.f;
        stats.mBrutalPickupPhase = 1;
        const bool facing = horizDist < 4.f || zTurn(actor, std::atan2(toItem.x(), toItem.y()), osg::DegreesToRadians(15.f));
        if (!facing || storage.mBrutalPickupStill < BrutalPickupSettled)
            return true;

        if (!waterPickupReady && characterController.canBrutalPickup())
        {
            if (!characterController.startBrutalPickup(item))
                return true;
            storage.mBrutalPickupCrouching = true;
            stats.mBrutalPickupPhase = 2;
            return true;
        }

        // Swimming/water retrieval or classic NPC animations without a crouch clip: take directly.
        if (characterController.takeBrutalPickup(item, /*allowWaterReach*/ waterPickupReady))
        {
            cancelBrutalPickup(actor, storage);
            return true;
        }
        return true;
    }

    bool AiCombat::updateBrutalPickup(const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
        CharacterController& characterController, AiCombatStorage& storage, float duration, bool externalAI)
    {
        auto& stats = actor.getClass().getCreatureStats(actor);
        const auto world = MWBase::Environment::get().getWorld();
        const double now = world->getTimeManager()->getSimulationTime();
        auto self = actor.getCellRef().getRefNum();
        const auto finish = [&](bool reject) {
            if (storage.mBrutalPickupItem.isSet())
            {
                if (reject)
                    storage.mBrutalPickupRejected.push_back(
                        { storage.mBrutalPickupItem, storage.mBrutalPickupLastPos, now + 3.0 });
                const auto claim = sBrutalPickupClaims.find(storage.mBrutalPickupItem);
                if (claim != sBrutalPickupClaims.end() && claim->second.first == self)
                    sBrutalPickupClaims.erase(claim);
            }
            storage.mBrutalPickupItem = ESM::RefNum();
            storage.mBrutalPickupCrouching = false;
            stats.mBrutalPickupPhase = 0;
            stats.mBrutalPickupTarget = ESM::RefId();
            return false;
        };
        if (!Settings::game().mBrutalNpcWeaponPickup || !actor.getClass().isNpc() || actor == getPlayer()
            || actor.getClass().getNpcStats(actor).isWerewolf())
            return finish(false);

        // Check active claims and crouches every frame. Otherwise look up the contact key
        // on the gear refresh tick and before a new search, not on every combat update.
        const bool checkClipNow = storage.mBrutalPickupCrouching || storage.mBrutalPickupItem.isSet()
            || storage.mBrutalPickupGearScan <= duration;
        if (checkClipNow && !characterController.canBrutalPickup())
            return finish(false);

        // The crouch and the rise with the item in hand, until the clip ends.
        if (storage.mBrutalPickupCrouching)
        {
            if (characterController.isBrutalPickingUp())
            {
                if (storage.mBrutalPickupItem.isSet())
                    sBrutalPickupClaims[storage.mBrutalPickupItem] = { self, now + 1.0 };
                stopMovementForBrutalAction(actor);
                stats.setAttackingOrSpell(false);
                return true;
            }
            finish(false);
            storage.mActionCooldown = 0.f; // Choose the next action with the new item at once.
            storage.mBrutalPickupScan = 0.f; // Then look for a shield right beside.
            storage.mBrutalPickupGearScan = 0.f;
            return false;
        }

        // A knockdown, a paired clinch, paralysis, or an active flight ends pickup;
        // once a timed flight finishes and the fighter turns back, weapon pickup works again.
        // Under an external Lua AI (e.g. Mercy: CAO), the Lua AI owns flee/retreat states via
        // mBrutalExternalAiSuppress, so native mBrutalFleeUntil must not block scavenging while fighting.
        if (!externalAI && Settings::game().mBrutalNpcFlee && storage.mBrutalLastHealth >= 0.f)
        {
            recordBrutalNpcHealthLoss(actor, storage.mBrutalLastHealth);
            storage.mBrutalLastHealth = stats.getHealth().getCurrent();
        }
        const bool shouldFlee = !externalAI && Settings::game().mBrutalNpcFlee && now < stats.mBrutalFleeUntil;
        if ((!externalAI && (storage.isFleeing() || shouldFlee)) || stats.getKnockedDown() || stats.isParalyzed()
            || characterController.isKnockedDown() || characterController.isKnockedOut() || stats.inPairedAnimation()
            || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
            return finish(false);

        // Never interrupt a selected potion/cast to scavenge, including its cooldown.
        // Re-evaluate during approach too: newly needed healing can preempt an existing claim.
        if (storage.mCurrentAction && !storage.mCurrentAction->isFleeing()
            && !dynamic_cast<const ActionWeapon*>(storage.mCurrentAction.get()))
            return finish(false);

        bool armed = false;
        bool shieldOwned = false;
        ESM::RefId curRightId;
        int curRightCount = 0;
        ESM::RefId curLeftId;
        int curLeftCount = 0;
        ESM::RefId curAmmoId;
        int curAmmoCount = 0;
        bool rightHealthy = false;
        bool leftHealthy = false;
        if (actor.getClass().hasInventoryStore(actor))
        {
            auto& inv = actor.getClass().getInventoryStore(actor);
            const auto r = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (r != inv.end())
            {
                curRightId = r->getCellRef().getRefId();
                curRightCount = r->getCellRef().getCount();
                rightHealthy = !r->getClass().hasItemHealth(*r) || r->getClass().getItemHealth(*r) > 0;
            }
            const auto l = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            if (l != inv.end())
            {
                curLeftId = l->getCellRef().getRefId();
                curLeftCount = l->getCellRef().getCount();
                leftHealthy = !l->getClass().hasItemHealth(*l) || l->getClass().getItemHealth(*l) > 0;
            }
            const auto a = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
            if (a != inv.end())
            {
                curAmmoId = a->getCellRef().getRefId();
                curAmmoCount = a->getCellRef().getCount();
            }
        }
        storage.mBrutalPickupGearScan -= duration;
        const bool gearCacheValid = storage.mBrutalPickupGearScan > 0.f
            && curRightId == storage.mBrutalPickupCachedRightId
            && curRightCount == storage.mBrutalPickupCachedRightCount
            && curLeftId == storage.mBrutalPickupCachedLeftId
            && curLeftCount == storage.mBrutalPickupCachedLeftCount
            && curAmmoId == storage.mBrutalPickupCachedAmmoId
            && curAmmoCount == storage.mBrutalPickupCachedAmmoCount
            && rightHealthy == storage.mBrutalPickupCachedRightHealthy
            && leftHealthy == storage.mBrutalPickupCachedLeftHealthy
            && storage.mBrutalPickupCachedTarget.ptrOrEmpty() == target;
        if (gearCacheValid)
        {
            armed = storage.mBrutalPickupCachedArmed;
            shieldOwned = storage.mBrutalPickupCachedHasShield;
        }
        else
        {
            armed = hasUsableWeapon(actor, target);
            shieldOwned = armed && hasShield(actor);
            storage.mBrutalPickupCachedArmed = armed;
            storage.mBrutalPickupCachedHasShield = shieldOwned;
            storage.mBrutalPickupCachedRightId = curRightId;
            storage.mBrutalPickupCachedRightCount = curRightCount;
            storage.mBrutalPickupCachedLeftId = curLeftId;
            storage.mBrutalPickupCachedLeftCount = curLeftCount;
            storage.mBrutalPickupCachedAmmoId = curAmmoId;
            storage.mBrutalPickupCachedAmmoCount = curAmmoCount;
            storage.mBrutalPickupCachedRightHealthy = rightHealthy;
            storage.mBrutalPickupCachedLeftHealthy = leftHealthy;
            storage.mBrutalPickupCachedTarget = MWWorld::SafePtr(target);
            storage.mBrutalPickupGearScan = AI_REACTION_TIME;
        }

        const bool wantShield = armed && !shieldOwned && !holdsTwoHanded(actor);
        if (armed && !wantShield)
            return finish(false);

        storage.mBrutalPickupPriorityScan -= duration;
        if (storage.mBrutalPickupPriorityScan <= 0.f)
        {
            storage.mBrutalPickupPriorityScan = AI_REACTION_TIME;
            const auto choice = chooseNextAction(actor, target);
            storage.mBrutalPickupPreferAction = choice && !choice->isFleeing()
                && !dynamic_cast<const ActionWeapon*>(choice.get());
        }
        if (storage.mBrutalPickupPreferAction)
        {
            storage.mActionCooldown = std::min(storage.mActionCooldown, 0.f);
            return finish(false);
        }
        if (wantShield)
        {
            // An already armed fighter should not drop its guard and turn its back
            // to chase a loose shield while actively pressed in melee range.
            const float enemyDist = getDistanceToBounds(actor, target);
            const bool enemyPressing = enemyDist <= 170.f
                && (targetAttackActive(target) || isTargetKicking(target) || stats.mBrutalNpcCombat.pressured(now)
                    || (stats.mBrutalFastPressure >= 1 && now - stats.mBrutalLastFastPressureAt <= 1.2));
            if (enemyPressing)
                return finish(false);
        }
        MWWorld::WorldModel* model = MWBase::Environment::get().getWorldModel();
        MWWorld::Ptr item;
        if (storage.mBrutalPickupItem.isSet())
        {
            item = model->getPtr(storage.mBrutalPickupItem);
            const auto claim = sBrutalPickupClaims.find(storage.mBrutalPickupItem);
            if (claim != sBrutalPickupClaims.end() && claim->second.first != self)
                return finish(false);
            // Taken by someone else, grabbed by the player, or the need changed.
            if (!isBrutalPickupPresent(item) || storage.mBrutalPickupShield != wantShield
                || (item.getClass().hasItemHealth(item) && item.getClass().getItemHealth(item) <= 0))
            {
                finish(false);
                item = MWWorld::Ptr();
                storage.mBrutalPickupScan = 0.f;
            }
        }
        if (!item.isEmpty())
            sBrutalPickupClaims[storage.mBrutalPickupItem] = { self, now + 1.0 };
        // A blow's reaction: keep the chosen item and resume once it ends.
        if (characterController.isRecovery())
        {
            if (item.isEmpty())
                return false;
            stopMovementForBrutalAction(actor);
            return true;
        }
        if (item.isEmpty())
        {
            storage.mBrutalPickupScan -= duration;
            if (storage.mBrutalPickupScan > 0.f)
                return false;
            if (!checkClipNow && !characterController.canBrutalPickup())
                return finish(false);
            storage.mBrutalPickupScan = BrutalPickupRescan;
            // An unarmed spellcaster is not a disarmed swordsman. Let native
            // combat choose its usable magic before a loose weapon claims movement.
            // An effect still ticking on the enemy is only a temporary casting
            // pause; lack of magicka, silence and unusable spells still allow pickup.
            if (!armed)
            {
                for (const ESM::Spell* spell : stats.getSpells())
                    if (rateSpell(spell, actor, target) > 0.f
                        || ((getRangeTypes(spell->mEffects) & (RangeTypes::Touch | RangeTypes::Target))
                            && rateSpell(spell, actor, target, true, false) > 0.f))
                        return finish(false);
            }
            model->registerPtr(actor);
            self = actor.getCellRef().getRefNum();
            item = findBrutalPickup(actor, target, wantShield, now, storage.mBrutalPickupRejected);
            if (item.isEmpty())
                return false;
            model->registerPtr(item);
            storage.mBrutalPickupItem = item.getCellRef().getRefNum();
            storage.mBrutalPickupShield = wantShield;
            storage.mBrutalPickupLastPos = world->getLooseEquipmentPosition(item);
            storage.mBrutalPickupStill = 0.f;
            storage.mBrutalPickupTime = 0.f;
            storage.mBrutalPickupStall = 0.f;
            storage.mBrutalPickupActorLast = actor.getRefData().getPosition().asVec3();
            stats.mBrutalPickupTarget = item.getCellRef().getRefId();
            Log(Debug::Verbose) << "Brutal pickup: " << actor.getCellRef().getRefId() << " goes for "
                                << item.getCellRef().getRefId() << " at "
                                << (storage.mBrutalPickupLastPos - actor.getRefData().getPosition().asVec3()).length();
        }
        if (storage.mBrutalPickupItem.isSet())
            sBrutalPickupClaims[storage.mBrutalPickupItem] = { actor.getCellRef().getRefNum(), now + 1.0 };

        storage.mBrutalPickupTime += duration;
        if (storage.mBrutalPickupTime > (wantShield ? BrutalPickupShieldGiveUp : BrutalPickupWeaponGiveUp))
        {
            Log(Debug::Verbose) << "Brutal pickup: " << actor.getCellRef().getRefId() << " gives up "
                                << item.getCellRef().getRefId();
            return finish(true);
        }
        const osg::Vec3f itemPos = world->getLooseEquipmentPosition(item);
        storage.mBrutalPickupStill
            = (itemPos - storage.mBrutalPickupLastPos).length() > 1.5f ? 0.f : storage.mBrutalPickupStill + duration;
        storage.mBrutalPickupLastPos = itemPos;

        stats.setAttackingOrSpell(false);
        storage.stopAttack();
        storage.stopCombatMove();
        osg::Vec3f toItem = itemPos - actor.getRefData().getPosition().asVec3();
        const bool table = toItem.z() > sBrutalPickupTableHeight;
        toItem.z() = 0.f;
        const float reach = table ? BrutalPickupTableReach : BrutalPickupReach;
        const osg::Vec3f actorPos = actor.getRefData().getPosition().asVec3();
        bool stalled = false;
        if (toItem.length() > reach || !characterController.hasClearBrutalPickupReach(item))
        {
            stats.mBrutalPickupPhase = 1;
            stats.setMovementFlag(CreatureStats::Flag_Run, toItem.length() > reach + 55.f);
            if (pathTo(actor, itemPos, duration, characterController.getSupportedMovementDirections(), reach * .85f))
            {
                // The path ended short of the item: straight at it.
                zTurn(actor, std::atan2(toItem.x(), toItem.y()));
                actor.getClass().getMovementSettings(actor).mPosition[1] = 1.f;
                const float advanced = (actorPos - storage.mBrutalPickupActorLast).length();
                storage.mBrutalPickupStall = advanced < 60.f * duration ? storage.mBrutalPickupStall + duration : 0.f;
            }
            else
                storage.mBrutalPickupStall = 0.f;
            storage.mBrutalPickupActorLast = actorPos;
            stalled = storage.mBrutalPickupStall >= BrutalPickupStalled
                && toItem.length() <= reach + BrutalPickupStretch
                && characterController.hasClearBrutalPickupReach(item);
            if (!stalled)
                return true;
        }
        stopMovementForBrutalAction(actor);
        storage.mBrutalPickupStall = 0.f;
        stats.mBrutalPickupPhase = 1;
        const bool facing = zTurn(actor, std::atan2(toItem.x(), toItem.y()), osg::DegreesToRadians(15.f));
        if (!facing || storage.mBrutalPickupStill < BrutalPickupSettled)
            return true;
        // A scripted animation or a reaction may refuse the crouch for now; the time limit applies.
        if (!characterController.startBrutalPickup(item))
            return true;
        storage.mBrutalPickupCrouching = true;
        stats.mBrutalPickupPhase = 2;
        return true;
    }

    bool evaluateHeldCombatSpell(float currentRating, float ratingIgnoringActive, float& actionCooldown,
        std::unique_ptr<Action>& currentAction, bool& readyToAttack)
    {
        if (currentRating > 0.f)
            return true;
        if (ratingIgnoringActive <= 0.f)
        {
            // The held spell is no longer usable (e.g. magicka depleted or target switched DrawState),
            // not merely still ticking on the target. Drop it so the next decision immediately picks
            // an alternative spell or weapon instead of stalling.
            actionCooldown = 0.f;
            currentAction.reset();
            readyToAttack = false;
        }
        return false;
    }

    bool AiCombat::attack(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, AiCombatStorage& storage,
        CharacterController& characterController)
    {
        const MWWorld::CellStore*& currentCell = storage.mCell;
        bool cellChange = currentCell && (actor.getCell() != currentCell);
        if (!currentCell || cellChange)
        {
            currentCell = actor.getCell();
        }

        const MWWorld::Class& actorClass = actor.getClass();
        MWMechanics::CreatureStats& stats = actorClass.getCreatureStats(actor);
        if (stats.isParalyzed() || stats.getKnockedDown())
            return false;

        bool forceFlee = false;
        const bool ignoreMagicalStealth = Settings::game().mBrutalEnabled && target == getPlayer();
        if (!canFight(actor, target, ignoreMagicalStealth))
        {
            storage.stopAttack();
            stats.setAttackingOrSpell(false);
            characterController.cancelNpcAttackWindup();
            storage.mActionCooldown = 0.f;
            // Continue combat if target is player or player follower/escorter and an attack has been attempted
            const auto& playerFollowersAndEscorters
                = MWBase::Environment::get().getMechanicsManager()->getActorsSidingWith(MWMechanics::getPlayer());
            bool targetSidesWithPlayer
                = (std::find(playerFollowersAndEscorters.begin(), playerFollowersAndEscorters.end(), target)
                    != playerFollowersAndEscorters.end());
            if ((target == MWMechanics::getPlayer() || targetSidesWithPlayer)
                && (hitAttemptMatchesTarget(actor, target) || hitAttemptMatchesTarget(target, actor)))
                forceFlee = true;
            else // Otherwise end combat
                return true;
        }

        float& actionCooldown = storage.mActionCooldown;
        std::unique_ptr<Action>& currentAction = storage.mCurrentAction;

        // Dark Messiah's flee: a blow that leaves an NPC below the flee fraction of its health makes
        // it run for TimeFleeStop seconds. Afterwards it fights on; a later blow below the
        // fraction makes it run again. Disabled when an external Lua AI (e.g. Mercy: CAO) manages
        // retreat/surrender so brief vanilla fallback windows never override Mercy's decision.
        const auto* luaControls = MWBase::Environment::get().getLuaManager()->getActorControls(actor);
        const bool externalAiManaged = luaControls && luaControls->mBrutalExternalAiManaged;
        const bool blockNativeActions = luaControls && luaControls->mBrutalExternalAiBlockNative;
        if (Settings::game().mBrutalNpcFlee && !externalAiManaged && actorClass.isNpc() && actor != getPlayer())
        {
            const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
            const float health = stats.getHealth().getCurrent();
            recordBrutalNpcHealthLoss(actor, storage.mBrutalLastHealth);
            storage.mBrutalLastHealth = health;
            if (now < stats.mBrutalFleeUntil)
            {
                forceFlee = true;
                storage.mBrutalFleeing = true;
            }
            else if (storage.mBrutalFleeing)
            {
                storage.mBrutalFleeing = false;
                actionCooldown = 0.f; // Turn back at once rather than after the flight's cooldown.
            }
        }
        else if (storage.mBrutalFleeing)
        {
            storage.mBrutalFleeing = false;
            stats.mBrutalFleeUntil = 0.0;
            actionCooldown = 0.f;
        }

        bool drawingForLeap = false;
        if (!forceFlee)
        {
            if (actionCooldown > 0)
                return false;

            if (characterController.readyToPrepareAttack())
            {
                auto preference = storage.mArcher.preferBlade(actor, target)
                    ? WeaponPreference::ArcherBackup : WeaponPreference::Default;
                // A cast can occupy the entire approach window. Keep
                // the weapon drawn while a jump or guard break is available.
                if (characterController.usesCreatureSpecials() && !blockNativeActions
                    && !(luaControls && luaControls->mBrutalExternalAiSuppress) && !isTargetMagicallyHidden(target))
                {
                    const auto world = MWBase::Environment::get().getWorld();
                    const auto delta = target.getRefData().getPosition().asVec3() - actor.getRefData().getPosition().asVec3();
                    const float distance = std::hypot(delta.x(), delta.y());
                    const float gap = getDistanceToBounds(actor, target);
                    const bool leap = characterController.canCreatureSpecialJump()
                        && distance >= NpcApproach::MinOpenLeapDistance && distance <= NpcApproach::MaxDistance
                        && delta.z() <= 48.f
                        && world->getTimeManager()->getSimulationTime() >= stats.mBrutalNextApproach
                        && characterController.hasBrutalNpcAction(BrutalNpcAction::AttackJump)
                        && world->isOnGround(actor) && world->isOnGround(target);
                    const bool kick = characterController.canCreatureSpecialKick()
                        && (target.getClass().getCreatureStats(target).mBrutalBlockRaised
                            || storage.mDmClosingForGuardBreak)
                        && gap <= 110.f && storage.mDmMeleeKickCooldown <= 0.f
                        && characterController.hasBrutalNpcAction(BrutalNpcAction::MeleeKick);
                    const bool closeMelee = isCreatureSpecialBoss(actor)
                        && gap <= 175.f && stats.getDrawState() == DrawState::Weapon;
                    drawingForLeap = leap && !characterController.readyToStartAttack();
                    if (leap || kick || closeMelee)
                        preference = WeaponPreference::CreatureSpecial;
                }
                currentAction = prepareNextAction(actor, target, preference);
                storage.mDmStrikeRange = 0.f;
                actionCooldown = currentAction->getActionCooldown();
            }
        }
        else
        {
            currentAction = std::make_unique<ActionFlee>();
            storage.mDmStrikeRange = 0.f;
            actionCooldown = currentAction->getActionCooldown();
        }

        if (!currentAction)
            return false;

        if (storage.isFleeing() != currentAction->isFleeing())
        {
            if (currentAction->isFleeing())
            {
                storage.stopAttack();
                stats.setAttackingOrSpell(false);
                characterController.cancelNpcAttackWindup();
                stats.setMovementFlag(CreatureStats::Flag_Run, true);
                storage.startFleeing();
                MWBase::Environment::get().getDialogueManager()->say(actor, ESM::RefId::stringRefId("flee"));
                return false;
            }
            else
                storage.stopFleeing();
        }
        if (storage.isFleeing())
        {
            stats.setMovementFlag(CreatureStats::Flag_Run, true);
            return false;
        }

        bool isRangedCombat = false;
        float& rangeAttack = storage.mAttackRange;

        rangeAttack = currentAction->getCombatRange(isRangedCombat);

        // Get weapon characteristics
        const ESM::Weapon* weapon = currentAction->getWeapon();
        if (isRangedCombat && weapon && weapon->mData.mType == ESM::WeaponType::MarksmanThrown
            && ArcherTactics::enabled(actor))
        {
            // Close to a practical throwing distance. A low projectile speed
            // setting can make even that distance physically unreachable.
            const float speed = getProjectileLaunchSpeed(true, .9f);
            const float reach = speed * speed / std::max(1.f, getProjectileGravity());
            rangeAttack = std::min({ rangeAttack, 1650.f, .7f * speed, .55f * reach });
        }
        if (isRangedCombat && weapon && MWMechanics::physicalProjectiles()
            && MWBase::Environment::get().getWorld()->isUnderwater(MWWorld::ConstPtr(actor), 0.75f))
        {
            const bool thrown = MWMechanics::getWeaponType(weapon->mData.mType)->mWeaponClass == ESM::WeaponType::Thrown;
            rangeAttack = std::min(rangeAttack, thrown ? 180.f : 260.f);
        }

        ESM::Position pos = actor.getRefData().getPosition();
        const osg::Vec3f vActorPos(pos.asVec3());
        const osg::Vec3f vTargetPos(target.getRefData().getPosition().asVec3());

        float distToTarget = getDistanceToBounds(actor, target);
        const bool dmMelee = darkMessiahMelee(actor, isRangedCombat)
            && isMeleeWeaponAction(currentAction.get(), isRangedCombat);
        if (!dmMelee)
        {
            // Fast special-rig bosses cover the gap before finishing the draw or
            // slam through the player between swings. Walk when already in close
            // melee unless chasing a retreating opponent or closing in for a kick.
            const bool specialClosePace = characterController.usesCreatureSpecials()
                && !isRangedCombat && (!weapon || isMeleeWeapon(weapon))
                && distToTarget <= 185.f && !storage.mDmTargetWithdrawing && !storage.mDmClosingForGuardBreak
                && (isCreatureSpecialBoss(actor) || stats.getAttribute(ESM::Attribute::Speed).getModified() >= 60.f);
            const bool walk = (drawingForLeap && isMeleeWeapon(weapon)) || specialClosePace;
            stats.setMovementFlag(CreatureStats::Flag_Run,
                !walk && (!darkMessiahMelee(actor, isRangedCombat) || distToTarget > rangeAttack + DmYellowZone));
        }
        if (isMeleeWeaponAction(currentAction.get(), isRangedCombat))
        {
            if (const float reach = characterController.getNpcMeleeReach(); reach > 0.f)
                rangeAttack = std::min(rangeAttack, reach);
        }
        if (dmMelee)
        {
            storage.mDmTimeToHit = characterController.getAIMeleeTimeToHit();
        }

        const float effectiveMeleeRange = (dmMelee && storage.mDmStrikeRange > 0.f)
            ? std::min(rangeAttack, storage.mDmStrikeRange)
            : rangeAttack;
        storage.mReadyToAttack = currentAction->isAttackingOrSpell() && storage.mLOS
            && distToTarget <= effectiveMeleeRange;

        const bool archer = weapon && ArcherTactics::supports(weapon->mData.mType)
            && ArcherTactics::enabled(actor) && !actorClass.getCreatureStats(actor).getKnockedDown()
            && !MWBase::Environment::get().getWorld()->isSwimming(actor);
        // A crossbow is already cocked. Sight it from the firing point,
        // once the lateral run has stopped rotating the torso off the rail.
        const bool prepareInCover = archer && weapon->mData.mType != ESM::WeaponType::MarksmanCrossbow
            && storage.mArcher.preparingShot() && distToTarget <= rangeAttack && !isTargetMagicallyHidden(target);
        if (archer && storage.mArcher.mCloseRangeUntil > 0.)
            storage.mReadyToAttack = false;
        else if (prepareInCover)
            storage.mReadyToAttack = true;
        if (isRangedCombat)
        {
            // rotate actor taking into account target movement direction and projectile speed
            auto previous = storage.mLastTargetPos;
            float elapsed = AI_REACTION_TIME;
            if (archer)
            {
                // Reaction ticks vary in length. Ignore the first observation,
                // teleports and samples from before a long interruption.
                const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
                const double dt = now - storage.mArcher.mLastAim;
                storage.mArcher.mLastAim = now;
                const auto travel = vTargetPos - previous;
                if (dt < .03 || dt > .6 || travel.length2() > 200.f * 200.f)
                    previous = vTargetPos;
                else
                {
                    elapsed = static_cast<float>(dt);
                    previous = vTargetPos - travel * (.55f + .45f * ArcherTactics::skill(actor));
                }
            }
            else
                storage.mArcher.mLastAim = -1.;
            osg::Vec3f vAimDir = AimDirToMovingTarget(actor, target, previous, elapsed,
                (weapon ? weapon->mData.mType : ESM::RefId{}), storage.mStrength, archer);
            if (archer)
                storage.mArcher.adjustAim(vAimDir, vTargetPos - vActorPos,
                    storage.mAttack || characterController.isMissileAttackActive());

            storage.mMovement.mRotation[0] = getXAngleToDir(vAimDir);
            storage.mMovement.mRotation[2] = getZAngleToDir(vAimDir);
        }
        else
        {
            osg::Vec3f vAimDir = MWBase::Environment::get().getWorld()->aimToTarget(actor, target, false);
            storage.mMovement.mRotation[0] = getXAngleToDir(vAimDir);
            storage.mMovement.mRotation[2] = getZAngleToDir(
                (vTargetPos - vActorPos)); // using vAimDir results in spastic movements since the head is animated
        }

        storage.mLastTargetPos = vTargetPos;

        if (storage.mReadyToAttack)
        {
            if (!archer)
                storage.startCombatMove(isRangedCombat, distToTarget, rangeAttack, actor, target, characterController);
            // start new attack
            bool canShout = true;
            bool canStart = true;
            ESM::RefId spellId = storage.mCurrentAction->getSpell();
            if (!spellId.empty())
            {
                const ESM::Spell* spell = MWBase::Environment::get().getESMStore()->get<ESM::Spell>().find(spellId);
                if (spell->mEffects.mList.empty() || spell->mEffects.mList[0].mData.mRange != ESM::RT_Target)
                    canShout = false;
                if (Settings::game().mBrutalEnabled && actorClass.isNpc() && actor != getPlayer())
                {
                    const float currentRating = rateSpell(spell, actor, target);
                    const float ratingIgnoringActive
                        = currentRating > 0.f ? currentRating : rateSpell(spell, actor, target, true, false);
                    canStart = evaluateHeldCombatSpell(currentRating, ratingIgnoringActive, storage.mActionCooldown,
                        storage.mCurrentAction, storage.mReadyToAttack);
                }
            }
            if (archer && !prepareInCover && (storage.mArcher.mHoldFire
                || !ArcherTactics::clearShot(actor, target, vActorPos, .9f)))
                canStart = false;
            if (canStart && !blockNativeActions)
                storage.startAttackIfReady(actor, target, characterController, weapon, isRangedCombat, canShout);
        }

        if (archer && storage.mArcher.mOwnsMovement)
            return false;

        // If actor uses custom destination it has to try to rebuild path because environment can change
        // (door is opened between actor and target) or target position has changed and current custom destination
        // is not good enough to attack target.
        if (storage.mCurrentAction && storage.mCurrentAction->isAttackingOrSpell()
            && ((!storage.mReadyToAttack && !mPathFinder.isPathConstructed())
                || (storage.mUseCustomDestination && (storage.mCustomDestination - vTargetPos).length() > rangeAttack)))
        {
            const MWBase::World* world = MWBase::Environment::get().getWorld();
            // Try to build path to the target.
            const auto agentBounds = world->getPathfindingAgentBounds(actor);
            const DetourNavigator::Flags navigatorFlags = getNavigatorFlags(actor);
            const DetourNavigator::AreaCosts areaCosts = getAreaCosts(actor, navigatorFlags);
            const ESM::Pathgrid* pathgrid = world->getStore().get<ESM::Pathgrid>().search(*actor.getCell()->getCell());
            const auto& pathGridGraph = getPathGridGraph(pathgrid);
            mPathFinder.buildPath(actor, vActorPos, vTargetPos, pathGridGraph, agentBounds, navigatorFlags, areaCosts,
                storage.mAttackRange, PathType::Full);

            if (!mPathFinder.isPathConstructed())
            {
                // If there is no path, try to find a point on a line from the actor position to target projected
                // on navmesh to attack the target from there.
                const auto navigator = world->getNavigator();
                const auto hit
                    = DetourNavigator::raycast(*navigator, agentBounds, vActorPos, vTargetPos, navigatorFlags);

                if (hit.has_value() && (*hit - vTargetPos).length() <= rangeAttack)
                {
                    // If the point is close enough, try to find a path to that point.
                    mPathFinder.buildPath(actor, vActorPos, *hit, pathGridGraph, agentBounds, navigatorFlags, areaCosts,
                        storage.mAttackRange, PathType::Full);
                    if (mPathFinder.isPathConstructed())
                    {
                        // If path to that point is found use it as custom destination.
                        storage.mCustomDestination = *hit;
                        storage.mUseCustomDestination = true;
                    }
                }

                if (!mPathFinder.isPathConstructed())
                {
                    storage.mUseCustomDestination = false;
                    storage.stopAttack();
                    stats.setAttackingOrSpell(false);
                    characterController.cancelNpcAttackWindup();
                    stats.setMovementFlag(CreatureStats::Flag_Run, true);
                    currentAction = std::make_unique<ActionFlee>();
                    storage.mDmStrikeRange = 0.f;
                    actionCooldown = currentAction->getActionCooldown();
                    storage.startFleeing();
                    MWBase::Environment::get().getDialogueManager()->say(actor, ESM::RefId::stringRefId("flee"));
                }
            }
            else
            {
                storage.mUseCustomDestination = false;
            }
        }

        return false;
    }

    void MWMechanics::AiCombat::updateLOS(
        const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float duration, MWMechanics::AiCombatStorage& storage)
    {
        const float losUpdateDuration = 0.5f;
        if (storage.mUpdateLOSTimer <= 0.f)
        {
            auto world = MWBase::Environment::get().getWorld();
            storage.mLOS = world->getLOS(actor, target);
            storage.mUpdateLOSTimer = losUpdateDuration;
            if (target == getPlayer() && storage.mLOS
                && MWBase::Environment::get().getMechanicsManager()->awarenessCheck(target, actor, true))
            {
                auto& stats = actor.getClass().getCreatureStats(actor);
                stats.mBrutalLastSawPlayerAt = world->getTimeManager()->getSimulationTime();
                stats.mBrutalLastKnownPlayerPos = target.getRefData().getPosition().asVec3();
                stats.mBrutalHasLastKnownPlayerPos = true;
            }
        }
        else
            storage.mUpdateLOSTimer -= duration;
    }

    void MWMechanics::AiCombat::finishCombatOnTimeout(
        const MWWorld::Ptr& actor, const MWWorld::Ptr& target, AiCombatStorage& storage) const
    {
        auto& actorStats = actor.getClass().getCreatureStats(actor);
        auto& targetStats = target.getClass().getCreatureStats(target);
        if (actorStats.getHitAttemptActor() == target.getCellRef().getRefNum())
            actorStats.setHitAttemptActor(ESM::RefNum());
        if (targetStats.getHitAttemptActor() == actor.getCellRef().getRefNum())
            targetStats.setHitAttemptActor(ESM::RefNum());

        storage.stopAttack();
        storage.stopFleeing();
        storage.mBrutalFleeing = false;
        storage.mBlind = {};
        actorStats.mBrutalAiFleeing = false;
        actorStats.mBrutalBlindCombatActive = false;
        actorStats.mBrutalAdrenalineArrestCombat = false;
        actorStats.mBrutalHasLastKnownPlayerPos = false;
        actorStats.mBrutalLastHitFromPlayerAt = -1e9;
        actorStats.mBrutalLastHitPlayerAt = -1e9;
        actorStats.setAttackingOrSpell(false);
        actorStats.setMovementFlag(CreatureStats::Flag_Run, false);
        actorStats.setDrawState(DrawState::Nothing);
        stopMovementForBrutalAction(actor);
    }

    int MWMechanics::AiCombat::updateBlindCombat(const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
        CharacterController& characterController, AiCombatStorage& storage, float duration, bool magicalConcealment)
    {
        auto& actorStats = actor.getClass().getCreatureStats(actor);
        const auto world = MWBase::Environment::get().getWorld();
        const auto mech = MWBase::Environment::get().getMechanicsManager();
        auto& prng = world->getPrng();
        const double simNow = world->getTimeManager()->getSimulationTime();
        const osg::Vec3f actorPos = actor.getRefData().getPosition().asVec3();
        const osg::Vec3f targetPos = target.getRefData().getPosition().asVec3();
        const MWWorld::CellStore* curCell = actor.isInCell() ? actor.getCell() : nullptr;

        storage.mActionCooldown = std::max(0.f, storage.mActionCooldown - duration);

        // Drop held combat spells that are no longer usable (e.g. magicka exhausted / silenced)
        // so the actor switches cleanly to a fallback weapon (M3).
        auto clearStaleBlindAction = [&]() {
            storage.stopAttack();
            actorStats.setAttackingOrSpell(false);
            characterController.cancelNpcAttackWindup();
            storage.mCurrentAction.reset();
            storage.mActionCooldown = 0.f;
        };
        if (storage.mCurrentAction && !storage.mCurrentAction->getSpell().empty())
        {
            const ESM::Spell* spell = world->getStore().get<ESM::Spell>().find(storage.mCurrentAction->getSpell());
            if (!spell || rateSpell(spell, actor, target, true, false) <= 0.f)
                clearStaleBlindAction();
        }

        // Drop ranged bow/crossbow/thrown action if its ammunition or stack has been exhausted (M3).
        if (storage.mCurrentAction && storage.mCurrentAction->getWeapon() && actor.getClass().hasInventoryStore(actor))
        {
            const auto wt = storage.mCurrentAction->getWeapon()->mData.mType;
            const auto& inv = actor.getClass().getInventoryStore(actor);
            if ((wt == ESM::WeaponType::MarksmanBow || wt == ESM::WeaponType::MarksmanCrossbow)
                && inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition) == inv.end())
                clearStaleBlindAction();
            else if (wt == ESM::WeaponType::MarksmanThrown
                && inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight) == inv.end())
                clearStaleBlindAction();
        }

        // Drop depleted or unusable enchanted items (e.g. CastOnce scroll spent / WhenUsed out of charge)
        // so the actor switches cleanly to a fallback weapon (M3).
        if (const auto* enchAction = dynamic_cast<const ActionEnchantedItem*>(storage.mCurrentAction.get()))
        {
            const auto& store = actor.getClass().getContainerStore(actor);
            if (enchAction->mItem == store.end() || enchAction->mItem.getType() == -1
                || enchAction->mItem->getCellRef().getCount() <= 0
                || rateMagicItem(*enchAction->mItem, actor, target) <= 0.f)
                clearStaleBlindAction();
        }

        const bool needAction = !storage.mCurrentAction
            || (storage.mCurrentAction->isFleeing() && storage.mActionCooldown <= 0.f)
            || (storage.mActionCooldown <= 0.f && !storage.mAttack && characterController.readyToPrepareAttack()
                && (!storage.mCurrentAction->isAttackingOrSpell() || storage.mBlind.mFlurryTimer <= 0.f));
        if (needAction)
        {
            storage.mCurrentAction = prepareNextAction(actor, target, WeaponPreference::Default);
            if (!storage.mCurrentAction || storage.mCurrentAction->isFleeing())
                storage.mActionCooldown = 1.0f;
            else
                storage.mActionCooldown = std::max(storage.mCurrentAction->getActionCooldown(), 1.5f);
        }
        if (!storage.mCurrentAction || storage.mCurrentAction->isFleeing())
        {
            // Preserve real low-HP / high-Flee cowardice rather than overriding it.
            actorStats.mBrutalBlindCombatActive = false;
            storage.mBlind.mActive = false;
            absorbBlindHitCues(actorStats, storage.mBlind.mHandledHitFromAt, storage.mBlind.mHandledLandedAt,
                storage.mBlind.mUndetectedTimer, simNow);
            storage.mBlind.mUndetectedTimer += duration;
            const float timeoutSec = (magicalConcealment || mech->isSneaking(target)) ? 16.0f : 20.0f;
            if (storage.mBlind.mUndetectedTimer >= timeoutSec)
                return -1;
            return 0;
        }
        if (storage.isFleeing())
            storage.stopFleeing();

        bool isRanged = false;
        storage.mCurrentAction->getCombatRange(isRanged);
        const bool canAttackAction = storage.mCurrentAction->isAttackingOrSpell();
        const bool isSpell = !storage.mCurrentAction->getSpell().empty()
            || dynamic_cast<const ActionEnchantedItem*>(storage.mCurrentAction.get()) != nullptr;
        if (dynamic_cast<const ActionWeapon*>(storage.mCurrentAction.get()) != nullptr
            && actorStats.getDrawState() != DrawState::Weapon)
            actorStats.setDrawState(DrawState::Weapon);
        else if (isSpell && actorStats.getDrawState() != DrawState::Spell)
            actorStats.setDrawState(DrawState::Spell);

        auto& blind = storage.mBlind;
        if (blind.mSearchCell && curCell && blind.mSearchCell != curCell)
        {
            blind.mHasSearchPos = false;
            blind.mReachedSearchPos = true;
            actorStats.mBrutalHasLastKnownPlayerPos = false;
        }
        if (!blind.mActive)
        {
            blind.mActive = true;
            blind.mSearchTimer = 0.f;
            blind.mFlurryTimer = 0.f;
            blind.mSweepPhase = 0.f;
            blind.mSwingCooldown = 0.25f;
            blind.mBumpCooldown = 0.f;
            blind.mReachedSearchPos = false;
            blind.mSearchCell = curCell;
            if (actorStats.mBrutalHasLastKnownPlayerPos)
            {
                blind.mSearchPos = actorStats.mBrutalLastKnownPlayerPos;
                blind.mHasSearchPos = true;
                osg::Vec3f toLast = blind.mSearchPos - actorPos;
                blind.mAimYaw = toLast.length2() > 1e-2f ? getZAngleToDir(toLast) : actor.getRefData().getPosition().rot[2];
                blind.mAimPitch = toLast.length2() > 1e-2f ? getXAngleToDir(toLast) : 0.f;
            }
            else
            {
                const float yaw = actor.getRefData().getPosition().rot[2];
                blind.mAimYaw = yaw;
                blind.mAimPitch = 0.f;
                blind.mHasSearchPos = false;
                blind.mReachedSearchPos = true;
            }
        }
        else
            blind.mSearchCell = curCell;
        actorStats.mBrutalBlindCombatActive = true;

        blind.mUndetectedTimer += duration;
        blind.mSwingCooldown = std::max(0.f, blind.mSwingCooldown - duration);
        blind.mBumpCooldown = std::max(0.f, blind.mBumpCooldown - duration);

        // Cue 1: Actor took a recent non-backstab hit from the hidden player -> turn roughly toward hit and react.
        if (actorStats.mBrutalLastHitFromPlayerAt > blind.mHandledHitFromAt)
        {
            const double age = simNow - actorStats.mBrutalLastHitFromPlayerAt;
            blind.mHandledHitFromAt = actorStats.mBrutalLastHitFromPlayerAt;
            if (age <= 2.5)
            {
                blind.mUndetectedTimer = 0.f;
                osg::Vec3f dir = actorStats.mBrutalLastHitFromPlayerDir;
                if (dir.length2() <= 1e-4f)
                {
                    const float yaw = actor.getRefData().getPosition().rot[2];
                    dir = osg::Vec3f(std::sin(yaw), std::cos(yaw), 0.f);
                }
                const float jitterYaw = (Misc::Rng::rollClosedProbability(prng) * 2.f - 1.f) * 0.30f; // +-17 deg
                const float jitterPitch = (Misc::Rng::rollClosedProbability(prng) * 2.f - 1.f) * 0.06f;
                blind.mAimYaw = getZAngleToDir(dir) + jitterYaw;
                blind.mAimPitch = std::clamp(getXAngleToDir(dir) + jitterPitch, -0.65f, 0.65f);
                if (magicalConcealment)
                {
                    blind.mFlurryTimer = isRanged ? 2.6f : 2.3f;
                    blind.mSwingCooldown = std::min(blind.mSwingCooldown, 0.14f);
                }
                const osg::Vec3f estHoriz(std::sin(blind.mAimYaw), std::cos(blind.mAimYaw), 0.f);
                blind.mSearchPos = actorPos + estHoriz * (isRanged ? 180.f : 110.f);
                blind.mHasSearchPos = true;
                blind.mReachedSearchPos = false;
                blind.mSearchTimer = 0.f;
            }
        }

        // Cue 2: A recent blind swing or shot connected with the player -> keep pressing in that direction!
        if (actorStats.mBrutalLastHitPlayerAt > blind.mHandledLandedAt)
        {
            const double age = simNow - actorStats.mBrutalLastHitPlayerAt;
            blind.mHandledLandedAt = actorStats.mBrutalLastHitPlayerAt;
            if (age <= 2.5)
            {
                blind.mUndetectedTimer = 0.f;
                if (magicalConcealment)
                    blind.mFlurryTimer = std::max(blind.mFlurryTimer, 1.9f);
            }
        }

        // Cue 3: Physical bump against the hidden player -> turn and slash instead of ObstacleCheck::Evade.
        // Require actual body contact (<= 5u between bounding hulls) so approaching at normal
        // backstab range (~56u center-to-center, ~11u hull gap) does not trigger a false bump turn.
        const float gapToPlayer = getDistanceToBounds(actor, target);
        if (blind.mBumpCooldown <= 0.f && gapToPlayer <= 5.f && std::abs(targetPos.z() - actorPos.z()) <= 64.f)
        {
            blind.mBumpCooldown = 0.95f;
            blind.mUndetectedTimer = std::max(0.f, blind.mUndetectedTimer - 3.f);
            osg::Vec3f toBump = targetPos - actorPos;
            if (toBump.length2() > 1e-4f)
            {
                const float jitter = (Misc::Rng::rollClosedProbability(prng) * 2.f - 1.f) * 0.24f; // +-14 deg
                blind.mAimYaw = getZAngleToDir(toBump) + jitter;
                blind.mAimPitch = std::clamp(getXAngleToDir(toBump), -0.5f, 0.5f);
            }
            blind.mFlurryTimer = std::max(blind.mFlurryTimer, 1.7f);
            blind.mSwingCooldown = std::min(blind.mSwingCooldown, 0.12f);
            mObstacleCheck.clear();
        }

        // Prolonged undetection timeout (#11).
        const float timeoutSec = (magicalConcealment || mech->isSneaking(target)) ? 16.0f : 20.0f;
        if (blind.mUndetectedTimer >= timeoutSec)
            return -1;

        const bool physicallyUnreachable = !isRanged
            && ((actor.getClass().isPureWaterCreature(actor) && !world->isWading(target))
                || (actor.getClass().isPureLandCreature(actor) && world->isSwimming(target)));

        // Restore full movement scale when taking over from an external Lua AI (e.g. Mercy: CAO),
        // which may have left mSpeedFactor = 0 on its last frame before pausing.
        actor.getClass().getMovementSettings(actor).mSpeedFactor = 1.f;

        // Advance any active windup first (same order as AiCombat::execute -> attack).
        if (storage.mAttack)
            storage.updateAttack(actor, characterController);

        if (blind.mFlurryTimer > 0.f && !physicallyUnreachable && canAttackAction)
        {
            blind.mFlurryTimer = std::max(0.f, blind.mFlurryTimer - duration);
            blind.mSweepPhase += duration * 3.1f;
            const bool recentLanded = (simNow - actorStats.mBrutalLastHitPlayerAt) <= 2.0;
            const float sweepAmp = isRanged ? 0.14f : (recentLanded ? 0.20f : 0.44f);
            const float desiredYaw = blind.mAimYaw + std::sin(blind.mSweepPhase) * sweepAmp;
            zTurn(actor, desiredYaw);
            if (isRanged)
                smoothTurn(actor, blind.mAimPitch, 0);

            auto& movement = actor.getClass().getMovementSettings(actor);
            movement.mPosition[0] = 0.f;
            movement.mPosition[1] = (!isRanged && gapToPlayer > 26.f) ? 0.35f : 0.f;
            actorStats.setMovementFlag(CreatureStats::Flag_Run, false);

            if (!storage.mAttack && blind.mSwingCooldown <= 0.f && characterController.readyToStartAttack())
            {
                if (!isRanged && !isSpell)
                {
                    const float roll = Misc::Rng::rollClosedProbability(prng);
                    characterController.setAIAttackType(roll < 0.65f ? "slash" : (roll < 0.88f ? "chop" : "thrust"));
                }
                storage.mAttack = true;
                storage.mDmChargedHold = 0.f;
                storage.mStrength = isRanged ? 0.72f : (usesNpcMelee(actor) ? 0.35f : 0.25f);
                actorStats.setAttackingOrSpell(true);
                blind.mSwingCooldown = isRanged ? 0.90f : 0.45f;
            }
            return 1;
        }

        // Not in flurry: move cautiously toward last known position, then scan around.
        if (storage.mAttack)
        {
            storage.stopAttack();
            actorStats.setAttackingOrSpell(false);
        }

        if (blind.mHasSearchPos && !blind.mReachedSearchPos && !physicallyUnreachable)
        {
            blind.mSearchTimer += duration;
            const float distToSearch = (blind.mSearchPos - actorPos).length();
            actorStats.setMovementFlag(CreatureStats::Flag_Run, distToSearch > 240.f);
            const bool reached = pathTo(
                actor, blind.mSearchPos, duration, characterController.getSupportedMovementDirections(), 58.f);
            if (reached || blind.mSearchTimer >= 4.5f)
            {
                blind.mReachedSearchPos = true;
                if (magicalConcealment && canAttackAction && !isRanged && reached)
                    blind.mFlurryTimer = 0.85f; // One quick exploratory slash through last known spot.
            }
        }
        else
        {
            auto& movement = actor.getClass().getMovementSettings(actor);
            movement.mPosition[0] = 0.f;
            movement.mPosition[1] = 0.f;
            actorStats.setMovementFlag(CreatureStats::Flag_Run, false);
            blind.mSweepPhase += duration * 1.15f;
            zTurn(actor, blind.mAimYaw + std::sin(blind.mSweepPhase) * 1.15f);
        }
        return 1;
    }

    void MWMechanics::AiCombat::updateFleeing(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float duration,
        MWWorld::MovementDirectionFlags supportedMovementDirections, AiCombatStorage& storage)
    {
        const float blindRunDuration = 1.0f;

        updateLOS(actor, target, duration, storage);

        AiCombatStorage::FleeState& state = storage.mFleeState;
        switch (state)
        {
            case AiCombatStorage::FleeState_None:
                return;

            case AiCombatStorage::FleeState_Idle:
            {
                float triggerDist = getMaxAttackDistance(target);
                static const float fFleeDistance = MWBase::Environment::get()
                                                       .getESMStore()
                                                       ->get<ESM::GameSetting>()
                                                       .find("fFleeDistance")
                                                       ->mValue.getFloat();
                if (storage.mBrutalFleeing)
                    triggerDist = std::max(triggerDist, fFleeDistance);
                const MWWorld::Cell* cellVariant = actor.isInCell()
                    ? actor.getCell()->getCell() : storage.mCell->getCell();
                if (storage.mLOS && (triggerDist >= 1000 || getDistanceMinusHalfExtents(actor, target) <= triggerDist))
                {
                    const ESM::Pathgrid* pathgrid
                        = MWBase::Environment::get().getESMStore()->get<ESM::Pathgrid>().search(*cellVariant);

                    bool runFallback = true;

                    if (pathgrid != nullptr && !pathgrid->mPoints.empty()
                        && !actor.getClass().isPureWaterCreature(actor))
                    {
                        ESM::Pathgrid::PointList points;
                        const Misc::CoordinateConverter coords = Misc::makeCoordinateConverter(*cellVariant);

                        osg::Vec3f localPos = actor.getRefData().getPosition().asVec3();
                        coords.toLocal(localPos);

                        const std::size_t closestPointIndex = Misc::getClosestPoint(*pathgrid, localPos);
                        for (std::size_t i = 0; i < pathgrid->mPoints.size(); i++)
                        {
                            if (i != closestPointIndex
                                && getPathGridGraph(pathgrid).isPointConnected(closestPointIndex, i))
                            {
                                points.push_back(pathgrid->mPoints[i]);
                            }
                        }

                        // Dark Messiah's flight (FindFleeFromEnemy) runs away from the enemy:
                        // keep the points farther from it, on the far side of the actor.
                        if (storage.mBrutalFleeing)
                        {
                            const osg::Vec3f actorPos = actor.getRefData().getPosition().asVec3();
                            const osg::Vec3f enemyPos = target.getRefData().getPosition().asVec3();
                            const osg::Vec3f away = actorPos - enemyPos;
                            ESM::Pathgrid::PointList awayPoints;
                            for (ESM::Pathgrid::Point point : points)
                            {
                                coords.toWorld(point);
                                const osg::Vec3f position(point.mX, point.mY, point.mZ);
                                if ((position - enemyPos).length() > away.length() + 200.f
                                    && (position - actorPos) * away > 0.f)
                                    awayPoints.push_back(point);
                            }
                            if (!awayPoints.empty())
                            {
                                for (ESM::Pathgrid::Point& point : awayPoints)
                                    coords.toLocal(point); // The common path below converts to world.
                                points = std::move(awayPoints);
                            }
                        }

                        if (storage.mFleeHasFailedDest && points.size() > 1)
                        {
                            ESM::Pathgrid::PointList filtered;
                            for (const ESM::Pathgrid::Point& point : points)
                            {
                                ESM::Pathgrid::Point worldPt = point;
                                coords.toWorld(worldPt);
                                if (worldPt.mX != storage.mFleeFailedDest.mX
                                    || worldPt.mY != storage.mFleeFailedDest.mY
                                    || worldPt.mZ != storage.mFleeFailedDest.mZ)
                                    filtered.push_back(point);
                            }
                            if (!filtered.empty())
                                points = std::move(filtered);
                        }

                        if (!points.empty())
                        {
                            auto& prng = MWBase::Environment::get().getWorld()->getPrng();
                            ESM::Pathgrid::Point dest = points[Misc::Rng::rollDice(points.size(), prng)];
                            coords.toWorld(dest);

                            state = AiCombatStorage::FleeState_RunToDestination;
                            storage.mFleeDest = ESM::Pathgrid::Point(dest.mX, dest.mY, dest.mZ);
                            storage.mFleeDestTimer = 0.0f;
                            storage.mFleeStuckTimer = 0.0f;
                            storage.mFleeLastPos = actor.getRefData().getPosition().asVec3();
                            storage.mFleeHasLastPos = true;
                            mPathFinder.clearPath();
                            mObstacleCheck.clear();

                            runFallback = false;
                        }
                    }

                    if (runFallback)
                    {
                        state = AiCombatStorage::FleeState_RunBlindly;
                        storage.mFleeBlindRunTimer = 0.0f;
                    }
                }
            }
            break;

            case AiCombatStorage::FleeState_RunBlindly:
            {
                // timer to prevent twitchy movement that can be observed in vanilla MW
                if (storage.mFleeBlindRunTimer < blindRunDuration)
                {
                    storage.mFleeBlindRunTimer += duration;

                    storage.mMovement.mRotation[0] = -actor.getRefData().getPosition().rot[0];
                    storage.mMovement.mRotation[2] = osg::PIf
                        + getZAngleToDir(
                            target.getRefData().getPosition().asVec3() - actor.getRefData().getPosition().asVec3());
                    storage.mMovement.mPosition[0] = 0;
                    storage.mMovement.mPosition[1] = 1;
                    updateActorsMovement(actor, duration, storage);
                }
                else
                    state = AiCombatStorage::FleeState_Idle;
            }
            break;

            case AiCombatStorage::FleeState_RunToDestination:
            {
                static const float fFleeDistance = MWBase::Environment::get()
                                                       .getESMStore()
                                                       ->get<ESM::GameSetting>()
                                                       .find("fFleeDistance")
                                                       ->mValue.getFloat();

                const osg::Vec3f actorPos = actor.getRefData().getPosition().asVec3();
                const float dist = (actorPos - target.getRefData().getPosition().asVec3()).length();
                if ((dist > fFleeDistance && !storage.mLOS)
                    || pathTo(
                        actor, Misc::Convert::makeOsgVec3f(storage.mFleeDest), duration, supportedMovementDirections))
                {
                    state = AiCombatStorage::FleeState_Idle;
                    storage.mFleeDestTimer = 0.0f;
                    storage.mFleeStuckTimer = 0.0f;
                    storage.mFleeHasLastPos = false;
                    storage.mFleeHasFailedDest = false;
                }
                else
                {
                    storage.mFleeDestTimer += duration;
                    if (!storage.mFleeHasLastPos)
                    {
                        storage.mFleeLastPos = actorPos;
                        storage.mFleeHasLastPos = true;
                        storage.mFleeStuckTimer = 0.0f;
                    }
                    else
                    {
                        const osg::Vec2f delta(actorPos.x() - storage.mFleeLastPos.x(),
                            actorPos.y() - storage.mFleeLastPos.y());
                        if (delta.length2() >= 24.f * 24.f)
                        {
                            storage.mFleeLastPos = actorPos;
                            storage.mFleeStuckTimer = 0.0f;
                        }
                        else
                            storage.mFleeStuckTimer += duration;
                    }
                    const bool unreachable
                        = mPathFinder.getPath().empty() && storage.mFleeDestTimer >= AI_REACTION_TIME + 0.05f;
                    if (unreachable || storage.mFleeStuckTimer >= 1.25f)
                    {
                        storage.mFleeHasFailedDest = true;
                        storage.mFleeFailedDest = storage.mFleeDest;
                        storage.mFleeDestTimer = 0.0f;
                        storage.mFleeStuckTimer = 0.0f;
                        storage.mFleeHasLastPos = false;
                        mPathFinder.clearPath();
                        mObstacleCheck.clear();
                        state = AiCombatStorage::FleeState_RunBlindly;
                        storage.mFleeBlindRunTimer = 0.0f;
                    }
                }
            }
            break;
        };
    }

    void AiCombat::updateActorsMovement(const MWWorld::Ptr& actor, float duration, AiCombatStorage& storage)
    {
        // apply combat movement
        float deltaAngle = storage.mMovement.mRotation[2] - actor.getRefData().getPosition().rot[2];
        osg::Vec2f movement = Misc::rotateVec2f(
            osg::Vec2f(storage.mMovement.mPosition[0], storage.mMovement.mPosition[1]), -deltaAngle);

        MWMechanics::Movement& actorMovementSettings = actor.getClass().getMovementSettings(actor);
        actorMovementSettings.mPosition[0] = movement.x();
        actorMovementSettings.mPosition[1] = movement.y();
        actorMovementSettings.mPosition[2] = storage.mMovement.mPosition[2];

        rotateActorOnAxis(actor, 2, actorMovementSettings, storage);
        rotateActorOnAxis(actor, 0, actorMovementSettings, storage);
    }

    void AiCombat::rotateActorOnAxis(
        const MWWorld::Ptr& actor, int axis, MWMechanics::Movement& actorMovementSettings, AiCombatStorage& storage)
    {
        actorMovementSettings.mRotation[axis] = 0;
        bool isRangedCombat = false;
        if (storage.mCurrentAction)
            storage.mCurrentAction->getCombatRange(isRangedCombat);
        float eps = isRangedCombat ? osg::DegreesToRadians(0.5f) : osg::DegreesToRadians(3.f);
        // Half a degree spans an entire body at the edge of bow range.
        if (isRangedCombat && storage.mArcher.mLastAim >= 0.)
            eps = osg::DegreesToRadians(.08f);
        float targetAngleRadians = storage.mMovement.mRotation[axis];
        storage.mRotateMove = !smoothTurn(actor, targetAngleRadians, axis, eps);
    }

    void AiCombat::writeState(ESM::AiSequence::AiSequence& sequence) const
    {
        auto combat = std::make_unique<ESM::AiSequence::AiCombat>();
        combat->mTargetActor = mTargetActor;

        ESM::AiSequence::AiPackageContainer package;
        package.mType = ESM::AiSequence::Ai_Combat;
        package.mPackage = std::move(combat);
        sequence.mPackages.push_back(std::move(package));
    }

    AiCombatStorage::AiCombatStorage()
        : mAttackCooldown(0.0f)
        , mReaction(MWBase::Environment::get().getWorld()->getPrng())
        , mTimerCombatMove(0.0f)
        , mReadyToAttack(false)
        , mAttack(false)
        , mAttackRange(0.0f)
        , mCombatMove(false)
        , mRotateMove(false)
        , mLastTargetPos(0, 0, 0)
        , mCell(nullptr)
        , mCurrentAction()
        , mActionCooldown(0.0f)
        , mStrength()
        , mForceNoShortcut(false)
        , mShortcutFailPos()
        , mMovement()
        , mFleeState(FleeState_None)
        , mLOS(false)
        , mUpdateLOSTimer(0.0f)
        , mFleeBlindRunTimer(0.0f)
        , mUseCustomDestination(false)
        , mCustomDestination()
    {
    }

    void AiCombatStorage::startCombatMove(bool isDistantCombat, float distToTarget, float rangeAttack,
        const MWWorld::Ptr& actor, const MWWorld::Ptr& target, const CharacterController& characterController)
    {
        auto& prng = MWBase::Environment::get().getWorld()->getPrng();

        // get the range of the target's weapon
        MWWorld::Ptr targetWeapon = MWWorld::Ptr();
        const MWWorld::Class& targetClass = target.getClass();

        if (targetClass.hasInventoryStore(target))
        {
            ESM::RefId weapType;
            MWWorld::ContainerStoreIterator weaponSlot = MWMechanics::getActiveWeapon(target, &weapType);
            if (MWMechanics::isWeaponType(weapType))
                targetWeapon = *weaponSlot;
        }

        bool targetUsesRanged = false;
        float rangeAttackOfTarget = ActionWeapon(targetWeapon).getCombatRange(targetUsesRanged);

        if (darkMessiahMelee(actor, isDistantCombat)
            && isMeleeWeaponAction(mCurrentAction.get(), isDistantCombat))
        {
            const bool unarmed = isUnarmedMeleeAction(mCurrentAction.get(), isDistantCombat);
            if (mDmCounter.active())
                return; // Keep pursuit/attack in charge instead of starting a dodge/backstep.
            if (actor.getClass().getCreatureStats(actor).mBrutalNpcGuardRequested)
            {
                mMovement.mPosition[0] = mMovement.mPosition[1] = 0.f;
                return;
            }
            // Dark Messiah's guards hold their ground and face the target. They do not chain
            // 0.1-0.2 s side steps: a dodge is a deliberate step, at most once per DodgeDelay,
            // against an incoming attack (base_dodge_chance) or preventively.
            if (mCombatMove)
                return;
            mMovement.mPosition[0] = mMovement.mPosition[1] = 0;
            const bool targetAttacks = targetClass.isActor() && targetAttackActive(target);
            const bool hasRealDodge = characterController.hasBrutalNpcAction(BrutalNpcAction::DodgeLeft)
                || characterController.hasBrutalNpcAction(BrutalNpcAction::DodgeRight);
            float chance = 0.f;
            if (!hasRealDodge && mDmDodgeCooldown <= 0.f && distToTarget <= rangeAttackOfTarget)
            {
                if (targetAttacks)
                    chance = DmDodgeChance;
                else if (mDmPreventiveTimer <= 0.f)
                {
                    chance = DmPreventiveDodgeChance;
                    mDmPreventiveTimer = DmDodgeDelay;
                }
            }
            const auto world = MWBase::Environment::get().getWorld();
            const float hulls = world->getHalfExtents(actor).y() + world->getHalfExtents(target).y();
            // DmRedZone (40 in ≈ 73.7u) is center-to-center in Dark Messiah; convert to bounds-to-bounds
            // and cap against the attacker's own weapon reach so a short weapon never backsteps out of range.
            const float redZoneGap = std::min(std::max(0.f, DmRedZone - hulls), rangeAttack * 0.55f);
            const float targetBackGap = std::min(redZoneGap + 28.f, rangeAttack * 0.80f);
            if (chance > 0.f && Misc::Rng::rollClosedProbability(prng) < chance)
            {
                mMovement.mPosition[0] = Misc::Rng::rollProbability(prng) < 0.5 ? 1.0f : -1.0f;
                mTimerCombatMove = DmDodgeDuration;
                mCombatMove = true;
                mDmDodgeCooldown = DmDodgeDelay;
            }
            else if (!unarmed && distToTarget < redZoneGap && targetBackGap - distToTarget >= 10.f
                && !mDmTargetWithdrawing && !mDmClosingForGuardBreak
                && mDmBackstepCooldown <= 0.f && mAttackCooldown > 0.35f
                && (!mDmBerserk || distToTarget < redZoneGap * 0.72f))
            {
                // Inside the red zone: step back to the ideal distance if there is floor behind.
                const int mask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP
                    | MWPhysics::Layers::DOOR;
                const osg::Vec3f half = world->getHalfExtents(actor);
                const osg::Vec3f pos = actor.getRefData().getPosition().asVec3();
                const auto* baseNode = actor.getRefData().getBaseNode();
                const float yaw = actor.getRefData().getPosition().rot[2];
                const osg::Vec3f back = baseNode
                    ? baseNode->getAttitude() * osg::Vec3f(0, -1, 0)
                    : osg::Vec3f(-std::sin(yaw), -std::cos(yaw), 0.f);
                const osg::Vec3f source = pos + osg::Vec3f(0, 0, 0.75f * half.z());
                const auto* rays = world->getRayCasting();
                const osg::Vec3f behind = source + back * (half.y() + 64);
                if (!rays->castRay(source, behind, mask).mHit
                    && rays->castRay(behind, behind - osg::Vec3f(0, 0, 0.75f * half.z() + 96), mask).mHit)
                {
                    const float walkSpeed = std::max(60.f, actor.getClass().getWalkSpeed(actor));
                    mMovement.mPosition[1] = -1;
                    mTimerCombatMove = std::clamp((targetBackGap - distToTarget) / walkSpeed, 0.16f, 0.4f);
                    mCombatMove = true;
                    mDmBackstep = true;
                    mDmBackstepCooldown = 2.2f;
                }
            }
            return;
        }

        if (mDmBackstep)
            stopCombatMove();
        if (mMovement.mPosition[0])
        {
            mTimerCombatMove = 0.1f + 0.1f * Misc::Rng::rollClosedProbability(prng);
            mCombatMove = true;
        }
        // dodge movements (for NPCs and bipedal creatures)
        // Note: do not use for ranged combat yet since in couple with back up behaviour can move actor out of cliff
        else if (actor.getClass().isBipedal(actor) && !isDistantCombat)
        {
            float moveDuration = 0;
            double angleToTarget
                = Misc::normalizeAngle(mMovement.mRotation[2] - actor.getRefData().getPosition().rot[2]);
            // Apply a big side step if enemy tries to get around and come from behind.
            // Otherwise apply a random side step (kind of dodging) with some probability
            // if actor is within range of target's weapon.
            if (std::abs(angleToTarget) > osg::PI / 4)
                moveDuration = 0.2f;
            else if (distToTarget <= rangeAttackOfTarget && Misc::Rng::rollClosedProbability(prng) < 0.25)
                moveDuration = 0.1f + 0.1f * Misc::Rng::rollClosedProbability(prng);
            if (moveDuration > 0)
            {
                mMovement.mPosition[0] = Misc::Rng::rollProbability(prng) < 0.5 ? 1.0f : -1.0f; // to the left/right
                mTimerCombatMove = moveDuration;
                mCombatMove = true;
            }
        }

        mMovement.mPosition[1] = 0;
        if (isDistantCombat)
        {
            // Backing up behaviour
            // Actor backs up slightly further away than opponent's weapon range
            // (in vanilla - only as far as opponent's weapon range),
            // or not at all if opponent is using a ranged weapon

            if (targetUsesRanged
                || distToTarget > rangeAttackOfTarget * 1.5) // Don't back up if the target is wielding ranged weapon
                return;

            // actor should not back up into water
            if (MWBase::Environment::get().getWorld()->isUnderwater(MWWorld::ConstPtr(actor), 0.5f))
                return;

            int mask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;

            // Actor can not back up if there is no free space behind
            // Currently we take the 35% of actor's height from the ground as vector height.
            // This approach allows us to detect small obstacles (e.g. crates) and curved walls.
            osg::Vec3f halfExtents = MWBase::Environment::get().getWorld()->getHalfExtents(actor);
            osg::Vec3f pos = actor.getRefData().getPosition().asVec3();
            osg::Vec3f source = pos + osg::Vec3f(0, 0, 0.75f * halfExtents.z());
            const auto* baseNode = actor.getRefData().getBaseNode();
            const float yaw = actor.getRefData().getPosition().rot[2];
            osg::Vec3f fallbackDirection = baseNode
                ? baseNode->getAttitude() * osg::Vec3f(0, -1, 0)
                : osg::Vec3f(-std::sin(yaw), -std::cos(yaw), 0.f);
            osg::Vec3f destination = source + fallbackDirection * (halfExtents.y() + 16);

            const auto* rayCasting = MWBase::Environment::get().getWorld()->getRayCasting();
            bool isObstacleDetected = rayCasting->castRay(source, destination, mask).mHit;
            if (isObstacleDetected)
                return;

            // Check if there is nothing behind - probably actor is near cliff.
            // A current approach: cast ray 1.5-yard ray down in 1.5 yard behind actor from 35% of actor's height.
            // If we did not hit anything, there is a cliff behind actor.
            source = pos + osg::Vec3f(0, 0, 0.75f * halfExtents.z()) + fallbackDirection * (halfExtents.y() + 96);
            destination = source - osg::Vec3f(0, 0, 0.75f * halfExtents.z() + 96);
            bool isCliffDetected = !rayCasting->castRay(source, destination, mask).mHit;
            if (isCliffDetected)
                return;

            mMovement.mPosition[1] = -1;
        }
    }

    void AiCombatStorage::publishCounterState(const MWWorld::Ptr& actor) const
    {
        auto& stats = actor.getClass().getCreatureStats(actor);
        stats.mBrutalCounterPhase = static_cast<int>(mDmCounter.mPhase);
        stats.mBrutalCounterRequests = mDmCounter.mRequests;
        stats.mBrutalCounterStarts = mDmCounter.mStarts;
        stats.mBrutalCounterCancellations = mDmCounter.mCancellations;
        stats.mBrutalTargetPassive = mDmTargetPassive;
        stats.mBrutalMissileAimed = mDmMissileAimed;
        stats.mBrutalMissileGuard = mDmMissileGuard;
        stats.mBrutalMissileReadyAt = mDmMissile.mReadyAt;
    }

    void AiCombatStorage::updateDarkMessiah(float duration, const MWWorld::Ptr& actor,
        const MWWorld::Ptr& target, CharacterController& characterController, bool externalMelee)
    {
        auto& stats = actor.getClass().getCreatureStats(actor);
        bool ranged = false;
        if (!externalMelee && mCurrentAction)
            mCurrentAction->getCombatRange(ranged);
        const auto& targetStats = target.getClass().getCreatureStats(target);
        const float reactivityScale = target == getPlayer() ? BrutalDifficulty::aiReactivityScale() : 1.f;
        const float guardCooldownScale = target == getPlayer() ? BrutalDifficulty::aiGuardCooldownScale() : 1.f;
        const float attackCadenceScale = target == getPlayer() ? BrutalDifficulty::aiAttackCadenceScale() : 1.f;
        const float chargeThresholdScale = target == getPlayer() ? BrutalDifficulty::aiChargeThresholdScale() : 1.f;
        const bool hasMeleeAction = externalMelee
            || isMeleeWeaponAction(mCurrentAction.get(), ranged);
        const bool unarmed = externalMelee
            ? isUnarmedDrawn(actor)
            : isUnarmedMeleeAction(mCurrentAction.get(), ranged);
        const float dodgeCdScale = unarmed ? 0.65f : 1.f;
        if (mDmBackstep
            && (!hasMeleeAction || !darkMessiahMelee(actor, ranged) || stats.getDrawState() != DrawState::Weapon
                || (!externalMelee && isFleeing())))
            stopCombatMove();
        const bool fullMelee = darkMessiahMelee(actor, ranged) && hasMeleeAction && (externalMelee || !isFleeing());
        const bool specials = characterController.usesCreatureSpecials() && hasMeleeAction && !isFleeing();
        if (!fullMelee)
        {
            if (!specials)
            {
                stats.mBrutalNpcGuardRequested = false;
                mDmTargetGuardTime = 0.f;
                mDmChargeGuard = false;
            }
            stats.mBrutalGuardBreakingAttack = false;
            mDmCounter = {};
            mDmCounterTarget = {};
            mDmMissile = {};
            mDmMissileGuard = mDmMissileAimed = false;
            mDmKickGuard = false;
            mDmImmediateAttack = false;
            publishCounterState(actor);
            if (!specials)
                return;
        }
        const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
        const bool exhausted = Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat
            && stats.getFatigue().getCurrent() <= 0.f;
        const bool mobile = !stats.isDead() && !stats.isParalyzed() && !stats.getKnockedDown()
            && !stats.inPairedAnimation() && now >= stats.mBrutalGuardBrokenUntil && mLOS;
        const bool able = mobile && !exhausted;
        if (fullMelee && mDmCounterTarget.ptrOrEmpty() != target)
        {
            mDmCounter = {};
            mDmCounterTarget = MWWorld::SafePtr(target);
            mDmMissile = {};
            clearGuardKindFlags(*this);
            mDmChargeReactThreshold = 0.f;
            mDmTargetAttackHoldTime = mDmTargetGuardTime = 0.f;
            mDmSawTargetAttack = mDmSawTargetKick = mDmSawTargetCharge = mDmSawEarlyCharge = false;
            mDmWatchingFlank = false;
            mDmHaveTargetPosition = false;
            mDmBackstepCooldown = 0.f;
        }
        if (fullMelee && mDmPressureTarget.ptrOrEmpty() != target)
        {
            if (mDmPressureTarget.id().isSet() || !target.getCellRef().getRefNum().isSet())
            {
                stats.mBrutalNpcCombat = {};
                stats.mBrutalBlockedByTarget = 0;
            }
            mDmPressureTarget = MWWorld::SafePtr(target);
            mDmRecoveryAttack = false;
        }
        const float distToBounds = getDistanceToBounds(actor, target);
        // Count only a continuous guard the NPC can see at close range. A
        // newly raised guard starts over even if the lowered frame fell between updates.
        const bool observingGuard = able && distToBounds <= mAttackRange + 32.f
            && (target == getPlayer() ? targetStats.mBrutalBlockRequested : targetStats.mBrutalNpcGuardRequested)
            && targetStats.mBrutalBlockRaised;
        mDmTargetGuardTime = observingGuard
            ? std::min(mDmTargetGuardTime + duration, static_cast<float>(now - targetStats.mBrutalBlockRaisedAt))
            : 0.f;
        mDmGuardBreakerCooldown = std::max(0.f, mDmGuardBreakerCooldown - duration);
        mDmMeleeKickCooldown = std::max(0.f, mDmMeleeKickCooldown - duration);
        // A custom rig shares guard observation for kicks, weapon-parry defense
        // against light-attack spam / charged blows, and boss combat pacing
        // (calm/berserk rhythm and cooldown ticking), while retaining its native attacks.
        if (!fullMelee)
        {
            auto& prng = MWBase::Environment::get().getWorld()->getPrng();
            const bool combatStamina = Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat;
            const float maximumFatigue = std::max(1.f, stats.getFatigue().getBase());
            const bool meleeAttack = hasMeleeDrawn(target) && targetAttackActive(target);
            const bool holdingMelee = meleeAttack && targetStats.getAttackingOrSpell()
                && (target == getPlayer() || targetStats.mBrutalGuardBreakingAttack);
            mDmTargetAttackHoldTime = holdingMelee ? (mDmTargetAttackHoldTime + duration) : 0.f;
            if (!holdingMelee)
                mDmSawTargetCharge = false;

            const bool targetExhausted = isBrutalMeleeExhausted(target);
            if (stats.mBrutalNpcGuardRequested)
            {
                const int totalAbsorbed = std::max(0, stats.mBrutalGuardBlocks - mDmGuardBlocksAtStart);
                const bool absorbedEnough = stats.mBrutalBlockRaised && totalAbsorbed >= std::max(1, mDmGuardCounterBlocks)
                    && now - stats.mBrutalNpcCombat.mLastGuardContact >= BrutalNpcCombat::GuardImpactPeak;
                if (!able || now >= stats.mBrutalGuardUntil || distToBounds > mAttackRange + 96.f || absorbedEnough)
                {
                    stats.mBrutalNpcGuardRequested = false;
                    stats.mBrutalGuardUntil = 0.;
                    clearGuardKindFlags(*this);
                    if (absorbedEnough && able)
                    {
                        if (mDmGuardBreakerCooldown <= 0.f && mDmMeleeKickCooldown <= 0.f
                            && !anotherNpcKicking(target, now) && distToBounds <= 86.f
                            && characterController.hasBrutalNpcAction(BrutalNpcAction::MeleeKick)
                            && Misc::Rng::rollClosedProbability(prng) < 0.45f
                            && characterController.startBrutalNpcAction(
                                BrutalNpcAction::MeleeKick, target, BrutalNpcCombat::Intent::Counter))
                        {
                            const float cadenceScale
                                = (target == getPlayer()) ? BrutalDifficulty::aiAttackCadenceScale() : 1.f;
                            mDmGuardBreakerCooldown = BrutalNpcCombat::CounterDelay * cadenceScale;
                            mDmMeleeKickCooldown = 3.2f * cadenceScale;
                            mAttackCooldown = 0.35f * cadenceScale;
                            stopAttack();
                            stopCombatMove();
                        }
                        else
                        {
                            mAttackCooldown = 0.f;
                            mDmImmediateAttack = true;
                        }
                    }
                }
                else
                {
                    mMovement.mPosition[0] = mMovement.mPosition[1] = 0.f;
                    stopCombatMove();
                }
            }
            else if (able && now >= stats.mBrutalGuardCooldownUntil
                && (!combatStamina || stats.getFatigue().getCurrent() >= maximumFatigue * BrutalNpcCombat::GuardReserve)
                && characterController.readyToStartBrutalGuard())
            {
                const bool lightSpam = !targetExhausted && hasMeleeDrawn(target)
                    && stats.mBrutalFastPressure >= 2 && now - stats.mBrutalLastFastPressureAt <= 1.8
                    && now >= stats.mBrutalGuardReactAt;
                bool chargeParry = false;
                if (!lightSpam && holdingMelee && mDmTargetAttackHoldTime >= 0.22f && !mDmSawTargetCharge
                    && distToBounds <= mAttackRange + 64.f && aimsMeleeAt(target, actor))
                {
                    mDmSawTargetCharge = true;
                    chargeParry = Misc::Rng::rollClosedProbability(prng) < 0.65f;
                }
                if (lightSpam || chargeParry)
                {
                    stats.mBrutalNpcGuardRequested = true;
                    mDmMissileGuard = false;
                    mDmChargeGuard = chargeParry;
                    mDmKickGuard = false;
                    mDmGuardBlocksAtStart = stats.mBrutalGuardBlocks;
                    mDmGuardBlocksChecked = stats.mBrutalGuardBlocks;
                    mDmGuardCounterBlocks = 1 + (Misc::Rng::rollClosedProbability(prng) < 0.5f ? 1 : 0);
                    stats.mBrutalGuardUntil = now + (chargeParry ? 1.25 : 2.1);
                    stats.mBrutalFastPressure = 0;
                    mAttack = false;
                    stats.setAttackingOrSpell(false);
                    mMovement.mPosition[0] = mMovement.mPosition[1] = 0.f;
                    stopCombatMove();
                }
            }

            if (!mAttack && !characterController.isBrutalNpcActionActive())
            {
                const float cooldownRate
                    = (!stats.mBrutalNpcGuardRequested && characterController.readyToStartAttack()) ? 1.f : .5f;
                mAttackCooldown = std::max(0.f, mAttackCooldown - duration * cooldownRate);
            }
            if (mDmRhythmTimer > 0.f)
            {
                mDmRhythmTimer -= duration;
                if (mDmRhythmTimer <= 0.f)
                {
                    mDmBerserk = !mDmBerserk;
                    if (!mDmBerserk)
                        mDmTargetPassive = 0.f;
                }
            }
            if (mDmRhythmTimer <= 0.f)
                mDmRhythmTimer = 8.f + 5.f * Misc::Rng::rollClosedProbability(prng);
            if (target.getClass().isActor() && (targetAttackActive(target) || isTargetKicking(target)))
                mDmTargetPassive = 0.f;
            else
            {
                mDmTargetPassive += duration;
                if (!mDmBerserk && mDmTargetPassive >= 2.f)
                {
                    mDmBerserk = true;
                    mDmRhythmTimer = 8.f + 5.f * Misc::Rng::rollClosedProbability(prng);
                }
            }
            return;
        }
        // Once inside our stopping gap, engage the archer instead of waiting indefinitely for a shot.
        const bool missileEligible = able && MWMechanics::physicalProjectiles()
            && carriesShield(actor) && !holdsTwoHanded(actor) && hasMissileDrawn(target)
            && distToBounds > std::max(0.f, mAttackRange - DmPursuitInset);
        mDmMissileAimed = missileEligible
            && MWBase::Environment::get().getMechanicsManager()->isMissileAttackActive(target)
            && aimsMissileAt(target, actor);
        double reaction = BrutalMissileGuard::ReactionMin;
        if (mDmMissileAimed && mDmMissile.mAimedSince < 0.)
            reaction += (BrutalMissileGuard::ReactionMax - BrutalMissileGuard::ReactionMin)
                * Misc::Rng::rollClosedProbability(MWBase::Environment::get().getWorld()->getPrng());
        // The paired-dagger throw uses a melee inventory slot. Keep an
        // accepted shield counter raised while that projectile is in flight.
        const bool incomingDagger = able && stats.mBrutalNpcGuardRequested && !stats.mBrutalAdrenalineFinisherVictim
            && targetStats.mBrutalAdrenalineFinisherKind && targetStats.mBrutalAdrenalineFinisherTarget.ptrOrEmpty() == actor
            && carriesShield(actor) && !holdsTwoHanded(actor);
        const bool missileThreat = mDmMissile.update(missileEligible, mDmMissileAimed, now, reaction) || incomingDagger;
        float targetMeleeRange = mAttackRange;
        if (target.getClass().hasInventoryStore(target))
        {
            ESM::RefId targetWeapType;
            MWWorld::ContainerStoreIterator targetSlot = MWMechanics::getActiveWeapon(target, &targetWeapType);
            MWWorld::Ptr targetWeapon = (MWMechanics::isWeaponType(targetWeapType)) ? *targetSlot : MWWorld::Ptr();
            bool targetRanged = false;
            targetMeleeRange = ActionWeapon(targetWeapon).getCombatRange(targetRanged);
        }
        const bool available = (able && distToBounds <= mAttackRange + 48.f) || missileThreat;
        const bool meleeThreatRange = able && distToBounds <= targetMeleeRange + 64.f;
        const bool guardAvailable = meleeThreatRange || missileThreat;
        // Sheathing only removes the current opportunity. It does not end the
        // fatigue episode or grant another priority counter after redrawing.
        const bool targetExhausted = isBrutalMeleeExhausted(target);
        const bool counterAble = able && hasMeleeDrawn(target) && !stats.getHitRecovery() && !stats.mBrutalBackstabVictim
            && !stats.mBrutalGroundFinisherVictim && !stats.mBrutalAdrenalineFinisherVictim;
        const bool hasReserve
            = BrutalCounter::hasReserve(stats.getFatigue().getCurrent(), stats.getFatigue().getBase());
        const bool actualAttack = characterController.isBrutalMeleeAttackActive();
        if (mDmCounter.ready() && actualAttack)
        {
            mDmCounter.commit();
            stats.mBrutalFastPressure = 0;
        }
        const bool wasCountering = mDmCounter.active();
        mDmCounter.update(now, targetExhausted, counterAble, hasReserve, available,
            actualAttack);
        if (!wasCountering && mDmCounter.active())
            stopCombatMove();
        if (mDmCounter.ready() && !stats.mBrutalAdrenalineClashGuard)
        {
            stats.mBrutalNpcGuardRequested = false;
            stats.mBrutalGuardUntil = 0.;
            if (!mAttack)
                mDmImmediateAttack = true;
        }
        auto& prng = MWBase::Environment::get().getWorld()->getPrng();
        mDmDodgeCooldown = std::max(0.f, mDmDodgeCooldown - duration);
        mDmPreventiveTimer = std::max(0.f, mDmPreventiveTimer - duration);
        mDmBlockAttackCooldown = std::max(0.f, mDmBlockAttackCooldown - duration);
        mDmKickDodgeCooldown = std::max(0.f, mDmKickDodgeCooldown - duration);
        mDmChargeInterruptCooldown = std::max(0.f, mDmChargeInterruptCooldown - duration);
        mDmBackstepCooldown = std::max(0.f, mDmBackstepCooldown - duration);
        // Filter before rolling, so a nearby kick leaves every other legal
        // counter, bash or swing available without spending a cooldown.
        const bool kickReady = mDmMeleeKickCooldown <= 0.f && !anotherNpcKicking(target, now);
        auto& policy = stats.mBrutalNpcCombat;
        const bool combatStamina = Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat;
        const float maximumFatigue = std::max(1.f, stats.getFatigue().getBase());
        const float fatigueFraction = stats.getFatigue().getCurrent() / maximumFatigue;
        const bool defensiveReserve = !combatStamina || policy.counterReserve(fatigueFraction);
        policy.updateRecovery(now, fatigueFraction,
            stats.mBrutalHeavyPressure >= 2 && now - stats.mBrutalLastHeavyPressureAt <= 4.5,
            combatStamina && !mDmCounter.active());
        const bool resourceCounter = !policy.mRecovering || !combatStamina
            || fatigueFraction >= BrutalNpcCombat::RecoveryCounterReserve;
        const bool wounded = isBrutalWoundedNpc(actor);
        const bool emergency = !wounded || (!policy.mWoundedEscapeUsed && policy.pressured(now));
        if (available && !stats.mBrutalNpcGuardRequested && characterController.readyToStartAttack())
            policy.mFreeIdle += duration;
        else
            policy.mFreeIdle = 0.f;
        mDmRecoveryAttack = false;
        if (policy.mRecovering && policy.mFreeIdle >= 0.9f && !mDmCounter.active())
        {
            if (!policy.mRecoveryDodgeUsed && mDmDodgeCooldown <= 0.f
                && (!combatStamina || fatigueFraction >= .12f)
                && tryStartBrutalNpcDodge(actor, target, characterController, false, false, true,
                    BrutalNpcCombat::Intent::Recovery))
            {
                policy.mRecoveryDodgeUsed = true;
                mDmDodgeCooldown = DmDodgeDelay * .5f * guardCooldownScale;
                stopAttack();
                stopCombatMove();
            }
            else if (!externalMelee)
            {
                mDmRecoveryAttack = true;
                mAttackCooldown = 0.f;
                mDmImmediateAttack = true;
            }
        }
        if (policy.pressured(now))
            mAttackCooldown = std::min(mAttackCooldown, .35f);

        const auto counterBlocks = [&] {
            return (policy.urgent(now, stats.getHealth().getModified()) ? 1 : 2)
                + (Misc::Rng::rollClosedProbability(prng) < .5f ? 1 : 0);
        };

        if (!stats.mBrutalNpcGuardRequested)
            clearGuardKindFlags(*this);
        if (stats.mBrutalNpcGuardRequested)
        {
            // A visible windup/release is still pressure even after the player
            // has released the input. Keep the braced defence through that
            // attack, while the absolute cap still forces a counterattack gap.
            const bool incomingAttack
                = MWBase::Environment::get().getMechanicsManager()->isAttackingOrSpell(target);
            const bool targetStillHolding = hasMeleeDrawn(target) && targetAttackActive(target)
                && targetStats.getAttackingOrSpell()
                && (target == getPlayer() || targetStats.mBrutalGuardBreakingAttack)
                && aimsMeleeAt(target, actor);
            // Let the arm absorb the contact before a bash, kick or riposte
            // replaces the guard. Guard breaks and forced exits still win.
            const bool canGuardCounter = !stats.mBrutalAdrenalineClashGuard && !mDmMissileGuard && guardAvailable
                && now - policy.mLastGuardContact >= BrutalNpcCombat::GuardImpactPeak
                && stats.mBrutalBlockRaised && emergency;
            bool startedGuardCounter = false;
            if (canGuardCounter)
            {
                const int totalAbsorbed = std::max(0, stats.mBrutalGuardBlocks - mDmGuardBlocksAtStart);
                const bool freshBlock = stats.mBrutalGuardBlocks > mDmGuardBlocksChecked;
                const bool absorbedHeavy = now - stats.mBrutalLastHeavyGuardHitAt <= 0.25;
                const double guardAge = now - stats.mBrutalBlockRaisedAt;
                // A weapon guard may miss the actual body contact. Do not wait for shield-block
                // receipts while the visible guard is losing health under repeated light blows.
                const double lastLoss = policy.mLightLosses.empty() ? -1e9 : policy.mLightLosses.back().time;
                const bool losingGuard = guardAge >= .14 && policy.pressured(now)
                    && policy.urgent(now, stats.getHealth().getModified()) && lastLoss > mDmGuardDamageCheckedAt;
                // Punish a player who holds a charged windup in front of a raised shield
                // instead of standing frozen until the 1.05s charge-guard cap expires.
                const bool heldChargePunish = !mDmGuardPauseRolled && mDmChargeGuard
                    && targetStillHolding && guardAge >= 0.55;
                // Absorbing a heavy strike without guard-breaking opens a riposte after GuardImpactPeak.
                const bool heavyRiposte = freshBlock && absorbedHeavy && guardAge >= 0.14;
                const bool pauseWindow = !mDmGuardPauseRolled && !mDmChargeGuard && guardAge >= 0.75 && !incomingAttack;
                if ((freshBlock && guardAge >= 0.14 && totalAbsorbed >= mDmGuardCounterBlocks)
                    || heavyRiposte || losingGuard || heldChargePunish || pauseWindow)
                {
                    mDmGuardDamageCheckedAt = std::max(mDmGuardDamageCheckedAt, lastLoss);
                    if (freshBlock)
                        mDmGuardBlocksChecked = stats.mBrutalGuardBlocks;
                    if (pauseWindow || heldChargePunish)
                        mDmGuardPauseRolled = true;
                    const bool hasShield = carriesShield(actor) && !holdsTwoHanded(actor);
                    const bool twoHanded = holdsTwoHanded(actor);
                    const bool canSpendCounter = defensiveReserve && resourceCounter;
                    const float spamBoost = totalAbsorbed >= 2 ? 1.6f : 1.0f;
                    struct GuardCounterOpt
                    {
                        BrutalNpcAction action;
                        int moveId;
                        float weight;
                    };
                    std::array<GuardCounterOpt, 5> opts;
                    std::size_t optCount = 0;
                    if (hasShield)
                    {
                        if (canSpendCounter && mDmBlockAttackCooldown <= 0.f && distToBounds <= 105.f
                            && characterController.hasBrutalNpcAction(BrutalNpcAction::BlockAttack))
                            opts[optCount++] = { BrutalNpcAction::BlockAttack, 8, heavyRiposte ? 2.2f : 1.4f };
                        if (canSpendCounter && mDmGuardBreakerCooldown <= 0.f && distToBounds <= 86.f
                            && characterController.hasBrutalNpcAction(BrutalNpcAction::ShieldBash))
                            opts[optCount++]
                                = { BrutalNpcAction::ShieldBash, 6, (heldChargePunish ? 2.4f : 1.1f) * spamBoost };
                        if (canSpendCounter && mDmGuardBreakerCooldown <= 0.f && kickReady && distToBounds <= 78.f
                            && characterController.hasBrutalNpcAction(BrutalNpcAction::MeleeKick))
                            opts[optCount++]
                                = { BrutalNpcAction::MeleeKick, 7, (heldChargePunish ? 1.4f : 0.7f) * spamBoost };
                        if (canSpendCounter && distToBounds <= 95.f
                            && characterController.hasBrutalNpcAction(BrutalNpcAction::AttackFast))
                            opts[optCount++]
                                = { BrutalNpcAction::AttackFast, 5, (heldChargePunish || heavyRiposte) ? 1.4f : 0.8f };
                        if (!externalMelee && (!incomingAttack || heldChargePunish || heavyRiposte)
                            && distToBounds <= mAttackRange)
                            opts[optCount++]
                                = { BrutalNpcAction::None, 9, (heldChargePunish || heavyRiposte) ? 1.3f : 0.9f };
                    }
                    else if (twoHanded)
                    {
                        ESM::RefId activeType;
                        getActiveWeapon(actor, &activeType);
                        // Only an actual blocked blow opens the riposte.
                        // A pause or a hit that bypassed the guard isn't a parry.
                        if (canSpendCounter && freshBlock && mDmBlockAttackCooldown <= 0.f && distToBounds <= mAttackRange
                            && characterController.hasPairedNpcAction(BrutalNpcAction::WeaponCounter)
                            && (activeType != ESM::WeaponType::LongBladeTwoHand || NpcPairedCombat::hasSwingRoom(actor)))
                            opts[optCount++] = { BrutalNpcAction::WeaponCounter, 14, 4.2f };
                        if (!externalMelee && (!incomingAttack || heldChargePunish || heavyRiposte)
                            && distToBounds <= mAttackRange)
                            opts[optCount++] = { BrutalNpcAction::None, 9, 1.6f };
                        if (defensiveReserve && mDmDodgeCooldown <= 0.f
                            && (characterController.hasBrutalNpcAction(BrutalNpcAction::DodgeLeft)
                                || characterController.hasBrutalNpcAction(BrutalNpcAction::DodgeRight)
                                || characterController.hasBrutalNpcAction(BrutalNpcAction::DodgeBackSmall)))
                            opts[optCount++] = { BrutalNpcAction::None, 10, 0.9f };
                        if (canSpendCounter && mDmGuardBreakerCooldown <= 0.f && kickReady
                            && mDmLastMove != 7 && distToBounds <= 74.f
                            && characterController.hasBrutalNpcAction(BrutalNpcAction::MeleeKick))
                            opts[optCount++] = { BrutalNpcAction::MeleeKick, 7, 0.65f };
                    }
                    else
                    {
                        if (canSpendCounter && mDmGuardBreakerCooldown <= 0.f && kickReady && distToBounds <= 78.f
                            && characterController.hasBrutalNpcAction(BrutalNpcAction::MeleeKick))
                            opts[optCount++] = { BrutalNpcAction::MeleeKick, 7, 0.85f * spamBoost };
                        if (canSpendCounter && (!incomingAttack || heldChargePunish) && distToBounds <= 95.f
                            && characterController.hasBrutalNpcAction(BrutalNpcAction::AttackFast))
                            opts[optCount++] = { BrutalNpcAction::AttackFast, 5, 1.1f };
                        if (!externalMelee && (!incomingAttack || heldChargePunish || heavyRiposte)
                            && distToBounds <= mAttackRange)
                            opts[optCount++] = { BrutalNpcAction::None, 9, 1.0f };
                    }
                    const float triggerChance = (losingGuard || heldChargePunish) ? .88f
                        : (heavyRiposte ? .80f : (freshBlock ? (totalAbsorbed >= 2 ? 0.85f : 0.72f) : 0.45f));
                    if (optCount > 0 && Misc::Rng::rollClosedProbability(prng)
                        < triggerChance * reactivityScale)
                    {
                        float totalW = 0.f;
                        for (std::size_t i = 0; i < optCount; ++i)
                        {
                            if (opts[i].moveId == mDmLastMove)
                                opts[i].weight *= 0.15f;
                            totalW += opts[i].weight;
                        }
                        float roll = Misc::Rng::rollClosedProbability(prng) * totalW;
                        GuardCounterOpt picked = opts[optCount - 1];
                        for (std::size_t i = 0; i < optCount; ++i)
                        {
                            roll -= opts[i].weight;
                            if (roll <= 0.f)
                            {
                                picked = opts[i];
                                break;
                            }
                        }
                        const float cadenceScale = (target == getPlayer()) ? attackCadenceScale : 1.f;
                        if (picked.moveId == 9)
                        {
                            stats.mBrutalNpcGuardRequested = false;
                            stats.mBrutalGuardCooldownUntil
                                = std::max(stats.mBrutalGuardCooldownUntil, now + BrutalNpcCombat::GuardDelay);
                            clearGuardKindFlags(*this);
                            mAttackCooldown = 0.f;
                            mDmImmediateAttack = true;
                            mDmLastMove = 9;
                            startedGuardCounter = true;
                        }
                        else if (picked.moveId == 10)
                        {
                            if (tryStartBrutalNpcDodge(actor, target, characterController, mDmBerserk, false, true,
                                    BrutalNpcCombat::Intent::Counter))
                            {
                                clearGuardKindFlags(*this);
                                mDmDodgeCooldown = DmDodgeDelay * guardCooldownScale;
                                mDmLastMove = 10;
                                stopAttack();
                                stopCombatMove();
                                startedGuardCounter = true;
                            }
                        }
                        else if (characterController.startBrutalNpcAction(picked.action, target, BrutalNpcCombat::Intent::Counter))
                        {
                            clearGuardKindFlags(*this);
                            if (picked.action == BrutalNpcAction::BlockAttack
                                || picked.action == BrutalNpcAction::WeaponCounter)
                                mDmBlockAttackCooldown = 4.5f * cadenceScale;
                            else if (picked.action == BrutalNpcAction::ShieldBash
                                || picked.action == BrutalNpcAction::MeleeKick)
                            {
                                mDmGuardBreakerCooldown = BrutalNpcCombat::CounterDelay * cadenceScale;
                                if (picked.action == BrutalNpcAction::MeleeKick)
                                    mDmMeleeKickCooldown = 3.5f * cadenceScale;
                            }
                            mDmLastMove = picked.moveId;
                            mAttackCooldown = ((picked.action == BrutalNpcAction::ShieldBash
                                || picked.action == BrutalNpcAction::MeleeKick)
                                ? 0.40f : (mDmBerserk ? 0.6f : 1.6f)) * cadenceScale;
                            stopAttack();
                            stopCombatMove();
                            startedGuardCounter = true;
                        }
                    }
                }
            }
            if (!startedGuardCounter)
            {
                if (missileThreat)
                {
                    mDmMissileGuard = true;
                    mDmChargeGuard = false;
                    mDmKickGuard = false;
                    stats.mBrutalGuardUntil = now + BrutalMissileGuard::LowerDelay;
                }
                else
                {
                    const bool dropChargeGuard = mDmChargeGuard
                        && ((!incomingAttack || !aimsMeleeAt(target, actor))
                            && now - stats.mBrutalBlockRaisedAt >= 0.30);
                    const bool dropKickGuard = mDmKickGuard
                        && (!isTargetKicking(target) && now - stats.mBrutalBlockRaisedAt >= 0.32);
                    const bool dropFastGuard = !stats.mBrutalAdrenalineClashGuard && !mDmChargeGuard && !mDmKickGuard
                        && (now - stats.mBrutalLastFastPressureAt > 1.2 && !incomingAttack);
                    if (mDmMissileGuard || !guardAvailable || now >= stats.mBrutalGuardUntil
                        || dropChargeGuard || dropKickGuard || dropFastGuard)
                    {
                        const bool expiredAgainstHeldCharge = mDmChargeGuard && now >= stats.mBrutalGuardUntil
                            && targetStillHolding && guardAvailable;
                        stats.mBrutalNpcGuardRequested = false;
                        const double cdScale = (target == getPlayer())
                            ? static_cast<double>(guardCooldownScale) : 1.0;
                        const double guardCooldown = mDmMissileGuard ? .25
                            : (mDmKickGuard ? (0.45 * cdScale)
                            : (mDmChargeGuard ? (3.0 * cdScale) : BrutalNpcCombat::GuardDelay));
                        stats.mBrutalGuardCooldownUntil
                            = std::max(stats.mBrutalGuardCooldownUntil, now + guardCooldown);
                        clearGuardKindFlags(*this);
                        if (expiredAgainstHeldCharge)
                        {
                            // Never passively drop the shield into a still-held swing: sidestep or trade immediately.
                            if (!wounded && mDmDodgeCooldown <= 0.f
                                && tryStartBrutalNpcDodge(actor, target, characterController, mDmBerserk, false, true,
                                    BrutalNpcCombat::Intent::Counter))
                            {
                                mDmDodgeCooldown = DmDodgeDelay * dodgeCdScale * guardCooldownScale;
                                mDmLastMove = 10;
                                stopAttack();
                                stopCombatMove();
                            }
                            else if (!externalMelee)
                            {
                                mAttackCooldown = 0.f;
                                mDmImmediateAttack = true;
                            }
                        }
                        else
                            mAttackCooldown = std::min(mAttackCooldown, .25f);
                    }
                }
            }
        }
        else if (!mDmCounter.active() && guardAvailable
            && ((!targetExhausted && hasMeleeDrawn(target) && stats.mBrutalFastPressure >= 2
                    && now - stats.mBrutalLastFastPressureAt <= 1.8 && now >= stats.mBrutalGuardReactAt)
                || missileThreat)
            && now >= stats.mBrutalGuardCooldownUntil
            && (missileThreat || !combatStamina
                || stats.getFatigue().getCurrent() >= maximumFatigue * BrutalNpcCombat::GuardReserve)
            && characterController.readyToStartBrutalGuard())
        {
            stats.mBrutalNpcGuardRequested = true;
            mDmMissileGuard = missileThreat;
            mDmChargeGuard = false;
            mDmKickGuard = false;
            mDmGuardBlocksAtStart = stats.mBrutalGuardBlocks;
            mDmGuardBlocksChecked = stats.mBrutalGuardBlocks;
            mDmGuardPauseRolled = false;
            mDmGuardCounterBlocks = counterBlocks();
            mDmGuardDamageCheckedAt = now;
            stats.mBrutalGuardUntil = now + (missileThreat ? BrutalMissileGuard::LowerDelay : 2.4);
            stats.mBrutalFastPressure = 0;
            mAttack = false;
            stats.setAttackingOrSpell(false);
            mMovement.mPosition[0] = mMovement.mPosition[1] = 0.f;
            stopCombatMove();
        }

        // Frame-accurate reactive dodges (no i-frames), kick-spam dodge escalation (DM 0x222abda0),
        // and adaptive defence (shield block / interrupt / dodge) against held charged swings.
        bool kickInWindup = false;
        const bool targetKick = isTargetKicking(target, &kickInWindup);
        const bool meleeAttack = hasMeleeDrawn(target) && targetAttackActive(target);
        // NPCs publish whether their windup is the deliberate charged guard breaker.
        const bool holdingMelee = meleeAttack && targetStats.getAttackingOrSpell()
            && (target == getPlayer() || targetStats.mBrutalGuardBreakingAttack);
        mDmTargetAttackHoldTime = holdingMelee ? (mDmTargetAttackHoldTime + duration) : 0.f;
        if (!targetKick)
            mDmSawTargetKick = false;
        else if (!kickInWindup)
            mDmSawTargetKick = true;
        if (!meleeAttack)
            mDmSawTargetAttack = false;
        if (!holdingMelee)
        {
            mDmSawEarlyCharge = false;
            mDmSawTargetCharge = false;
            mDmChargeReactThreshold = 0.f;
        }
        else if (mDmChargeReactThreshold <= 0.f)
        {
            const int recentHeavy = (now - stats.mBrutalLastHeavyPressureAt <= 6.0) ? stats.mBrutalHeavyPressure : 0;
            const float u = Misc::Rng::rollClosedProbability(prng);
            if (recentHeavy >= 2)
                mDmChargeReactThreshold = 0.30f + 0.14f * u; // adapts to repeated 0.43s optimal charged spam
            else if (recentHeavy == 1)
                mDmChargeReactThreshold = 0.47f + 0.26f * u;
            else
                mDmChargeReactThreshold = 0.55f + 0.30f * u; // optimal first charges land before the block
            mDmChargeReactThreshold *= chargeThresholdScale;
        }

        // In a group, keep pressing from the flank until the player turns
        // towards us. Do not consume the reaction roll while outside the arc.
        if (!targetKick && !meleeAttack)
            mDmWatchingFlank = false;
        const auto threatened = [&](float minimumDot) {
            if (target != getPlayer())
                return true;
            const auto& playerPos = target.getRefData().getPosition();
            auto dir = actor.getRefData().getPosition().asVec3() - playerPos.asVec3();
            dir.z() = 0.f;
            const osg::Vec3f forward(std::sin(playerPos.rot[2]), std::cos(playerPos.rot[2]), 0.f);
            if (dir.normalize() < .001f || dir * forward >= minimumDot)
                return true;
            if (!mDmWatchingFlank)
                mDmWatchingFlank = characterController.getBrutalNpcGroup(target).count > 1;
            return !mDmWatchingFlank;
        };
        const bool hasDodgeClips = characterController.hasBrutalNpcAction(BrutalNpcAction::DodgeLeft)
            || characterController.hasBrutalNpcAction(BrutalNpcAction::DodgeRight);
        if (targetKick && mobile && distToBounds <= 165.f && policy.observeKick(targetStats.mBrutalKickAttempt))
        {
            stats.mBrutalKicksTaken = now - stats.mBrutalLastKickTakenAt <= 20.
                ? std::min(8, stats.mBrutalKicksTaken + 1) : 1;
            stats.mBrutalLastKickTakenAt = now;
        }
        const int recentKicks = (now - stats.mBrutalLastKickTakenAt <= 20.0) ? stats.mBrutalKicksTaken : 0;
        const int precedingKicks = std::max(0, recentKicks - (targetKick && targetStats.mBrutalKickAttempt != 0
            && policy.mLastKickAttempt == targetStats.mBrutalKickAttempt ? 1 : 0));
        const float kickDodgeFatigueMin = combatStamina ? std::max(1.f, maximumFatigue * 0.08f) : 0.f;
        const bool kickEmergency = !wounded
            || (!policy.mWoundedEscapeUsed && (policy.pressured(now) || precedingKicks >= 1));
        const bool canKickDodge = mobile && !mDmCounter.active() && kickEmergency
            && ((!exhausted && stats.getFatigue().getCurrent() >= kickDodgeFatigueMin)
                || (precedingKicks >= 1 && stats.getFatigue().getCurrent() >= kickDodgeFatigueMin))
            && hasDodgeClips && characterController.readyToDodgeBrutalKick();
        const bool canMeleeDodge = able && !stats.mBrutalNpcGuardRequested && !mDmCounter.active()
            && characterController.readyToStartAttack() && !isBrutalWoundedNpc(actor)
            && hasDodgeClips;

        // Ledge & trip-obstacle awareness for strong enemies: never invisible-wall a kick or
        // heavy strike, but react visibly (sidestep, shield-brace, or counter-kick on narrow bridges)
        // while healthy, rested, and facing the attacker.
        const float strongTier = (target == getPlayer()) ? getBrutalStrongEnemyTier(actor, target) : 0.f;
        const auto& hpStat = stats.getHealth();
        const float hpFrac = hpStat.getModified() > 0.f
            ? std::clamp(hpStat.getCurrent() / hpStat.getModified(), 0.f, 1.f) : 0.f;
        const float strongHpFactor = std::clamp((hpFrac - 0.30f) / 0.50f, 0.f, 1.f);
        const bool hazardStaminaOk = !combatStamina
            || stats.getFatigue().getCurrent() >= std::max(1.f, maximumFatigue * 0.16f);
        const bool hazardGuardReady = strongTier > 0.f && strongHpFactor > 0.f
            && !wounded && !exhausted && hazardStaminaOk && now >= stats.mBrutalGuardBrokenUntil
            && !stats.mWristWound.active() && !externalMelee;
        int hazardBehind = 0;
        if (hazardGuardReady && distToBounds <= 190.f && (targetKick || holdingMelee || meleeAttack))
        {
            const osg::Vec3f awayFromTarget
                = actor.getRefData().getPosition().asVec3() - target.getRefData().getPosition().asVec3();
            hazardBehind = MWBase::Environment::get().getWorld()->getNpcKickHazardBehind(actor, awayFromTarget);
        }
        const bool allowBackDodge = !(hazardGuardReady && hazardBehind >= 1);

        bool dodged = false;
        // Never fire pre-release windup dodges or charge-punishes while the player has an
        // armed adrenaline strike (or is already inside an adrenaline release slow-mo clash);
        // defenders react honestly on release inside the slow-mo clash instead.
        const bool targetAdrenalineArmed = target == getPlayer()
            && (!targetStats.mPowerStrike.token.empty() || targetStats.mBrutalAdrenalineClashId != 0);
        // Punish repetitive charged windups early across all melee archetypes (shield, 1H, 2H, spear, unarmed).
        if (able && !targetAdrenalineArmed && !mDmCounter.active() && !stats.mBrutalNpcGuardRequested && holdingMelee
            && !mDmSawEarlyCharge && mDmTargetAttackHoldTime >= .14f
            && stats.mBrutalHeavyPressure >= 2 && now - stats.mBrutalLastHeavyPressureAt <= 4.5
            && characterController.readyToStartAttack() && (!wounded || !policy.mWoundedEscapeUsed)
            && distToBounds <= std::max(78.f, mAttackRange) && aimsMeleeAt(target, actor))
        {
            mDmSawEarlyCharge = true;
            const float baseEarly = 0.35f + 0.15f * static_cast<float>(std::min(2, stats.mBrutalHeavyPressure - 1));
            const float chance = std::min(0.90f, (baseEarly + (recentKicks >= 1 ? .50f : 0.f)) * reactivityScale);
            if (Misc::Rng::rollClosedProbability(prng) < chance)
            {
                const bool earlyShield = carriesShield(actor) && !holdsTwoHanded(actor);
                const bool earlyTwoHanded = holdsTwoHanded(actor);
                const bool canSpendEarly = defensiveReserve && resourceCounter;
                BrutalNpcAction action = BrutalNpcAction::None;
                int moveId = 0;
                if (canSpendEarly && mDmGuardBreakerCooldown <= 0.f)
                {
                    if (earlyShield && distToBounds <= 86.f
                        && characterController.hasBrutalNpcAction(BrutalNpcAction::ShieldBash))
                    {
                        action = BrutalNpcAction::ShieldBash;
                        moveId = 6;
                    }
                    else if (earlyTwoHanded && distToBounds <= 62.f
                        && characterController.hasPairedNpcAction(BrutalNpcAction::WeaponCheck))
                    {
                        action = BrutalNpcAction::WeaponCheck;
                        moveId = 11;
                    }
                    else if (kickReady && mDmLastMove != 7 && distToBounds <= 78.f
                        && characterController.hasBrutalNpcAction(BrutalNpcAction::MeleeKick))
                    {
                        action = BrutalNpcAction::MeleeKick;
                        moveId = 7;
                    }
                }
                if (action == BrutalNpcAction::None && canSpendEarly && mDmChargeInterruptCooldown <= 0.f
                    && !earlyTwoHanded && !unarmed && distToBounds <= 95.f
                    && characterController.hasBrutalNpcAction(BrutalNpcAction::AttackFast))
                {
                    action = BrutalNpcAction::AttackFast;
                    moveId = 5;
                }
                if (action != BrutalNpcAction::None
                    && characterController.startBrutalNpcAction(action, target, BrutalNpcCombat::Intent::Counter))
                {
                    const float cadenceScale = attackCadenceScale;
                    mDmLastMove = moveId;
                    if (action == BrutalNpcAction::ShieldBash || action == BrutalNpcAction::MeleeKick
                        || action == BrutalNpcAction::WeaponCheck)
                    {
                        mDmGuardBreakerCooldown = BrutalNpcCombat::CounterDelay * cadenceScale;
                        if (action == BrutalNpcAction::MeleeKick)
                            mDmMeleeKickCooldown = 3.5f * cadenceScale;
                    }
                    else
                        mDmChargeInterruptCooldown = 2.6f * guardCooldownScale;
                    mAttackCooldown = .35f;
                    stopAttack();
                    stopCombatMove();
                }
                else if (!externalMelee && mDmChargeInterruptCooldown <= 0.f && distToBounds <= mAttackRange)
                {
                    // Interrupt repeated slow windups with an immediate weapon/unarmed strike.
                    mDmChargeInterruptCooldown = 2.0f * guardCooldownScale;
                    mAttackCooldown = 0.f;
                    mDmImmediateAttack = true;
                }
            }
        }
        const bool targetSuperKick
            = targetKick && target == getPlayer() && targetStats.mBrutalAdrenalineEffectActive;
        const bool kickHazardAlert = !targetSuperKick && hazardGuardReady && hazardBehind >= 1;
        if (targetKick && !targetSuperKick && !mDmSawTargetKick && (canKickDodge || kickHazardAlert)
            && (mDmKickDodgeCooldown <= (kickHazardAlert ? 0.35f : 0.f))
            && distToBounds <= 165.f && threatened(.55f))
        {
            mDmSawTargetKick = true;
            // Observe each attempt once, even when the previous boot missed. Short retreats still need safe floor.
            const float skillScale = npcDodgeSkillScale(actor);
            const float reactScale = reactivityScale;
            const float initChance = std::clamp(0.30f * skillScale, 0.16f, 0.55f);
            const float addChance = std::clamp(0.38f * skillScale, 0.28f, 0.58f);
            float kickChance = std::min(1.0f, (initChance + addChance * precedingKicks) * reactScale);
            if (kickHazardAlert)
                kickChance = std::max(kickChance, std::clamp(0.45f + 0.42f * strongTier * strongHpFactor, 0.45f, 0.88f));
            if (Misc::Rng::rollClosedProbability(prng) < kickChance)
            {
                const bool kickHasShield = carriesShield(actor) && !holdsTwoHanded(actor);
                const bool kickTwoHanded = holdsTwoHanded(actor);
                bool handled = false;
                if (kickHazardAlert && kickHasShield)
                {
                    // Strong shield-bearer near a ledge/trip obstacle: brace shield (65%) or
                    // sidestep if room permits (35%), holding any already-raised guard firm.
                    const bool shieldAlreadyUp = stats.mBrutalBlockRaised || stats.mBrutalNpcGuardRequested;
                    if (shieldAlreadyUp)
                    {
                        mDmKickGuard = true;
                        stats.mBrutalGuardUntil = std::max(stats.mBrutalGuardUntil, now + 0.75);
                        mDmKickDodgeCooldown = .6f * guardCooldownScale;
                        handled = true;
                    }
                    else if (canKickDodge && Misc::Rng::rollClosedProbability(prng) < 0.35f
                        && tryStartBrutalNpcDodge(actor, target, characterController, mDmBerserk, true, false,
                            BrutalNpcCombat::Intent::KickDodge))
                    {
                        mDmKickDodgeCooldown = .8f * guardCooldownScale;
                        dodged = true;
                        handled = true;
                    }
                    else if (now >= stats.mBrutalGuardCooldownUntil
                        && characterController.readyToStartBrutalGuard())
                    {
                        stats.mBrutalNpcGuardRequested = true;
                        mDmMissileGuard = false;
                        mDmChargeGuard = false;
                        mDmKickGuard = true;
                        mDmGuardBlocksAtStart = stats.mBrutalGuardBlocks;
                        mDmGuardBlocksChecked = stats.mBrutalGuardBlocks;
                        mDmGuardPauseRolled = false;
                        mDmGuardCounterBlocks = counterBlocks();
                        mDmGuardDamageCheckedAt = now;
                        stats.mBrutalGuardUntil = now + 0.85;
                        stats.mBrutalFastPressure = 0;
                        mAttack = false;
                        stats.setAttackingOrSpell(false);
                        mMovement.mPosition[0] = mMovement.mPosition[1] = 0.f;
                        stopCombatMove();
                        mDmKickDodgeCooldown = .5f * guardCooldownScale;
                        handled = true;
                    }
                }
                if (!handled && canKickDodge
                    && tryStartBrutalNpcDodge(actor, target, characterController, mDmBerserk, true, allowBackDodge,
                        BrutalNpcCombat::Intent::KickDodge))
                {
                    mDmKickDodgeCooldown = .8f * guardCooldownScale;
                    dodged = true;
                    handled = true;
                }
                // Narrow bridge / cornered strong fighter without room to sidestep:
                // prefer an immediate counter-kick (or weapon check fallback) over passively tumbling.
                if (!handled && kickHazardAlert && distToBounds <= 95.f
                    && characterController.readyToStartAttack())
                {
                    if (characterController.hasBrutalNpcAction(BrutalNpcAction::MeleeKick)
                        && characterController.startBrutalNpcAction(
                            BrutalNpcAction::MeleeKick, target, BrutalNpcCombat::Intent::Counter))
                    {
                        mDmMeleeKickCooldown = 2.5f * attackCadenceScale;
                        mDmKickDodgeCooldown = .8f * guardCooldownScale;
                        mAttackCooldown = .35f * attackCadenceScale;
                        stopAttack();
                        stopCombatMove();
                        handled = true;
                    }
                    else if (kickTwoHanded && distToBounds <= 72.f
                        && characterController.hasPairedNpcAction(BrutalNpcAction::WeaponCheck)
                        && characterController.startBrutalNpcAction(
                            BrutalNpcAction::WeaponCheck, target, BrutalNpcCombat::Intent::Counter))
                    {
                        mDmKickDodgeCooldown = .8f * guardCooldownScale;
                        mAttackCooldown = .35f * attackCadenceScale;
                        stopAttack();
                        stopCombatMove();
                        handled = true;
                    }
                }
            }
        }
        else if (able && !targetAdrenalineArmed && !mDmCounter.active() && !stats.mBrutalNpcGuardRequested && holdingMelee
            && mDmTargetAttackHoldTime >= (hazardGuardReady && hazardBehind >= 2
                ? std::min(mDmChargeReactThreshold, 0.24f) : mDmChargeReactThreshold)
            && !mDmSawTargetCharge
            && distToBounds <= targetMeleeRange + 64.f && aimsMeleeAt(target, actor)
            && (characterController.readyToStartBrutalGuard() || characterController.readyToStartAttack()))
        {
            mDmSawTargetCharge = true;
            const bool ledgeChargeAlert = hazardGuardReady && hazardBehind >= 2;
            const int recentHeavy = (now - stats.mBrutalLastHeavyPressureAt <= 6.0) ? stats.mBrutalHeavyPressure : 0;
            const float blockSkill = std::clamp(actor.getClass().getSkill(actor, ESM::Skill::Block), 0.f, 100.f);
            const float blkFactor = 0.55f + 0.65f * (blockSkill / 100.f);
            float reactChance = std::min(0.90f,
                (0.50f * blkFactor + 0.18f * static_cast<float>(std::min(2, recentHeavy)))
                    * reactivityScale);
            if (ledgeChargeAlert)
                reactChance = std::max(reactChance, std::clamp(0.50f + 0.40f * strongTier * strongHpFactor, 0.50f, 0.90f));
            const bool chargeWounded = isBrutalWoundedNpc(actor);
            if (chargeWounded)
                reactChance *= 0.35f;
            if (Misc::Rng::rollClosedProbability(prng) < reactChance)
            {
                const bool hasShield = carriesShield(actor) && !holdsTwoHanded(actor);
                const bool twoHanded = holdsTwoHanded(actor);
                const float fatBase = stats.getFatigue().getBase();
                const float heavyBlockFrac = BrutalStamina::NpcHeavyShieldBlockFraction
                    * BrutalStamina::npcHeavyShieldBlockMultiplier(blockSkill);
                // Do not raise a doomed shield when stamina cannot absorb a charged hit without
                // instantly guard-breaking back to 0; punish or dodge instead.
                const float minShieldFrac = (recentHeavy >= 2 || policy.mRecovering)
                    ? heavyBlockFrac
                    : std::max(BrutalStamina::NpcChargeGuardMinStaminaFraction, heavyBlockFrac * 0.85f);
                const bool enoughStamina = !combatStamina
                    || (fatBase > 0.f && stats.getFatigue().getCurrent() >= fatBase * minShieldFrac);
                const bool canChargeShield = hasShield && !chargeWounded && enoughStamina
                    && now >= stats.mBrutalGuardCooldownUntil && characterController.readyToStartBrutalGuard();
                const bool canChargeTwoHandGuard = twoHanded && !chargeWounded && enoughStamina
                    && now >= stats.mBrutalGuardCooldownUntil && characterController.readyToStartBrutalGuard();
                // Against repeated charged swings, shift from passive shield-camping toward active punishment.
                const float shieldPref = recentHeavy >= 2 ? 0.35f : (mDmBerserk ? 0.55f : 0.80f);
                const float twoHandPref = recentHeavy >= 2 ? 0.30f : 0.48f;
                if ((canChargeShield && Misc::Rng::rollClosedProbability(prng) < shieldPref)
                    || (canChargeTwoHandGuard && Misc::Rng::rollClosedProbability(prng) < twoHandPref))
                {
                    stats.mBrutalNpcGuardRequested = true;
                    mDmMissileGuard = false;
                    mDmChargeGuard = true;
                    mDmKickGuard = false;
                    mDmGuardBlocksAtStart = stats.mBrutalGuardBlocks;
                    mDmGuardBlocksChecked = stats.mBrutalGuardBlocks;
                    mDmGuardPauseRolled = false;
                    mDmGuardCounterBlocks = counterBlocks();
                    mDmGuardDamageCheckedAt = now;
                    stats.mBrutalGuardUntil = now + 1.05;
                    stats.mBrutalFastPressure = 0;
                    mAttack = false;
                    stats.setAttackingOrSpell(false);
                    mMovement.mPosition[0] = mMovement.mPosition[1] = 0.f;
                    stopCombatMove();
                }
                else
                {
                    struct ChargeResp
                    {
                        BrutalNpcAction action;
                        int moveId;
                        float weight;
                    };
                    std::array<ChargeResp, 6> resps;
                    std::size_t respCount = 0;
                    const bool canSpendInterrupt = !chargeWounded && resourceCounter
                        && mDmChargeInterruptCooldown <= 0.f && defensiveReserve
                        && characterController.readyToStartAttack();
                    if (canSpendInterrupt)
                    {
                        if (hasShield && distToBounds <= 86.f
                            && characterController.hasBrutalNpcAction(BrutalNpcAction::ShieldBash))
                            resps[respCount++] = { BrutalNpcAction::ShieldBash, 6, 1.35f };
                        if (twoHanded && distToBounds <= 62.f
                            && characterController.hasPairedNpcAction(BrutalNpcAction::WeaponCheck))
                            resps[respCount++] = { BrutalNpcAction::WeaponCheck, 11, 1.3f };
                        if (distToBounds <= 78.f && kickReady && mDmLastMove != 7
                            && characterController.hasBrutalNpcAction(BrutalNpcAction::MeleeKick))
                            resps[respCount++]
                                = { BrutalNpcAction::MeleeKick, 7, unarmed ? 1.15f : (twoHanded ? 0.75f : 1.0f) };
                        if (!twoHanded && !unarmed && distToBounds <= 95.f
                            && characterController.hasBrutalNpcAction(BrutalNpcAction::AttackFast))
                            resps[respCount++] = { BrutalNpcAction::AttackFast, 5, 1.2f };
                    }
                    // Every melee archetype (1H+shield, 1H shieldless, 2H, spear, unarmed) can punish
                    // a telegraphed windup with an immediate strike even when stamina is low.
                    if (!externalMelee && !chargeWounded && mDmChargeInterruptCooldown <= 0.f
                        && characterController.readyToStartAttack() && distToBounds <= mAttackRange)
                        resps[respCount++] = { BrutalNpcAction::None, 9, recentHeavy >= 2 ? 1.35f : 1.0f };
                    if (canMeleeDodge && mDmDodgeCooldown <= 0.f)
                        resps[respCount++] = { BrutalNpcAction::None, 10, unarmed ? 1.25f : (twoHanded ? 1.35f : 0.95f) };
                    if (respCount > 0)
                    {
                        float totalW = 0.f;
                        for (std::size_t i = 0; i < respCount; ++i)
                        {
                            if (resps[i].moveId == mDmLastMove)
                                resps[i].weight *= 0.15f;
                            totalW += resps[i].weight;
                        }
                        float roll = Misc::Rng::rollClosedProbability(prng) * totalW;
                        ChargeResp picked = resps[respCount - 1];
                        for (std::size_t i = 0; i < respCount; ++i)
                        {
                            roll -= resps[i].weight;
                            if (roll <= 0.f)
                            {
                                picked = resps[i];
                                break;
                            }
                        }
                        const float cadenceScale = attackCadenceScale;
                        if (picked.moveId == 10)
                        {
                            const float dodgeCd = DmDodgeDelay * dodgeCdScale * guardCooldownScale;
                            mDmPreventiveTimer = dodgeCd;
                            if (tryStartBrutalNpcDodge(actor, target, characterController, mDmBerserk, false, allowBackDodge))
                            {
                                mDmDodgeCooldown = dodgeCd;
                                mDmLastMove = 10;
                                dodged = true;
                            }
                            else if (ledgeChargeAlert && distToBounds <= 95.f
                                && characterController.hasBrutalNpcAction(BrutalNpcAction::MeleeKick)
                                && characterController.startBrutalNpcAction(
                                    BrutalNpcAction::MeleeKick, target, BrutalNpcCombat::Intent::Counter))
                            {
                                mDmMeleeKickCooldown = 2.5f * cadenceScale;
                                mDmLastMove = 7;
                                mAttackCooldown = .35f * cadenceScale;
                                stopAttack();
                                stopCombatMove();
                            }
                        }
                        else if (picked.moveId == 9)
                        {
                            mDmChargeInterruptCooldown = 2.2f * guardCooldownScale;
                            mDmLastMove = picked.moveId;
                            mAttackCooldown = 0.f;
                            mDmImmediateAttack = true;
                        }
                        else if (picked.action != BrutalNpcAction::None
                            && characterController.startBrutalNpcAction(picked.action, target, BrutalNpcCombat::Intent::Counter))
                        {
                            mDmChargeInterruptCooldown = 2.6f * guardCooldownScale;
                            if (picked.action == BrutalNpcAction::MeleeKick)
                                mDmMeleeKickCooldown = 3.5f * cadenceScale;
                            mDmLastMove = picked.moveId;
                            mAttackCooldown = ((picked.action == BrutalNpcAction::AttackFast) ? 0.65f : 0.40f)
                                * cadenceScale;
                            BrutalStamina::delayNpcRecovery(stats.mBrutalStamina, now, BrutalStamina::NpcAttackRecoveryDelay);
                            stopAttack();
                            stopCombatMove();
                        }
                    }
                }
            }
        }
        else if (!targetKick && !targetAdrenalineArmed && canMeleeDodge && meleeAttack && !mDmSawTargetAttack && mDmDodgeCooldown <= 0.f
            && distToBounds <= targetMeleeRange + 64.f && threatened(.15f))
        {
            const float skillScale = npcDodgeSkillScale(actor);
            mDmSawTargetAttack = true;
            const float dodgeChance = std::clamp(
                DmDodgeChance * (unarmed ? 1.25f : 1.f) * skillScale * reactivityScale, 0.22f, unarmed ? 0.82f : 0.78f);
            if (Misc::Rng::rollClosedProbability(prng) < dodgeChance
                && tryStartBrutalNpcDodge(actor, target, characterController, mDmBerserk, false, allowBackDodge))
            {
                mDmDodgeCooldown = DmDodgeDelay * dodgeCdScale * guardCooldownScale;
                dodged = true;
            }
        }
        if (dodged)
        {
            BrutalStamina::delayNpcRecovery(stats.mBrutalStamina, now, BrutalStamina::NpcAttackRecoveryDelay);
            stopAttack();
            stopCombatMove();
        }

        // A defensive reply owns its own opportunity, rather than waiting behind the ordinary attack clock.
        // Never preempt an eligible or pending guard raise (especially for 2H/spear NPCs who should
        // block incoming light pressure rather than spamming kicks on every second hit).
        const bool guardPendingOrReady = !targetExhausted && hasMeleeDrawn(target)
            && stats.mBrutalFastPressure >= 2 && now - stats.mBrutalLastFastPressureAt <= 1.8
            && now >= stats.mBrutalGuardCooldownUntil
            && (!combatStamina || stats.getFatigue().getCurrent() >= maximumFatigue * BrutalNpcCombat::GuardReserve)
            && (now < stats.mBrutalGuardReactAt || characterController.readyToStartBrutalGuard());
        if (able && !mDmCounter.active() && !stats.mBrutalNpcGuardRequested && !guardPendingOrReady
            && emergency && resourceCounter && defensiveReserve && policy.pressured(now)
            && mDmGuardBreakerCooldown <= 0.f && distToBounds <= 78.f && characterController.readyToStartAttack()
            && Misc::Rng::rollClosedProbability(prng) < 1.f - std::exp(-5.f * duration))
        {
            const bool hasShield = carriesShield(actor) && !holdsTwoHanded(actor);
            const bool canBashNow = hasShield && characterController.hasBrutalNpcAction(BrutalNpcAction::ShieldBash);
            const bool canKickNow = kickReady && mDmLastMove != 7
                && characterController.hasBrutalNpcAction(BrutalNpcAction::MeleeKick);
            BrutalNpcAction action = BrutalNpcAction::None;
            if (canBashNow && canKickNow)
            {
                const float wBash = (mDmLastMove == 6) ? 0.15f : 1.1f;
                const float wKick = 0.85f;
                action = (Misc::Rng::rollClosedProbability(prng) * (wBash + wKick) < wBash)
                    ? BrutalNpcAction::ShieldBash : BrutalNpcAction::MeleeKick;
            }
            else if (canBashNow)
                action = BrutalNpcAction::ShieldBash;
            else if (canKickNow)
                action = BrutalNpcAction::MeleeKick;
            if (action != BrutalNpcAction::None
                && characterController.startBrutalNpcAction(action, target, BrutalNpcCombat::Intent::Counter))
            {
                const float cadenceScale = attackCadenceScale;
                mDmLastMove = action == BrutalNpcAction::ShieldBash ? 6 : 7;
                mDmGuardBreakerCooldown = BrutalNpcCombat::CounterDelay * cadenceScale;
                if (action == BrutalNpcAction::MeleeKick)
                    mDmMeleeKickCooldown = 3.5f * cadenceScale;
                mAttackCooldown = .35f;
                stopAttack();
                stopCombatMove();
            }
            else if (canMeleeDodge && mDmDodgeCooldown <= 0.f
                && tryStartBrutalNpcDodge(actor, target, characterController, mDmBerserk, false, true,
                    BrutalNpcCombat::Intent::Counter))
            {
                mDmDodgeCooldown = DmDodgeDelay * dodgeCdScale * guardCooldownScale;
                mDmLastMove = 10;
                stopAttack();
                stopCombatMove();
            }
        }

        // The authored pause ticks at full speed when free and at half speed
        // while guarding or recovering from a blow so sustained pressure does
        // not freeze ordinary attacks indefinitely.
        if (!mAttack && !characterController.isBrutalNpcActionActive())
        {
            const float cooldownRate
                = (!stats.mBrutalNpcGuardRequested && characterController.readyToStartAttack()) ? 1.f : .5f;
            mAttackCooldown = std::max(0.f, mAttackCooldown - duration * cooldownRate);
        }
        // AttackRythmMinTime/MaxTime: alternate the calm and berserk attack rhythm.
        if (mDmRhythmTimer > 0.f)
        {
            mDmRhythmTimer -= duration;
            if (mDmRhythmTimer <= 0.f)
            {
                mDmBerserk = !mDmBerserk;
                if (!mDmBerserk)
                    mDmTargetPassive = 0.f;
            }
        }
        if (mDmRhythmTimer <= 0.f)
        {
            // The first interval starts in the declared calm state. Zero is
            // an uninitialised clock, not a completed calm interval.
            mDmRhythmTimer = 10.f + 5.f * Misc::Rng::rollClosedProbability(prng);
        }
        // PlayerNoAttackDelayToGoBersekerMode: both a passive opponent and
        // relentless repetitive pressure escalate the NPC into the berserk rhythm.
        const bool sustainedTargetAggression
            = (stats.mBrutalHeavyPressure >= 2 && now - stats.mBrutalLastHeavyPressureAt <= 4.5)
            || (policy.pressured(now) && policy.mLightPressure >= 3);
        if (!mDmBerserk && sustainedTargetAggression)
        {
            mDmBerserk = true;
            mDmRhythmTimer = 10.f + 5.f * Misc::Rng::rollClosedProbability(prng);
        }
        if (target.getClass().isActor() && (targetAttackActive(target) || targetKick))
            mDmTargetPassive = 0.f;
        else
        {
            mDmTargetPassive += duration;
            if (!mDmBerserk && mDmTargetPassive >= (unarmed ? 1.2f : 2.f))
            {
                mDmBerserk = true;
                mDmRhythmTimer = 10.f + 5.f * Misc::Rng::rollClosedProbability(prng);
            }
        }
        publishCounterState(actor);
    }

    void AiCombatStorage::updateCombatMove(float duration)
    {
        if (mCombatMove)
        {
            mTimerCombatMove -= duration;
            if (mTimerCombatMove <= 0)
            {
                stopCombatMove();
            }
        }
    }

    void AiCombatStorage::stopCombatMove()
    {
        mTimerCombatMove = 0;
        mMovement.mPosition[0] = 0;
        if (mDmBackstep)
        {
            mMovement.mPosition[1] = 0;
            mDmBackstep = false;
        }
        mCombatMove = false;
    }

    void AiCombatStorage::startAttackIfReady(const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
        CharacterController& characterController, const ESM::Weapon* weapon, bool distantCombat, bool canShout)
    {
        // Action selection can change after the per-frame defence update.
        // Never carry a reserved melee cooldown bypass into a spell or shot.
        const bool meleeAction = isMeleeWeaponAction(mCurrentAction.get(), distantCombat);
        const bool unarmed = isUnarmedMeleeAction(mCurrentAction.get(), distantCombat);
        if (mDmCounter.active() && (!meleeAction || !darkMessiahMelee(actor, distantCombat)))
        {
            mDmCounter.cancel();
            publishCounterState(actor);
        }
        if (actor.getClass().getCreatureStats(actor).mBrutalNpcGuardRequested)
            return;
        if (mDmCounter.mPhase == BrutalCounter::Phase::Reaction)
            return;
        if (mDmCounter.ready() && mAttack)
            return; // The native controller may still be lowering its shield.
        if (mReadyToAttack && characterController.readyToStartAttack())
        {
            if (mAttackCooldown <= 0 || mDmCounter.ready())
            {
                auto& prng = MWBase::Environment::get().getWorld()->getPrng();
                const bool darkMessiah = darkMessiahMelee(actor, distantCombat) && meleeAction;
                auto& stats = actor.getClass().getCreatureStats(actor);
                const bool specials = characterController.usesCreatureSpecials() && meleeAction
                    && (!weapon || isMeleeWeapon(weapon));
                const bool dmMeleeActive = (darkMessiah || specials) && !isBrutalWoundedNpc(actor) && !mDmRecoveryAttack
                    && !target.isEmpty();
                const bool oneHanded = dmMeleeActive && isOneHandedMeleeWeapon(weapon);
                const bool hasGuardBreakerClips = dmMeleeActive
                    && ((oneHanded && carriesShield(actor)
                            && characterController.hasBrutalNpcAction(BrutalNpcAction::ShieldBash))
                        || characterController.hasBrutalNpcAction(BrutalNpcAction::MeleeKick));
                bool canUseGuardBreaker = false;

                if (dmMeleeActive)
                {
                    const float distToBounds = getDistanceToBounds(actor, target);
                    const auto decision = trySelectBrutalMeleeAttack(actor, target, weapon, characterController,
                        *this, distToBounds, unarmed, specials, /*externalAI*/ false, /*allowPairedAttack*/ true);
                    canUseGuardBreaker = decision.canUseGuardBreaker;
                    if (decision.status == BrutalMeleeSelection::WaitForCloseIn
                        || decision.status == BrutalMeleeSelection::StartedAction)
                        return;
                    if (decision.status == BrutalMeleeSelection::PickedOneHand)
                    {
                        mDmLastMove = decision.pickedMove;
                        mAttack = true;
                        stats.setAttackingOrSpell(true);
                        characterController.setAIAttackType(
                            decision.pickedMove == 1 ? "chop" : (decision.pickedMove == 2 ? "slash" : "thrust"));
                        mStrength = 1.f;
                        stats.mBrutalGuardBreakingAttack = (!hasGuardBreakerClips || !canUseGuardBreaker)
                            && mDmTargetGuardTime >= DmGuardChargeDelay;
                        mDmChargedHold = stats.mBrutalGuardBreakingAttack ? .45f : 0.f;
                        if (canShout)
                        {
                            const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();
                            const int iVoiceAttackOdds
                                = store.get<ESM::GameSetting>().find("iVoiceAttackOdds")->mValue.getInteger();
                            if (Misc::Rng::roll0to99(prng) < iVoiceAttackOdds)
                                MWBase::Environment::get().getDialogueManager()->say(
                                    actor, ESM::RefId::stringRefId("attack"));
                        }
                        const float cadenceScale
                            = (target == getPlayer()) ? BrutalDifficulty::aiAttackCadenceScale() : 1.f;
                        mAttackCooldown
                            = rollEliteAttackCooldown(actor, weapon, mDmBerserk, cadenceScale, prng);
                        return;
                    }
                }

                mAttack = true; // attack starts just now
                stats.setAttackingOrSpell(true);

                if (!distantCombat)
                {
                    if (darkMessiah && weapon && characterController.hasPairedNpcAction(BrutalNpcAction::WeaponCheck))
                    {
                        const auto kind = NpcPairedCombat::chooseStroke(actor, *weapon, mDmLastMove - 1);
                        mDmLastMove = kind == "chop" ? 1 : kind == "slash" ? 2 : 3;
                        characterController.setAIAttackType(kind);
                    }
                    else if (darkMessiah && (weapon || unarmed))
                    {
                        // Mix punches and fallback strikes without a paired set.
                        const float chop = weapon ? std::max(1.f, 0.5f * (weapon->mData.mChop[0] + weapon->mData.mChop[1])) : 1.f;
                        const float slash = weapon ? std::max(1.f, 0.5f * (weapon->mData.mSlash[0] + weapon->mData.mSlash[1])) : 1.f;
                        const float thrust = weapon ? std::max(1.f, 0.5f * (weapon->mData.mThrust[0] + weapon->mData.mThrust[1])) : 1.f;
                        const float floorW = 0.35f * std::max({ chop, slash, thrust });
                        struct DirOpt { int id; const char* name; float weight; };
                        DirOpt dirs[3] = {
                            { 1, "chop", std::max(chop, floorW) },
                            { 2, "slash", std::max(slash, floorW) },
                            { 3, "thrust", std::max(thrust, floorW) },
                        };
                        float total = 0.f;
                        for (auto& d : dirs)
                        {
                            if (d.id == mDmLastMove)
                                d.weight *= 0.15f;
                            total += d.weight;
                        }
                        float roll = Misc::Rng::rollClosedProbability(prng) * total;
                        const DirOpt* chosen = &dirs[2];
                        for (const auto& d : dirs)
                        {
                            roll -= d.weight;
                            if (roll <= 0.f) { chosen = &d; break; }
                        }
                        mDmLastMove = chosen->id;
                        characterController.setAIAttackType(chosen->name);
                    }
                    else
                        characterController.setAIAttackType(chooseBestAttack(weapon));
                }

                mStrength = Misc::Rng::rollClosedProbability(prng);
                const bool tacticalShot = weapon && ArcherTactics::supports(weapon->mData.mType)
                    && ArcherTactics::enabled(actor);
                if (tacticalShot)
                {
                    mArcher.beginDraw(actor);
                    const float gap = getDistanceToBounds(actor, target);
                    const float minimum = gap > 650.f ? .9f : mArcher.preparingShot() ? .85f : gap > 185.f ? .75f : .5f;
                    // A cocked crossbow always fires at full speed. Hold the
                    // sight picture until the end of the aiming motion.
                    mStrength = weapon->mData.mType == ESM::WeaponType::MarksmanCrossbow
                        ? 1.f : minimum + mStrength * ((minimum >= .75f ? 1.f : .8f) - minimum);
                }
                stats.mBrutalGuardBreakingAttack = darkMessiah && !unarmed
                    && (!hasGuardBreakerClips || !canUseGuardBreaker)
                    && mDmTargetGuardTime >= DmGuardChargeDelay;
                mDmChargedHold = stats.mBrutalGuardBreakingAttack ? .45f : 0.f;
                if (darkMessiah)
                {
                    if (unarmed && !stats.mBrutalGuardBreakingAttack && !mDmCounter.ready())
                    {
                        const float quickChance = mDmBerserk ? 0.65f : 0.50f;
                        mStrength = Misc::Rng::rollClosedProbability(prng) < quickChance
                            ? (0.35f + 0.35f * Misc::Rng::rollClosedProbability(prng))
                            : (0.85f + 0.15f * Misc::Rng::rollClosedProbability(prng));
                    }
                    else
                        mStrength = 1.f; // guards play the whole authored wind-up
                }

                const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();

                float baseDelay = store.get<ESM::GameSetting>().find("fCombatDelayCreature")->mValue.getFloat();
                if (darkMessiah || actor.getClass().isNpc())
                {
                    baseDelay = store.get<ESM::GameSetting>().find("fCombatDelayNPC")->mValue.getFloat();
                }

                if (canShout)
                {
                    // Say a provoking combat phrase
                    const int iVoiceAttackOdds
                        = store.get<ESM::GameSetting>().find("iVoiceAttackOdds")->mValue.getInteger();
                    if (Misc::Rng::roll0to99(prng) < iVoiceAttackOdds)
                    {
                        MWBase::Environment::get().getDialogueManager()->say(actor, ESM::RefId::stringRefId("attack"));
                    }
                }
                mAttackCooldown = std::min(baseDelay + 0.01f * Misc::Rng::roll0to99(prng), baseDelay + 0.9f);
                if (tacticalShot)
                    mAttackCooldown = .25f + .75f * (1.f - ArcherTactics::skill(actor));
                // AttackCool/BersekerMin/MaxTime, counted after recovery in updateDarkMessiah.
                if (darkMessiah || specials)
                {
                    const float cadenceScale = (target == getPlayer()) ? BrutalDifficulty::aiAttackCadenceScale() : 1.f;
                    if (unarmed)
                    {
                        const float woundedScale = isBrutalWoundedNpc(actor) ? 1.5f : 1.f;
                        mAttackCooldown = (mDmBerserk
                            ? (0.05f + 0.35f * Misc::Rng::rollClosedProbability(prng))
                            : (0.55f + 0.70f * Misc::Rng::rollClosedProbability(prng)))
                            * cadenceScale * woundedScale;
                    }
                    else if (specials && !darkMessiah)
                    {
                        // Deliberate boss cadence for custom-rig melee bosses (e.g. Almalexia)
                        // instead of stock fCombatDelayCreature (0.10s) spam.
                        mAttackCooldown = (mDmBerserk
                            ? (0.45f + 0.45f * Misc::Rng::rollClosedProbability(prng))
                            : (0.90f + 0.60f * Misc::Rng::rollClosedProbability(prng)))
                            * cadenceScale;
                    }
                    else
                    {
                        mAttackCooldown
                            = rollEliteAttackCooldown(actor, weapon, mDmBerserk, cadenceScale, prng);
                    }
                }
            }
            // Only DM / special-rig melee pauses are ticked in updateDarkMessiah.
            else if (!meleeAction || (!darkMessiahMelee(actor, distantCombat) && !characterController.usesCreatureSpecials()))
                mAttackCooldown -= AI_REACTION_TIME;
        }
    }

    void AiCombatStorage::updateAttack(const MWWorld::Ptr& actor, CharacterController& characterController)
    {
        if (mDmCounter.ready() && mAttack && !characterController.isBrutalMeleeAttackActive())
        {
            // Keep the selected request until a real windup accepts it, or
            // updateDarkMessiah cancels/expires the bounded reservation.
            actor.getClass().getCreatureStats(actor).setAttackingOrSpell(true);
            return;
        }
        if (actor.getClass().getCreatureStats(actor).mBrutalNpcGuardRequested)
            mAttack = false;
        if (mAttack)
        {
            const float attackStrength = characterController.calculateWindUp();
            const bool heavyHold = attackStrength >= 1.f && mDmChargedHold > 0.f;
            if (heavyHold)
                mDmChargedHold = std::max(0.f,
                    mDmChargedHold - MWBase::Environment::get().getFrameDuration());
            mAttack = !characterController.readyToPrepareAttack() && attackStrength != -1.f
                && (attackStrength < mStrength || heavyHold);
        }
        actor.getClass().getCreatureStats(actor).setAttackingOrSpell(mAttack);
    }

    void AiCombatStorage::stopAttack()
    {
        if (mDmBackstep)
            stopCombatMove();
        mMovement.mPosition[0] = 0;
        mMovement.mPosition[1] = 0;
        mMovement.mPosition[2] = 0;
        mReadyToAttack = false;
        mAttack = false;
        mDmChargedHold = 0.f;
    }

    void AiCombatStorage::startFleeing()
    {
        stopFleeing();
        mUpdateLOSTimer = 0.0f;
        mFleeState = FleeState_Idle;
    }

    void AiCombatStorage::stopFleeing()
    {
        if (mDmBackstep)
            stopCombatMove();
        mMovement.mPosition[0] = 0;
        mMovement.mPosition[1] = 0;
        mMovement.mPosition[2] = 0;
        mFleeState = FleeState_None;
        mFleeDest = ESM::Pathgrid::Point(0, 0, 0);
        mFleeDestTimer = 0.0f;
        mFleeStuckTimer = 0.0f;
        mFleeHasLastPos = false;
        mFleeHasFailedDest = false;
    }

    float projectileLeadTime(float speed, float perpendicularSpeed, float radialSpeed, float distance, float projection)
    {
        const float forwardSquared = speed * speed - perpendicularSpeed * perpendicularSpeed;
        if (!(forwardSquared > 0.f))
            return 0.f;
        const float closingSpeed = std::sqrt(forwardSquared) - radialSpeed;
        if (!(closingSpeed > 1e-3f))
            return 0.f;

        // Roundoff can put the projection just beyond the target distance.
        const float offset = std::sqrt(std::max(0.f, distance * distance - projection * projection));
        const float time = offset / closingSpeed;
        return std::isfinite(time) ? time : 0.f;
    }

    bool AiCombatStorage::isFleeing() const
    {
        return mFleeState != FleeState_None;
    }
}

namespace
{

    std::string_view chooseBestAttack(const ESM::Weapon* weapon)
    {
        if (weapon != nullptr)
        {
            // the more damage attackType deals the more probability it has
            int slash = (weapon->mData.mSlash[0] + weapon->mData.mSlash[1]) / 2;
            int chop = (weapon->mData.mChop[0] + weapon->mData.mChop[1]) / 2;
            int thrust = (weapon->mData.mThrust[0] + weapon->mData.mThrust[1]) / 2;

            auto& prng = MWBase::Environment::get().getWorld()->getPrng();
            const float roll = Misc::Rng::rollClosedProbability(prng) * static_cast<float>(slash + chop + thrust);
            if (roll <= static_cast<float>(slash))
                return "slash";
            else if (roll <= static_cast<float>(slash + thrust))
                return "thrust";
            else
                return "chop";
        }
        return MWMechanics::CharacterController::getRandomAttackType();
    }

    osg::Vec3f AimDirToMovingTarget(const MWWorld::Ptr& actor, const MWWorld::Ptr& target,
        const osg::Vec3f& vLastTargetPos, float duration, ESM::RefId weapType, float strength, bool archer)
    {
        float projSpeed;
        const MWWorld::Store<ESM::GameSetting>& gmst
            = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();

        // get projectile speed (depending on weapon type)
        const bool missile = !weapType.empty();
        const bool thrown = missile && MWMechanics::getWeaponType(weapType)->mWeaponClass == ESM::WeaponType::Thrown;
        const float effectiveStrength
            = (weapType == ESM::WeaponType::MarksmanCrossbow || strength <= 0.f) ? 1.f : strength;
        if (thrown)
            projSpeed = MWMechanics::getProjectileLaunchSpeed(true, effectiveStrength);
        else if (missile)
            projSpeed = MWMechanics::getProjectileLaunchSpeed(false, effectiveStrength);
        else // weapType is empty ==> it's a target spell projectile
        {
            projSpeed = gmst.find("fTargetSpellMaxSpeed")->mValue.getFloat();
        }
        const bool underwaterMissile = missile && MWMechanics::physicalProjectiles()
            && MWBase::Environment::get().getWorld()->isUnderwater(MWWorld::ConstPtr(actor), 0.75f);
        if (underwaterMissile)
            projSpeed *= MWPhysics::getProjectileWaterProfile(thrown).mLaunchSpeedScale;

        // idea: perpendicular to dir to target speed components of target move vector and projectile vector should be
        // the same

        osg::Vec3f vTargetPos = target.getRefData().getPosition().asVec3();
        osg::Vec3f vDirToTarget = MWBase::Environment::get().getWorld()->aimToTarget(actor, target, true);
        float distToTarget = vDirToTarget.length();

        osg::Vec3f vTargetMoveDir = vTargetPos - vLastTargetPos;
        vTargetMoveDir /= duration; // |vTargetMoveDir| is target real speed in units/sec now

        if (missile && MWMechanics::physicalProjectiles()
            && (underwaterMissile || MWBase::Environment::get().getWorld()->isUnderwater(MWWorld::ConstPtr(target), 0.75f)))
        {
            const float gravity = MWMechanics::getProjectileGravity();
            // The first AI tick has no previous target sample.
            if (vLastTargetPos.length2() == 0.f)
                vTargetMoveDir.set(0.f, 0.f, 0.f);
            auto aim = vDirToTarget;
            for (int i = 0; i < 2; ++i)
            {
                const auto prediction = MWBase::Environment::get().getWorld()->predictProjectileInWater(
                    actor, aim, projSpeed, gravity, thrown);
                aim = vDirToTarget + vTargetMoveDir * prediction.mFlightTime;
                aim.z() += prediction.mDrop;
            }
            return aim;
        }

        if (archer && projSpeed > 0.f)
        {
            // The perpendicular distance vanishes for a target retreating
            // straight down the shot line. Solve flight time using the full
            // displacement, including the target's radial motion and fall
            // compensation. Leave the existing underwater predictor above.
            const float gravity = MWMechanics::physicalProjectiles() ? MWMechanics::getProjectileGravity() : 0.f;
            const float direct = distToTarget / projSpeed;
            float flight = direct;
            auto aim = vDirToTarget;
            for (int i = 0; i < 4; ++i)
            {
                aim = vDirToTarget + vTargetMoveDir * flight;
                aim.z() += .5f * gravity * flight * flight;
                // Unreachable trajectories must not produce an unbounded lead.
                flight = std::min(aim.length() / projSpeed, 2.f * direct);
            }
            return aim;
        }

        osg::Vec3f vPerpToDir = vDirToTarget ^ osg::Vec3f(0, 0, 1); // cross product

        vPerpToDir.normalize();
        osg::Vec3f vDirToTargetNormalized = vDirToTarget;
        vDirToTargetNormalized.normalize();

        // dot product
        float velPerp = vTargetMoveDir * vPerpToDir;
        float velDir = vTargetMoveDir * vDirToTargetNormalized;

        osg::Vec3f vTargetMoveDirNormalized = vTargetMoveDir;
        vTargetMoveDirNormalized.normalize();
        const float tCollision = MWMechanics::projectileLeadTime(
            projSpeed, velPerp, velDir, distToTarget, vDirToTarget * vTargetMoveDirNormalized);

        osg::Vec3f aim = vDirToTarget + vTargetMoveDir * tCollision;
        if (missile && MWMechanics::physicalProjectiles() && projSpeed > 0.f)
        {
            // Aim above the target by the drop over the flight. The flight time is taken along the aim line,
            // which is close enough at the angles a bow is used at.
            const float flight = aim.length() / projSpeed;
            const float gravity = MWMechanics::getProjectileGravity();
            aim.z() += 0.5f * gravity * flight * flight;
        }
        return aim;
    }

}
