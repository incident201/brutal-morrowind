/*
 * OpenMW - The completely unofficial reimplementation of Morrowind
 *
 * This file (character.cpp) is part of the OpenMW package.
 *
 * OpenMW is distributed as free software: you can redistribute it
 * and/or modify it under the terms of the GNU General Public License
 * version 3, as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * version 3 along with this program. If not, see
 * https://www.gnu.org/licenses/ .
 */

#include "character.hpp"

#include "brutalfootsteps.hpp"

#include "../mwphysics/creaturerig.hpp"
#include "../mwmechanics/brutaloptions.hpp"
#include "../mwphysics/playerkinetics.hpp"

#include <array>
#include <unordered_set>
#include <utility>

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/esm/records.hpp>
#include <components/misc/mathutil.hpp>
#include <components/misc/resourcehelpers.hpp>
#include <components/misc/rng.hpp>
#include <components/misc/strings/algorithm.hpp>
#include <components/misc/strings/conversion.hpp>

#include <components/settings/values.hpp>

#include <components/sceneutil/positionattitudetransform.hpp>

#include "../mwrender/animation.hpp"
#include "../mwrender/brutalblood.hpp"
#include "../mwrender/camera.hpp"
#include "../mwrender/npcanimation.hpp"
#include "../mwrender/projectilemodel.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/soundmanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwphysics/raycasting.hpp"

#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/inventorystore.hpp"
#include "../mwworld/player.hpp"
#include "../mwworld/spellcaststate.hpp"

#include "actorutil.hpp"
#include "archertactics.hpp"
#include "aicombataction.hpp"
#include "combat.hpp"
#include "creaturestats.hpp"
#include "meleeocclusion.hpp"
#include "movement.hpp"
#include "npcstats.hpp"
#include "security.hpp"
#include "spellcasting.hpp"
#include "npcpairedcombat.hpp"
#include "weapontype.hpp"

namespace
{
    const std::string sGroundFinisher = "brutal_ground_finisher";
    const std::string sBackstabIn = "brutal_backstab_in";
    const std::string sBackstabIdle = "brutal_backstab_idle";
    const std::string sBackstabCancel = "brutal_backstab_cancel";
    const std::string sBackstabOut = "brutal_backstab_out";
    const std::string sBackstabVictim = "brutal_backstabbed";
    const std::string sImpaleSword = "brutal_impale_sword";
    const std::string sDaggerThrow = "brutal_dagger_throw";
    const std::string sDieImpaled = "brutal_die_impaled";
    const std::string sDieDaggersFront = "brutal_die_daggers_front";
    constexpr std::string_view sBowKick = "brutal_npc_bow_kick";
    constexpr std::string_view sCrossbowKick = "brutal_npc_crossbow_kick";

    std::string_view rangedSearchGroup(const ESM::RefId& type)
    {
        if (type == ESM::WeaponType::MarksmanCrossbow)
            return "brutal_crossbow_search";
        if (type == ESM::WeaponType::MarksmanThrown)
            return "brutal_throw_search";
        return "brutal_bow_search";
    }

    const std::string sSwordWipe = "brutal_sword_wipe";

    struct BrutalNpcWaypoint
    {
        float t;
        float x;
        float y;
    };

    std::string_view brutalNpcActionGroupName(MWMechanics::BrutalNpcAction action)
    {
        using A = MWMechanics::BrutalNpcAction;
        switch (action)
        {
            case A::DodgeLeft: return "brutal_npc_dodge_left";
            case A::DodgeRight: return "brutal_npc_dodge_right";
            case A::DodgeBackSmall: return "brutal_npc_dodge_back_small";
            case A::DodgeBackMedium: return "brutal_npc_dodge_back_medium";
            case A::DodgeStrikeLeft: return "brutal_npc_dodgestrike_left";
            case A::DodgeStrikeRight: return "brutal_npc_dodgestrike_right";
            case A::ShieldBash: return "brutal_npc_bash";
            case A::MeleeKick: return "brutal_npc_kick";
            case A::Shove: return "brutal_npc_shove";
            case A::ShoulderBash: return "brutal_npc_shoulder_bash";
            case A::BlockAttack: return "brutal_npc_block_attack";
            case A::AttackRight: return "brutal_npc_attack_right";
            case A::AttackFast: return "brutal_npc_attack_fast";
            case A::AttackJump: return "brutal_npc_attack_jump";
            case A::AttackForward: return "brutal_npc_attack_forward";
            case A::AttackLong: return "brutal_npc_attack_long";
            case A::WeaponCheck: return "brutal_npc_weapon_check";
            case A::WeaponCounter: return "brutal_npc_weapon_counter";
            case A::RetreatThrust: return "brutal_npc_retreat_thrust";
            case A::KickSwing: return "brutal_npc_kick_swing";
            case A::None: default: return {};
        }
    }

    struct BrutalNpcStrikeParams
    {
        float mStrength = -1.f;
        float mExtraPush = 0.f;
    };

    BrutalNpcStrikeParams brutalNpcActionStrikeParams(MWMechanics::BrutalNpcAction action, bool secondStroke = false)
    {
        using A = MWMechanics::BrutalNpcAction;
        switch (action)
        {
            case A::AttackFast: return { secondStroke ? 0.55f : 0.50f, 0.f };
            case A::AttackJump: return { 1.f, 0.f };
            case A::AttackLong:
            case A::AttackForward: return { 0.90f, 0.f };
            case A::WeaponCounter: return { 0.85f, 0.f };
            case A::RetreatThrust: return { 0.66f, 0.f };
            case A::BlockAttack: return { 0.90f, 150.f };
            case A::DodgeStrikeLeft:
            case A::DodgeStrikeRight:
            case A::AttackRight: return { 0.80f, 0.f };
            case A::KickSwing: return { 0.78f, 0.f };
            default: return {};
        }
    }

    // Piecewise-linear horizontal travel curves derived from Dark Messiah's
    // npc_guard_combat_animations.mdl mstudiomovement_t (converted to Morrowind
    // local X=right, Y=forward via DmInch = 1.8426555, scaled to ~75-80% for
    // Morrowind interiors). Zero i-frames: evasion relies strictly on real movement.
    osg::Vec2f sampleBrutalNpcActionPos(MWMechanics::BrutalNpcAction action, float time)
    {
        using A = MWMechanics::BrutalNpcAction;
        auto sample = [time](const BrutalNpcWaypoint* pts, std::size_t count, float scale) -> osg::Vec2f {
            if (count == 0 || time <= pts[0].t)
                return { 0.f, 0.f };
            for (std::size_t i = 1; i < count; ++i)
            {
                if (time <= pts[i].t)
                {
                    const float span = std::max(1e-4f, pts[i].t - pts[i - 1].t);
                    const float u = std::clamp((time - pts[i - 1].t) / span, 0.f, 1.f);
                    return {
                        (pts[i - 1].x + (pts[i].x - pts[i - 1].x) * u) * scale,
                        (pts[i - 1].y + (pts[i].y - pts[i - 1].y) * u) * scale
                    };
                }
            }
            return { pts[count - 1].x * scale, pts[count - 1].y * scale };
        };
        // Front-loaded athletic burst on dodges so an NPC physically exits a
        // player kick/swing cone within 0.35s with ZERO i-frames, then plants feet cleanly.
        static constexpr BrutalNpcWaypoint kDodgeLeft[] = {
            { 0.f, 0.f, 0.f }, { 0.140f, -40.0f, 0.f }, { 0.280f, -72.0f, 0.f },
            { 0.420f, -84.0f, 0.f }, { 0.620f, -86.0f, 0.f }, { 0.833f, -86.0f, 0.f }
        };
        static constexpr BrutalNpcWaypoint kDodgeRight[] = {
            { 0.f, 0.f, 0.f }, { 0.140f, 40.0f, 0.f }, { 0.280f, 72.0f, 0.f },
            { 0.420f, 84.0f, 0.f }, { 0.650f, 86.0f, 0.f }, { 0.917f, 86.0f, 0.f }
        };
        static constexpr BrutalNpcWaypoint kDodgeBackSmall[] = {
            { 0.f, 0.f, 0.f }, { 0.160f, 0.f, -38.0f }, { 0.320f, 0.f, -66.0f },
            { 0.550f, 0.f, -74.0f }, { 0.833f, 0.f, -74.0f }
        };
        static constexpr BrutalNpcWaypoint kDodgeBackMedium[] = {
            { 0.f, 0.f, 0.f }, { 0.167f, 0.f, -54.0f }, { 0.333f, 0.f, -102.0f },
            { 0.500f, 0.f, -118.0f }, { 0.700f, 0.f, -124.0f }, { 0.958f, 0.f, -124.0f }
        };
        static constexpr BrutalNpcWaypoint kDodgeStrikeLeft[] = {
            { 0.f, 0.f, 0.f }, { 0.160f, -44.0f, 0.f }, { 0.320f, -76.0f, 4.0f },
            { 0.550f, -82.0f, 12.0f }, { 0.850f, -76.0f, 26.0f },
            { 1.150f, -66.0f, 52.0f }, { 1.500f, -64.0f, 58.0f }, { 1.917f, -62.0f, 60.0f }
        };
        static constexpr BrutalNpcWaypoint kDodgeStrikeRight[] = {
            { 0.f, 0.f, 0.f }, { 0.160f, 44.0f, 0.f }, { 0.320f, 76.0f, 4.0f },
            { 0.550f, 82.0f, 12.0f }, { 0.850f, 76.0f, 26.0f },
            { 1.200f, 66.0f, 54.0f }, { 1.650f, 64.0f, 62.0f }, { 2.083f, 62.0f, 64.0f }
        };
        static constexpr BrutalNpcWaypoint kShieldBash[] = {
            { 0.f, 0.f, 0.f }, { 0.500f, 0.8f, 28.0f }, { 1.000f, -4.6f, 52.3f },
            { 1.500f, 0.0f, 55.3f }
        };
        static constexpr BrutalNpcWaypoint kMeleeKick[] = {
            { 0.f, 0.f, 0.f }, { 0.450f, 0.f, 28.0f }, { 0.850f, 0.f, 28.0f },
            { 1.375f, 0.f, 22.0f }
        };
        // The palm shove compensates for this step in npc_shoves.py.
        static constexpr BrutalNpcWaypoint kShove[] = {
            { 0.14f, 0.f, 0.f }, { .25f, 0.f, 7.36f }, { .36f, 0.f, 16.f }
        };
        // Close the gap during the split step. The left foot lands at .35
        // and stays put through impact, even if proximity cut the step short.
        static constexpr BrutalNpcWaypoint kShoulder[] = {
            { .18f, 0.f, 0.f }, { .22f, 0.f, 4.f }, { .30f, 0.f, 24.f }, { .35f, 0.f, 28.f }
        };
        static constexpr BrutalNpcWaypoint kBlockAttack[] = {
            { 0.f, 0.f, 0.f }, { 0.292f, 4.1f, -12.0f }, { 0.583f, 5.2f, -11.2f },
            { 0.875f, -1.7f, 27.0f }, { 1.167f, -4.9f, 58.8f }, { 1.458f, -2.3f, 66.5f },
            { 1.833f, 0.0f, 92.1f }
        };
        static constexpr BrutalNpcWaypoint kAttackRight[] = {
            { 0.f, 0.f, 0.f }, { 0.417f, 0.f, -8.0f }, { 0.833f, 0.f, 51.6f },
            { 1.250f, 0.f, 69.8f }, { 1.667f, 0.f, 92.1f }
        };
        static constexpr BrutalNpcWaypoint kAttackFast[] = {
            { 0.f, 0.f, 0.f }, { 0.458f, 0.f, 23.5f }, { 0.917f, 0.f, 45.9f },
            { 1.375f, 0.f, 80.0f }, { 1.833f, 0.f, 96.4f }, { 1.917f, 0.f, 100.7f }
        };
        static constexpr BrutalNpcWaypoint kRetreatThrust[] = {
            { 0.f, 0.f, 0.f }, { .15f, 0.f, -11.f }, { .34f, 0.f, -37.f },
            { .52f, 0.f, -42.f }, { .88f, 0.f, -48.f }
        };
        static constexpr BrutalNpcWaypoint kKickSwing[] = {
            { 0.f, 0.f, 0.f }, { .45f, 0.f, 22.f }, { .86f, 0.f, 22.f },
            { 1.11f, 0.f, 32.f }, { 1.34f, 0.f, 58.f }, { 1.55f, 0.f, 62.f }
        };
        switch (action)
        {
            case A::WeaponCheck: return sample(kShieldBash, std::size(kShieldBash), .45f);
            case A::WeaponCounter: return sample(kBlockAttack, std::size(kBlockAttack), .50f);
            case A::RetreatThrust: return sample(kRetreatThrust, std::size(kRetreatThrust), 1.f);
            case A::KickSwing: return sample(kKickSwing, std::size(kKickSwing), 1.f);
            case A::DodgeLeft: return sample(kDodgeLeft, std::size(kDodgeLeft), 1.0f);
            case A::DodgeRight: return sample(kDodgeRight, std::size(kDodgeRight), 1.0f);
            case A::DodgeBackSmall: return sample(kDodgeBackSmall, std::size(kDodgeBackSmall), 1.0f);
            case A::DodgeBackMedium: return sample(kDodgeBackMedium, std::size(kDodgeBackMedium), 1.0f);
            case A::DodgeStrikeLeft: return sample(kDodgeStrikeLeft, std::size(kDodgeStrikeLeft), 1.0f);
            case A::DodgeStrikeRight: return sample(kDodgeStrikeRight, std::size(kDodgeStrikeRight), 1.0f);
            case A::ShieldBash: return sample(kShieldBash, std::size(kShieldBash), 0.80f);
            case A::BlockAttack: return sample(kBlockAttack, std::size(kBlockAttack), 0.75f);
            case A::AttackRight: return sample(kAttackRight, std::size(kAttackRight), 0.65f);
            case A::AttackFast: return sample(kAttackFast, std::size(kAttackFast), 0.75f);
            case A::Shove: return sample(kShove, std::size(kShove), 1.f);
            case A::ShoulderBash: return sample(kShoulder, std::size(kShoulder), 1.f);
            case A::MeleeKick: return sample(kMeleeKick, std::size(kMeleeKick), 0.80f);
            case A::None:
            default:
                return { 0.f, 0.f };
        }
    }

    constexpr int sFinisherGround = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR
        | MWPhysics::Layers::HEIGHTMAP;
    constexpr int sBackstabObstruction = sFinisherGround | MWPhysics::Layers::DYNAMIC_WORLD;

    float backstabBlend(float fraction)
    {
        const float t = std::clamp(fraction, 0.f, 1.f);
        return t * t * (3.f - 2.f * t);
    }

    bool backstabPathClear(const MWBase::World& world, const osg::Vec3f& from, const osg::Vec3f& to,
        const osg::Vec3f& extent, int mask = sBackstabObstruction)
    {
        if ((from - to).length2() < .01f)
            return true;
        const auto* rays = world.getRayCasting();
        const float radius = std::min(extent.x(), extent.y()) * .85f;
        for (float height : { extent.z() * .5f, extent.z() * 1.55f })
        {
            const osg::Vec3f offset(0.f, 0.f, std::max(radius + 2.f, height));
            if (rays->castSphere(from + offset, to + offset, radius, mask).mHit)
                return false;
        }
        return true;
    }

    std::optional<osg::Vec3f> backstabPlacement(const MWBase::World& world, const MWWorld::Ptr& player,
        const MWWorld::Ptr& victim, const osg::Vec3f& forward)
    {
        const osg::Vec3f from = victim.getRefData().getPosition().asVec3();
        const osg::Vec3f extent = world.getHalfExtents(victim);
        // The paired clip brings the bodies inside ordinary movement range.
        // Those larger collision hulls would leave the wrist beyond the neck.
        constexpr float separation = 42.f;
        osg::Vec3f to = player.getRefData().getPosition().asVec3() + forward * separation;
        to.z() = from.z();
        const auto* rays = world.getRayCasting();
        const osg::Vec3f side(forward.y(), -forward.x(), 0.f);
        for (float lateral : { 0.f, -.6f, .6f })
        {
            const osg::Vec3f foot = to + side * (extent.x() * lateral);
            const auto ground = rays->castRay(foot + osg::Vec3f(0.f, 0.f, 12.f),
                foot - osg::Vec3f(0.f, 0.f, 14.f), sFinisherGround);
            if (!ground.mHit || ground.mHitNormal.z() < .7f)
                return std::nullopt;
            if (lateral == 0.f)
                to.z() = ground.mHitPos.z() + 1.f;
        }
        return backstabPathClear(world, from, to, extent) ? std::optional(to) : std::nullopt;
    }

    osg::Vec3f backstabContact(const MWWorld::Ptr& victim, MWRender::NpcAnimation* player, int step,
        osg::Vec3f& outward)
    {
        const auto world = MWBase::Environment::get().getWorld();
        MWPhysics::RayCastingResult hit;
        if (player)
        {
            auto blade = player->getBackstabBlade();
            if (!blade)
                blade = player->getWeaponBladeForBlood();
            if (blade)
            {
                if (world->castRenderingRay(hit, blade->first, blade->second, true, false, false, {}, true)
                    && hit.mHitObject == victim)
                {
                    MWPhysics::RayCastingResult viewHit;
                    const bool covered = world->castRenderingRay(viewHit,
                        osg::Vec3f(world->getCamera()->getPosition()), blade->second, true, false, false, {}, true)
                        && viewHit.mHitObject == victim;
                    Log(Debug::Verbose) << "Brutal backstab blade contact " << step << " on "
                        << victim.getCellRef().getRefId() << ", tip covered=" << covered
                        << ", blade past surface=" << (blade->second - hit.mHitPos).length();
                    outward = hit.mHitNormal;
                    return hit.mHitPos;
                }
            }
        }
        const auto* animation = world->getAnimation(victim);
        const auto neck = animation ? animation->getBoneWorldMatrix("Bip01 Neck") : std::nullopt;
        const auto spine = animation ? animation->getBoneWorldMatrix("Bip01 Spine1") : std::nullopt;
        osg::Vec3f destination = MWMechanics::getMeleeTorsoPosition(victim);
        if (neck && spine)
            destination = step == 1 ? (spine->getTrans() + neck->getTrans()) * .5f : neck->getTrans();
        // The animation key is processed before the scene graph traverses the
        // new blade pose. Find the live body surface when the last sample misses.
        if (world->castRenderingRay(hit, destination + outward * 30.f, destination, true, false, false, {}, true)
            && hit.mHitObject == victim)
        {
            outward = hit.mHitNormal;
            return hit.mHitPos;
        }
        return destination;
    }

    const char* adrenalineVoiceId(const MWWorld::Ptr& victim)
    {
        const ESM::NPC* npc = victim.get<ESM::NPC>()->mBase;
        const std::string race = Misc::StringUtils::lowerCase(npc->mRace.getRefIdString());
        if (race == "orc")
            return "Brutal Impale Voice Orc";
        if (!npc->isMale())
            return "Brutal Impale Voice Female";
        if ((victim.getCellRef().getRefNum().mIndex & 1u) != 0)
            return "Brutal Impale Voice Male B";
        return "Brutal Impale Voice Male";
    }

    std::optional<osg::Vec3f> adrenalineImpalePlacement(const MWBase::World& world, const MWWorld::Ptr& player,
        const MWWorld::Ptr& victim, const osg::Vec3f& forward, float idealDist)
    {
        const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();
        const osg::Vec3f from = victim.getRefData().getPosition().asVec3();
        const osg::Vec3f extent = world.getHalfExtents(victim);
        const auto* rays = world.getRayCasting();
        const osg::Vec3f side(forward.y(), -forward.x(), 0.f);

        auto probePos = [&](osg::Vec3f candidate) -> std::optional<osg::Vec3f> {
            for (float lateral : { 0.f, -.6f, .6f })
            {
                const osg::Vec3f foot = candidate + side * (extent.x() * lateral);
                const auto ground = rays->castRay(foot + osg::Vec3f(0.f, 0.f, 26.f),
                    foot - osg::Vec3f(0.f, 0.f, 28.f), sFinisherGround);
                if (!ground.mHit || ground.mHitNormal.z() < .58f)
                    return std::nullopt;
                if (lateral == 0.f)
                    candidate.z() = ground.mHitPos.z() + 1.f;
            }
            if (!backstabPathClear(world, from, candidate, extent, sFinisherGround))
                return std::nullopt;
            if (!backstabPathClear(world, playerPos, candidate, extent * .55f, sFinisherGround))
                return std::nullopt;
            return candidate;
        };

        for (float dist : { idealDist, idealDist - 12.f, idealDist + 14.f })
        {
            osg::Vec3f candidate = playerPos + forward * std::max(44.f, dist);
            candidate.z() = from.z();
            if (auto placed = probePos(candidate))
                return placed;
        }

        // If a wall blocks sliding backward/forward to idealDist, allow keeping
        // the victim in place when already within safe non-clipping range.
        const osg::Vec3f delta = from - playerPos;
        const float currentDist = std::hypot(delta.x(), delta.y());
        if (currentDist >= 42.f && currentDist <= idealDist + 36.f)
            return probePos(from);
        return std::nullopt;
    }

    std::optional<osg::Vec3f> adrenalineThrowPlacement(const MWBase::World& world, const MWWorld::Ptr& player,
        const MWWorld::Ptr& victim, const osg::Vec3f& forward)
    {
        const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();
        const osg::Vec3f from = victim.getRefData().getPosition().asVec3();
        const osg::Vec3f delta = from - playerPos;
        const float dist = std::hypot(delta.x(), delta.y());
        if (dist >= 64.f)
            return from;
        if (dist < 24.f)
            return std::nullopt;

        const osg::Vec3f extent = world.getHalfExtents(victim);
        const auto* rays = world.getRayCasting();
        const osg::Vec3f side(forward.y(), -forward.x(), 0.f);
        for (float targetDist : { 66.f, 54.f })
        {
            if (targetDist <= dist + 2.f)
                continue;
            osg::Vec3f nudged = playerPos + forward * targetDist;
            nudged.z() = from.z();
            bool groundOk = true;
            for (float lateral : { 0.f, -.55f, .55f })
            {
                const osg::Vec3f foot = nudged + side * (extent.x() * lateral);
                const auto ground = rays->castRay(foot + osg::Vec3f(0.f, 0.f, 26.f),
                    foot - osg::Vec3f(0.f, 0.f, 28.f), sFinisherGround);
                if (!ground.mHit || ground.mHitNormal.z() < .58f)
                {
                    groundOk = false;
                    break;
                }
                if (lateral == 0.f)
                    nudged.z() = ground.mHitPos.z() + 1.f;
            }
            if (groundOk && backstabPathClear(world, from, nudged, extent, sFinisherGround))
                return nudged;
        }
        return from;
    }

    osg::Vec3f adrenalineFinisherContact(const MWWorld::Ptr& victim, std::string_view boneName, osg::Vec3f& outward)
    {
        const auto world = MWBase::Environment::get().getWorld();
        const auto* animation = world->getAnimation(victim);
        osg::Vec3f destination = MWMechanics::getMeleeTorsoPosition(victim);
        if (animation)
        {
            if (const auto bone = animation->getBoneWorldMatrix(boneName))
                destination = bone->getTrans();
        }
        MWPhysics::RayCastingResult hit;
        if (world->castRenderingRay(hit, destination + outward * 32.f, destination, true, false, false, {}, true)
            && hit.mHitObject == victim)
        {
            outward = hit.mHitNormal;
            return hit.mHitPos;
        }
        return destination;
    }

    osg::Matrixf makeFlyingDaggerMatrix(const osg::Vec3f& pos, const osg::Vec3f& dir, float rollAngle, bool backward)
    {
        osg::Vec3f forward = backward ? -dir : dir;
        if (forward.normalize() < 1e-4f)
            forward = osg::Y_AXIS;
        osg::Vec3f right = forward ^ osg::Z_AXIS;
        if (right.normalize() < 1e-4f)
            right = osg::X_AXIS;
        const osg::Vec3f up = right ^ forward;
        const osg::Matrixf basis(right.x(), right.y(), right.z(), 0.f,
            forward.x(), forward.y(), forward.z(), 0.f,
            up.x(), up.y(), up.z(), 0.f,
            0.f, 0.f, 0.f, 1.f);
        return osg::Matrixf::rotate(rollAngle, osg::Y_AXIS) * basis * osg::Matrixf::translate(pos);
    }

    const ESM::RefId wolfRun = ESM::RefId::stringRefId("WolfRun");

    std::string_view getBestAttack(const ESM::Weapon* weapon)
    {
        int slash = weapon->mData.mSlash[0] + weapon->mData.mSlash[1];
        int chop = weapon->mData.mChop[0] + weapon->mData.mChop[1];
        int thrust = weapon->mData.mThrust[0] + weapon->mData.mThrust[1];
        if (slash == chop && slash == thrust)
            return "slash";
        else if (thrust >= chop && thrust >= slash)
            return "thrust";
        else if (slash >= chop && slash >= thrust)
            return "slash";
        else
            return "chop";
    }

    // Converts a movement Run state to its equivalent Walk state, if there is one.
    MWMechanics::CharacterState runStateToWalkState(MWMechanics::CharacterState state)
    {
        using namespace MWMechanics;
        switch (state)
        {
            case CharState_RunForward:
                return CharState_WalkForward;
            case CharState_RunBack:
                return CharState_WalkBack;
            case CharState_RunLeft:
                return CharState_WalkLeft;
            case CharState_RunRight:
                return CharState_WalkRight;
            case CharState_SwimRunForward:
                return CharState_SwimWalkForward;
            case CharState_SwimRunBack:
                return CharState_SwimWalkBack;
            case CharState_SwimRunLeft:
                return CharState_SwimWalkLeft;
            case CharState_SwimRunRight:
                return CharState_SwimWalkRight;
            default:
                return state;
        }
    }

    // Converts a Hit state to its equivalent Death state.
    MWMechanics::CharacterState hitStateToDeathState(MWMechanics::CharacterState state)
    {
        using namespace MWMechanics;
        switch (state)
        {
            case CharState_SwimKnockDown:
                return CharState_SwimDeathKnockDown;
            case CharState_SwimKnockOut:
                return CharState_SwimDeathKnockOut;
            case CharState_KnockDown:
                return CharState_DeathKnockDown;
            case CharState_KnockOut:
                return CharState_DeathKnockOut;
            default:
                return CharState_None;
        }
    }

    // Converts a movement state to its equivalent base animation group as long as it is a movement state.
    std::string_view movementStateToAnimGroup(MWMechanics::CharacterState state)
    {
        using namespace MWMechanics;
        switch (state)
        {
            case CharState_WalkForward:
                return "walkforward";
            case CharState_WalkBack:
                return "walkback";
            case CharState_WalkLeft:
                return "walkleft";
            case CharState_WalkRight:
                return "walkright";

            case CharState_SwimWalkForward:
                return "swimwalkforward";
            case CharState_SwimWalkBack:
                return "swimwalkback";
            case CharState_SwimWalkLeft:
                return "swimwalkleft";
            case CharState_SwimWalkRight:
                return "swimwalkright";

            case CharState_RunForward:
                return "runforward";
            case CharState_RunBack:
                return "runback";
            case CharState_RunLeft:
                return "runleft";
            case CharState_RunRight:
                return "runright";

            case CharState_SwimRunForward:
                return "swimrunforward";
            case CharState_SwimRunBack:
                return "swimrunback";
            case CharState_SwimRunLeft:
                return "swimrunleft";
            case CharState_SwimRunRight:
                return "swimrunright";

            case CharState_SneakForward:
                return "sneakforward";
            case CharState_SneakBack:
                return "sneakback";
            case CharState_SneakLeft:
                return "sneakleft";
            case CharState_SneakRight:
                return "sneakright";

            case CharState_TurnLeft:
                return "turnleft";
            case CharState_TurnRight:
                return "turnright";
            case CharState_SwimTurnLeft:
                return "swimturnleft";
            case CharState_SwimTurnRight:
                return "swimturnright";
            default:
                return {};
        }
    }

    // Converts a death state to its equivalent animation group as long as it is a death state.
    std::string_view deathStateToAnimGroup(MWMechanics::CharacterState state)
    {
        using namespace MWMechanics;
        switch (state)
        {
            case CharState_SwimDeath:
                return "swimdeath";
            case CharState_SwimDeathKnockDown:
                return "swimdeathknockdown";
            case CharState_SwimDeathKnockOut:
                return "swimdeathknockout";
            case CharState_DeathKnockDown:
                return "deathknockdown";
            case CharState_DeathKnockOut:
                return "deathknockout";
            case CharState_Death1:
                return "death1";
            case CharState_Death2:
                return "death2";
            case CharState_Death3:
                return "death3";
            case CharState_Death4:
                return "death4";
            case CharState_Death5:
                return "death5";
            default:
                return {};
        }
    }

    // Converts a hit state to its equivalent animation group as long as it is a hit state.
    std::string hitStateToAnimGroup(MWMechanics::CharacterState state)
    {
        using namespace MWMechanics;
        switch (state)
        {
            case CharState_SwimHit:
                return "swimhit";
            case CharState_SwimKnockDown:
                return "swimknockdown";
            case CharState_SwimKnockOut:
                return "swimknockout";

            case CharState_Hit:
                return "hit";
            case CharState_KnockDown:
                return "knockdown";
            case CharState_KnockOut:
                return "knockout";

            case CharState_Block:
                return "shield";

            default:
                return {};
        }
    }

    // Converts an idle state to its equivalent animation group.
    std::string idleStateToAnimGroup(MWMechanics::CharacterState state)
    {
        using namespace MWMechanics;
        switch (state)
        {
            case CharState_IdleSwim:
                return "idleswim";
            case CharState_IdleSneak:
                return "idlesneak";
            case CharState_Idle:
            case CharState_SpecialIdle:
                return "idle";
            default:
                return {};
        }
    }

    MWRender::Animation::AnimPriority getIdlePriority(MWMechanics::CharacterState state)
    {
        using namespace MWMechanics;
        MWRender::Animation::AnimPriority priority(Priority_Default);
        switch (state)
        {
            case CharState_IdleSwim:
                return Priority_SwimIdle;
            case CharState_IdleSneak:
                priority[MWRender::BoneGroup_LowerBody] = Priority_SneakIdleLowerBody;
                [[fallthrough]];
            default:
                return priority;
        }
    }

    float getFallDamage(const MWWorld::Ptr& ptr, float fallHeight)
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::Store<ESM::GameSetting>& store = world->getStore().get<ESM::GameSetting>();

        const float fallDistanceMin = store.find("fFallDamageDistanceMin")->mValue.getFloat();

        if (fallHeight >= fallDistanceMin)
        {
            const float acrobaticsSkill = static_cast<float>(ptr.getClass().getSkill(ptr, ESM::Skill::Acrobatics));
            const float jumpSpellBonus = ptr.getClass()
                                             .getCreatureStats(ptr)
                                             .getMagicEffects()
                                             .getOrDefault(ESM::MagicEffect::Jump)
                                             .getMagnitude();
            const float fallAcroBase = store.find("fFallAcroBase")->mValue.getFloat();
            const float fallAcroMult = store.find("fFallAcroMult")->mValue.getFloat();
            const float fallDistanceBase = store.find("fFallDistanceBase")->mValue.getFloat();
            const float fallDistanceMult = store.find("fFallDistanceMult")->mValue.getFloat();

            float x = fallHeight - fallDistanceMin;
            x -= (1.5f * acrobaticsSkill) + jumpSpellBonus;
            x = std::max(0.0f, x);

            float a = fallAcroBase + fallAcroMult * (100 - acrobaticsSkill);
            x = fallDistanceBase + fallDistanceMult * x;
            x *= a;

            return x;
        }
        return 0.f;
    }

}

namespace MWMechanics
{
    namespace
    {
        bool isPlacedCorpse(const MWWorld::Ptr& ptr)
        {
            if (!ptr.getCellRef().getRefNum().hasContentFile()
                || ptr.getClass().getCreatureStats(ptr).getHealth().getBase() != 0.f)
                return false;
            if (ptr.getClass().isNpc())
            {
                const auto* base = ptr.get<ESM::NPC>()->mBase;
                return base->mNpdtType == ESM::NPC::NPC_DEFAULT && base->mNpdt.mHealth == 0;
            }
            return ptr.getType() == ESM::Creature::sRecordId && ptr.get<ESM::Creature>()->mBase->mData.mHealth == 0;
        }

        // Dark Messiah's sword combos, parry and kicks use one-handed melee weapons.
        bool isBrutalOneHanded(ESM::RefId weaponType)
        {
            return weaponType == ESM::WeaponType::ShortBladeOneHand || weaponType == ESM::WeaponType::LongBladeOneHand
                || weaponType == ESM::WeaponType::BluntOneHand || weaponType == ESM::WeaponType::AxeOneHand
                || (brutalStaffWeapon(weaponType) && brutalDmFirstPerson());
        }

        MWRender::Animation::AnimPriority brutalSlidePriority()
        {
            // The authored low body/camera wins over weapon and movement tracks.
            // Arms keep the slide pose at rest, but an ordinary weapon attack can
            // override them without outranking a death or knockdown interruption.
            MWRender::Animation::AnimPriority priority(Priority_Scripted);
            priority[MWRender::BoneGroup_LeftArm] = Priority_Hit;
            priority[MWRender::BoneGroup_RightArm] = Priority_Hit;
            return priority;
        }

        // A combo strike pushes in proportion to its keyvalue impactcoeff, anchored on the shield
        // bash (impactcoeff 2, config.lua bashPushSpeed 300) and capped at the kick's 460.
        // Dark Messiah sets mmplayer_rushattackpushfactor and mmplayer_pushfactor alike (400).
        float brutalComboPush(float impactCoeff)
        {
            return std::min(460.f, impactCoeff * 150.f);
        }

        double brutalSimulationTime()
        {
            return MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
        }
    }

    float calculateRagdollFallDamage(const MWWorld::Ptr& ptr, float height)
    {
        return getFallDamage(ptr, height)*(1.f-.25f*ptr.getClass().getCreatureStats(ptr).getFatigueTerm());
    }

    std::string CharacterController::chooseRandomGroup(const std::string& prefix, int* num) const
    {
        auto& prng = MWBase::Environment::get().getWorld()->getPrng();

        int numAnims = 0;
        while (mAnimation->hasAnimation(prefix + std::to_string(numAnims + 1)))
            ++numAnims;

        int roll = Misc::Rng::rollDice(numAnims, prng) + 1; // [1, numAnims]
        if (num)
            *num = roll;
        return prefix + std::to_string(roll);
    }

    void CharacterController::clearStateAnimation(std::string& anim) const
    {
        if (anim.empty())
            return;
        if (mAnimation)
            mAnimation->disable(anim);
        anim.clear();
    }

    void CharacterController::resetCurrentJumpState()
    {
        clearStateAnimation(mCurrentJump);
        mJumpState = JumpState_None;
    }

    void CharacterController::resetCurrentMovementState()
    {
        clearStateAnimation(mCurrentMovement);
        mMovementState = CharState_None;
        mBrutalSprintRequested = false;
        mMovementAnimationHasMovement = false;
    }

    void CharacterController::resetCurrentIdleState()
    {
        clearStateAnimation(mCurrentIdle);
        clearStateAnimation(mCurrentThrownLeftIdle);
        mIdleState = CharState_None;
    }

    void CharacterController::resetCurrentHitState()
    {
        clearStateAnimation(mCurrentHit);
        mHitState = CharState_None;
    }

    void CharacterController::resetTransientBrutalCombatState(bool resetButton)
    {
        mBrutalStrokeInterrupted = false;
        mReadyToHit = false;
        mAttackVictim = MWWorld::Ptr();
        mAttackSuccess = false;
        mAttackStrength = mAttackWindUp = -1.f;
        mBrutalOffhandType = -1;
        mBrutalOffhandStrength = 0.f;
        mBrutalBowRepeatUntil = -1.;
        mBrutalBowRepeatQueued = mBrutalBowFastDraw = false;
        mBrutalChargedHold = mBrutalGuardCharge = false;
        mBrutalGuardPress = false;
        mBrutalGuardHeld = 0.f;
        mBrutalNeutralAttack = false;
        mBrutalFast = BrutalFast::None;
        mBrutalFastQueued = 0;
        mBrutalFastIndex = 0;
        mBrutalFastHeld = 0.f;
        if (resetButton)
            mBrutalFastButton = false;
        resetBrutalFastContinuation();
        mResetIdleOnAttackEnd = false;
        if (mPtr.getRefData().getCustomData() && mPtr.getClass().isActor())
        {
            auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            stats.mBrutalPowerCounter = {};
            stats.mBrutalSlashRight = false;
            stats.mBrutalSlideAttack = false;
        }
    }

    void CharacterController::resetBrutalGuardAndPairedState()
    {
        mBrutalBlock = BrutalBlock::None;
        mBrutalGuardLatch = {};
        mBrutalPickupItem = {};
        mBrutalPickupGroup.clear();
        mBrutalBowKickTarget = {};
        mBrutalBowKickWeapon = {};
        if (mAnimation)
        {
            mAnimation->disable("brutal_block");
            mAnimation->disable("brutal_parrybreak");
            if (!mBrutalNpcGuardGroup.empty())
                mAnimation->disable(mBrutalNpcGuardGroup);
            if (!mPairedGroup.empty())
                mAnimation->disable(mPairedGroup);
        }
        mBrutalNpcGuardGroup.clear();
        mPairedGroup.clear();
        if (mPtr.getRefData().getCustomData() && mPtr.getClass().isActor())
        {
            auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            stats.mBrutalBlockRequested = stats.mBrutalBlockRaised = stats.mBrutalBlockImpact = stats.mBrutalParry = false;
            stats.mBrutalParryResult = BrutalParry_None;
            stats.mBrutalNpcGuardRequested = false;
            stats.mBrutalBlockAttackBracing = false;
            stats.mBrutalGuardUntil = 0.0;
            stats.mBrutalPickupPhase = 0;
            stats.mBrutalPickupTarget = {};
        }
    }

    void CharacterController::reattachCrossbowBoltIfReloading() const
    {
        if (!mAnimation || mWeaponTypeId != ESM::WeaponType::MarksmanCrossbow
            || mUpperBodyState != UpperBodyState::AttackEnd || !mPtr.getClass().hasInventoryStore(mPtr))
            return;
        const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto ammo = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
        const auto ammoType = getWeaponType(ESM::WeaponType::MarksmanCrossbow)->mAmmoType;
        if (ammo != inv.end() && ammo->getType() == ESM::Weapon::sRecordId
            && ammo->get<ESM::Weapon>()->mBase->mData.mType == ammoType)
            mAnimation->attachArrow();
    }

    void CharacterController::resetCurrentWeaponState()
    {
        finalizeMeleeStroke(true);
        cancelBrutalCombo();
        cancelBrutalWeaponWipe();
        cancelGroundFinisher();
        cancelBackstab(false);
        cancelAdrenalineFinisher();
        clearStateAnimation(mCurrentWeapon);
        mUpperBodyState = UpperBodyState::None;
        resetTransientBrutalCombatState(false);
    }

    void CharacterController::cancelBrutalActionsForFormChange()
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        stats.mBrutalPowerCounter = {};
        finalizeMeleeStroke(true);
        const bool hadBrutalMotion = stats.mBrutalSlidePhase != 0 || stats.mBrutalSliding || stats.mBrutalRushing;
        cancelGroundFinisher();
        cancelBackstab(false);
        cancelAdrenalineFinisher();
        cancelBrutalSlide();
        cancelBrutalCombo();
        cancelBrutalWeaponWipe();
        cancelBrutalNpcAction();
        cancelBrutalPlayerKick();
        cancelAttackForKick();
        if (mAnimation)
        {
            for (const char* group : { "brutal_kick", "brutal_kick1h", "brutal_kick1h_low",
                     "brutal_shieldbash", "brutal_block", "brutal_parrybreak", "shield" })
                mAnimation->disable(group);
        }
        mBrutalBlock = BrutalBlock::None;
        mBrutalChargedHold = mBrutalGuardCharge = false;
        mBrutalGuardPress = false;
        mBrutalGuardHeld = 0.f;
        mBrutalFast = BrutalFast::None;
        mBrutalFastQueued = 0;
        mBrutalFastIndex = 0;
        mBrutalFastButton = false;
        mBrutalFastHeld = 0.f;
        resetBrutalFastContinuation();
        stats.mBrutalBlockRequested = stats.mBrutalBlockRaised = stats.mBrutalBlockImpact = stats.mBrutalParry = false;
        stats.mBrutalParryResult = BrutalParry_None;
        stats.mPowerStrike = {};
        stats.mBrutalComboMultiplier = 1.f;
        stats.mBrutalFastStrike = false;
        stats.mBrutalOffhandStrike = false;
        stats.mBrutalSlideAttack = false;
        stats.mBrutalSlashRight = false;
        stats.mBrutalRushing = false;
        stats.mBrutalRushStrike = false;
        stats.mBrutalFallStrike = false;
        if (hadBrutalMotion && mPtr == getPlayer())
            MWBase::Environment::get().getWorld()->clearActorExternalVelocity(mPtr);
    }

    void CharacterController::resetCurrentDeathState()
    {
        clearStateAnimation(mCurrentDeath);
        mDeathState = CharState_None;
    }

    // An exhausted actor (fatigue below zero) slumps into a living ragdoll instead of
    // Morrowind's knockout clip, and stays down until its fatigue recovers
    // (PhysicsSystem holds the recovery). True while the ragdoll owns the body.
    bool CharacterController::collapseIntoRagdoll(bool swimming)
    {
        if (!mPtr.getClass().isNpc() || swimming || !Settings::game().mBrutalEnabled
            || !Settings::game().mBrutalRagdoll)
            return false;
        if (mAnimation->isRagdollPose())
            return true;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
            return false;
        if (mPtr == getPlayer())
        {
            if (MWBase::Environment::get().getWorld()->isFlying(mPtr)
                || mPtr.getClass().getNpcStats(mPtr).isWerewolf())
                return false;
            cancelAttackForKick();
            cancelBrutalSlide();
        }
        // A slight forward slump: the legs give way under the actor's own weight.
        const float yaw = mPtr.getRefData().getPosition().rot[2];
        const osg::Vec3f slump(std::sin(yaw), std::cos(yaw), 0.f);
        return MWBase::Environment::get().getWorld()->applyNpcKick(mPtr, slump * 60.f, MWWorld::Ptr(), true);
    }

    void CharacterController::finishPlayerKnockdownRecovery()
    {
        if (mPtr != getPlayer() || !mAnimation || mAnimation->isRagdollPose())
            return;
        auto* playerAnim = dynamic_cast<MWRender::NpcAnimation*>(mAnimation);
        if (!playerAnim || !playerAnim->hasPlayerDeathView())
            return;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead())
            return;
        const auto world = MWBase::Environment::get().getWorld();
        auto* camera = world->getCamera();
        const float targetYaw = (camera && camera->getPlayerKnockdownTargetYaw())
            ? *camera->getPlayerKnockdownTargetYaw()
            : mPtr.getRefData().getPosition().rot[2];
        stats.setKnockedDown(false);
        stats.setHitRecovery(false);
        if (mHitState != CharState_None)
        {
            clearStateAnimation(mCurrentHit);
            mHitState = CharState_None;
            mCurrentHit.clear();
        }
        world->rotateObject(mPtr, osg::Vec3f(0.f, 0.f, targetYaw));
        if (camera)
            camera->endPlayerKnockdownView();
        playerAnim->restorePlayerDeathView(true);
        if (camera)
            camera->processViewChange();
        auto& movementSettings = mPtr.getClass().getMovementSettings(mPtr);
        movementSettings.mPosition[0] = movementSettings.mPosition[1] = movementSettings.mPosition[2] = 0.f;
        movementSettings.mRotation[0] = movementSettings.mRotation[1] = movementSettings.mRotation[2] = 0.f;
        forceStateUpdate();
    }

    void CharacterController::refreshHitRecoilAnims()
    {
        auto& charClass = mPtr.getClass();
        if (!charClass.isActor())
            return;
        const auto world = MWBase::Environment::get().getWorld();
        auto& stats = charClass.getCreatureStats(mPtr);
        bool knockout = stats.getFatigue().getCurrent() < 0 || stats.getFatigue().getBase() == 0;
        bool recovery = stats.getHitRecovery();
        bool knockdown = stats.getKnockedDown();
        stats.mBrutalHitReaction.observe(recovery || knockdown || knockout || isRecovery(),
            isBrutalMeleeAttackActive(), brutalSimulationTime());
        bool block = stats.getBlock() && !knockout && !recovery && !knockdown
            && !isBrutalNpcActionActive();
        bool isSwimming = world->isSwimming(mPtr);

        stats.setBlock(false);

        if (mPtr == getPlayer() && mHitState == CharState_Block && block)
        {
            mHitState = CharState_None;
            resetCurrentIdleState();
        }

        if (!usesNpcMeleeRig() && mUpperBodyState > UpperBodyState::WeaponEquipped)
        {
            recovery = false;
            stats.setHitRecovery(false);
        }

        if (mHitState != CharState_None)
        {
            if (!mAnimation->isPlaying(mCurrentHit))
            {
                if (isKnockedOut() && mCurrentHit.empty() && knockout)
                    return;

                mHitState = CharState_None;
                mCurrentHit.clear();
                stats.setKnockedDown(false);
                stats.setHitRecovery(false);
                stats.mBrutalHitReaction.observe(false, isBrutalMeleeAttackActive(), brutalSimulationTime());
                resetCurrentIdleState();
            }
            else if (isKnockedOut())
                mAnimation->setLoopingEnabled(mCurrentHit, knockout);
            return;
        }

        if (!knockout && !knockdown && !recovery && !block)
            return;

        if (mPtr == getPlayer())
        {
            // Switching from first-person arms to the full body rebuilds the
            // model and re-enters this function. Do not start a second fall
            // before the arm pose and off-hand mount have been transferred.
            // A new exhaustion during the stand-up can still interrupt it.
            const auto* playerAnim = dynamic_cast<const MWRender::NpcAnimation*>(mAnimation);
            const auto* camera = world->getCamera();
            const bool interruptRecovery = knockout && camera && camera->getPlayerKnockdownTargetYaw();
            if (mAnimation->isRagdollPose()
                || (playerAnim && playerAnim->hasPlayerDeathView() && !interruptRecovery))
                return;
        }

        if ((knockout || (mPtr == getPlayer() && knockdown)) && collapseIntoRagdoll(isSwimming))
            return;

        MWRender::Animation::AnimPriority priority(Priority_Knockdown);
        std::string_view startKey = "start";
        std::string_view stopKey = "stop";
        if (knockout)
        {
            mHitState = isSwimming ? CharState_SwimKnockOut : CharState_KnockOut;
            stats.setKnockedDown(true);
        }
        else if (knockdown)
        {
            mHitState = isSwimming ? CharState_SwimKnockDown : CharState_KnockDown;
        }
        else if (recovery)
        {
            mHitState = isSwimming ? CharState_SwimHit : CharState_Hit;
            priority = Priority_Hit;
        }
        else if (block)
        {
            mHitState = CharState_Block;
            priority = Priority_Hit;
            priority[MWRender::BoneGroup_LeftArm] = Priority_Block;
            priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
            startKey = "block start";
            stopKey = "block stop";
        }

        mCurrentHit = hitStateToAnimGroup(mHitState);

        if (isRecovery())
        {
            mCurrentHit = chooseRandomGroup(mCurrentHit);
            if (mHitState == CharState_SwimHit && !mAnimation->hasAnimation(mCurrentHit))
                mCurrentHit = chooseRandomGroup(hitStateToAnimGroup(CharState_Hit));
        }

        // Cancel upper body animations
        if (isKnockedOut() || isKnockedDown())
        {
            cancelBrutalNpcAction();
            finalizeMeleeStroke(true);
            if (!mCurrentWeapon.empty())
                mAnimation->disable(mCurrentWeapon);
            if (mUpperBodyState != UpperBodyState::None)
            {
                mUpperBodyState = UpperBodyState::WeaponEquipped;
                if (isWeaponType(mWeaponTypeId))
                    mAnimation->showWeapons(true);
            }
        }

        if (!mAnimation->hasAnimation(mCurrentHit))
        {
            mCurrentHit.clear();
            return;
        }

        // Imported Source small-hit layers explicitly exclude root/leg weights.
        // Preserve the underlying locomotion mask rather than replacing it with
        // an empty or neutral lower-body track. Unmarked vanilla clips keep All.
        playBlendedAnimation(mCurrentHit, priority,
            isUpperBodyRecovery() ? MWRender::BlendMask_UpperBody : MWRender::BlendMask_All,
            true, 1, startKey, stopKey, 0.0f, std::numeric_limits<uint32_t>::max());
    }

    void CharacterController::refreshJumpAnims(JumpingState jump, bool force)
    {
        if (!force && jump == mJumpState)
            return;

        if (jump == JumpState_None)
        {
            if (!mCurrentJump.empty())
                resetCurrentIdleState();
            resetCurrentJumpState();
            return;
        }

        std::string_view weapShortGroup = getWeaponShortGroup(mWeaponTypeId);
        std::string jumpAnimName = "jump";
        jumpAnimName += weapShortGroup;
        MWRender::Animation::BlendMask jumpmask = MWRender::BlendMask_All;
        if (!weapShortGroup.empty() && !mAnimation->hasAnimation(jumpAnimName))
            jumpAnimName = fallbackShortWeaponGroup("jump", &jumpmask);

        if (!mAnimation->hasAnimation(jumpAnimName))
        {
            if (!mCurrentJump.empty())
                resetCurrentIdleState();
            resetCurrentJumpState();
            return;
        }

        bool startAtLoop = (jump == mJumpState);
        mJumpState = jump;
        clearStateAnimation(mCurrentJump);

        mCurrentJump = jumpAnimName;
        if (mJumpState == JumpState_InAir)
            playBlendedAnimation(jumpAnimName, Priority_Jump, jumpmask, false, 1.0f,
                startAtLoop ? "loop start" : "start", "stop", 0.f, std::numeric_limits<uint32_t>::max());
        else if (mJumpState == JumpState_Landing)
            playBlendedAnimation(jumpAnimName, Priority_Jump, jumpmask, true, 1.0f, "loop stop", "stop", 0.0f, 0);
    }

    bool CharacterController::onOpen() const
    {
        if (mPtr.getType() == ESM::Container::sRecordId && mAnimation)
        {
            if (!mAnimation->hasAnimation("containeropen"))
                return true;

            if (mAnimation->isPlaying("containeropen"))
                return false;

            if (mAnimation->isPlaying("containerclose"))
                return false;

            mAnimation->play(
                "containeropen", Priority_Scripted, MWRender::BlendMask_All, false, 1.0f, "start", "stop", 0.f, 0);
            if (mAnimation->isPlaying("containeropen"))
                return false;
        }

        return true;
    }

    void CharacterController::onClose() const
    {
        if (mPtr.getType() == ESM::Container::sRecordId)
        {
            if (!mAnimation || !mAnimation->hasAnimation("containerclose"))
                return;

            float complete, startPoint = 0.f;
            bool animPlaying = mAnimation->getInfo("containeropen", &complete);
            if (animPlaying)
                startPoint = 1.f - complete;

            mAnimation->play("containerclose", Priority_Scripted, MWRender::BlendMask_All, false, 1.0f, "start", "stop",
                startPoint, 0);
        }
    }

    ESM::RefId CharacterController::brutalAnimationWeaponType(ESM::RefId weaponType) const
    {
        // The staff viewmodel set replaces the one-handed group names, like the
        // shield set: every combo, kick and body group keeps its established name.
        if (brutalStaffWeapon(weaponType) && mPtr == getPlayer() && mAnimation && mAnimation->useBrutalStaffSet())
            return ESM::WeaponType::LongBladeOneHand;
        return weaponType;
    }

    std::string_view CharacterController::getWeaponAnimation(ESM::RefId weaponType) const
    {
        weaponType = brutalAnimationWeaponType(weaponType);
        std::string_view weaponGroup = getWeaponType(weaponType)->mLongGroup;
        if (isWeaponOrToolType(weaponType) && !mAnimation->hasAnimation(weaponGroup))
        {
            static const std::string_view oneHandFallback
                = getWeaponType(ESM::WeaponType::LongBladeOneHand)->mLongGroup;
            static const std::string_view twoHandFallback
                = getWeaponType(ESM::WeaponType::LongBladeTwoHand)->mLongGroup;

            const ESM::WeaponType* weapInfo = getWeaponType(weaponType);

            // For real two-handed melee weapons use 2h swords animations as fallback, otherwise use the 1h ones
            if (weapInfo->mFlags & ESM::WeaponType::TwoHanded && weapInfo->mWeaponClass == ESM::WeaponType::Melee)
                weaponGroup = twoHandFallback;
            else
                weaponGroup = oneHandFallback;
        }
        else if (weaponType == ESM::WeaponType::HandToHand && !mPtr.getClass().isBipedal(mPtr))
            return "attack1";

        return weaponGroup;
    }

    std::string_view CharacterController::getWeaponShortGroup(ESM::RefId weaponType) const
    {
        if (weaponType == ESM::WeaponType::HandToHand && !mPtr.getClass().isBipedal(mPtr))
            return {};
        return getWeaponType(brutalAnimationWeaponType(weaponType))->mShortGroup;
    }

    std::string CharacterController::fallbackShortWeaponGroup(
        const std::string& baseGroupName, MWRender::Animation::BlendMask* blendMask) const
    {
        if (!isWeaponOrToolType(mWeaponTypeId))
        {
            if (blendMask != nullptr)
                *blendMask = MWRender::BlendMask_LowerBody;

            return baseGroupName;
        }

        static const std::string_view oneHandFallback = getWeaponShortGroup(ESM::WeaponType::LongBladeOneHand);
        static const std::string_view twoHandFallback = getWeaponShortGroup(ESM::WeaponType::LongBladeTwoHand);

        std::string groupName = baseGroupName;
        const ESM::WeaponType* weapInfo = getWeaponType(mWeaponTypeId);

        // For real two-handed melee weapons use 2h swords animations as fallback, otherwise use the 1h ones
        if (weapInfo->mFlags & ESM::WeaponType::TwoHanded && weapInfo->mWeaponClass == ESM::WeaponType::Melee)
            groupName += twoHandFallback;
        else
            groupName += oneHandFallback;

        // Special case for crossbows - we should apply 1h animations a fallback only for lower body
        if (mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow && blendMask != nullptr)
            *blendMask = MWRender::BlendMask_LowerBody;
        // Dark Messiah first-person bows have no dedicated jump1h/fallback arm clips:
        // keep the bow mounted in the left hand (idlebow) instead of snapping both
        // arms into the 1h sword jump pose.
        else if (mWeaponTypeId == ESM::WeaponType::MarksmanBow && blendMask != nullptr
            && ((mPtr == getPlayer() && brutalDmFirstPerson() && MWBase::Environment::get().getWorld()->isFirstPerson())
                || (mPtr != getPlayer() && mAnimation->hasAnimation("brutal_bow_search")))
            && mAnimation->hasAnimation("idlebow"))
            *blendMask = MWRender::BlendMask_LowerBody;
        // Dark Messiah first-person thrown weapons keep their right-arm ready stance
        // (idle1t) instead of snapping the throwing hand into a 1h sword grip while moving.
        else if (mWeaponTypeId == ESM::WeaponType::MarksmanThrown && blendMask != nullptr && mPtr == getPlayer()
            && brutalDmFirstPerson() && MWBase::Environment::get().getWorld()->isFirstPerson()
            && mAnimation->hasAnimation("idle1t"))
            *blendMask = static_cast<MWRender::Animation::BlendMask>(
                MWRender::BlendMask_LowerBody | MWRender::BlendMask_LeftArm);

        if (!mAnimation->hasAnimation(groupName))
        {
            groupName = baseGroupName;
            if (blendMask != nullptr)
                *blendMask = MWRender::BlendMask_LowerBody;
        }

        return groupName;
    }

    bool CharacterController::usesNpcMeleeRig() const
    {
        return mPtr.getClass().isNpc() || (mAnimation && mAnimation->usesCreatureMelee());
    }

    bool CharacterController::usesCreatureSpecials() const
    {
        return mAnimation && mAnimation->usesCreatureSpecials();
    }

    bool CharacterController::canCreatureSpecialKick() const
    {
        return mAnimation && mAnimation->hasCreatureSpecialCap(MWRender::Animation::CreatureSpecial_Kick);
    }

    bool CharacterController::canCreatureSpecialJump() const
    {
        return mAnimation && mAnimation->hasCreatureSpecialCap(MWRender::Animation::CreatureSpecial_Jump);
    }

    bool CharacterController::canCreatureSpecialGrab() const
    {
        return mAnimation && mAnimation->hasCreatureSpecialCap(MWRender::Animation::CreatureSpecial_Grab);
    }

    bool CharacterController::canCreatureSpecialGuard() const
    {
        return mAnimation && mAnimation->hasCreatureSpecialCap(MWRender::Animation::CreatureSpecial_Guard);
    }

    bool CharacterController::canCreatureSpecialBash() const
    {
        return mAnimation && mAnimation->hasCreatureSpecialCap(MWRender::Animation::CreatureSpecial_Bash);
    }

    bool CharacterController::usesBrutalNpcMeleeMovement() const
    {
        const auto& cls = mPtr.getClass();
        return mPtr != getPlayer() && usesNpcMeleeRig() && Settings::game().mBrutalEnabled
            && Settings::game().mDarkMessiahNpcCombat && cls.getCreatureStats(mPtr).getAiSequence().isInCombat()
            && isWeaponOrToolType(mWeaponTypeId)
            && getWeaponType(mWeaponTypeId)->mWeaponClass == ESM::WeaponType::Melee;
    }

    void CharacterController::refreshMovementAnims(CharacterState movement, bool force)
    {
        if (usesNpcMeleeRig() && mPtr != getPlayer())
        {
            const auto& movementStats = mPtr.getClass().getCreatureStats(mPtr);
            if (mAnimation->setNpcCombatWalking(movementStats.getAiSequence().isInCombat()
                    || (movementStats.mWristWound.active() && !movementStats.isDead())))
                force |= mCurrentMovement.starts_with("walk");
        }
        const bool sprintRequested = (mBrutalSprinting || mBrutalSprintTail) && movement == CharState_RunForward;
        if (movement == mMovementState && !force && sprintRequested == mBrutalSprintRequested)
            return;

        std::string_view movementAnimGroup = movementStateToAnimGroup(movement);

        if (movementAnimGroup.empty())
        {
            if (!mCurrentMovement.empty())
                resetCurrentIdleState();
            resetCurrentMovementState();
            return;
        }
        std::string movementAnimName{ movementAnimGroup };

        mMovementState = movement;
        mBrutalSprintRequested = sprintRequested;
        MWRender::Animation::BlendMask movemask = MWRender::BlendMask_All;

        std::string_view weapShortGroup = getWeaponShortGroup(mWeaponTypeId);

        // Non-biped creatures don't use spellcasting-specific movement animations.
        if (!isWeaponOrToolType(mWeaponTypeId) && !mPtr.getClass().isBipedal(mPtr))
            weapShortGroup = {};

        std::string::size_type swimpos = movementAnimName.find("swim");
        const bool isWerewolf = mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf();
        // Imported DM first-person swim clips are bare-handed strokes. Keep
        // armed, spell, fist, bow, thrown and probe stances when drawn in water.
        const bool bareSwimOnly = swimpos != std::string::npos && !weapShortGroup.empty()
            && !isWerewolf && mPtr == getPlayer() && brutalDmFirstPerson()
            && MWBase::Environment::get().getWorld()->isFirstPerson();
        if (bareSwimOnly || !mAnimation->hasAnimation(movementAnimName))
        {
            if (swimpos != std::string::npos)
            {
                movementAnimName.erase(swimpos, 4);
                swimpos = std::string::npos;
            }
        }

        if (swimpos == std::string::npos && !weapShortGroup.empty())
        {
            std::string weapMovementAnimName;
            // Spellcasting stance turning is a special case
            if (mWeaponTypeId == ESM::WeaponType::Spell && isTurning())
            {
                weapMovementAnimName = weapShortGroup;
                weapMovementAnimName += movementAnimName;
            }
            else
            {
                weapMovementAnimName = movementAnimName;
                weapMovementAnimName += weapShortGroup;
            }

            if (!mAnimation->hasAnimation(weapMovementAnimName))
                weapMovementAnimName = fallbackShortWeaponGroup(movementAnimName, &movemask);

            movementAnimName = std::move(weapMovementAnimName);
        }

        // Dark Messiah's player sprint (@Megasprint_*) replaces the forward run.
        bool sprintAnim = false;
        if (sprintRequested)
        {
            std::string sprint = "brutal_sprint";
            sprint += weapShortGroup;
            // Short blades share the imported one-handed set. Ordinary gait
            // groups already use that fallback; the sprint must use it too.
            if (!mAnimation->hasAnimation(sprint) && mWeaponTypeId == ESM::WeaponType::ShortBladeOneHand)
                sprint = "brutal_sprint1h";
            if (mAnimation->hasAnimation(sprint))
            {
                movementAnimName = std::move(sprint);
                movemask = MWRender::BlendMask_All;
                sprintAnim = true;
            }
        }

        if (!mAnimation->hasAnimation(movementAnimName))
        {
            std::string::size_type runpos = movementAnimName.find("run");
            if (runpos != std::string::npos)
                movementAnimName.replace(runpos, 3, "walk");

            if (!mAnimation->hasAnimation(movementAnimName))
            {
                if (!mCurrentMovement.empty())
                    resetCurrentIdleState();
                resetCurrentMovementState();
                return;
            }
        }

        // Compare the actual playing and next selected sources, including
        // their support-foot contacts. Unknown replacement clips start normally.
        const bool meleeMovement = usesBrutalNpcMeleeMovement();
        const bool npcWalk = meleeMovement
            && ((mAnimation->hasNpcPairedFamily() && movementAnimName.starts_with("walk"))
                || movementAnimName == "walkforward1h" || movementAnimName == "walkback1h"
                || movementAnimName == "walkleft1h" || movementAnimName == "walkright1h");
        const bool oneHandedGait = meleeMovement && movementAnimName.ends_with("1h") && mCurrentMovement.ends_with("1h");
        const bool combatGait = (mAnimation->hasNpcPairedFamily() || oneHandedGait)
            && (movementAnimName.starts_with("walk") || movementAnimName.starts_with("run"))
            && (mCurrentMovement.starts_with("walk") || mCurrentMovement.starts_with("run"));
        const bool carrySwim = !isWerewolf && mPtr == getPlayer() && brutalDmFirstPerson()
            && MWBase::Environment::get().getWorld()->isFirstPerson()
            && mCurrentMovement.starts_with("swim") && movementAnimName.starts_with("swim");
        float startpoint = 0.f;
        if (!mCurrentMovement.empty() && ((!npcWalk && movementAnimName == mCurrentMovement) || carrySwim))
            mAnimation->getInfo(mCurrentMovement, &startpoint);
        else if (npcWalk || combatGait)
            startpoint = mAnimation->getNpcStrideStart(mCurrentMovement, movementAnimName);

        mMovementAnimationHasMovement = true;

        clearStateAnimation(mCurrentMovement);
        mCurrentMovement = std::move(movementAnimName);

        // For non-flying creatures, MW uses the Walk animation to calculate the animation velocity
        // even if we are running. This must be replicated, otherwise the observed speed would differ drastically.
        mAdjustMovementAnimSpeed = true;
        // Imported humanoid combat uses the actual gait's accumulated
        // travel, including different lengths for the walk and run cycles.
        if (mPtr.getClass().getType() == ESM::Creature::sRecordId
            && !(mAnimation->usesCreatureMelee() && meleeMovement
                && (mCurrentMovement.starts_with("walk") || mCurrentMovement.starts_with("run")))
            && !(mPtr.get<ESM::Creature>()->mBase->mFlags & ESM::Creature::Flies))
        {
            CharacterState walkState = runStateToWalkState(mMovementState);
            std::string_view anim = movementStateToAnimGroup(walkState);

            mMovementAnimSpeed = mAnimation->getVelocity(anim);
            if (mMovementAnimSpeed <= 1.0f)
            {
                // Another bug: when using a fallback animation (e.g. RunForward as fallback to SwimRunForward),
                // then the equivalent Walk animation will not use a fallback, and if that animation doesn't exist
                // we will play without any scaling.
                // Makes the speed attribute of most water creatures totally useless.
                // And again, this can not be fixed without patching game data.
                mAdjustMovementAnimSpeed = false;
                mMovementAnimSpeed = 1.f;
            }
        }
        else
        {
            mMovementAnimSpeed = mAnimation->getVelocity(mCurrentMovement);

            if (mMovementAnimSpeed <= 1.0f)
            {
                // The first person anims don't have any velocity to calculate a speed multiplier from.
                // We use the third person velocities instead.
                // FIXME: should be pulled from the actual animation, but it is not presently loaded.
                bool sneaking = mMovementState == CharState_SneakForward || mMovementState == CharState_SneakBack
                    || mMovementState == CharState_SneakLeft || mMovementState == CharState_SneakRight;
                bool swimming = swimpos != std::string::npos;
                mMovementAnimSpeed = swimming ? (isRunning() ? 107.73f : 82.52f)
                                              : (sneaking ? 33.5452f : (isRunning() ? 222.857f : 154.064f));
                mMovementAnimationHasMovement = false;
                const auto& cls = mPtr.getClass();
                if (mPtr == getPlayer() && Settings::game().mKineticPlayerMovement
                    && (cls.getCreatureStats(mPtr).mBrutalGait != MWPhysics::PlayerKinetics::Gait_Stance
                        || cls.getNormalizedEncumbrance(mPtr) > 1.f || swimming))
                {
                    // Imported Dark Messiah clips play at their authored rate at DM's speeds.
                    namespace K = MWPhysics::PlayerKinetics;
                    mMovementAnimSpeed = swimming ? K::SwimSpeed
                        : sneaking                ? K::SneakSpeed
                        : sprintAnim              ? K::SprintSpeed
                        : isRunning()             ? K::RunSpeed
                                                  : K::WalkSpeed;
                }
            }
        }

        playBlendedAnimation(mCurrentMovement, Priority_Movement, movemask, false, 1.f, "start", "stop", startpoint,
            std::numeric_limits<uint32_t>::max(), true);
    }

    void CharacterController::refreshIdleAnims(CharacterState idle, bool force)
    {
        // FIXME: if one of the below states is close to their last animation frame (i.e. will be disabled in the coming
        // update), the idle animation should be displayed
        if (((mUpperBodyState != UpperBodyState::None && mUpperBodyState != UpperBodyState::WeaponEquipped)
                || mMovementState != CharState_None || !mCurrentHit.empty())
            && !mPtr.getClass().isBipedal(mPtr))
        {
            resetCurrentIdleState();
            return;
        }

        if (!force && idle == mIdleState && (mAnimation->isPlaying(mCurrentIdle) || !mAnimQueue.empty()))
            return;

        mIdleState = idle;

        std::string idleGroup = idleStateToAnimGroup(mIdleState);
        if (idleGroup.empty())
        {
            resetCurrentIdleState();
            return;
        }

        // Imported first-person melee sets distinguish bare and armed crouch.
        // The common bare clip must not replace stock bows, spells, fists or probes.
        // Imported DM swimming idle is likewise bare-handed only.
        const std::string_view shortGroup = getWeaponShortGroup(mWeaponTypeId);
        const bool isWerewolf = mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf();
        const bool brutalFp = !isWerewolf && mPtr == getPlayer() && brutalDmFirstPerson()
            && MWBase::Environment::get().getWorld()->isFirstPerson();
        const bool importedWeaponSneak = mIdleState == CharState_IdleSneak && brutalFp && !shortGroup.empty();
        const bool importedWeaponSwim = mIdleState == CharState_IdleSwim && brutalFp && !shortGroup.empty();
        bool importedCrouch = false;
        if (importedWeaponSneak && isWeaponOrToolType(mWeaponTypeId) && mWeaponTypeId != ESM::WeaponType::PickProbe)
        {
            const std::string_view suffix = shortGroup == "1h" || shortGroup == "1s" ? "1h"
                : usesBrutalPairedWeapon()                                           ? shortGroup
                                                                                     : "";
            std::string armedSneak = idleGroup;
            armedSneak += suffix;
            if (!suffix.empty() && mAnimation->hasAnimation(armedSneak))
            {
                idleGroup = std::move(armedSneak);
                importedCrouch = true;
            }
        }

        MWRender::Animation::AnimPriority priority = getIdlePriority(mIdleState);
        size_t numLoops = std::numeric_limits<uint32_t>::max();

        // Only play "idleswim" or "idlesneak" if they exist. Otherwise, fallback to
        // "idle"+weapon or "idle".
        bool fallback = mIdleState != CharState_Idle
            && (!mAnimation->hasAnimation(idleGroup) || (importedWeaponSneak && !importedCrouch)
                || importedWeaponSwim);
        if (fallback)
        {
            priority = getIdlePriority(CharState_Idle);
            idleGroup = idleStateToAnimGroup(CharState_Idle);
        }

        if (fallback || mIdleState == CharState_Idle || mIdleState == CharState_SpecialIdle)
        {
            std::string_view weapShortGroup = getWeaponShortGroup(mWeaponTypeId);
            if (!weapShortGroup.empty())
            {
                std::string weapIdleGroup = idleGroup;
                weapIdleGroup += weapShortGroup;
                if (!mAnimation->hasAnimation(weapIdleGroup))
                    weapIdleGroup = fallbackShortWeaponGroup(idleGroup);
                idleGroup = std::move(weapIdleGroup);

                // play until the Loop Stop key 2 to 5 times, then play until the Stop key
                // this replicates original engine behavior for the "Idle1h" 1st-person animation
                auto& prng = MWBase::Environment::get().getWorld()->getPrng();
                numLoops = 1 + Misc::Rng::rollDice(4, prng);
            }
        }

        if (!mAnimation->hasAnimation(idleGroup))
        {
            resetCurrentIdleState();
            return;
        }

        float startPoint = 0.f;
        // There is no need to restart anim if the new and old anims are the same.
        // Just update the number of loops.
        if (mCurrentIdle == idleGroup)
            mAnimation->getInfo(mCurrentIdle, &startPoint);

        clearStateAnimation(mCurrentIdle);
        // Imported thrown clips animate only the right arm. Keep a separate
        // shield idle on the left, rather than inheriting a previous weapon's
        // pose (or the rebuilt skeleton's rest pose after an inventory pause).
        bool thrownShield = false;
        if (mPtr == getPlayer() && brutalDmFirstPerson()
            && MWBase::Environment::get().getWorld()->isFirstPerson()
            && getWeaponType(mWeaponTypeId)->mWeaponClass == ESM::WeaponType::Thrown)
        {
            const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
            const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            thrownShield = left != inventory.end() && left->getType() == ESM::Armor::sRecordId
                && mAnimation->hasAnimation("idle1h");
        }
        if (thrownShield)
        {
            if (mCurrentThrownLeftIdle.empty() || !mAnimation->isPlaying(mCurrentThrownLeftIdle))
            {
                mCurrentThrownLeftIdle = "idle1h";
                MWRender::Animation::AnimPriority leftPriority(Priority_Default);
                leftPriority[MWRender::BoneGroup_LeftArm] = Priority_WeaponLowerBody;
                playBlendedAnimation(mCurrentThrownLeftIdle, leftPriority, MWRender::BlendMask_LeftArm,
                    false, 1.f, "start", "stop", 0.f, std::numeric_limits<uint32_t>::max(), true);
            }
        }
        else
            clearStateAnimation(mCurrentThrownLeftIdle);

        mCurrentIdle = std::move(idleGroup);
        playBlendedAnimation(mCurrentIdle, priority, MWRender::BlendMask_All, false, 1.0f, "start", "stop", startPoint,
            static_cast<uint32_t>(numLoops), true);
    }

    void CharacterController::refreshCurrentAnims(
        CharacterState idle, CharacterState movement, JumpingState jump, bool force)
    {
        // If the current animation is scripted, do not touch it
        if (isScriptedAnimPlaying())
            return;

        refreshHitRecoilAnims();
        refreshJumpAnims(jump, force);
        refreshMovementAnims(movement, force);

        // idle handled last as it can depend on the other states
        refreshIdleAnims(idle, force);
    }

    void CharacterController::playDeath(float startpoint, CharacterState death)
    {
        if (!mPtr.getClass().isNpc() && mAnimation && mAnimation->isRagdollPose())
            return; // A creature's falling body owns its pose.
        if (Settings::game().mBrutalRagdoll && mPtr.getClass().isNpc() && mPtr != getPlayer())
        {
            const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            // NPC death never runs a canned sequence. A loaded finished corpse
            // may sample its saved static endpoint, but must not disturb either
            // a physical ragdoll or the unsupported-skeleton frozen fallback.
            if (!stats.isDead() || (!stats.isDeathAnimationFinished() && !isPlacedCorpse(mPtr)) || startpoint < 1.f
                || (mAnimation && mAnimation->isRagdollPose())
                || MWBase::Environment::get().getWorld()->getNpcRagdollStatus(mPtr).mExists)
                return;
        }
        mDeathState = death;
        mCurrentDeath = deathStateToAnimGroup(mDeathState);
        mPtr.getClass().getCreatureStats(mPtr).setDeathAnimation(
            static_cast<signed char>(mDeathState - CharState_Death1));

        // For dead actors, refreshCurrentAnims is no longer called, so we need to disable the movement state manually.
        // Note that these animations wouldn't actually be visible (due to the Death animation's priority being higher).
        // However, they could still trigger text keys, such as Hit events, or sounds.
        resetCurrentMovementState();
        resetCurrentWeaponState();
        resetCurrentHitState();
        resetCurrentIdleState();
        resetCurrentJumpState();

        playBlendedAnimation(
            mCurrentDeath, Priority_Death, MWRender::BlendMask_All, false, 1.0f, "start", "stop", startpoint, 0);
    }

    CharacterState CharacterController::chooseRandomDeathState() const
    {
        int selected = 0;
        chooseRandomGroup("death", &selected);
        return static_cast<CharacterState>(CharState_Death1 + (selected - 1));
    }

    void CharacterController::playRandomDeath(float startpoint)
    {
        if (mPtr == getPlayer())
        {
            const bool deathScene = brutalPlayerDeathScene();
            if (!deathScene)
                MWBase::Environment::get().getWorld()->getCamera()->setMode(MWRender::Camera::Mode::ThirdPerson, true);
            if (auto* animation = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
            {
                // Both death views need animations from the full rig.
                if (deathScene)
                    animation->preparePlayerDeathPose();
                else
                    animation->setViewMode(MWRender::NpcAnimation::VM_Normal);
            }
        }

        mDeathState = hitStateToDeathState(mHitState);
        if (mDeathState == CharState_None && MWBase::Environment::get().getWorld()->isSwimming(mPtr))
            mDeathState = CharState_SwimDeath;

        if (mDeathState == CharState_None
            || (mAnimation && !mAnimation->hasAnimation(deathStateToAnimGroup(mDeathState))))
            mDeathState = chooseRandomDeathState();

        // Do not interrupt scripted animation by death
        if (!mAnimation || isScriptedAnimPlaying())
            return;

        playDeath(startpoint, mDeathState);
    }

    std::string CharacterController::chooseRandomAttackAnimation() const
    {
        std::string result;
        bool isSwimming = MWBase::Environment::get().getWorld()->isSwimming(mPtr);
        const bool isSpell = mWeaponTypeId == ESM::WeaponType::Spell;

        if (isSwimming)
            result = isSpell ? "swimattack1" : chooseRandomGroup("swimattack");

        if (!isSwimming || !mAnimation->hasAnimation(result))
            result = isSpell ? "attack1" : chooseRandomGroup("attack");

        return result;
    }

    CharacterController::CharacterController(const MWWorld::Ptr& ptr, MWRender::Animation& anim)
        : mPtr(ptr)
        , mAnimation(&anim)
    {
        mAnimation->setTextKeyListener(this);

        const MWWorld::Class& cls = mPtr.getClass();
        if (cls.isActor())
        {
            /* Accumulate along X/Y only for now, until we can figure out how we should
             * handle knockout and death which moves the character down. */
            mAnimation->setAccumulation(osg::Vec3f(1.0f, 1.0f, 0.0f));

            if (cls.hasInventoryStore(mPtr))
            {
                getActiveWeapon(mPtr, &mWeaponTypeId);
                if (!mWeaponTypeId.empty())
                {
                    mUpperBodyState = UpperBodyState::WeaponEquipped;
                    mCurrentWeapon = getWeaponAnimation(mWeaponTypeId);
                }

                if (!mWeaponTypeId.empty() && mWeaponTypeId != ESM::WeaponType::Spell
                    && mWeaponTypeId != ESM::WeaponType::HandToHand)
                {
                    mAnimation->showWeapons(true);
                    // Note: controllers for ranged weapon should use time for beginning of animation to play shooting
                    // properly, for other weapons they should use absolute time. Some mods rely on this behaviour (to
                    // rotate throwing projectiles, for example)
                    ESM::WeaponType::Class weaponClass = getWeaponType(mWeaponTypeId)->mWeaponClass;
                    bool useRelativeDuration = weaponClass == ESM::WeaponType::Ranged;
                    mAnimation->setWeaponGroup(mCurrentWeapon, useRelativeDuration);
                }

                mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
            }

            if (!cls.getCreatureStats(mPtr).isDead())
            {
                mIdleState = CharState_Idle;
                if (cls.getCreatureStats(mPtr).getFallHeight() > 0)
                    mJumpState = JumpState_InAir;
            }
            else
            {
                const MWMechanics::CreatureStats& cStats = mPtr.getClass().getCreatureStats(mPtr);
                if (cStats.isDeathAnimationFinished())
                {
                    // Set the death state, but don't play it yet
                    // We will play it in the first frame, but only if no script set the skipAnim flag
                    signed char deathanim = cStats.getDeathAnimation();
                    if (deathanim == -1)
                        mDeathState = chooseRandomDeathState();
                    else
                        mDeathState = static_cast<CharacterState>(CharState_Death1 + deathanim);

                    mFloatToSurface = cStats.getHealth().getBase() != 0;
                }
                // else: nothing to do, will detect death in the next frame and start playing death animation
            }
        }
        else
        {
            /* Don't accumulate with non-actors. */
            mAnimation->setAccumulation(osg::Vec3f(0.f, 0.f, 0.f));

            mIdleState = CharState_Idle;
        }

        // Do not update animation status for dead actors
        if (mDeathState == CharState_None && (!cls.isActor() || !cls.getCreatureStats(mPtr).isDead()))
            refreshCurrentAnims(mIdleState, mMovementState, mJumpState, true);

        mAnimation->runAnimation(0.f);

        unpersistAnimationState();
    }

    CharacterController::~CharacterController()
    {
        detachAnimation();
    }

    void CharacterController::detachAnimation()
    {
        // invalidate() already detaches actors before their cell is destroyed.
        // A later destructor must not dereference that actor's old Ptr again.
        if (!mAnimation)
            return;
        // World cleanup can replace the player's RefData before mechanics
        // destroys this controller. Cancelling a clip would rebuild its layers
        // and lazily recreate those cleared actor data. Only detach in that case.
        if (mPtr == getPlayer() && !mPtr.getRefData().getCustomData())
        {
            mAnimation->setTextKeyListener(nullptr);
            mAnimation = nullptr;
            return;
        }
        cancelBackstab(false);
        cancelAdrenalineFinisher();
        cancelGroundFinisher();
        cancelBrutalCombo();
        cancelBrutalNpcAction();
        finalizeMeleeStroke(true);
        if (mAnimation)
        {
            persistAnimationState();
            mAnimation->setTextKeyListener(nullptr);
            mAnimation = nullptr;
        }
    }

    void CharacterController::handleTextKey(
        std::string_view groupname, SceneUtil::TextKeyMap::ConstIterator key, const SceneUtil::TextKeyMap& map)
    {
        if (!mAnimation)
            return;
        std::string_view evt = key->second;

        const bool ownKey = evt.starts_with(groupname) && evt.substr(groupname.size(), 2) == ": ";
        const auto action = ownKey ? evt.substr(groupname.size() + 2) : std::string_view{};
        const bool meleeHit = action == "chop hit" || action == "chopright hit" || action == "slash hit"
            || action == "slashright hit" || action == "thrust hit" || action == "neutral hit" || action == "hit";
        const bool fastHit = mBrutalFast == BrutalFast::Attack && action.starts_with("fast")
            && (action.ends_with(" hit") || action.ends_with(" hit left"));
        const bool checkWall = ((meleeHit && mReadyToHit) || fastHit) && groupname == mCurrentWeapon
            && mPtr == getPlayer() && Settings::game().mBrutalWallBounce && brutalDmFirstPerson()
            && isBrutalWallWeapon() && dynamic_cast<MWRender::NpcAnimation*>(mAnimation);
        const auto* swordKey = checkWall ? &key->second : nullptr;
        if (!swordKey)
            MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, key->second);

        if (evt.substr(0, 7) == "sound: ")
        {
            MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();
            sndMgr->playSound3D(mPtr, ESM::RefId::stringRefId(evt.substr(7)), 1.0f, 1.0f);
            return;
        }

        auto& charClass = mPtr.getClass();
        if (evt.substr(0, 10) == "soundgen: ")
        {
            std::string_view soundgen = evt.substr(10);

            // The event can optionally contain volume and pitch modifiers
            float volume = 1.0f;
            float pitch = 1.0f;

            if (soundgen.find(' ') != std::string::npos)
            {
                std::vector<std::string_view> tokens;
                Misc::StringUtils::split(soundgen, tokens);
                soundgen = tokens[0];

                if (tokens.size() >= 2)
                {
                    volume = Misc::StringUtils::toNumeric<float>(tokens[1], volume);
                }

                if (tokens.size() >= 3)
                {
                    pitch = Misc::StringUtils::toNumeric<float>(tokens[2], pitch);
                }
            }

            if (soundgen == "left" || soundgen == "right")
            {
                if (mPtr != getPlayer())
                    if (auto* blood = MWRender::BrutalBlood::get())
                        blood->queueStep(mPtr, soundgen == "left");
                // The player's Dark Messiah steps follow the leg cycle, not the arms' clip.
                if (mPtr == getPlayer() && BrutalFootsteps::available())
                    return;
                if (BrutalFootsteps::play(mPtr, soundgen == "left", false, BrutalFootsteps::Gait::Walk))
                    return;
            }

            const ESM::RefId sound = charClass.getSoundIdFromSndGen(mPtr, soundgen);
            if (!sound.empty())
            {
                MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();
                if (soundgen == "left" || soundgen == "right")
                {
                    if (!sndMgr->getSoundPlaying(mPtr, wolfRun))
                        sndMgr->playSound3D(
                            mPtr, sound, volume, pitch, MWSound::Type::Foot, MWSound::PlayMode::NoPlayerLocal);
                }
                else
                {
                    sndMgr->playSound3D(mPtr, sound, volume, pitch);
                }
            }
            return;
        }

        if (!ownKey)
            return;
        if (groupname == sBowKick || groupname == sCrossbowKick)
        {
            if (action == "hit")
                hitBrutalBowKick();
            return;
        }
        if (mBrutalNpcAction != BrutalNpcAction::None && groupname == mBrutalNpcActionGroup)
        {
            handleBrutalNpcActionKey(action);
            return;
        }
        if (groupname == sGroundFinisher)
        {
            if (mGroundFinisher && action == "swing")
                playSwishSound();
            else if (action == "hit")
                hitGroundFinisher();
            else if (action == "return start")
                onGroundFinisherPullOut();
            return;
        }
        if (groupname == sBackstabOut)
        {
            if (mBackstab.mPhase == BrutalBackstabPhase::Executing)
            {
                if (action == "stab1")
                    onBackstabStab(1);
                else if (action == "stab2")
                    onBackstabStab(2);
                else if (action == "release")
                    onBackstabRelease();
            }
            return;
        }
        if (groupname == sImpaleSword)
        {
            if (mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::SwordImpale)
            {
                if (action == "impale")
                    onAdrenalineImpaleHit();
                else if (action == "kick start")
                    mAdrenalineFinisher.mKickStarted = true;
                else if (action == "kick hit")
                    onAdrenalineImpaleKickHit();
            }
            return;
        }
        if (groupname == sDaggerThrow)
        {
            if (mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::DaggerThrow && action == "throw")
                onAdrenalineDaggerThrowRelease();
            return;
        }
        if (mPtr == getPlayer() && (groupname == "brutal_rush" || groupname == "brutal_fallattack"))
        {
            // first_basic.qct HitPow relative to the charged big slash (1.5), which matches a
            // full-strength Morrowind swing: rush event0 0.5 and event1 1.5; falling attack 2,
            // 1.5 with a shield.
            if (action == "swing" || action == "swing2")
            {
                playSwishSound();
                if (groupname == "brutal_rush" && action == "swing2" && !brutalPairedWeapon(mWeaponTypeId)
                    && canUseWeaponSweep(hasBrutalOffhandDagger() ? 1u : 0u))
                {
                    ActiveMeleeStroke stroke;
                    stroke.mActive = true;
                    stroke.mUseSweep = true;
                    stroke.mSecondStroke = true;
                    stroke.mGroup = "brutal_rush";
                    stroke.mAttackType = ESM::Weapon::AT_Slash;
                    stroke.mStrength = 1.f;
                    stroke.mWindUp = -1.f;
                    stroke.mComboMultiplier = 1.f;
                    stroke.mComboPush = brutalComboPush(1.5f);
                    stroke.mRush = true;
                    stroke.mSlashRight = true;
                    stroke.mOffhand = hasBrutalOffhandDagger();
                    stroke.mMount = stroke.mOffhand ? 1u : 0u;
                    auto& inv = mPtr.getClass().getInventoryStore(mPtr);
                    const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                    stroke.mShieldRush = shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                        && updateCarriedLeftVisible(mWeaponTypeId);
                    const auto wslot = inv.getSlot(stroke.mOffhand ? MWWorld::InventoryStore::Slot_CarriedLeft
                                                                   : MWWorld::InventoryStore::Slot_CarriedRight);
                    if (wslot != inv.end() && wslot->getType() == ESM::Weapon::sRecordId)
                    {
                        stroke.mWeapon = *wslot;
                        stroke.mWeaponType = wslot->get<ESM::Weapon>()->mBase->mData.mType;
                    }
                    stroke.mWindowStart = mAnimation->getTextKeyTime("brutal_rush: swing2");
                    beginMeleeStroke(std::move(stroke));
                }
            }
            else if (action == "hit" && groupname == "brutal_fallattack" && mBrutalFallQuick)
            {
                if (mActiveStroke.mUseSweep && mActiveStroke.mActive && mActiveStroke.mGroup == "brutal_fallattack")
                    mActiveStroke.mHitKeySeen = true;
                else
                    brutalFastHit("fast chop hit", nullptr);
            }
            else if (action == "hit" && groupname == "brutal_rush")
            {
                if (mActiveStroke.mUseSweep && mActiveStroke.mActive && mActiveStroke.mGroup == "brutal_rush")
                    mActiveStroke.mHitKeySeen = true;
                else
                    brutalComboHit(.5f / 1.5f, 0.f, false); // event0 "push 0": an ordinary hit reaction
            }
            else if (action == "hit2")
            {
                const bool canSweepHit2 = mBrutalCombo == BrutalCombo::Rush
                    && canUseWeaponSweep(hasBrutalOffhandDagger() ? 1u : 0u);
                if (mActiveStroke.mUseSweep && mActiveStroke.mActive && mActiveStroke.mGroup == "brutal_rush"
                    && (mActiveStroke.mSecondStroke || !mActiveStroke.mHitKeySeen))
                {
                    mActiveStroke.mHitKeySeen = true;
                }
                else if (canSweepHit2)
                {
                    // Clip has no swing2 key (or Stroke 1 already expired its post-hit window):
                    // finalize Stroke 1 if still active and arm Stroke 2 with full rush flags (M1).
                    if (mActiveStroke.mActive && !mActiveStroke.mFinalized)
                        finalizeMeleeStroke(false);
                    const bool offhand = hasBrutalOffhandDagger();
                    ActiveMeleeStroke stroke2;
                    stroke2.mActive = true;
                    stroke2.mUseSweep = true;
                    stroke2.mRush = true;
                    stroke2.mSecondStroke = true;
                    stroke2.mSlashRight = true;
                    auto& inv = mPtr.getClass().getInventoryStore(mPtr);
                    const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                    stroke2.mShieldRush = shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                        && updateCarriedLeftVisible(mWeaponTypeId);
                    stroke2.mGroup = "brutal_rush";
                    stroke2.mAttackType = ESM::Weapon::AT_Slash;
                    stroke2.mStrength = 1.f;
                    stroke2.mWindUp = -1.f;
                    stroke2.mComboPush = brutalComboPush(1.5f);
                    stroke2.mOffhand = offhand;
                    stroke2.mMount = offhand ? 1u : 0u;
                    const auto slot = inv.getSlot(
                        offhand ? MWWorld::InventoryStore::Slot_CarriedLeft : MWWorld::InventoryStore::Slot_CarriedRight);
                    if (slot != inv.end() && slot->getType() == ESM::Weapon::sRecordId)
                    {
                        stroke2.mWeapon = *slot;
                        stroke2.mWeaponType = slot->get<ESM::Weapon>()->mBase->mData.mType;
                    }
                    stroke2.mHitKeySeen = true;
                    beginMeleeStroke(std::move(stroke2));
                }
                else
                {
                    // The second dagger delivers the rush's second stroke when there is one.
                    auto& offhand = mPtr.getClass().getCreatureStats(mPtr).mBrutalOffhandStrike;
                    offhand = hasBrutalOffhandDagger();
                    brutalComboHit(1.f, brutalComboPush(1.5f), false, true);
                    offhand = false;
                }
            }
            else if (action == "hit")
            {
                if (mActiveStroke.mUseSweep && mActiveStroke.mActive && mActiveStroke.mGroup == "brutal_fallattack")
                {
                    mActiveStroke.mHitKeySeen = true;
                }
                else
                {
                    const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
                    const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                    const bool hasShield = shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                        && updateCarriedLeftVisible(mWeaponTypeId);
                    brutalComboHit(hasShield ? 1.f : 2.f / 1.5f, brutalComboPush(hasShield ? 15.f : 2.f), true);
                }
            }
            return;
        }
        if (action == "equip attach")
        {
            if (groupname == "shield")
                mAnimation->showCarriedLeft(true);
            else if (mUpperBodyState == UpperBodyState::Equipping)
                mAnimation->showWeapons(true);
        }
        else if (action == "unequip detach")
        {
            if (groupname == "shield")
                mAnimation->showCarriedLeft(false);
            else if (mUpperBodyState == UpperBodyState::Unequipping)
                mAnimation->showWeapons(false);
        }
        else if (mPtr == getPlayer() && action.starts_with("fast"))
        {
            if (mBrutalFast == BrutalFast::Attack && action.ends_with(" swing"))
                playSwishSound();
            else if (fastHit)
                brutalFastHit(action, swordKey);
        }
        else if (action.ends_with(" swing") && mReadyToHit && mPtr == getPlayer()
            && groupname == mCurrentWeapon && usesBrutalStrikeSet())
            playSwishSound();
        else if (meleeHit)
        {
            int attackType = -1;
            if (action == "hit")
            {
                if (groupname == "attack1" || groupname == "swimattack1")
                    attackType = ESM::Weapon::AT_Chop;
                else if (groupname == "attack2" || groupname == "swimattack2")
                    attackType = ESM::Weapon::AT_Slash;
                else if (groupname == "attack3" || groupname == "swimattack3")
                    attackType = ESM::Weapon::AT_Thrust;
            }
            else if (action == "chop hit" || action == "chopright hit")
                attackType = ESM::Weapon::AT_Chop;
            else if (action == "slash hit" || action == "slashright hit")
                attackType = ESM::Weapon::AT_Slash;
            else if (action == "thrust hit")
                attackType = ESM::Weapon::AT_Thrust;
            else if (action == "neutral hit")
                attackType = mAttackType == "slash" ? ESM::Weapon::AT_Slash
                    : mAttackType == "thrust"       ? ESM::Weapon::AT_Thrust
                                                    : ESM::Weapon::AT_Chop;
            // We want to avoid hit keys that come out of nowhere (e.g. in the follow animation)
            // and processing multiple hit keys for a single attack
            if (mReadyToHit)
            {
                if (mActiveStroke.mUseSweep && mActiveStroke.mActive && mActiveStroke.mGroup == groupname)
                {
                    mActiveStroke.mAttackType = attackType;
                    mActiveStroke.mHitKeySeen = true;
                    if (swordKey)
                    {
                        if (mActiveStroke.mPrimaryHitDone)
                            MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, *swordKey);
                        else
                            mActiveStroke.mHitTextKey = *swordKey;
                    }
                    const bool cancelled = mAttackStrength < 0.f || mBrutalStrokeInterrupted
                        || !mPtr.getClass().getCreatureStats(mPtr).mBrutalClinchOpponent.ptrOrEmpty().isEmpty();
                    mReadyToHit = false;
                    mBrutalOffhandType = !cancelled && (hasBrutalOffhandDagger() || brutalStaffSecondStrike())
                        ? attackType
                        : -1;
                    mBrutalOffhandStrength = cancelled ? -1.f : mAttackStrength;
                }
                else
                {
                    if (!swordKey)
                        ++mBrutalAcceptedStrikes;
                    applyMeleeImpact(attackType, swordKey);
                    const bool cancelled = !mReadyToHit || mAttackStrength < 0.f || mBrutalStrokeInterrupted
                        || !mPtr.getClass().getCreatureStats(mPtr).mBrutalClinchOpponent.ptrOrEmpty().isEmpty();
                    mBrutalWallBodyHit = !cancelled && !mAttackVictim.isEmpty();
                    mReadyToHit = false;
                    mBrutalOffhandType = !cancelled && (hasBrutalOffhandDagger() || brutalStaffSecondStrike())
                        ? attackType
                        : -1;
                    mBrutalOffhandStrength = cancelled ? -1.f : mAttackStrength;
                }
            }
        }
        else if (mBrutalOffhandType != -1 && (action == "chop swing2" || action == "slash swing2" || action == "thrust swing2" || action == "neutral swing2"))
        {
            playSwishSound();
            if ((hasBrutalOffhandDagger() || brutalStaffSecondStrike())
                && canUseWeaponSweep(hasBrutalOffhandDagger() ? 1u : 0u))
            {
                ActiveMeleeStroke stroke;
                stroke.mActive = true;
                stroke.mUseSweep = true;
                stroke.mGroup = std::string(groupname);
                stroke.mAttackType = mBrutalOffhandType;
                stroke.mStrength = mBrutalOffhandStrength;
                stroke.mWindUp = mAttackWindUp;
                stroke.mOffhand = hasBrutalOffhandDagger();
                stroke.mSecondStroke = true;
                stroke.mMount = stroke.mOffhand ? 1u : 0u;
                auto& inv = charClass.getInventoryStore(mPtr);
                const auto slot = inv.getSlot(stroke.mOffhand ? MWWorld::InventoryStore::Slot_CarriedLeft
                                                              : MWWorld::InventoryStore::Slot_CarriedRight);
                if (slot != inv.end() && slot->getType() == ESM::Weapon::sRecordId)
                {
                    stroke.mWeapon = *slot;
                    stroke.mWeaponType = slot->get<ESM::Weapon>()->mBase->mData.mType;
                }
                stroke.mWindowStart = mAnimation->getCurrentTime(groupname);
                beginMeleeStroke(std::move(stroke));
            }
        }
        else if (action == "chop hit2" || action == "slash hit2" || action == "thrust hit2" || action == "neutral hit2")
        {
            // The left dagger's own strike in the same authored swing: a complete native
            // melee hit with its own target, damage, wear, enchantment and effects.
            if (mBrutalOffhandType != -1 && (hasBrutalOffhandDagger() || brutalStaffSecondStrike()))
            {
                if (mActiveStroke.mUseSweep && mActiveStroke.mActive && mActiveStroke.mGroup == groupname
                    && mActiveStroke.mSecondStroke)
                {
                    mActiveStroke.mHitKeySeen = true;
                }
                else
                {
                    auto& stats = charClass.getCreatureStats(mPtr);
                    const MWWorld::Ptr victim = mAttackVictim;
                    const osg::Vec3f hitPos = mAttackHitPos;
                    const bool success = mAttackSuccess;
                    const int part = mAttackContactPart;
                    const float strength = mAttackStrength;
                    stats.mBrutalOffhandStrike = hasBrutalOffhandDagger();
                    mAttackStrength = mBrutalOffhandStrength;
                    ++mBrutalAcceptedStrikes;
                    applyMeleeImpact(mBrutalOffhandType);
                    stats.mBrutalOffhandStrike = false;
                    const bool cancelled = mAttackStrength < 0.f || mBrutalStrokeInterrupted
                        || mUpperBodyState == UpperBodyState::None
                        || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty();
                    if (!cancelled)
                    {
                        mAttackVictim = victim;
                        mAttackHitPos = hitPos;
                        mAttackSuccess = success;
                        mAttackContactPart = part;
                        mAttackStrength = strength;
                    }
                }
            }
            mBrutalOffhandType = -1;
        }
        else if (isRandomAttackAnimation(groupname) && action == "start")
        {
            std::multimap<float, std::string>::const_iterator hitKey = key;

            // Not all animations have a hit key defined. If there is none, the hit happens with the start key.
            bool hasHitKey = false;
            while (hitKey != map.end())
            {
                if (hitKey->second.starts_with(groupname))
                {
                    std::string_view suffix = std::string_view(hitKey->second).substr(groupname.size());
                    if (suffix == ": hit")
                    {
                        hasHitKey = true;
                        break;
                    }
                    if (suffix == ": stop")
                        break;
                }
                ++hitKey;
            }
            if (!hasHitKey)
            {
                // State update doesn't expect the start key to be the hit key,
                // so we have to do this early. Disarm any sweep started by prepareHit()
                // so armed creatures without a hit key never double-hit (H3).
                prepareHit();
                finalizeMeleeStroke(true);
                resolveMeleeHit();
                const MWWorld::Ptr victim = mAttackVictim;
                const osg::Vec3f position = mAttackHitPos;

                if (groupname == "attack1" || groupname == "swimattack1")
                    charClass.hit(
                        mPtr, mAttackStrength, mAttackWindUp, ESM::Weapon::AT_Chop, victim, position, mAttackSuccess, mAttackContactPart);
                else if (groupname == "attack2" || groupname == "swimattack2")
                    charClass.hit(
                        mPtr, mAttackStrength, mAttackWindUp, ESM::Weapon::AT_Slash, victim, position, mAttackSuccess, mAttackContactPart);
                else if (groupname == "attack3" || groupname == "swimattack3")
                    charClass.hit(
                        mPtr, mAttackStrength, mAttackWindUp, ESM::Weapon::AT_Thrust, victim, position, mAttackSuccess, mAttackContactPart);
                mReadyToHit=false;
            }
        }
        else if (action == "shoot attach" || action == "shoot fast attach")
            mAnimation->attachArrow();
        else if (action == "shoot release" || action == "shoot fast release")
        {
            // See notes for melee release above
            if (mReadyToHit)
            {
                // An ally can still step into the lane during the release
                // animation, after the AI has let go of the attack button.
                if (ArcherTactics::supports(mWeaponTypeId) && ArcherTactics::enabled(mPtr))
                {
                    MWWorld::Ptr enemy;
                    const auto& ai = charClass.getCreatureStats(mPtr).getAiSequence();
                    if (ai.getCombatTarget(enemy) && !enemy.isEmpty())
                    {
                        const auto* plan = ai.getArcherTactics();
                        const auto offset = plan && plan->mTarget == enemy.getCellRef().getRefNum()
                            ? plan->mAimOffset : osg::Vec3f{};
                        if (!ArcherTactics::clearShot(
                                mPtr, enemy, mPtr.getRefData().getPosition().asVec3(), mAttackStrength, offset))
                        {
                            if (mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow)
                                mBrutalBoltHeld = true;
                            else
                                mAnimation->detachArrow();
                            mReadyToHit = false;
                            return;
                        }
                    }
                }
                MWWorld::ConstPtr ammo;
                if (mPtr == getPlayer() && mWeaponTypeId == ESM::WeaponType::MarksmanBow && brutalDmFirstPerson())
                {
                    const auto& inv = charClass.getInventoryStore(mPtr);
                    const auto slot = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
                    if (slot != inv.end())
                        ammo = *slot;
                }
                const int count = ammo.isEmpty() ? 0 : ammo.getCellRef().getCount();
                mAnimation->releaseArrow(mAttackStrength, mAttackWindUp);
                if (count > 0 && ammo.getCellRef().getCount() < count)
                    mBrutalBowRepeatUntil = brutalSimulationTime() + 1.15;
                mReadyToHit = false;
            }
        }
        else if (action == "shoot follow attach")
            mAnimation->attachArrow();
        // Make sure this key is actually for the RangeType we are casting. The flame atronach has
        // the same animation for all range types, so there are 3 "release" keys on the same time, one for each range
        // type.
        else if (groupname == "spellcast" && action == mAttackType + " release")
        {
            if (mCanCast)
                MWBase::Environment::get().getWorld()->castSpell(mPtr, mCastingScriptedSpell);
            mCastingScriptedSpell = false;
            mCanCast = false;
        }
        else if (groupname == "containeropen" && action == "loot")
            MWBase::Environment::get().getWindowManager()->pushGuiMode(MWGui::GM_Container, mPtr);
    }

    void CharacterController::updatePtr(const MWWorld::Ptr& ptr)
    {
        mPtr = ptr;
    }

    void CharacterController::updateIdleStormState(bool inwater)
    {
        const auto world = MWBase::Environment::get().getWorld();
        const bool animPlaying = mAnimation->isPlaying("idlestorm");
        const bool inStorm = world->isInStorm();
        if ((!inStorm && !animPlaying) || !mAnimation->hasAnimation("idlestorm"))
        {
            mStormLoweringForWeapon = false;
            return;
        }

        const bool isWerewolf = mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf();
        const bool brutalFpStorm = mPtr == getPlayer() && !isWerewolf && brutalDmFirstPerson()
            && world->isFirstPerson() && mAnimation->getNode("Brutal Camera Pivot") != nullptr;

        if (!brutalFpStorm)
            mStormLoweringForWeapon = false;

        bool actionBusy = false;
        bool drawActive = false;
        if (brutalFpStorm)
        {
            const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            drawActive = stats.getDrawState() != DrawState::Nothing;
            actionBusy = mBrutalSprinting || stats.mBrutalCarryingObject
                || stats.mBrutalSlidePhase != 0 || stats.inPairedAnimation()
                || stats.mBrutalClinchBlendOut > 0.f || mGroundFinisher
                || mBackstab.mPhase != BrutalBackstabPhase::None
                || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None
                || isBrutalPlayerKicking() || isKnockedDown() || isKnockedOut()
                || isScriptedAnimPlaying();
        }

        if (mUpperBodyState != UpperBodyState::None || inwater || actionBusy)
        {
            if (animPlaying)
                mAnimation->disable("idlestorm");
            mStormLoweringForWeapon = false;
            return;
        }

        if (mStormLoweringForWeapon)
        {
            if (!animPlaying || !drawActive)
                mStormLoweringForWeapon = false;
            else
            {
                mAnimation->setLoopingEnabled("idlestorm", false);
                return;
            }
        }

        if (!drawActive && inStorm)
        {
            osg::Vec3f stormDirection = world->getStormDirection();
            osg::Vec3f characterDirection = mPtr.getRefData().getBaseNode()->getAttitude() * osg::Vec3f(0, 1, 0);
            stormDirection.normalize();
            characterDirection.normalize();
            if (stormDirection * characterDirection < -0.5f)
            {
                if (!animPlaying)
                {
                    // On the Dark Messiah first-person rig, drive only the right arm so torso
                    // breathing, walk/run bobbing, and left-hand torches remain untouched.
                    const int mask = brutalFpStorm
                        ? MWRender::BlendMask_RightArm
                        : (MWRender::BlendMask_Torso | MWRender::BlendMask_RightArm);
                    playBlendedAnimation("idlestorm", Priority_Storm, mask, true, 1.0f, "start", "stop", 0.0f,
                        std::numeric_limits<uint32_t>::max(), true);
                }
                else
                {
                    mAnimation->setLoopingEnabled("idlestorm", true);
                }
                return;
            }
        }

        if (animPlaying)
        {
            if (brutalFpStorm)
            {
                const float loopStop = mAnimation->getTextKeyTime("idlestorm: loop stop");
                const float curTime = mAnimation->getCurrentTime("idlestorm");
                if (loopStop >= 0.f && curTime >= 0.f && curTime < loopStop)
                {
                    MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
                    mAnimation->disable("idlestorm");
                    playBlendedAnimation("idlestorm", Priority_Storm, MWRender::BlendMask_RightArm, true, 1.0f,
                        "loop stop", "stop", 0.0f, 0, false);
                    return;
                }
            }
            mAnimation->setLoopingEnabled("idlestorm", false);
        }
    }

    bool CharacterController::updateCarriedLeftVisible(ESM::RefId weaptype) const
    {
        // Shields/torches shouldn't be visible during any operation involving two hands
        // There seems to be no text keys for this purpose, except maybe for "[un]equip start/stop",
        // but they are also present in weapon drawing animation.
        return mAnimation->updateCarriedLeftVisible(weaptype);
    }

    std::string CharacterController::getAttackAnimationType() const
    {
        if (mAttackType == "shoot" && mBrutalBowFastDraw
            && mAnimation->activeSourceHasTextKey(mCurrentWeapon + ": shoot start",
                mCurrentWeapon + ": shoot fast start"))
            return "shoot fast";
        // A different playback range keeps the logical attack type used
        // by contact resolution, damage and adrenaline rules.
        if (mNpcReverseSwing && (mAttackType == "chop" || mAttackType == "slash"))
            return mAttackType + "right";
        if (mBrutalNeutralAttack && mPtr == getPlayer())
            return "neutral";
        if (mAttackType == "slash" && mPtr == getPlayer()
            && mPtr.getClass().getCreatureStats(mPtr).mBrutalSlashRight)
            return "slashright";
        return mAttackType;
    }

    float CharacterController::getAIMeleeTimeToHit() const
    {
        if (!mAnimation || mCurrentWeapon.empty())
            return 0.f;
        float speed = 1.f;
        if (mWeaponTypeId == ESM::WeaponType::HandToHand)
        {
            if (!mPtr.getClass().isBipedal(mPtr))
                return 0.f;
        }
        else
        {
            if (mWeapon.isEmpty() || mWeapon.getType() != ESM::Weapon::sRecordId)
                return 0.f;
            const auto& weapon = mWeapon.get<ESM::Weapon>()->mBase->mData;
            if (getWeaponType(weapon.mType)->mWeaponClass != ESM::WeaponType::Melee)
                return 0.f;
            speed = weapon.mSpeed;
        }
        float seconds = 0.f;
        // Use the controller's actual set, including fallback groups for daggers
        // and maces. The data-record group need not be the one being played.
        for (const std::string_view kind : { "chop", "slash", "thrust" })
        {
            const std::string prefix = mCurrentWeapon + ": " + std::string(kind);
            const float start = mAnimation->getTextKeyTime(prefix + " start");
            const float hit = mAnimation->getTextKeyTime(prefix + " hit");
            if (start >= 0.f && hit > start)
                seconds = std::max(seconds, (hit - start) / std::max(.1f, speed));
        }
        return std::min(seconds, 1.f);
    }

    float CharacterController::calculateWindUp() const
    {
        if (!mAnimation || mCurrentWeapon.empty() || mWeaponTypeId == ESM::WeaponType::PickProbe
            || isRandomAttackAnimation(mCurrentWeapon))
            return -1.f;

        const std::string attackAnimation = getAttackAnimationType();
        float minAttackTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attackAnimation + " min attack");
        float maxAttackTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attackAnimation + " max attack");
        if (minAttackTime == -1.f || minAttackTime >= maxAttackTime)
            return -1.f;

        return std::clamp(
            (mAnimation->getCurrentTime(mCurrentWeapon) - minAttackTime) / (maxAttackTime - minAttackTime), 0.f, 1.f);
    }

    void CharacterController::prepareHit()
    {
        if (mReadyToHit)
            return;

        mBrutalStrokeInterrupted = false;

        ++mBrutalWallSwing;
        mBrutalWallBodyHit = false;
        mBrutalOffhandType = -1;
        auto& prng = MWBase::Environment::get().getWorld()->getPrng();
        mAttackStrength = calculateWindUp();
        mAttackWindUp = mAttackStrength;
        if (mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow && ArcherTactics::enabled(mPtr))
            mAttackStrength = 1.f;
        else if (mAttackStrength == -1.f)
            mAttackStrength = std::min(1.f, 0.1f + Misc::Rng::rollClosedProbability(prng));
        // A ready adrenaline slide finisher needs one click, rather than a
        // charged hold inside the short glide. Keep the authored windup/release
        // and actual hit key; the existing native token still authenticates and
        // spends the charge only through the ordinary melee receipt.
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (mPtr == getPlayer() && stats.mBrutalSlideAttack && !stats.mPowerStrike.token.empty()
            && stats.mPowerStrike.weapon.ptrOrEmpty() == mWeapon)
            mAttackStrength = 1.f;
        ESM::WeaponType::Class weapclass = getWeaponType(mWeaponTypeId)->mWeaponClass;
        if (mPtr == getPlayer() && weapclass == ESM::WeaponType::Melee && !mWeapon.isEmpty()
            && !stats.mPowerStrike.token.empty() && stats.mPowerStrike.weapon.ptrOrEmpty() == mWeapon
            && !stats.mBrutalFastStrike && !stats.mBrutalOffhandStrike
            && mAttackStrength >= stats.mPowerStrike.minimumStrength
            && stats.mBrutalPowerCounter.token != stats.mPowerStrike.token)
            tryBeginInFlightAdrenalineCounter();
        if (weapclass != ESM::WeaponType::Ranged)
        {
            if (!Settings::game().mBrutalMeleeGeometry && weapclass != ESM::WeaponType::Thrown)
            {
                mAttackContactPart = -1;
                mAttackSuccess = mPtr.getClass().evaluateHit(mPtr, mAttackVictim, mAttackHitPos, &mAttackContactPart);
                if (!mAttackSuccess && !(mPtr == getPlayer() && Settings::game().mBrutalEnabled
                        && Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat))
                    mAttackStrength = 0.f;
            }
            else if (weapclass == ESM::WeaponType::Melee && canUseWeaponSweep())
            {
                ActiveMeleeStroke stroke;
                stroke.mActive = true;
                stroke.mUseSweep = true;
                stroke.mGroup = mCurrentWeapon;
                stroke.mAttackType = mAttackType == "slash" ? ESM::Weapon::AT_Slash
                    : mAttackType == "thrust"               ? ESM::Weapon::AT_Thrust
                                                            : ESM::Weapon::AT_Chop;
                stroke.mStrength = mAttackStrength;
                stroke.mWindUp = mAttackWindUp;
                stroke.mSlashRight = stats.mBrutalSlashRight;
                stroke.mSlideAttack = stats.mBrutalSlideAttack;
                stroke.mMount = 0u;
                stroke.mWeapon = mWeapon;
                if (!mWeapon.isEmpty() && mWeapon.getType() == ESM::Weapon::sRecordId)
                    stroke.mWeaponType = mWeapon.get<ESM::Weapon>()->mBase->mData.mType;
                else
                    stroke.mWeaponType = ESM::RefId();
                const std::string animPrefix = getAttackAnimationType();
                // Do NOT compare against getCurrentTime() here: prepareHit() runs while the outgoing
                // charged hold-loop clip is still playing at a much higher timeline timestamp!
                const float swingTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + animPrefix + " swing");
                const float maxTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + animPrefix + " max attack");
                const float hitTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + animPrefix + " hit");
                if (swingTime >= 0.f && (hitTime < 0.f || swingTime <= hitTime))
                    stroke.mWindowStart = swingTime;
                else if (maxTime >= 0.f && (hitTime < 0.f || maxTime <= hitTime))
                    stroke.mWindowStart = maxTime;
                else
                    stroke.mWindowStart = -1.f;
                beginMeleeStroke(std::move(stroke));
            }
            // A partial release can precede the downswing by half a second.
            // Only defer the sound if the selected clip has its own cue.
            if (mPtr != getPlayer() || !usesBrutalStrikeSet() || !brutalActiveKey(getAttackAnimationType() + " swing"))
                playSwishSound();
        }

        mReadyToHit = true;
    }

    void CharacterController::tryBeginInFlightAdrenalineCounter()
    {
        if (mPtr != getPlayer() || mWeapon.isEmpty())
            return;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const auto& armed = stats.mPowerStrike;
        if (armed.token.empty() || armed.weapon.ptrOrEmpty() != mWeapon)
            return;
        const float reach = getMeleeWeaponReach(mPtr, mWeapon);
        const std::string_view swing = mAttackType == "slash" || mAttackType == "chop" || mAttackType == "thrust"
            ? std::string_view(mAttackType) : std::string_view("any");
        int contactPart = -1;
        const auto [victim, hitPos] = getHitContact(mPtr, reach + 24.f, &contactPart, swing);
        if (victim.isEmpty() || victim == mPtr || !victim.getClass().isActor()
            || victim.getClass().getCreatureStats(victim).isDead())
            return;

        BrutalAdrenalineCounterKind kind = BrutalAdrenalineCounterKind::None;
        const auto outcome = tryCounterBrutalAdrenalineMelee(
            mPtr, victim, mWeapon, hitPos, false, true, &kind);
        stats.mBrutalPowerCounter = {};
        stats.mBrutalPowerCounter.token = armed.token;
        stats.mBrutalPowerCounter.target = MWWorld::SafePtr(victim);
        stats.mBrutalPowerCounter.weapon = MWWorld::SafePtr(mWeapon);
        stats.mBrutalPowerCounter.kind = kind;
        stats.mBrutalPowerCounter.outcome = outcome == BrutalAdrenalineCounterOutcome::Countered
            ? CreatureStats::BrutalPowerCounter::Outcome::Countered
            : outcome == BrutalAdrenalineCounterOutcome::Resisted
                ? CreatureStats::BrutalPowerCounter::Outcome::Resisted
                : CreatureStats::BrutalPowerCounter::Outcome::None;
    }

    void CharacterController::resolveMeleeHit()
    {
        // Classic target/accuracy selection belongs to the windup's original prepareHit.
        // Authored multi-hit/fast events have no pending vanilla preparation and resolve here.
        if (!Settings::game().mBrutalMeleeGeometry && mReadyToHit)
        {
            refreshMeleeGuardContact(mPtr, mAttackVictim, mAttackHitPos, mAttackContactPart);
            return;
        }
        // Resolve once at the actual hit key. prepareHit captures charge and
        // starts the swish, but cannot lock in an earlier aim/target/blood point.
        mAttackContactPart=-1;
        const std::string_view swing = mAttackType == "slash" || mAttackType == "chop" || mAttackType == "thrust"
            ? std::string_view(mAttackType) : std::string_view("any");
        mAttackSuccess = mPtr.getClass().evaluateHit(mPtr, mAttackVictim, mAttackHitPos, &mAttackContactPart, swing);
        if (!Settings::game().mBrutalMeleeGeometry)
            refreshMeleeGuardContact(mPtr, mAttackVictim, mAttackHitPos, mAttackContactPart);
        // Replacement stamina pays the performed charge, regardless of the
        // accuracy roll. The success flag still prevents damage on a miss.
        if (!mAttackSuccess && !(mPtr == getPlayer() && Settings::game().mBrutalEnabled
                && Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat))
            mAttackStrength = 0.f;
    }

    void CharacterController::applyMeleeImpact(int attackType, const std::string* swordKey)
    {
        if (mBrutalStrokeInterrupted)
            return;
        // This path has no sampled weapon trajectory. An aim query can supply
        // one fallback target, but cannot establish additional blade contacts.
        resolveMeleeHit();
        // Unequipping a broken weapon can synchronously reset the controller
        // inside hit(). Keep the target and point alive through damage and Lua.
        const MWWorld::Ptr victim = mAttackVictim;
        const osg::Vec3f position = mAttackHitPos;
        const auto& cls = mPtr.getClass();
        if (swordKey)
        {
            // Actor aim, reach, guard and accuracy belong to the hit key. A
            // confirmed target wins as usual. On an empty swing the rendered
            // blade can still find a wall *in this frame*. Wait for its sweep
            // before sending a miss to Lua, spending stamina or moving props.
            if (victim.isEmpty())
            {
                const auto& stats = cls.getCreatureStats(mPtr);
                mPendingSwordMiss.emplace(PendingSwordMiss{ *swordKey, mBrutalWallSwing, attackType, mAttackStrength,
                    mAttackWindUp, stats.mBrutalFastStrike, stats.mBrutalOffhandStrike, stats.mBrutalSlashRight });
                return;
            }
            ++mBrutalAcceptedStrikes;
            MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, *swordKey);
        }
        cls.hit(mPtr, mAttackStrength, mAttackWindUp, attackType, victim, position, mAttackSuccess, mAttackContactPart);
    }

    void CharacterController::finishSwordWallSweep(bool blocked)
    {
        if (!mPendingSwordMiss)
            return;
        const auto miss = std::exchange(mPendingSwordMiss, std::nullopt);
        if (blocked || miss->mSwing != mBrutalWallSwing || mBrutalStrokeInterrupted)
            return;
        const auto& cls = mPtr.getClass();
        auto& stats = cls.getCreatureStats(mPtr);
        if (stats.isDead())
            return;

        ++mBrutalAcceptedStrikes;
        MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, miss->mTextKey);
        // Fast attacks clear these transient flags immediately after the key.
        const bool fast = std::exchange(stats.mBrutalFastStrike, miss->mFast);
        const bool left = std::exchange(stats.mBrutalOffhandStrike, miss->mLeft);
        const bool right = std::exchange(stats.mBrutalSlashRight, miss->mSlashRight);
        cls.hit(mPtr, miss->mStrength, miss->mWindUp, miss->mAttackType, {}, {}, true, -1);
        stats.mBrutalSlashRight = right;
        stats.mBrutalOffhandStrike = left;
        stats.mBrutalFastStrike = fast;
    }

    bool CharacterController::brutalStaffSecondStrike() const
    {
        return mPtr == getPlayer() && mAnimation && mAnimation->useBrutalStaffSet() && brutalStaffWeapon(mWeaponTypeId);
    }

    bool CharacterController::canPlayGroundFinisher() const
    {
        const auto& settings = Settings::game();
        if (mPtr != getPlayer() || !settings.mBrutalGroundFinisher || !brutalDmFirstPerson()
            || (mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf())
            || mWeapon.isEmpty() || getWeaponType(mWeaponTypeId)->mWeaponClass != ESM::WeaponType::Melee
            || mWeapon.getType() != ESM::Weapon::sRecordId || !mAnimation)
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!world->isFirstPerson() || !world->isOnGround(mPtr) || world->isSwimming(mPtr) || world->isFlying(mPtr)
            || stats.isDead() || stats.isParalyzed() || stats.getKnockedDown() || stats.getHitRecovery()
            || stats.mBrutalBlockRequested || stats.mBrutalSlidePhase || stats.mBrutalSlideAttack
            || stats.inPairedAnimation() || isScriptedAnimPlaying() || stats.wasTeleported()
            || stats.getDrawState() != DrawState::Weapon)
            return false;
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        return equipped != inventory.end() && *equipped == mWeapon;
    }

    std::optional<osg::Vec3f> CharacterController::groundFinisherContact(
        const MWWorld::Ptr& target, bool lockedTarget, int attackType) const
    {
        const auto world = MWBase::Environment::get().getWorld();
        if (target.isEmpty() || !target.isInCell() || !target.getRefData().isEnabled()
            || !target.getClass().isNpc() || target == mPtr)
            return std::nullopt;
        const auto& stats = target.getClass().getCreatureStats(target);
        const auto& health = stats.getHealth();
        if (stats.isDead() || health.getCurrent() <= 0.f || !stats.getAiSequence().isInCombat(mPtr))
            return std::nullopt;

        const bool groundedRagdoll = world->isNpcGroundedRagdoll(target);
        if (!groundedRagdoll && (!stats.getKnockedDown() || !world->isOnGround(target) || world->isSwimming(target)))
            return std::nullopt;

        const bool belowThreshold
            = health.getCurrent() * 100.f < health.getModified() * Settings::game().mBrutalGroundFinisherHealth.get();
        if (!belowThreshold && !isChargedMeleeAttackLethal(mPtr, target, mWeapon, attackType))
            return std::nullopt;

        const osg::Vec3f torso = getMeleeTorsoPosition(target);
        const auto targetBounds = world->getHalfExtents(target, true);
        // The knocked-down flag also covers the upright parts of a fall and get-up.
        if (!groundedRagdoll && torso.z() - target.getRefData().getPosition().pos[2] > targetBounds.z() * .8f)
            return std::nullopt;
        const auto& playerPose = mPtr.getRefData().getPosition();
        const auto playerBounds = world->getHalfExtents(mPtr, true);
        const osg::Vec3f origin = getMeleeAim(mPtr).first;
        const float reach = getMeleeWeaponReach(mPtr, mWeapon);
        const float radius = std::max(12.f, targetBounds.x());
        // Measure against the ragdoll's actual chest. Its standing actor bounds can be
        // several feet away when a kick moves the body.
        const osg::Vec2f horizontal(torso.x() - playerPose.pos[0], torso.y() - playerPose.pos[1]);
        const osg::Vec2f forward(std::sin(playerPose.rot[2]), std::cos(playerPose.rot[2]));
        const float distance = std::min(reach + playerBounds.y(), playerBounds.z() * 1.65f)
            + (lockedTarget ? playerBounds.y() : 0.f);
        // Select by proximity and horizontal facing. A locked victim can roll toward either side during the windup.
        if ((!lockedTarget && horizontal * forward < 0.f) || horizontal.length2() > distance * distance
            || torso.z() > origin.z() || torso.z() < playerPose.pos[2] - radius)
            return std::nullopt;

        constexpr int mask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR
            | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DYNAMIC_WORLD | MWPhysics::Layers::ACTOR;
        if (world->getRayCasting()->castRay(origin, torso, { mPtr, target }, {}, mask).mHit)
            return std::nullopt;
        MWPhysics::RayCastingResult surface;
        if (world->castRenderingRay(surface, origin, torso, true, false, false, {}, true) && surface.mHitObject != target)
            return std::nullopt;
        if (world->castRenderingRay(surface, torso + osg::Vec3f(0, 0, 44.f), torso, true, false, false, {}, true))
        {
            if (surface.mHitObject != target)
                return std::nullopt;
            return surface.mHitPos;
        }
        return torso;
    }

    bool CharacterController::startGroundFinisher()
    {
        if (mGroundFinisher || !canPlayGroundFinisher() || !mAnimation->hasAnimation(sGroundFinisher))
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        const auto& playerPose = mPtr.getRefData().getPosition();
        const osg::Vec3f origin = playerPose.asVec3();
        const float searchRadius = getMeleeWeaponReach(mPtr, mWeapon) * 2.f
            + MWBase::Environment::get().getWorld()->getHalfExtents(mPtr, true).z() * 2.f;
        std::vector<MWWorld::Ptr> actors;
        MWBase::Environment::get().getMechanicsManager()->getActorsInRange(origin, searchRadius, actors);
        const int attackType = mAttackType == "slash" ? ESM::Weapon::AT_Slash
            : mAttackType == "thrust"                 ? ESM::Weapon::AT_Thrust
                                                      : ESM::Weapon::AT_Chop;
        MWWorld::Ptr victim;
        osg::Vec3f entry;
        float closest = std::numeric_limits<float>::max();
        for (const auto& actor : actors)
        {
            const auto contact = groundFinisherContact(actor, false, attackType);
            if (!contact)
                continue;
            const float distance = osg::Vec2f(contact->x() - origin.x(), contact->y() - origin.y()).length2();
            if (distance < closest)
            {
                closest = distance;
                victim = actor;
                entry = *contact;
            }
        }
        if (victim.isEmpty())
            return false;

        const float yaw = playerPose.rot[2];
        const float pitch = playerPose.rot[0];
        const float strikePitch = brutalStaffWeapon(mWeaponTypeId) ? .57f : .20f;
        const float eyeHeight = getMeleeAim(mPtr).first.z() - origin.z();
        mGroundFinisher.emplace(GroundFinisher{ MWWorld::SafePtr(victim), MWWorld::SafePtr(victim),
            MWWorld::SafePtr(mWeapon), entry, entry - getMeleeTorsoPosition(victim), std::nullopt,
            strikePitch, eyeHeight, 0.f, 0.f, yaw, pitch, yaw, pitch, attackType });
        victim.getClass().getCreatureStats(victim).mBrutalGroundFinisherVictim = true;
        world->queueMovement(victim, {});
        mReadyToHit = false;
        mBrutalChargedHold = false;
        mBrutalFast = BrutalFast::None;
        resetBrutalFastContinuation();
        mUpperBodyState = UpperBodyState::WeaponEquipped;
        MWBase::Environment::get().getWorld()->breakInvisibility(mPtr);
        MWRender::Animation::ScopedDeferActiveGroupReset join(*mAnimation);
        mAnimation->disable(mCurrentWeapon);
        playBlendedAnimation(sGroundFinisher, Priority_Knockdown, MWRender::BlendMask_All,
            true, 1.f, "start", "stop", 0.f, 0);
        if (auto* npc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
        {
            mGroundFinisher->mStrikeOffset = npc->groundFinisherStrikeOffset(sGroundFinisher, strikePitch);
            mGroundFinisher->mAuthoredDrop = npc->groundFinisherCameraDrop(
                sGroundFinisher, mAnimation->getTextKeyTime(sGroundFinisher + ": hit"));
            mGroundFinisher->mLowering = mGroundFinisher->mAuthoredDrop;
        }
        return true;
    }

    bool CharacterController::updateGroundFinisher()
    {
        if (!mGroundFinisher)
            return false;
        if (!canPlayGroundFinisher() || mGroundFinisher->mWeapon.ptrOrEmpty() != mWeapon
            || !mAnimation->isPlaying(sGroundFinisher))
        {
            cancelGroundFinisher();
            return false;
        }
        auto& finisher = *mGroundFinisher;
        const auto& victim = finisher.mVictim.ptrOrEmpty();
        const auto world = MWBase::Environment::get().getWorld();
        const auto& playerPose = mPtr.getRefData().getPosition();
        const float time = mAnimation->getCurrentTime(sGroundFinisher);
        const float hit = mAnimation->getTextKeyTime(sGroundFinisher + ": hit");
        const float returning = mAnimation->getTextKeyTime(sGroundFinisher + ": return start");
        const float end = mAnimation->getTextKeyTime(sGroundFinisher + ": stop");
        if (!victim.isEmpty() && victim.isInCell())
            finisher.mContact = getMeleeTorsoPosition(victim) + finisher.mTorsoOffset;
        const auto facing = finisher.mContact - playerPose.asVec3();
        const float reach = std::hypot(facing.x(), facing.y());
        const auto strike = finisher.mStrikeOffset;
        // Scale the authored crouch for the actual weapon length and the
        // victim's height. The same curve carries the camera and both arms.
        const float authoredDrop = finisher.mAuthoredDrop;
        if (!victim.isEmpty() && victim.isInCell())
        {
            const float blend = std::clamp(MWBase::Environment::get().getFrameDuration() / .12f, 0.f, 1.f);
            if (strike)
            {
                const float lowering = std::clamp(authoredDrop + strike->z() - facing.z() + 2.f, 8.f, 64.f);
                finisher.mLowering = std::lerp(finisher.mLowering, lowering, blend);
            }
            if (reach > 8.f)
            {
                const float gripAngle = strike ? std::clamp(std::atan2(strike->x(), strike->y()), -.37f, .37f) : 0.f;
                const float angle = std::atan2(facing.x(), facing.y()) - gripAngle - finisher.mInitialYaw;
                const float yawOffset = std::clamp(std::remainder(angle, 2.f * osg::PIf), -1.6f, 1.6f);
                finisher.mFocusYaw = std::lerp(finisher.mFocusYaw, finisher.mInitialYaw + yawOffset, blend);
            }
            // The head layer supplies the rest of the downward look during the drive.
            const float framing = brutalStaffWeapon(mWeaponTypeId) ? .26f : .41f;
            const float pitch = std::clamp(
                std::atan2(finisher.mEyeHeight - finisher.mLowering - facing.z(), reach) - framing, .18f, 1.1f);
            finisher.mFocusPitch = std::lerp(finisher.mFocusPitch, pitch, blend);
        }
        const float weight = backstabBlend(time / std::max(.1f, hit * .72f))
            * (1.f - backstabBlend((time - returning) / std::max(.1f, end - returning)));
        const float pitch = std::lerp(finisher.mInitialPitch, finisher.mFocusPitch, weight);
        const float yaw = std::lerp(finisher.mInitialYaw, finisher.mFocusYaw, weight);
        if (std::abs(playerPose.rot[0] - pitch) > .001f
            || std::abs(std::remainder(playerPose.rot[2] - yaw, 2.f * osg::PIf)) > .001f)
            world->rotateObject(mPtr, osg::Vec3f(pitch, 0.f, yaw));
        if (auto* npc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
        {
            const float bodyRatio
                = authoredDrop > 1.f ? npc->groundFinisherCameraDrop(sGroundFinisher, time) / authoredDrop : 0.f;
            npc->setGroundFinisherStance(std::lerp(finisher.mInitialPitch, finisher.mStrikePitch, weight),
                (finisher.mLowering - authoredDrop) * bodyRatio);
        }
        return true;
    }

    void CharacterController::cancelGroundFinisher()
    {
        if (mGroundFinisher)
            releaseGroundFinisherVictim(mGroundFinisher->mHeldVictim.ptrOrEmpty());
        if (mGroundFinisher && mAnimation)
        {
            if (auto* npc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                npc->setGroundFinisherStance(std::nullopt, 0.f);
            mAnimation->disable(sGroundFinisher);
        }
        mGroundFinisher.reset();
    }

    void CharacterController::releaseGroundFinisherVictim(const MWWorld::Ptr& victim)
    {
        if (!victim.isEmpty() && victim.getRefData().getCustomData())
            victim.getClass().getCreatureStats(victim).mBrutalGroundFinisherVictim = false;
    }

    bool CharacterController::updateGroundFinisherVictim()
    {
        if (!mPtr.getClass().isNpc() || mPtr == getPlayer())
            return false;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!stats.mBrutalGroundFinisherVictim)
            return false;
        if (stats.isDead())
        {
            stats.mBrutalGroundFinisherVictim = false;
            return false;
        }
        auto& movement = mPtr.getClass().getMovementSettings(mPtr);
        std::fill(std::begin(movement.mPosition), std::end(movement.mPosition), 0.f);
        std::fill(std::begin(movement.mRotation), std::end(movement.mRotation), 0.f);
        movement.mSpeedFactor = 0.f;
        stats.setAttackingOrSpell(false);
        MWBase::Environment::get().getWorld()->queueMovement(mPtr, {});
        // Keep the selected low pose when ragdolls are disabled too. The
        // remaining knockdown animation resumes normally if the attack aborts.
        if (mAnimation && !mAnimation->isRagdollPose())
            mAnimation->runAnimation(0.f);
        return true;
    }

    void CharacterController::hitGroundFinisher()
    {
        if (!mGroundFinisher)
            return;
        const auto selected = std::exchange(mGroundFinisher->mVictim, MWWorld::SafePtr());
        const auto& victim = selected.ptrOrEmpty();
        if (victim.isEmpty())
            return;
        const auto contact = canPlayGroundFinisher() && mGroundFinisher->mWeapon.ptrOrEmpty() == mWeapon
            ? groundFinisherContact(victim, true, mGroundFinisher->mAttackType) : std::nullopt;
        if (contact)
        {
            mGroundFinisher->mContact = *contact;
            const auto& skill = mWeapon.getClass().getEquipmentSkill(mWeapon);
            const int attack = skill == ESM::Skill::ShortBlade || skill == ESM::Skill::LongBlade || skill == ESM::Skill::Spear
                ? ESM::Weapon::AT_Thrust : ESM::Weapon::AT_Chop;
            mPtr.getClass().hit(mPtr, 1.f, -1.f, attack, victim, *contact, true, -1, true);
        }
        else
        {
            // A rejected strike must not leave a healed or obstructed victim pinned.
            releaseGroundFinisherVictim(victim);
            mGroundFinisher->mHeldVictim = {};
        }
        // Successful hits pass through asynchronous Lua damage handlers. Keep
        // ownership until death or animation cleanup, including that frame gap.
    }

    void CharacterController::onGroundFinisherPullOut()
    {
        if (!mGroundFinisher || brutalStaffWeapon(mWeaponTypeId))
            return;
        const auto& victim = mGroundFinisher->mHeldVictim.ptrOrEmpty();
        if (victim.isEmpty() || !victim.isInCell() || !victim.getClass().getCreatureStats(victim).isDead())
            return;
        MWBase::Environment::get().getWorld()->applyNpcRagdollGroundFinisherImpulse(
            victim, mGroundFinisher->mContact, 1.f, true);
    }

    bool CharacterController::canPlayBackstab(bool executing) const
    {
        const auto& settings = Settings::game();
        if (mPtr != getPlayer() || !settings.mBrutalBackstab || !brutalDmFirstPerson() || !mAnimation
            || (mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf())
            || mWeapon.isEmpty() || mWeapon.getType() != ESM::Weapon::sRecordId
            || mWeaponTypeId != ESM::WeaponType::ShortBladeOneHand || !hasBrutalOffhandDagger())
            return false;
        if (!mAnimation->hasAnimation(sBackstabIn) || !mAnimation->hasAnimation(sBackstabIdle)
            || !mAnimation->hasAnimation(sBackstabCancel) || !mAnimation->hasAnimation(sBackstabOut))
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!world->isFirstPerson() || !world->isOnGround(mPtr) || world->isSwimming(mPtr) || world->isFlying(mPtr)
            || stats.isDead() || stats.isParalyzed() || stats.getKnockedDown() || stats.getHitRecovery()
            || stats.mBrutalBlockRequested || stats.mBrutalSlidePhase || stats.mBrutalSlideAttack
            || stats.inPairedAnimation() || stats.mBrutalCarryingObject || mGroundFinisher
            || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None
            || isScriptedAnimPlaying() || stats.wasTeleported()
            || stats.getDrawState() != DrawState::Weapon)
            return false;
        if (!executing)
        {
            if (mAnimation->isPlaying("brutal_kick") || mAnimation->isPlaying("brutal_kick1h")
                || mAnimation->isPlaying("brutal_kick1h_low") || isBrutalComboActive() || isBrutalShieldBlocking())
                return false;
            const bool stealthActive = isSneaking()
                || stats.getMagicEffects().getOrDefault(ESM::MagicEffect::Invisibility).getMagnitude() > 0.f
                || stats.getMagicEffects().getOrDefault(ESM::MagicEffect::Chameleon).getMagnitude() >= 50.f;
            if (!stealthActive)
                return false;
        }
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        return equipped != inventory.end() && *equipped == mWeapon;
    }

    bool CharacterController::isValidBackstabTarget(const MWWorld::Ptr& target, bool maintain) const
    {
        if (target.isEmpty() || !target.isInCell() || !target.getRefData().isEnabled()
            || !target.getClass().isNpc() || target == mPtr)
            return false;
        const auto& stats = target.getClass().getCreatureStats(target);
        const auto& npcStats = target.getClass().getNpcStats(target);
        if (stats.isDead() || stats.getHealth().getCurrent() <= 0.f || npcStats.isWerewolf()
            || stats.getKnockedDown() || stats.inPairedAnimation() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            || stats.mBrutalBackstabVictim || stats.mBrutalAdrenalineFinisherVictim)
            return false;
        const auto& seq = stats.getAiSequence();
        if (seq.isInCombat() || seq.isInPursuit())
            return false;

        const auto world = MWBase::Environment::get().getWorld();
        const auto* animation = world->getAnimation(target);
        if (!animation || !animation->hasAnimation(sBackstabVictim) || !world->isOnGround(target)
            || world->isSwimming(target) || world->isFlying(target) || world->isNpcGroundedRagdoll(target))
            return false;

        const auto& playerPosData = mPtr.getRefData().getPosition();
        const auto& targetPosData = target.getRefData().getPosition();
        const osg::Vec3f playerPos = playerPosData.asVec3();
        const osg::Vec3f targetPos = targetPosData.asVec3();
        const osg::Vec3f delta = targetPos - playerPos;
        if (std::abs(delta.z()) > 36.f)
            return false;

        const float maxDist = maintain ? 155.f : 115.f;
        osg::Vec2f flat(delta.x(), delta.y());
        const float dist = flat.length();
        if (dist < 1e-3f || dist > maxDist)
            return false;
        const osg::Vec2f dirToTarget = flat / dist;

        const osg::Vec2f playerFwd(std::sin(playerPosData.rot[2]), std::cos(playerPosData.rot[2]));
        const osg::Vec2f targetFwd(std::sin(targetPosData.rot[2]), std::cos(targetPosData.rot[2]));

        // The player aims at the target from a cone behind its back.
        const float aimCos = maintain ? 0.60f : 0.707f;
        if (targetFwd * dirToTarget < .707f || playerFwd * dirToTarget < aimCos)
            return false;

        const auto [origin, aim] = getMeleeAim(mPtr);
        const osg::Vec3f torso = getMeleeTorsoPosition(target);
        osg::Vec3f towardTorso = torso - origin;
        if (towardTorso.normalize() > .01f && aim * towardTorso < aimCos)
            return false;
        if (world->getRayCasting()->castRay(origin, torso, { mPtr, target }, {},
                sBackstabObstruction | MWPhysics::Layers::ACTOR).mHit)
            return false;

        return true;
    }

    MWWorld::Ptr CharacterController::findBackstabTarget(bool maintain) const
    {
        if (!canPlayBackstab(false))
            return MWWorld::Ptr();
        const osg::Vec3f origin = mPtr.getRefData().getPosition().asVec3();
        const float searchRadius = maintain ? 165.f : 125.f;
        std::vector<MWWorld::Ptr> actors;
        MWBase::Environment::get().getMechanicsManager()->getActorsInRange(origin, searchRadius, actors);
        MWWorld::Ptr best;
        float bestDist2 = std::numeric_limits<float>::max();
        for (const auto& actor : actors)
        {
            if (!isValidBackstabTarget(actor, maintain))
                continue;
            const float d2 = (actor.getRefData().getPosition().asVec3() - origin).length2();
            if (d2 < bestDist2)
            {
                bestDist2 = d2;
                best = actor;
            }
        }
        return best;
    }

    void CharacterController::enterBackstabStance(const MWWorld::Ptr& target)
    {
        mBackstab.mPhase = BrutalBackstabPhase::Entering;
        mBackstab.mVictim = MWWorld::SafePtr(target);
        mBackstab.mWeapon = MWWorld::SafePtr(mWeapon);
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        stats.mBrutalBackstabPhase = static_cast<int>(mBackstab.mPhase);
        stats.mBrutalBackstabTarget = MWWorld::SafePtr(target);
        // Keep the last pose until the controller can replace it on the next update.
        playBlendedAnimation(sBackstabIn, Priority_Weapon, MWRender::BlendMask_All,
            false, 1.f, "start", "stop", 0.f, 0);
    }

    bool CharacterController::startBackstabExecution(const MWWorld::Ptr& victim)
    {
        if (victim.isEmpty() || !canPlayBackstab(true))
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        auto* victimAnim = world->getAnimation(victim);
        const auto& playerPosition = mPtr.getRefData().getPosition();
        const auto& victimPosition = victim.getRefData().getPosition();
        osg::Vec3f forward = victimPosition.asVec3() - playerPosition.asVec3();
        forward.z() = 0.f;
        if (forward.normalize() < .01f || !victimAnim)
            return false;
        const auto goal = backstabPlacement(*world, mPtr, victim, forward);
        if (!goal)
        {
            cancelBackstab(true);
            return false;
        }
        auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto rightSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        const auto leftSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (rightSlot == inv.end() || leftSlot == inv.end())
            return false;
        MWWorld::Ptr rightWeapon = *rightSlot;
        MWWorld::Ptr leftWeapon = *leftSlot;

        auto weaponPeak = [&](MWWorld::Ptr& weapon) {
            const auto& data = weapon.get<ESM::Weapon>()->mBase->mData;
            float dmg = static_cast<float>(std::max({ data.mChop[1], data.mSlash[1], data.mThrust[1] }));
            MWMechanics::adjustWeaponDamage(dmg, weapon, mPtr);
            MWMechanics::resistNormalWeapon(victim, mPtr, weapon, dmg);
            MWMechanics::applyWerewolfDamageMult(victim, weapon, dmg);
            return std::max(0.f, dmg);
        };

        const float base = std::max(14.f, weaponPeak(rightWeapon) + weaponPeak(leftWeapon));
        const float sneak = static_cast<float>(mPtr.getClass().getSkill(mPtr, ESM::Skill::Sneak));
        const float shortBlade = static_cast<float>(mPtr.getClass().getSkill(mPtr, ESM::Skill::ShortBlade));
        const float skillTerm = 0.55f * sneak + 0.45f * shortBlade;
        const float weaponMult = 4.0f + 0.08f * skillTerm;
        const float flatSkillDamage = 45.f + 1.5f * skillTerm + 0.045f * skillTerm * skillTerm;
        const float totalDamage = base * weaponMult + flatSkillDamage;

        auto& playerStats = mPtr.getClass().getCreatureStats(mPtr);
        auto& victimStats = victim.getClass().getCreatureStats(victim);
        const float victimHp = victimStats.getHealth().getCurrent();

        mBackstab.mPhase = BrutalBackstabPhase::Executing;
        mBackstab.mVictim = MWWorld::SafePtr(victim);
        mBackstab.mWeapon = MWWorld::SafePtr(rightWeapon);
        mBackstab.mOffhandWeapon = MWWorld::SafePtr(leftWeapon);
        mBackstab.mPlayerOrigin = playerPosition.asVec3();
        mBackstab.mVictimOrigin = victimPosition.asVec3();
        mBackstab.mVictimGoal = *goal;
        mBackstab.mPlayerYaw = playerPosition.rot[2];
        mBackstab.mPlayerPitch = playerPosition.rot[0];
        mBackstab.mVictimYaw = victimPosition.rot[2];
        mBackstab.mPairYaw = std::atan2(forward.x(), forward.y());
        if (const auto neck = victimAnim->getBoneWorldMatrix("Bip01 Neck"))
        {
            // The reference raises both actors. Keep the victim on the local floor
            // and preserve the relative height of the eye and blades at the neck.
            const osg::Vec3f towardNeck = osg::Vec3f(neck->getTrans()) - getMeleeAim(mPtr).first;
            mBackstab.mNeckPitch = std::clamp(
                -std::atan2(towardNeck.z(), std::hypot(towardNeck.x(), towardNeck.y())), -.55f, .35f);
            mBackstab.mEyeLift = std::clamp(towardNeck.z() - 2.f, -8.f, 32.f);
        }
        mBackstab.mTotalDamage = totalDamage;
        mBackstab.mDealtDamage = 0.f;
        mBackstab.mLethal = totalDamage >= victimHp;
        mBackstab.mReleased = false;

        playerStats.mBrutalBackstabPhase = static_cast<int>(BrutalBackstabPhase::Executing);
        playerStats.mBrutalBackstabTarget = MWWorld::SafePtr(victim);
        playerStats.mBrutalBackstabLastDamage = totalDamage;

        victimStats.mBrutalBackstabVictim = true;
        victimStats.mBrutalBackstabTarget = MWWorld::SafePtr(mPtr);
        victimStats.mBrutalSilentBackstab = true;
        world->queueMovement(victim, {});
        world->clearActorExternalVelocity(victim);

        mReadyToHit = false;
        mBrutalChargedHold = false;
        mBrutalGuardCharge = false;
        mBrutalFast = BrutalFast::None;
        resetBrutalFastContinuation();
        mUpperBodyState = UpperBodyState::WeaponEquipped;
        setAttackingOrSpell(false);
        world->breakInvisibility(mPtr);
        MWBase::Environment::get().getWindowManager()->setEnemy(victim);

        {
            MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
            mAnimation->disable(mCurrentWeapon);
            mAnimation->disable(sBackstabIn);
            mAnimation->disable(sBackstabIdle);
            mAnimation->disable(sBackstabCancel);
            playBlendedAnimation(sBackstabOut, Priority_Knockdown, MWRender::BlendMask_All,
                true, 1.f, "start", "stop", 0.f, 0);
        }
        victimAnim->play(sBackstabVictim, Priority_Knockdown, MWRender::BlendMask_All,
            false, 1.f, "start", "stop", 0.f, 0);
        victimAnim->enableHeadAnimation(false);
        Log(Debug::Info) << "Brutal backstab: executing on " << victim.getCellRef().getRefId()
                         << " (sneak=" << sneak << ", shortBlade=" << shortBlade
                         << ", dmg=" << totalDamage << ", hp=" << victimHp
                         << ", lethal=" << (mBackstab.mLethal ? "yes" : "no") << ")";
        return true;
    }

    void CharacterController::releaseBackstabVictim(const MWWorld::Ptr& victim)
    {
        if (victim.isEmpty() || !victim.getClass().isActor() || !victim.getRefData().getCustomData())
            return;
        auto& victimStats = victim.getClass().getCreatureStats(victim);
        victimStats.mBrutalBackstabVictim = false;
        if (!victimStats.isDead())
        {
            victimStats.mBrutalBackstabTarget = {};
            victimStats.mBrutalSilentBackstab = false;
        }
        if (auto* victimAnim = MWBase::Environment::get().getWorld()->getAnimation(victim))
        {
            if (!victimStats.isDead())
            {
                victimAnim->disable(sBackstabVictim);
                victimAnim->enableHeadAnimation(true);
            }
        }
    }

    void CharacterController::cancelBackstab(bool playCancelAnim)
    {
        if (mBackstab.mPhase == BrutalBackstabPhase::None)
            return;
        if (playCancelAnim && mAnimation && mBackstab.mPhase == BrutalBackstabPhase::Entering
            && mAnimation->isPlaying(sBackstabIn)
            && mAnimation->getCurrentTime(sBackstabIn) < mAnimation->getTextKeyTime(sBackstabIn + ": hide offhand"))
            playCancelAnim = false;
        const bool wasExecuting = mBackstab.mPhase == BrutalBackstabPhase::Executing;
        if (wasExecuting)
        {
            const MWWorld::Ptr victim = mBackstab.mVictim.ptrOrEmpty();
            if (!victim.isEmpty() && !mBackstab.mReleased)
                releaseBackstabVictim(victim);
        }
        if (mAnimation)
        {
            mAnimation->disable(sBackstabIn);
            mAnimation->disable(sBackstabIdle);
            mAnimation->disable(sBackstabOut);
            if (!playCancelAnim)
                mAnimation->disable(sBackstabCancel);
        }
        mBackstab = {};
        if (playCancelAnim && mAnimation && mAnimation->hasAnimation(sBackstabCancel)
            && mUpperBodyState == UpperBodyState::WeaponEquipped && canPlayBackstab(true))
        {
            mBackstab.mPhase = BrutalBackstabPhase::Canceling;
            playBlendedAnimation(sBackstabCancel, Priority_Weapon, MWRender::BlendMask_All,
                true, 1.f, "start", "stop", 0.f, 0);
        }
        if (mPtr.getClass().isActor() && mPtr.getRefData().getCustomData())
        {
            auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            stats.mBrutalBackstabPhase = static_cast<int>(mBackstab.mPhase);
            stats.mBrutalBackstabTarget = {};
            stats.mBrutalBackstabEyeLift = 0.f;
        }
    }

    void CharacterController::onBackstabStab(int step)
    {
        if (mBackstab.mPhase != BrutalBackstabPhase::Executing)
            return;
        const MWWorld::Ptr victim = mBackstab.mVictim.ptrOrEmpty();
        if (victim.isEmpty() || !victim.getClass().isNpc())
            return;
        auto& victimStats = victim.getClass().getCreatureStats(victim);
        if (victimStats.isDead())
            return;

        const auto world = MWBase::Environment::get().getWorld();
        const auto sndMgr = MWBase::Environment::get().getSoundManager();

        if (Settings::game().mBrutalCombatSounds)
        {
            sndMgr->playSound3D(victim, ESM::RefId::stringRefId("Brutal Backstab Stab"), 1.f, 1.f);

            if (step == 2)
            {
                const ESM::NPC* npc = victim.get<ESM::NPC>()->mBase;
                const std::string race = Misc::StringUtils::lowerCase(npc->mRace.getRefIdString());
                const char* voiceId = "Brutal Backstab Voice Male";
                if (race == "orc")
                    voiceId = "Brutal Backstab Voice Orc";
                else if (!npc->isMale())
                    voiceId = "Brutal Backstab Voice Female";
                else if ((victim.getCellRef().getRefNum().mIndex & 1u) != 0)
                    voiceId = "Brutal Backstab Voice Male B";
                sndMgr->playSound3D(victim, ESM::RefId::stringRefId(voiceId), 1.f, 1.f, MWSound::Type::Voice);
            }
        }

        osg::Vec3f outward = mPtr.getRefData().getPosition().asVec3() - victim.getRefData().getPosition().asVec3();
        outward.z() = 0.f;
        if (outward.normalize() < 1e-3f)
            outward = osg::Vec3f(0.f, 0.f, 1.f);
        auto* playerNpc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation);
        const osg::Vec3f contact = backstabContact(victim, playerNpc, step, outward);
        const int bloodType = victim.get<ESM::NPC>()->mBase->mBloodType;
        const bool redBlood = bloodType == 0;
        if (Settings::game().mBrutalEnabled && Settings::game().mBrutalBloodEffects)
        {
            world->spawnBrutalImpact("blood", contact, outward, 1.8f, true, bloodType, "stab");
        }
        if (Settings::game().mBrutalEnabled && Settings::game().mNpcBloodDecals && redBlood)
        {
            if (auto* victimNpc = dynamic_cast<MWRender::NpcAnimation*>(world->getAnimation(victim)))
                if (victimNpc->addBloodDecal(contact, outward, "stab", true, -1))
                    MWBase::Environment::get().getLuaManager()->storeNpcBloodDecals(victim, victimNpc->getBloodDecalData());
        }
        if (playerNpc && Settings::game().mBrutalEnabled && Settings::game().mBrutalWeaponBlood && redBlood)
            playerNpc->addWeaponBlood(contact, "stab", true);

        const float hp = victimStats.getHealth().getCurrent();
        float chunk = mBackstab.mTotalDamage * 0.35f;
        // Keep the victim alive until the release key (0.80, end of @die_backstabbed) so ragdoll handoff is synced.
        if (hp - chunk <= 1.f)
            chunk = std::max(0.f, hp - 1.f);
        if (chunk > 0.f)
        {
            const MWWorld::Ptr weapon = mBackstab.mWeapon.ptrOrEmpty();
            const ESM::RefId weaponId = weapon.isEmpty() ? ESM::RefId() : weapon.getCellRef().getRefId();
            mBackstab.mDealtDamage += chunk;
            victim.getClass().onHit(
                victim, { { "health", chunk } }, weaponId, mPtr, true, MWMechanics::DamageSourceType::Melee);
        }
    }

    void CharacterController::onBackstabRelease()
    {
        if (mBackstab.mPhase != BrutalBackstabPhase::Executing || mBackstab.mReleased)
            return;
        mBackstab.mReleased = true;

        const MWWorld::Ptr victim = mBackstab.mVictim.ptrOrEmpty();
        if (victim.isEmpty() || !victim.getClass().isNpc())
            return;

        auto& playerStats = mPtr.getClass().getCreatureStats(mPtr);
        auto& victimStats = victim.getClass().getCreatureStats(victim);
        MWWorld::Ptr rightWeapon = mBackstab.mWeapon.ptrOrEmpty();
        // Breaking the dagger can rebuild the viewmodel and clear mBackstab
        // inside unequipItem. The release key has already committed the hit.
        const float totalDamage = mBackstab.mTotalDamage;
        float remaining = std::max(0.f, totalDamage - mBackstab.mDealtDamage);
        const bool lethal = mBackstab.mLethal;

        mPtr.getClass().skillUsageSucceeded(mPtr, ESM::Skill::Sneak, ESM::Skill::Sneak_AvoidNotice);
        mPtr.getClass().skillUsageSucceeded(mPtr, ESM::Skill::ShortBlade, ESM::Skill::Weapon_SuccessfulHit);

        const osg::Vec3f neckPos = getMeleeTorsoPosition(victim) + osg::Vec3f(0.f, 0.f, 14.f);
        if (!rightWeapon.isEmpty())
        {
            MWMechanics::reduceWeaponCondition(totalDamage * 0.25f, true, rightWeapon, mPtr);
            MWMechanics::applyOnStrikeEnchantment(mPtr, victim, rightWeapon, neckPos);
        }

        if (!victimStats.isDead())
        {
            if (lethal)
                remaining = std::max(remaining, victimStats.getHealth().getCurrent() + 1.f);
            const ESM::RefId weaponId = rightWeapon.isEmpty() ? ESM::RefId() : rightWeapon.getCellRef().getRefId();
            victim.getClass().onHit(
                victim, { { "health", remaining } }, weaponId, mPtr, true, MWMechanics::DamageSourceType::Melee);
        }

        if (victimStats.isDead())
        {
            ++playerStats.mBrutalBackstabKills;
            victimStats.mBrutalBackstabVictim = false;
            // killDeadActors consumes the flag when it skips the ordinary death cry.
        }
        else
        {
            // Rare case: massive-HP boss survived a low-skill backstab — exit cleanly into combat.
            releaseBackstabVictim(victim);
            victimStats.setHitRecovery(true);
            MWBase::Environment::get().getMechanicsManager()->actorAttacked(victim, mPtr);
        }
    }

    bool CharacterController::updateBackstabVictim(float duration)
    {
        if (!mPtr.getClass().isNpc() || mPtr == getPlayer())
            return false;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!stats.mBrutalBackstabVictim)
            return false;
        if (stats.isDead())
        {
            stats.mBrutalBackstabVictim = false;
            return false;
        }
        const MWWorld::Ptr attacker = stats.mBrutalBackstabTarget.ptrOrEmpty();
        const bool attackerValid = !attacker.isEmpty() && attacker.isInCell() && attacker.getClass().isActor()
            && !attacker.getClass().getCreatureStats(attacker).isDead()
            && attacker.getClass().getCreatureStats(attacker).mBrutalBackstabPhase
                == static_cast<int>(BrutalBackstabPhase::Executing);
        if (!attackerValid)
        {
            releaseBackstabVictim(mPtr);
            return false;
        }

        auto& movement = mPtr.getClass().getMovementSettings(mPtr);
        std::fill(std::begin(movement.mPosition), std::end(movement.mPosition), 0.f);
        std::fill(std::begin(movement.mRotation), std::end(movement.mRotation), 0.f);
        movement.mSpeedFactor = 0.f;
        stats.setAttackingOrSpell(false);
        stats.mBrutalBlockRaised = stats.mBrutalParry = false;
        if (mAnimation)
        {
            mAnimation->setLegsYawRadians(0.f);
            mAnimation->setUpperBodyYawRadians(0.f);
            mAnimation->setBodyPitchRadians(0.f);
            mAnimation->enableHeadAnimation(false);
            mAnimation->runAnimation(std::max(duration, 0.f));
        }
        return true;
    }

    bool CharacterController::updateBackstab()
    {
        if (mPtr != getPlayer())
            return false;
        auto& playerStats = mPtr.getClass().getCreatureStats(mPtr);
        const auto syncStats = [&] {
            playerStats.mBrutalBackstabPhase = static_cast<int>(mBackstab.mPhase);
            playerStats.mBrutalBackstabTarget = mBackstab.mVictim;
        };

        if (mBackstab.mPhase == BrutalBackstabPhase::Executing)
        {
            const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
            const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            if (!canPlayBackstab(true) || mBackstab.mWeapon.ptrOrEmpty() != mWeapon
                || left == inventory.end() || mBackstab.mOffhandWeapon.ptrOrEmpty() != *left
                || !mAnimation->isPlaying(sBackstabOut))
            {
                cancelBackstab(false);
                mBrutalComboRelease = true;
                return false;
            }
            const auto world = MWBase::Environment::get().getWorld();
            const auto& position = mPtr.getRefData().getPosition();
            const float time = mAnimation->getCurrentTime(sBackstabOut);
            const float align = mAnimation->getTextKeyTime(sBackstabOut + ": align");
            const float release = mAnimation->getTextKeyTime(sBackstabOut + ": release");
            const float placed = backstabBlend((time - align) / .14f);
            const float raised = backstabBlend((time - .10f) / .27f);
            const float recovered = backstabBlend((time - release) / .34f);
            playerStats.mBrutalBackstabEyeLift = mBackstab.mEyeLift * raised * (1.f - recovered);
            const MWWorld::Ptr victim = mBackstab.mVictim.ptrOrEmpty();
            if (!mBackstab.mReleased)
            {
                if (victim.isEmpty() || !victim.isInCell() || !victim.getRefData().isEnabled()
                    || victim.getClass().getCreatureStats(victim).isDead()
                    || (position.asVec3() - mBackstab.mPlayerOrigin).length2() > 14.f * 14.f)
                {
                    cancelBackstab(false);
                    return false;
                }
                const auto& victimPosition = victim.getRefData().getPosition();
                const osg::Vec3f next = mBackstab.mVictimOrigin
                    + (mBackstab.mVictimGoal - mBackstab.mVictimOrigin) * placed;
                if (placed > 0.f && (next - victimPosition.asVec3()).length2() > .04f)
                {
                    if (!backstabPathClear(*world, victimPosition.asVec3(), next, world->getHalfExtents(victim)))
                    {
                        cancelBackstab(false);
                        return false;
                    }
                    world->moveObject(victim, next, true, false);
                }
                const float yaw = mBackstab.mVictimYaw
                    + std::remainder(mBackstab.mPairYaw - mBackstab.mVictimYaw, 2.f * osg::PIf) * placed;
                if (std::abs(std::remainder(yaw - victimPosition.rot[2], 2.f * osg::PIf)) > .001f)
                    world->rotateObject(victim, osg::Vec3f(0.f, 0.f, yaw));
            }
            const float yaw = mBackstab.mPlayerYaw
                + std::remainder(mBackstab.mPairYaw - mBackstab.mPlayerYaw, 2.f * osg::PIf) * raised;
            const float reach = backstabBlend(time / .14f);
            const float pitch = (mBackstab.mPlayerPitch * (1.f - reach) + mBackstab.mNeckPitch * reach)
                * (1.f - placed);
            if (std::abs(position.rot[0] - pitch) > .001f
                || std::abs(std::remainder(position.rot[2] - yaw, 2.f * osg::PIf)) > .001f)
                world->rotateObject(mPtr, osg::Vec3f(pitch, 0.f, yaw));
            syncStats();
            return true;
        }

        if (mBackstab.mPhase == BrutalBackstabPhase::Canceling)
        {
            if (!canPlayBackstab(true) || getAttackingOrSpell() || !mAnimation->isPlaying(sBackstabCancel))
            {
                mAnimation->disable(sBackstabCancel);
                mBackstab = {};
                syncStats();
                return false;
            }
            syncStats();
            return false;
        }

        if (mBackstab.mPhase == BrutalBackstabPhase::Entering || mBackstab.mPhase == BrutalBackstabPhase::Ready)
        {
            const MWWorld::Ptr locked = mBackstab.mVictim.ptrOrEmpty();
            MWWorld::Ptr target = (!locked.isEmpty() && canPlayBackstab(false) && isValidBackstabTarget(locked, true))
                ? locked
                : findBackstabTarget(true);
            if (target.isEmpty() || mUpperBodyState != UpperBodyState::WeaponEquipped)
            {
                cancelBackstab(true);
                return false;
            }
            mBackstab.mVictim = MWWorld::SafePtr(target);
            mBackstab.mAttackQueued |= getAttackingOrSpell();
            if (mBackstab.mPhase == BrutalBackstabPhase::Entering)
            {
                if (mAnimation->isPlaying(sBackstabIn))
                {
                    syncStats();
                    return mBackstab.mAttackQueued;
                }
                if (mBackstab.mAttackQueued)
                    return startBackstabExecution(target);
                mBackstab.mPhase = BrutalBackstabPhase::Ready;
                MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
                mAnimation->disable(sBackstabIn);
                playBlendedAnimation(sBackstabIdle, Priority_Weapon, MWRender::BlendMask_All,
                    false, 1.f, "start", "stop", 0.f, std::numeric_limits<uint32_t>::max(), true);
            }
            else if (mBackstab.mAttackQueued)
                return startBackstabExecution(target);
            syncStats();
            return false;
        }

        // Phase::None — auto-enter backstab ready stance when sneaking behind a valid humanoid NPC.
        if (mUpperBodyState == UpperBodyState::WeaponEquipped && !getAttackingOrSpell() && canPlayBackstab(false))
        {
            const MWWorld::Ptr target = findBackstabTarget(false);
            if (!target.isEmpty())
                enterBackstabStance(target);
        }
        return false;
    }

    bool CharacterController::canPlayAdrenalineFinisher(bool executing) const
    {
        const auto& settings = Settings::game();
        if (mPtr != getPlayer() || !settings.mBrutalEnabled || !brutalDmFirstPerson() || !mAnimation
            || (mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf())
            || mWeapon.isEmpty() || mWeapon.getType() != ESM::Weapon::sRecordId)
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!world->isFirstPerson() || world->isSwimming(mPtr) || world->isFlying(mPtr)
            || stats.isDead() || stats.isParalyzed() || stats.getKnockedDown()
            || stats.inPairedAnimation() || stats.mBrutalCarryingObject || mGroundFinisher
            || mBackstab.mPhase != BrutalBackstabPhase::None || isScriptedAnimPlaying() || stats.wasTeleported()
            || stats.getDrawState() != DrawState::Weapon)
            return false;
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (equipped == inventory.end() || *equipped != mWeapon)
            return false;
        if (!executing)
        {
            if (!world->isOnGround(mPtr) || stats.getHitRecovery() || stats.mBrutalBlockRequested
                || stats.mBrutalSlidePhase || stats.mBrutalSlideAttack)
                return false;
            if (mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None)
                return false;
            if (stats.mPowerStrike.token.empty() || stats.mPowerStrike.weapon.ptrOrEmpty() != mWeapon)
                return false;
            // Forward-step charged swings map to non-neutral "chop", backward-step swings map to "thrust".
            // Never hijack lateral sidestep slashes ("slash" or active strafe) into impale/dagger-throw.
            const float* move = mPtr.getClass().getMovementSettings(mPtr).mPosition;
            if (mAttackType == "slash" || std::abs(move[0]) > 0.2f)
                return false;
            const bool liveForwardOrBack = std::abs(move[1]) > 0.2f;
            const bool forwardOrBack = mAttackType == "thrust"
                || (mAttackType == "chop" && !mBrutalNeutralAttack)
                || liveForwardOrBack;
            if (!forwardOrBack)
                return false;
            if (isBrutalPlayerKicking() || isBrutalComboActive() || isBrutalShieldBlocking())
                return false;
        }
        return true;
    }

    MWWorld::Ptr CharacterController::findAdrenalineFinisherTarget(
        BrutalAdrenalineFinisherKind& outKind, osg::Vec3f& outGoal) const
    {
        outKind = BrutalAdrenalineFinisherKind::None;
        const bool dualDaggers = mWeaponTypeId == ESM::WeaponType::ShortBladeOneHand && hasBrutalOffhandDagger();
        const bool oneHandBlade = mWeaponTypeId == ESM::WeaponType::LongBladeOneHand
            || (mWeaponTypeId == ESM::WeaponType::ShortBladeOneHand && !hasBrutalOffhandDagger());
        if (!dualDaggers && !oneHandBlade)
            return MWWorld::Ptr();

        const BrutalAdrenalineFinisherKind candidateKind = dualDaggers
            ? BrutalAdrenalineFinisherKind::DaggerThrow
            : BrutalAdrenalineFinisherKind::SwordImpale;
        const std::string& playerClip = dualDaggers ? sDaggerThrow : sImpaleSword;
        const std::string& victimClip = dualDaggers ? sDieDaggersFront : sDieImpaled;
        if (!mAnimation->hasAnimation(playerClip))
            return MWWorld::Ptr();

        const auto world = MWBase::Environment::get().getWorld();
        const auto [eyeOrigin, aimDir] = getMeleeAim(mPtr);
        const osg::Vec3f playerPos = mPtr.getRefData().getPosition().asVec3();
        const float minDist = 24.f;
        const float maxDist = dualDaggers ? 340.f : 175.f;
        const float maxDeltaZ = dualDaggers ? 95.f : 52.f;

        float idealImpaleDist = 74.f;
        if (!dualDaggers)
        {
            float bladeLen = mWeaponTypeId == ESM::WeaponType::ShortBladeOneHand ? 22.f : 38.f;
            if (auto* playerNpc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
            {
                if (const auto blade = playerNpc->getWeaponBladeForBlood())
                    bladeLen = std::clamp((blade->second - blade->first).length(), 16.f, 65.f);
            }
            idealImpaleDist = std::clamp(44.f + bladeLen * .72f, 62.f, 94.f);
        }

        MWPhysics::RayCastingResult directHit;
        const std::array<MWWorld::Ptr, 1> ignorePlayer{ mPtr };
        const bool hasDirectHit = world->castRenderingRay(
            directHit, eyeOrigin, eyeOrigin + aimDir * (maxDist + 24.f), true, false, false, ignorePlayer, true, true);

        std::vector<MWWorld::Ptr> actors;
        MWBase::Environment::get().getMechanicsManager()->getActorsInRange(playerPos, maxDist + 24.f, actors);

        MWWorld::Ptr best;
        osg::Vec3f bestGoal;
        float bestScore = -1e9f;

        for (const auto& actor : actors)
        {
            if (actor.isEmpty() || !actor.isInCell() || !actor.getRefData().isEnabled()
                || !actor.getClass().isNpc() || actor == mPtr)
                continue;
            const auto& vStats = actor.getClass().getCreatureStats(actor);
            const auto& vNpcStats = actor.getClass().getNpcStats(actor);
            if (vStats.isDead() || vStats.getHealth().getCurrent() <= 0.f || vNpcStats.isWerewolf()
                || vStats.getKnockedDown() || vStats.inPairedAnimation()
                || !vStats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
                || vStats.mBrutalBackstabVictim || vStats.mBrutalGroundFinisherVictim
                || vStats.mBrutalAdrenalineFinisherVictim)
                continue;
            const auto* vAnim = world->getAnimation(actor);
            if (!vAnim || !vAnim->hasAnimation(victimClip) || !world->isOnGround(actor)
                || world->isSwimming(actor) || world->isFlying(actor) || world->isNpcGroundedRagdoll(actor))
                continue;

            const osg::Vec3f vPos = actor.getRefData().getPosition().asVec3();
            const osg::Vec3f delta = vPos - playerPos;
            if (std::abs(delta.z()) > maxDeltaZ)
                continue;
            osg::Vec3f forward(delta.x(), delta.y(), 0.f);
            const float dist = forward.normalize();
            if (dist < minDist || dist > maxDist)
                continue;

            const osg::Vec3f extent = world->getHalfExtents(actor);
            const float feetZ = vPos.z();
            float topZ = feetZ + extent.z() * 2.f;
            if (const auto head = vAnim->getBoneWorldMatrix("Bip01 Head"))
                topZ = std::max(topZ, static_cast<float>(head->getTrans().z()) + 12.f);
            const float height = std::max(topZ - feetZ, 40.f);

            const bool exactMeshHit = hasDirectHit && directHit.mHitObject == actor;
            osg::Vec3f samplePoint;
            float alignCos = 1.f;
            if (exactMeshHit)
            {
                samplePoint = directHit.mHitPos;
            }
            else
            {
                const float aimHoriz2 = aimDir.x() * aimDir.x() + aimDir.y() * aimDir.y();
                if (aimHoriz2 < 1e-4f)
                    continue;
                const float tProj = ((vPos.x() - eyeOrigin.x()) * aimDir.x()
                    + (vPos.y() - eyeOrigin.y()) * aimDir.y()) / aimHoriz2;
                if (tProj <= 0.f || tProj > maxDist + 24.f)
                    continue;
                samplePoint = eyeOrigin + aimDir * tProj;
                const float lateral = std::hypot(samplePoint.x() - vPos.x(), samplePoint.y() - vPos.y());
                if (lateral > extent.x() * 1.45f + 10.f)
                    continue;
                osg::Vec3f toSample = samplePoint - eyeOrigin;
                if (toSample.normalize() < 1e-3f)
                    continue;
                alignCos = aimDir * toSample;
                if (alignCos < .94f)
                    continue;
            }

            if (vStats.mWristWound.active() || (!dualDaggers && vStats.mBrutalBlockRaised))
                continue;
            const float zFrac = (samplePoint.z() - feetZ) / height;
            if (dualDaggers)
            {
                // Dual daggers adrenaline throw: accept anywhere on the torso, neck, or head;
                // the throw animation aligns onto Bip01 Neck automatically.
                if (zFrac < .25f || zFrac > 1.05f)
                    continue;
                osg::Vec3f neckPos = vPos + osg::Vec3f(0.f, 0.f, height * .78f);
                if (const auto neck = vAnim->getBoneWorldMatrix("Bip01 Neck"))
                    neckPos = neck->getTrans();
                if (world->getRayCasting()->castRay(eyeOrigin, neckPos, { mPtr, actor }, {},
                        sFinisherGround | MWPhysics::Layers::ACTOR).mHit)
                    continue;
            }
            else
            {
                // 1H sword/dagger adrenaline impale: aimed anywhere on the torso.
                if (zFrac < .25f || zFrac > .90f)
                    continue;
                osg::Vec3f bellyPos = vPos + osg::Vec3f(0.f, 0.f, height * .54f);
                if (const auto spine = vAnim->getBoneWorldMatrix("Bip01 Spine1"))
                    bellyPos = spine->getTrans();
                if (world->getRayCasting()->castRay(eyeOrigin, bellyPos, { mPtr, actor }, {},
                        sFinisherGround | MWPhysics::Layers::ACTOR).mHit)
                    continue;
            }

            const auto placed = dualDaggers
                ? adrenalineThrowPlacement(*world, mPtr, actor, forward)
                : adrenalineImpalePlacement(*world, mPtr, actor, forward, idealImpaleDist);
            if (!placed)
                continue;

            const float score = (exactMeshHit ? 10.f : 0.f) + alignCos * 4.f - dist * .005f;
            if (score > bestScore)
            {
                bestScore = score;
                best = actor;
                bestGoal = *placed;
            }
        }

        if (!best.isEmpty())
        {
            outKind = candidateKind;
            outGoal = bestGoal;
        }
        return best;
    }

    bool CharacterController::startAdrenalineFinisher()
    {
        if (!canPlayAdrenalineFinisher(false))
            return false;

        BrutalAdrenalineFinisherKind kind = BrutalAdrenalineFinisherKind::None;
        osg::Vec3f goal;
        const MWWorld::Ptr victim = findAdrenalineFinisherTarget(kind, goal);
        if (victim.isEmpty() || kind == BrutalAdrenalineFinisherKind::None)
            return false;

        const auto world = MWBase::Environment::get().getWorld();
        auto* victimAnim = world->getAnimation(victim);
        if (!victimAnim)
            return false;

        const auto& playerPos = mPtr.getRefData().getPosition();
        const auto& victimPos = victim.getRefData().getPosition();
        osg::Vec3f forward = victimPos.asVec3() - playerPos.asVec3();
        forward.z() = 0.f;
        const float distance = forward.normalize();
        if (distance < .01f)
            return false;

        auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto rightSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (rightSlot == inv.end())
            return false;
        MWWorld::Ptr rightWeapon = *rightSlot;
        MWWorld::Ptr leftWeapon;
        if (kind == BrutalAdrenalineFinisherKind::DaggerThrow)
        {
            const auto leftSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            if (leftSlot == inv.end())
                return false;
            leftWeapon = *leftSlot;
        }

        const auto& wData = rightWeapon.get<ESM::Weapon>()->mBase->mData;
        float baseDmg = static_cast<float>(std::max({ wData.mChop[1], wData.mSlash[1], wData.mThrust[1] }));
        MWMechanics::adjustWeaponDamage(baseDmg, rightWeapon, mPtr);
        MWMechanics::resistNormalWeapon(victim, mPtr, rightWeapon, baseDmg);
        MWMechanics::applyWerewolfDamageMult(victim, rightWeapon, baseDmg);

        auto& playerStats = mPtr.getClass().getCreatureStats(mPtr);
        auto& victimStats = victim.getClass().getCreatureStats(victim);
        const float victimHp = victimStats.getHealth().getCurrent();
        const float totalDamage = std::max(std::max(30.f, baseDmg) * 6.f + 160.f, victimHp + 5.f);

        const std::string token = playerStats.mPowerStrike.token;
        osg::Vec3f outward = -forward;
        const osg::Vec3f reportPos = adrenalineFinisherContact(
            victim, kind == BrutalAdrenalineFinisherKind::DaggerThrow ? "Bip01 Neck" : "Bip01 Spine1", outward);
        MWMechanics::BrutalAdrenalineCounterKind counterKind = MWMechanics::BrutalAdrenalineCounterKind::None;
        // Beyond melee contact, resistance turns the execution into a
        // defendable projectile. Roll once, before locking either participant.
        const bool ranged = kind == BrutalAdrenalineFinisherKind::DaggerThrow
            && distance > getMeleeWeaponReach(mPtr, rightWeapon) + world->getHalfExtents(victim).y();
        const float chance = ranged ? getBrutalAdrenalineCounterChance(victim, mPtr) : 0.f;
        const bool resisted = chance >= 1.f || (chance > 0.f && Misc::Rng::rollProbability(world->getPrng()) < chance);
        const auto counter = ranged ? BrutalAdrenalineCounterOutcome::None
            : tryCounterBrutalAdrenalineMelee(mPtr, victim, rightWeapon, reportPos, true, true, &counterKind);
        if (counter == MWMechanics::BrutalAdrenalineCounterOutcome::Countered)
        {
            // Let the player's charged swing actually release and fly straight
            // into the already-countering defender so clash and counter feel
            // like one continuous combat event rather than a vanished attack.
            playerStats.mBrutalPowerCounter = {};
            playerStats.mBrutalPowerCounter.token = token;
            playerStats.mBrutalPowerCounter.target = MWWorld::SafePtr(victim);
            playerStats.mBrutalPowerCounter.weapon = MWWorld::SafePtr(rightWeapon);
            playerStats.mBrutalPowerCounter.kind = counterKind;
            playerStats.mBrutalPowerCounter.outcome = CreatureStats::BrutalPowerCounter::Outcome::Countered;
            return false;
        }
        if (counter == MWMechanics::BrutalAdrenalineCounterOutcome::Resisted)
        {
            // Strong target resists the cutscene instant-kill (e.g. undetected stealth or
            // external-AI suppression): fall through to an ordinary powered melee hit and
            // preserve this roll so Actor::hit applies the empowered critical without re-rolling.
            playerStats.mBrutalPowerCounter = {};
            playerStats.mBrutalPowerCounter.token = token;
            playerStats.mBrutalPowerCounter.target = MWWorld::SafePtr(victim);
            playerStats.mBrutalPowerCounter.weapon = MWWorld::SafePtr(rightWeapon);
            playerStats.mBrutalPowerCounter.outcome = CreatureStats::BrutalPowerCounter::Outcome::Resisted;
            return false;
        }

        // Commit the charge once. A resisted throw can still miss, so do not
        // report a melee block before the projectile has even reached its target.
        playerStats.mLastConsumedPowerStrikeToken = token;
        playerStats.mPowerStrike = {};
        const uint64_t attackId = MWMechanics::nextCombatAttackId();
        const auto lua = MWBase::Environment::get().getLuaManager();
        if (resisted)
            lua->projectileFinisher(mPtr, victim, attackId, "launched", token);
        else
            lua->meleeResolved(mPtr, victim, rightWeapon, attackId, token, true, true, false, totalDamage, 1.f, reportPos);

        mAdrenalineFinisher = {};
        mAdrenalineFinisher.mKind = kind;
        mAdrenalineFinisher.mVictim = MWWorld::SafePtr(victim);
        mAdrenalineFinisher.mWeapon = MWWorld::SafePtr(rightWeapon);
        mAdrenalineFinisher.mOffhandWeapon = leftWeapon.isEmpty() ? MWWorld::SafePtr() : MWWorld::SafePtr(leftWeapon);
        mAdrenalineFinisher.mPlayerOrigin = playerPos.asVec3();
        mAdrenalineFinisher.mVictimOrigin = victimPos.asVec3();
        mAdrenalineFinisher.mVictimGoal = goal;
        mAdrenalineFinisher.mPlayerYaw = playerPos.rot[2];
        mAdrenalineFinisher.mPlayerPitch = playerPos.rot[0];
        mAdrenalineFinisher.mVictimYaw = victimPos.rot[2];
        mAdrenalineFinisher.mPairYaw = std::atan2(forward.x(), forward.y());
        mAdrenalineFinisher.mTotalDamage = totalDamage;
        mAdrenalineFinisher.mLethal = !resisted;
        mAdrenalineFinisher.mDaggerAttackId = attackId;

        if (kind == BrutalAdrenalineFinisherKind::SwordImpale)
        {
            if (const auto spine = victimAnim->getBoneWorldMatrix("Bip01 Spine2"))
            {
                const osg::Vec3f toward = osg::Vec3f(spine->getTrans()) - getMeleeAim(mPtr).first;
                mAdrenalineFinisher.mTargetPitch = std::clamp(
                    -std::atan2(toward.z(), std::hypot(toward.x(), toward.y())), -.45f, .68f);
            }
            mAdrenalineFinisher.mEyeLift = 0.f;
        }
        else
        {
            if (const auto neck = victimAnim->getBoneWorldMatrix("Bip01 Neck"))
            {
                const osg::Vec3f toward = osg::Vec3f(neck->getTrans()) - getMeleeAim(mPtr).first;
                mAdrenalineFinisher.mTargetPitch = std::clamp(
                    -std::atan2(toward.z(), std::hypot(toward.x(), toward.y())), -.45f, .45f);
            }
        }

        playerStats.mBrutalAdrenalineFinisherKind = static_cast<int>(kind);
        playerStats.mBrutalAdrenalineFinisherTarget = MWWorld::SafePtr(victim);
        playerStats.mBrutalAdrenalineFinisherEyeLift = 0.f;

        if (!resisted)
        {
            victimStats.mBrutalAdrenalineFinisherVictim = true;
            victimStats.mBrutalAdrenalineFinisherVictimKind = static_cast<int>(kind);
            victimStats.mBrutalAdrenalineFinisherTarget = MWWorld::SafePtr(mPtr);
            victimStats.mBrutalSuppressDeathCry = true;
            world->queueMovement(victim, {});
            world->clearActorExternalVelocity(victim);
        }
        mSmoothedSpeed = osg::Vec2f();
        world->queueMovement(mPtr, {});
        world->clearActorExternalVelocity(mPtr);

        mReadyToHit = false;
        mBrutalChargedHold = false;
        mBrutalGuardCharge = false;
        mBrutalFast = BrutalFast::None;
        resetBrutalFastContinuation();
        mUpperBodyState = UpperBodyState::WeaponEquipped;
        setAttackingOrSpell(false);
        world->breakInvisibility(mPtr);
        MWBase::Environment::get().getWindowManager()->setEnemy(victim);
        MWBase::Environment::get().getMechanicsManager()->actorAttacked(victim, mPtr);

        const std::string& clip = kind == BrutalAdrenalineFinisherKind::SwordImpale ? sImpaleSword : sDaggerThrow;
        {
            MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
            mAnimation->disable(mCurrentWeapon);
            playBlendedAnimation(clip, Priority_Knockdown, MWRender::BlendMask_All, true, 1.f, "start", "stop", 0.f, 0);
        }
        if (resisted)
            Log(Debug::Info) << "Brutal adrenaline dagger throw resisted by " << victim.getCellRef().getRefId();
        else
            Log(Debug::Info) << "Brutal adrenaline finisher (" << clip << "): executing on "
                             << victim.getCellRef().getRefId() << " (dmg=" << totalDamage << ", hp=" << victimHp << ")";
        return true;
    }

    void CharacterController::releaseAdrenalineFinisherVictim(const MWWorld::Ptr& victim)
    {
        if (victim.isEmpty() || !victim.getClass().isActor() || !victim.getRefData().getCustomData())
            return;
        auto& victimStats = victim.getClass().getCreatureStats(victim);
        victimStats.mBrutalAdrenalineFinisherVictim = false;
        victimStats.mBrutalAdrenalineFinisherVictimKind = 0;
        victimStats.mBrutalAdrenalineFinisherVictimDamage = 0.f;
        victimStats.mBrutalAdrenalineFinisherVictimWeapon = {};
        victimStats.mBrutalAdrenalineFinisherVictimLethal = false;
        if (!victimStats.isDead())
        {
            victimStats.mBrutalAdrenalineFinisherTarget = {};
            victimStats.mBrutalSuppressDeathCry = false;
        }
        if (auto* victimAnim = MWBase::Environment::get().getWorld()->getAnimation(victim))
        {
            if (!victimStats.isDead())
            {
                victimAnim->disable(sDieImpaled);
                victimAnim->disable(sDieDaggersFront);
                victimAnim->enableHeadAnimation(true);
            }
        }
    }

    void CharacterController::cancelAdrenalineFinisher()
    {
        if (mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::None)
            return;
        if (auto* playerNpc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
            playerNpc->clearBrutalThrownDagger();
        const MWWorld::Ptr victim = mAdrenalineFinisher.mVictim.ptrOrEmpty();
        if (!victim.isEmpty() && mAdrenalineFinisher.mLethal && !mAdrenalineFinisher.mReleased)
        {
            // For DaggerThrow, once the dagger has hit, the victim owns their own death clip independently.
            const bool victimIndependent = mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::DaggerThrow
                && mAdrenalineFinisher.mDaggerHit;
            if (!victimIndependent)
                releaseAdrenalineFinisherVictim(victim);
        }
        if (mAnimation)
        {
            mAnimation->disable(sImpaleSword);
            mAnimation->disable(sDaggerThrow);
        }
        // An interrupted impale still wears the blade if it made contact.
        // Clear the action before unequipping can re-enter cancellation.
        const bool interrupted = mAdrenalineFinisher.mImpaled && !mAdrenalineFinisher.mReleased;
        const float damage = mAdrenalineFinisher.mTotalDamage;
        MWWorld::Ptr weapon = interrupted ? mAdrenalineFinisher.mWeapon.ptrOrEmpty() : MWWorld::Ptr();
        mAdrenalineFinisher = {};
        if (mPtr.getClass().isActor() && mPtr.getRefData().getCustomData())
        {
            auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            stats.mBrutalAdrenalineFinisherKind = 0;
            stats.mBrutalAdrenalineFinisherTarget = {};
            stats.mBrutalAdrenalineFinisherEyeLift = 0.f;
            if (mAnimation && !weapon.isEmpty())
            {
                const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
                const auto slot = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (slot != inventory.end() && *slot == weapon)
                    MWMechanics::reduceWeaponCondition(damage * .2f, true, weapon, mPtr);
            }
        }
    }

    void CharacterController::onAdrenalineImpaleHit()
    {
        if (mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::SwordImpale || mAdrenalineFinisher.mImpaled)
            return;
        const MWWorld::Ptr victim = mAdrenalineFinisher.mVictim.ptrOrEmpty();
        if (victim.isEmpty() || !victim.getClass().isNpc())
            return;
        auto& victimStats = victim.getClass().getCreatureStats(victim);
        if (victimStats.isDead())
            return;
        mAdrenalineFinisher.mImpaled = true;

        const auto world = MWBase::Environment::get().getWorld();
        const auto sndMgr = MWBase::Environment::get().getSoundManager();
        if (auto* victimAnim = world->getAnimation(victim))
        {
            victimAnim->play(sDieImpaled, Priority_Knockdown, MWRender::BlendMask_All, false, 1.f, "start", "stop", 0.f, 0);
            victimAnim->enableHeadAnimation(false);
        }

        // Drop the victim's weapon & shield so their hands clutch the impaling blade naturally.
        const osg::Vec3f dropVel(std::sin(mAdrenalineFinisher.mPairYaw) * 45.f,
            std::cos(mAdrenalineFinisher.mPairYaw) * 45.f, 35.f);
        world->disarmNpcWeapon(victim, dropVel);
        world->disarmNpcShield(victim, -dropVel * .6f + osg::Vec3f(0.f, 0.f, 45.f));

        if (Settings::game().mBrutalCombatSounds)
        {
            sndMgr->playSound3D(victim, ESM::RefId::stringRefId("Brutal Backstab Stab"), 1.f, 1.f);
            sndMgr->playSound3D(victim, ESM::RefId::stringRefId(adrenalineVoiceId(victim)), 1.f, 1.f, MWSound::Type::Voice);
        }

        osg::Vec3f outward = mPtr.getRefData().getPosition().asVec3() - victim.getRefData().getPosition().asVec3();
        outward.z() = 0.f;
        if (outward.normalize() < 1e-3f)
            outward = osg::Vec3f(0.f, 1.f, 0.f);
        const osg::Vec3f contact = adrenalineFinisherContact(victim, "Bip01 Spine1", outward);
        const int bloodType = victim.get<ESM::NPC>()->mBase->mBloodType;
        const bool redBlood = bloodType == 0;
        if (Settings::game().mBrutalEnabled && Settings::game().mBrutalBloodEffects)
            world->spawnBrutalImpact("blood", contact, outward, 2.0f, true, bloodType, "stab");
        if (Settings::game().mBrutalEnabled && Settings::game().mNpcBloodDecals && redBlood)
        {
            if (auto* victimNpc = dynamic_cast<MWRender::NpcAnimation*>(world->getAnimation(victim)))
                if (victimNpc->addBloodDecal(contact, outward, "stab", true, -1))
                    MWBase::Environment::get().getLuaManager()->storeNpcBloodDecals(victim, victimNpc->getBloodDecalData());
        }
        if (auto* playerNpc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
            if (Settings::game().mBrutalEnabled && Settings::game().mBrutalWeaponBlood && redBlood)
                playerNpc->addWeaponBlood(contact, "stab", true);

        MWWorld::Ptr weapon = mAdrenalineFinisher.mWeapon.ptrOrEmpty();
        if (!weapon.isEmpty())
        {
            const auto& skill = weapon.getClass().getEquipmentSkill(weapon);
            if (!skill.empty())
                mPtr.getClass().skillUsageSucceeded(mPtr, skill, ESM::Skill::Weapon_SuccessfulHit);
            MWMechanics::applyOnStrikeEnchantment(mPtr, victim, weapon, contact, false, true);
        }

        if (!victimStats.isDead())
        {
            const float hp = victimStats.getHealth().getCurrent();
            float chunk = mAdrenalineFinisher.mTotalDamage * .35f;
            if (hp - chunk <= 1.f)
                chunk = std::max(0.f, hp - 1.f);
            if (chunk > 0.f)
            {
                const ESM::RefId weaponId = weapon.isEmpty() ? ESM::RefId() : weapon.getCellRef().getRefId();
                mAdrenalineFinisher.mDealtDamage += chunk;
                victim.getClass().onHit(
                    victim, { { "health", chunk } }, weaponId, mPtr, true, MWMechanics::DamageSourceType::Melee);
            }
        }
    }

    void CharacterController::onAdrenalineImpaleKickHit()
    {
        if (mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::SwordImpale || mAdrenalineFinisher.mReleased)
            return;
        mAdrenalineFinisher.mReleased = true;

        const MWWorld::Ptr victim = mAdrenalineFinisher.mVictim.ptrOrEmpty();
        if (victim.isEmpty() || !victim.getClass().isNpc())
            return;

        const auto world = MWBase::Environment::get().getWorld();
        const auto sndMgr = MWBase::Environment::get().getSoundManager();
        if (Settings::game().mBrutalCombatSounds)
            sndMgr->playSound3D(victim, ESM::RefId::stringRefId("Brutal Kick Hit"), 1.f, 1.f);

        const osg::Vec3f forward(std::sin(mAdrenalineFinisher.mPairYaw), std::cos(mAdrenalineFinisher.mPairYaw), 0.f);
        osg::Vec3f outward = -forward;
        const osg::Vec3f contact = adrenalineFinisherContact(victim, "Bip01 Spine1", outward);
        const int bloodType = victim.get<ESM::NPC>()->mBase->mBloodType;
        if (Settings::game().mBrutalEnabled && Settings::game().mBrutalBloodEffects)
            world->spawnBrutalImpact("blood", contact, outward, 2.2f, true, bloodType, "kick");

        auto& playerStats = mPtr.getClass().getCreatureStats(mPtr);
        auto& victimStats = victim.getClass().getCreatureStats(victim);
        MWWorld::Ptr weapon = mAdrenalineFinisher.mWeapon.ptrOrEmpty();
        const float wear = mAdrenalineFinisher.mImpaled ? mAdrenalineFinisher.mTotalDamage * .2f : 0.f;

        if (!victimStats.isDead())
        {
            float remaining = std::max(0.f, mAdrenalineFinisher.mTotalDamage - mAdrenalineFinisher.mDealtDamage);
            if (mAdrenalineFinisher.mLethal)
                remaining = std::max(remaining, victimStats.getHealth().getCurrent() + 5.f);
            const ESM::RefId weaponId = weapon.isEmpty() ? ESM::RefId() : weapon.getCellRef().getRefId();
            victim.getClass().onHit(
                victim, { { "health", remaining } }, weaponId, mPtr, true, MWMechanics::DamageSourceType::Melee);
        }

        if (victimStats.isDead())
        {
            ++playerStats.mBrutalAdrenalineFinisherKills;
            victimStats.mBrutalAdrenalineFinisherVictim = false;
            victimStats.mBrutalAdrenalineFinisherVictimKind = 0;
            const osg::Vec3f kickVelocity = forward * 260.f + osg::Vec3f(0.f, 0.f, 55.f);
            world->startNpcRagdoll(victim, kickVelocity, contact);
        }
        else
        {
            releaseAdrenalineFinisherVictim(victim);
            victimStats.setHitRecovery(true);
            MWBase::Environment::get().getMechanicsManager()->actorAttacked(victim, mPtr);
        }
        // A broken blade unequips synchronously and clears the paired action.
        // Finish the hit and hand the victim to physics before releasing it.
        if (wear > 0.f && !weapon.isEmpty())
            MWMechanics::reduceWeaponCondition(wear, true, weapon, mPtr);
    }

    void CharacterController::onAdrenalineDaggerThrowRelease()
    {
        if (mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::DaggerThrow
            || mAdrenalineFinisher.mDaggerFlying || mAdrenalineFinisher.mDaggerHit)
            return;

        const MWWorld::Ptr victim = mAdrenalineFinisher.mVictim.ptrOrEmpty();
        if (victim.isEmpty() || !victim.getClass().isNpc())
            return;

        const auto world = MWBase::Environment::get().getWorld();
        if (Settings::game().mBrutalCombatSounds)
            MWBase::Environment::get().getSoundManager()->playSound3D(
                mPtr, ESM::RefId::stringRefId("Brutal Dagger Throw"), 1.f, 1.f);

        auto [eyePos, aimDir] = getMeleeAim(mPtr);
        osg::Vec3f right = aimDir ^ osg::Z_AXIS;
        if (right.normalize() < 1e-4f)
            right = osg::X_AXIS;
        const osg::Vec3f up = right ^ aimDir;
        osg::Vec3f startPos = eyePos + aimDir * 26.f + right * 7.f - up * 2.5f;
        if (const auto hand = mAnimation->getBoneWorldMatrix("Bip01 R Hand"))
            startPos = startPos * .65f + osg::Vec3f(hand->getTrans()) * .35f;

        osg::Vec3f targetPos = MWMechanics::getMeleeTorsoPosition(victim) + osg::Vec3f(0.f, 0.f, 16.f);
        if (const auto* victimAnim = world->getAnimation(victim))
        {
            if (const auto neck = victimAnim->getBoneWorldMatrix("Bip01 Neck"))
                targetPos = neck->getTrans() - osg::Vec3f(0.f, 0.f, 2.f);
            else if (const auto spine2 = victimAnim->getBoneWorldMatrix("Bip01 Spine2"))
                targetPos = spine2->getTrans() + osg::Vec3f(0.f, 0.f, 6.f);
        }

        osg::Vec3f dir = targetPos - startPos;
        const float dist = dir.normalize();
        if (dist < 1e-3f)
            dir = aimDir;

        if (!mAdrenalineFinisher.mLethal)
            tryCounterBrutalAdrenalineRanged(mPtr, victim, startPos, dir);

        mAdrenalineFinisher.mDaggerFlying = true;
        mAdrenalineFinisher.mDaggerStart = startPos;
        mAdrenalineFinisher.mDaggerTarget = targetPos;
        mAdrenalineFinisher.mDaggerDir = dir;
        mAdrenalineFinisher.mDaggerElapsed = 0.f;
        mAdrenalineFinisher.mDaggerDuration = std::clamp(dist / 1450.f, .045f, .24f);

        const MWWorld::Ptr weapon = mAdrenalineFinisher.mWeapon.ptrOrEmpty();
        if (!weapon.isEmpty() && weapon.getType() == ESM::Weapon::sRecordId)
        {
            const auto* record = weapon.get<ESM::Weapon>()->mBase;
            if (record && !record->mModel.empty())
            {
                const auto model = Misc::ResourceHelpers::correctMeshPath(record->mModel.getNormalized());
                const bool backward = MWRender::projectileModelFacesBackward(model);
                if (auto* playerNpc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                    playerNpc->setBrutalThrownDagger(model, makeFlyingDaggerMatrix(startPos, dir, 0.f, backward));
            }
        }
    }

    void CharacterController::onAdrenalineDaggerThrowImpact()
    {
        if (mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::DaggerThrow || mAdrenalineFinisher.mDaggerHit)
            return;
        mAdrenalineFinisher.mDaggerFlying = false;
        mAdrenalineFinisher.mDaggerHit = true;
        mAdrenalineFinisher.mReleased = true;

        if (auto* playerNpc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
            playerNpc->clearBrutalThrownDagger();

        const MWWorld::Ptr victim = mAdrenalineFinisher.mVictim.ptrOrEmpty();
        if (victim.isEmpty() || !victim.getClass().isNpc())
            return;
        auto& victimStats = victim.getClass().getCreatureStats(victim);
        if (victimStats.isDead())
            return;

        const auto world = MWBase::Environment::get().getWorld();
        const auto sndMgr = MWBase::Environment::get().getSoundManager();
        auto* victimAnim = world->getAnimation(victim);

        osg::Vec3f flight = mAdrenalineFinisher.mDaggerDir;
        if (flight.normalize() < 1e-4f)
            flight = osg::Vec3f(std::sin(mAdrenalineFinisher.mPairYaw), std::cos(mAdrenalineFinisher.mPairYaw), 0.f);

        if (!mAdrenalineFinisher.mLethal)
        {
            // Keep the release ray fixed so a sidestep really clears it.
            // Reuse projectile shield contact, impact and resisted damage.
            const auto weapon = mAdrenalineFinisher.mWeapon.ptrOrEmpty();
            if (weapon.isEmpty() || !victim.isInCell() || victim.getCell() != mPtr.getCell()
                || !victim.getRefData().isEnabled())
                return;
            const auto target = mAdrenalineFinisher.mDaggerTarget;
            const auto path = std::pair{ mAdrenalineFinisher.mDaggerStart, target };
            const auto contact = victimAnim ? victimAnim->findProjectileContact(target, flight) : std::nullopt;
            projectileHit(mPtr, victim, weapon, weapon, target, 1.f, 1.f, &path, mAdrenalineFinisher.mDaggerAttackId,
                true, contact ? &*contact : nullptr, false, 1.f, true, true);
            return;
        }

        osg::Vec3f neckPos = mAdrenalineFinisher.mDaggerTarget;
        if (victimAnim)
        {
            if (const auto neck = victimAnim->getBoneWorldMatrix("Bip01 Neck"))
                neckPos = neck->getTrans() - osg::Vec3f(0.f, 0.f, 2.f);
        }

        // Stick the thrown right-hand dagger right into the victim's neck/upper chest bone.
        MWWorld::Ptr weapon = mAdrenalineFinisher.mWeapon.ptrOrEmpty();
        if (victimAnim && !weapon.isEmpty() && weapon.getType() == ESM::Weapon::sRecordId)
        {
            const auto* record = weapon.get<ESM::Weapon>()->mBase;
            if (record && !record->mModel.empty())
            {
                const auto model = Misc::ResourceHelpers::correctMeshPath(record->mModel.getNormalized());
                auto contact = victimAnim->findProjectileContact(neckPos, flight);
                if (!contact)
                    contact = MWRender::ProjectileContact{ neckPos - flight * 3.5f, -flight, -1 };
                victimAnim->attachStuckProjectile(
                    model, *contact, flight, weapon.getCellRef().getRefId(), nullptr, 9.5f);
            }
        }

        if (Settings::game().mBrutalCombatSounds)
        {
            sndMgr->playSound3D(victim, ESM::RefId::stringRefId("Brutal Dagger Throw Hit"), 1.f, 1.f);
            sndMgr->playSound3D(victim, ESM::RefId::stringRefId(adrenalineVoiceId(victim)), 1.f, 1.f, MWSound::Type::Voice);
        }

        osg::Vec3f outward = -flight;
        const osg::Vec3f contact = adrenalineFinisherContact(victim, "Bip01 Neck", outward);
        const int bloodType = victim.get<ESM::NPC>()->mBase->mBloodType;
        const bool redBlood = bloodType == 0;
        if (Settings::game().mBrutalEnabled && Settings::game().mBrutalBloodEffects)
            world->spawnBrutalImpact("blood", contact, outward, 2.2f, true, bloodType, "stab");
        if (Settings::game().mBrutalEnabled && Settings::game().mNpcBloodDecals && redBlood)
        {
            if (auto* victimNpc = dynamic_cast<MWRender::NpcAnimation*>(victimAnim))
                if (victimNpc->addBloodDecal(contact, outward, "stab", true, -1))
                    MWBase::Environment::get().getLuaManager()->storeNpcBloodDecals(victim, victimNpc->getBloodDecalData());
        }

        // Drop the victim's weapon & shield so they clutch their bleeding throat.
        const osg::Vec3f dropVel = flight * 55.f + osg::Vec3f(0.f, 0.f, 40.f);
        world->disarmNpcWeapon(victim, dropVel);
        world->disarmNpcShield(victim, -flight * 35.f + osg::Vec3f(0.f, 0.f, 40.f));

        if (victimAnim)
        {
            victimAnim->play(sDieDaggersFront, Priority_Knockdown, MWRender::BlendMask_All, false, 1.f, "start", "stop", 0.f, 0);
            victimAnim->enableHeadAnimation(false);
        }

        if (!weapon.isEmpty())
        {
            mPtr.getClass().skillUsageSucceeded(mPtr, ESM::Skill::ShortBlade, ESM::Skill::Weapon_SuccessfulHit);
            MWMechanics::applyOnStrikeEnchantment(mPtr, victim, weapon, contact, false, true);
        }

        const osg::Vec3f flatDir(std::sin(mAdrenalineFinisher.mPairYaw), std::cos(mAdrenalineFinisher.mPairYaw), 0.f);
        if (victimStats.isDead())
        {
            ++mPtr.getClass().getCreatureStats(mPtr).mBrutalAdrenalineFinisherKills;
            victimStats.mBrutalAdrenalineFinisherVictim = false;
            victimStats.mBrutalAdrenalineFinisherVictimKind = 0;
            victimStats.mBrutalAdrenalineFinisherVictimDamage = 0.f;
            victimStats.mBrutalAdrenalineFinisherVictimLethal = false;
            victimStats.mBrutalAdrenalineFinisherVictimWeapon = {};
            world->startNpcRagdoll(victim, flatDir * 22.f + osg::Vec3f(0.f, 0.f, -15.f), std::nullopt);
            return;
        }

        const float hp = victimStats.getHealth().getCurrent();
        float chunk = mAdrenalineFinisher.mTotalDamage * .35f;
        if (hp - chunk <= 1.f)
            chunk = std::max(0.f, hp - 1.f);
        if (chunk > 0.f)
        {
            const ESM::RefId weaponId = weapon.isEmpty() ? ESM::RefId() : weapon.getCellRef().getRefId();
            mAdrenalineFinisher.mDealtDamage += chunk;
            victim.getClass().onHit(
                victim, { { "health", chunk } }, weaponId, mPtr, true, MWMechanics::DamageSourceType::Melee);
        }

        // Hand off lethal finish to the victim's independent throat-clutch animation.
        // Gentle backward/downward slump matching the end of @die_daggers_front (no neck kick).
        victimStats.mBrutalAdrenalineFinisherVictim = true;
        victimStats.mBrutalAdrenalineFinisherVictimKind = static_cast<int>(BrutalAdrenalineFinisherKind::DaggerThrow);
        victimStats.mBrutalAdrenalineFinisherVictimDamage
            = std::max(0.f, mAdrenalineFinisher.mTotalDamage - mAdrenalineFinisher.mDealtDamage);
        victimStats.mBrutalAdrenalineFinisherVictimWeapon = mAdrenalineFinisher.mWeapon;
        victimStats.mBrutalAdrenalineFinisherVictimPush = flatDir * 22.f + osg::Vec3f(0.f, 0.f, -15.f);
        victimStats.mBrutalAdrenalineFinisherVictimLethal = mAdrenalineFinisher.mLethal;
        // The victim must own the complete payload before a broken dagger
        // changes the equipped set and resets the player's action.
        if (!weapon.isEmpty())
            MWMechanics::reduceWeaponCondition(mAdrenalineFinisher.mTotalDamage * .2f, true, weapon, mPtr);
    }

    bool CharacterController::updateAdrenalineFinisherVictim(float duration)
    {
        if (!mPtr.getClass().isNpc() || mPtr == getPlayer())
            return false;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!stats.mBrutalAdrenalineFinisherVictim)
            return false;
        if (stats.isDead())
        {
            stats.mBrutalAdrenalineFinisherVictim = false;
            stats.mBrutalAdrenalineFinisherVictimKind = 0;
            return false;
        }

        const MWWorld::Ptr attacker = stats.mBrutalAdrenalineFinisherTarget.ptrOrEmpty();
        const bool attackerExecuting = !attacker.isEmpty() && attacker.isInCell() && attacker.getClass().isActor()
            && !attacker.getClass().getCreatureStats(attacker).isDead()
            && attacker.getClass().getCreatureStats(attacker).mBrutalAdrenalineFinisherKind
                == stats.mBrutalAdrenalineFinisherVictimKind;

        if (stats.mBrutalAdrenalineFinisherVictimKind == static_cast<int>(BrutalAdrenalineFinisherKind::SwordImpale))
        {
            if (!attackerExecuting)
            {
                releaseAdrenalineFinisherVictim(mPtr);
                return false;
            }
        }
        else if (stats.mBrutalAdrenalineFinisherVictimKind == static_cast<int>(BrutalAdrenalineFinisherKind::DaggerThrow))
        {
            const bool dyingPlaying = mAnimation && mAnimation->isPlaying(sDieDaggersFront);
            if (!dyingPlaying && !attackerExecuting)
            {
                if (stats.mBrutalAdrenalineFinisherVictimDamage <= 0.f && !stats.mBrutalAdrenalineFinisherVictimLethal)
                {
                    releaseAdrenalineFinisherVictim(mPtr);
                    return false;
                }
            }
        }

        auto& movement = mPtr.getClass().getMovementSettings(mPtr);
        std::fill(std::begin(movement.mPosition), std::end(movement.mPosition), 0.f);
        std::fill(std::begin(movement.mRotation), std::end(movement.mRotation), 0.f);
        movement.mSpeedFactor = 0.f;
        stats.setAttackingOrSpell(false);
        stats.mBrutalBlockRaised = stats.mBrutalParry = false;
        if (mAnimation)
        {
            mAnimation->setLegsYawRadians(0.f);
            mAnimation->setUpperBodyYawRadians(0.f);
            mAnimation->setBodyPitchRadians(0.f);
            mAnimation->enableHeadAnimation(false);
            mAnimation->runAnimation(std::max(duration, 0.f));
        }

        // Complete the independent throat-clutch death clip for DaggerThrow and hand off to ragdoll.
        if (stats.mBrutalAdrenalineFinisherVictimKind == static_cast<int>(BrutalAdrenalineFinisherKind::DaggerThrow)
            && (stats.mBrutalAdrenalineFinisherVictimLethal || stats.mBrutalAdrenalineFinisherVictimDamage > 0.f))
        {
            float complete = 0.f;
            const bool playing = mAnimation && mAnimation->getInfo(sDieDaggersFront, &complete);
            if (!playing || complete >= .97f)
            {
                const osg::Vec3f push = stats.mBrutalAdrenalineFinisherVictimPush;
                const MWWorld::Ptr weapon = stats.mBrutalAdrenalineFinisherVictimWeapon.ptrOrEmpty();
                const ESM::RefId weaponId = weapon.isEmpty() ? ESM::RefId() : weapon.getCellRef().getRefId();
                float remaining = stats.mBrutalAdrenalineFinisherVictimDamage;
                if (stats.mBrutalAdrenalineFinisherVictimLethal)
                    remaining = std::max(remaining, stats.getHealth().getCurrent() + 5.f);

                stats.mBrutalAdrenalineFinisherVictim = false;
                stats.mBrutalAdrenalineFinisherVictimKind = 0;
                stats.mBrutalAdrenalineFinisherVictimDamage = 0.f;
                stats.mBrutalAdrenalineFinisherVictimLethal = false;
                stats.mBrutalAdrenalineFinisherVictimWeapon = {};

                mPtr.getClass().onHit(
                    mPtr, { { "health", remaining } }, weaponId, attacker, true, MWMechanics::DamageSourceType::Melee);

                if (stats.isDead())
                {
                    if (!attacker.isEmpty() && attacker.getClass().isActor())
                        ++attacker.getClass().getCreatureStats(attacker).mBrutalAdrenalineFinisherKills;
                    // Uniform limp handoff (no point kick at the neck) so the body simply collapses naturally.
                    MWBase::Environment::get().getWorld()->startNpcRagdoll(mPtr, push, std::nullopt);
                }
                else
                {
                    releaseAdrenalineFinisherVictim(mPtr);
                    stats.setHitRecovery(true);
                }
                return false;
            }
        }
        return true;
    }

    bool CharacterController::updateAdrenalineFinisher(float duration)
    {
        if (mPtr != getPlayer() || mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::None)
            return false;

        auto& playerStats = mPtr.getClass().getCreatureStats(mPtr);
        const bool isImpale = mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::SwordImpale;
        const std::string& clip = isImpale ? sImpaleSword : sDaggerThrow;

        if (!canPlayAdrenalineFinisher(true) || mAdrenalineFinisher.mWeapon.ptrOrEmpty() != mWeapon
            || !mAnimation->isPlaying(clip))
        {
            if (mAdrenalineFinisher.mDaggerFlying && !mAdrenalineFinisher.mDaggerHit)
                onAdrenalineDaggerThrowImpact();
            cancelAdrenalineFinisher();
            mBrutalComboRelease = true;
            return false;
        }
        if (!isImpale)
        {
            const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
            const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            if (left == inventory.end() || mAdrenalineFinisher.mOffhandWeapon.ptrOrEmpty() != *left)
            {
                if (mAdrenalineFinisher.mDaggerFlying && !mAdrenalineFinisher.mDaggerHit)
                    onAdrenalineDaggerThrowImpact();
                cancelAdrenalineFinisher();
                return false;
            }
        }

        const auto world = MWBase::Environment::get().getWorld();
        const auto& position = mPtr.getRefData().getPosition();
        const float time = mAnimation->getCurrentTime(clip);
        const MWWorld::Ptr victim = mAdrenalineFinisher.mVictim.ptrOrEmpty();

        if (isImpale)
        {
            const float impaleTime = mAnimation->getTextKeyTime(sImpaleSword + ": impale");
            const float kickHitTime = mAnimation->getTextKeyTime(sImpaleSword + ": kick hit");
            const float placed = backstabBlend(time / std::max(impaleTime, .16f));
            const float recovered = backstabBlend((time - kickHitTime) / .38f);
            playerStats.mBrutalAdrenalineFinisherEyeLift = mAdrenalineFinisher.mEyeLift * placed * (1.f - recovered);

            if (!mAdrenalineFinisher.mReleased)
            {
                if (victim.isEmpty() || !victim.isInCell() || !victim.getRefData().isEnabled()
                    || victim.getClass().getCreatureStats(victim).isDead()
                    || (position.asVec3() - mAdrenalineFinisher.mPlayerOrigin).length2() > 72.f * 72.f)
                {
                    cancelAdrenalineFinisher();
                    return false;
                }
                const auto& victimPos = victim.getRefData().getPosition();
                // Align the victim before contact only. Once the blade is in, do not
                // re-run obstacle sweeps that could trip over the victim's own dropped
                // weapon/shield (DYNAMIC_WORLD) and abort the finisher mid-animation.
                if (!mAdrenalineFinisher.mImpaled)
                {
                    const osg::Vec3f next = mAdrenalineFinisher.mVictimOrigin
                        + (mAdrenalineFinisher.mVictimGoal - mAdrenalineFinisher.mVictimOrigin) * placed;
                    if (placed > 0.f && (next - victimPos.asVec3()).length2() > .04f
                        && backstabPathClear(*world, victimPos.asVec3(), next, world->getHalfExtents(victim), sFinisherGround))
                    {
                        world->moveObject(victim, next, true, false);
                    }
                    const float victimGoalYaw = mAdrenalineFinisher.mPairYaw + osg::PIf;
                    const float vYaw = mAdrenalineFinisher.mVictimYaw
                        + std::remainder(victimGoalYaw - mAdrenalineFinisher.mVictimYaw, 2.f * osg::PIf) * placed;
                    if (std::abs(std::remainder(vYaw - victimPos.rot[2], 2.f * osg::PIf)) > .001f)
                        world->rotateObject(victim, osg::Vec3f(0.f, 0.f, vYaw));
                }
            }

            const float pYaw = mAdrenalineFinisher.mPlayerYaw
                + std::remainder(mAdrenalineFinisher.mPairYaw - mAdrenalineFinisher.mPlayerYaw, 2.f * osg::PIf) * placed;
            // Track the victim's live chest/upper abdomen as they stagger and drop onto their knees
            // so the impaled torso, blade, and kick stay framed cleanly instead of pitching into the sky.
            float desiredPitch = mAdrenalineFinisher.mTargetPitch;
            if (!mAdrenalineFinisher.mReleased && !victim.isEmpty())
            {
                if (const auto* vAnim = world->getAnimation(victim))
                {
                    if (const auto chest = vAnim->getBoneWorldMatrix("Bip01 Spine2"))
                    {
                        const osg::Vec3f eye = getMeleeAim(mPtr).first;
                        const osg::Vec3f toward = osg::Vec3f(chest->getTrans()) - eye;
                        const float horiz = std::hypot(toward.x(), toward.y());
                        if (horiz > 8.f)
                        {
                            const float livePitch = std::clamp(-std::atan2(toward.z(), horiz), -.40f, .72f);
                            mAdrenalineFinisher.mTargetPitch += (livePitch - mAdrenalineFinisher.mTargetPitch)
                                * std::min(1.f, std::max(duration, 0.f) * 7.f);
                            desiredPitch = mAdrenalineFinisher.mTargetPitch;
                        }
                    }
                }
            }
            const float levelPitch = std::clamp(mAdrenalineFinisher.mPlayerPitch, -.25f, .30f);
            const float activePitch = mAdrenalineFinisher.mPlayerPitch * (1.f - placed) + desiredPitch * placed;
            const float pPitch = activePitch * (1.f - recovered) + levelPitch * recovered;
            if (std::abs(position.rot[0] - pPitch) > .001f
                || std::abs(std::remainder(position.rot[2] - pYaw, 2.f * osg::PIf)) > .001f)
                world->rotateObject(mPtr, osg::Vec3f(pPitch, 0.f, pYaw));
        }
        else
        {
            const float throwTime = std::max(mAnimation->getTextKeyTime(sDaggerThrow + ": throw"), .20f);
            const float aligned = backstabBlend(time / throwTime);
            if (!mAdrenalineFinisher.mDaggerHit)
            {
                if (victim.isEmpty() || !victim.isInCell() || victim.getCell() != mPtr.getCell()
                    || !victim.getRefData().isEnabled() || victim.getClass().getCreatureStats(victim).isDead())
                {
                    cancelAdrenalineFinisher();
                    return false;
                }
            }
            if (!mAdrenalineFinisher.mDaggerHit && mAdrenalineFinisher.mLethal)
            {
                const auto& victimPos = victim.getRefData().getPosition();
                const osg::Vec3f next = mAdrenalineFinisher.mVictimOrigin
                    + (mAdrenalineFinisher.mVictimGoal - mAdrenalineFinisher.mVictimOrigin) * aligned;
                if (aligned > 0.f && (next - victimPos.asVec3()).length2() > .04f)
                    world->moveObject(victim, next, true, false);
                const float victimGoalYaw = mAdrenalineFinisher.mPairYaw + osg::PIf;
                const float vYaw = mAdrenalineFinisher.mVictimYaw
                    + std::remainder(victimGoalYaw - mAdrenalineFinisher.mVictimYaw, 2.f * osg::PIf) * aligned;
                if (std::abs(std::remainder(vYaw - victimPos.rot[2], 2.f * osg::PIf)) > .001f)
                    world->rotateObject(victim, osg::Vec3f(0.f, 0.f, vYaw));
            }

            if (time <= throwTime + .12f)
            {
                const float pYaw = mAdrenalineFinisher.mPlayerYaw
                    + std::remainder(mAdrenalineFinisher.mPairYaw - mAdrenalineFinisher.mPlayerYaw, 2.f * osg::PIf) * aligned;
                const float pPitch = mAdrenalineFinisher.mPlayerPitch * (1.f - aligned)
                    + mAdrenalineFinisher.mTargetPitch * aligned;
                if (std::abs(position.rot[0] - pPitch) > .001f
                    || std::abs(std::remainder(position.rot[2] - pYaw, 2.f * osg::PIf)) > .001f)
                    world->rotateObject(mPtr, osg::Vec3f(pPitch, 0.f, pYaw));
            }

            if (mAdrenalineFinisher.mDaggerFlying && !mAdrenalineFinisher.mDaggerHit)
            {
                mAdrenalineFinisher.mDaggerElapsed += std::max(duration, 0.f);
                if (mAdrenalineFinisher.mLethal && !victim.isEmpty())
                {
                    if (const auto* victimAnim = world->getAnimation(victim))
                        if (const auto neck = victimAnim->getBoneWorldMatrix("Bip01 Neck"))
                            mAdrenalineFinisher.mDaggerTarget = neck->getTrans() - osg::Vec3f(0.f, 0.f, 2.f);
                }
                const float frac = mAdrenalineFinisher.mDaggerDuration > 1e-4f
                    ? std::clamp(mAdrenalineFinisher.mDaggerElapsed / mAdrenalineFinisher.mDaggerDuration, 0.f, 1.f)
                    : 1.f;
                osg::Vec3f dir = mAdrenalineFinisher.mDaggerTarget - mAdrenalineFinisher.mDaggerStart;
                if (dir.normalize() > 1e-4f)
                    mAdrenalineFinisher.mDaggerDir = dir;
                const osg::Vec3f curPos = mAdrenalineFinisher.mDaggerStart
                    + (mAdrenalineFinisher.mDaggerTarget - mAdrenalineFinisher.mDaggerStart) * frac;

                if (frac >= 1.f)
                    onAdrenalineDaggerThrowImpact();
                else
                {
                    const MWWorld::Ptr weapon = mAdrenalineFinisher.mWeapon.ptrOrEmpty();
                    if (!weapon.isEmpty() && weapon.getType() == ESM::Weapon::sRecordId)
                    {
                        const auto* record = weapon.get<ESM::Weapon>()->mBase;
                        if (record && !record->mModel.empty())
                        {
                            const auto model = Misc::ResourceHelpers::correctMeshPath(record->mModel.getNormalized());
                            const bool backward = MWRender::projectileModelFacesBackward(model);
                            if (auto* playerNpc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                                playerNpc->setBrutalThrownDagger(model,
                                    makeFlyingDaggerMatrix(curPos, mAdrenalineFinisher.mDaggerDir,
                                        mAdrenalineFinisher.mDaggerElapsed * 18.f, backward));
                        }
                    }
                }
            }
        }

        playerStats.mBrutalAdrenalineFinisherKind = static_cast<int>(mAdrenalineFinisher.mKind);
        playerStats.mBrutalAdrenalineFinisherTarget = !mAdrenalineFinisher.mLethal && mAdrenalineFinisher.mDaggerHit
            ? MWWorld::SafePtr() : mAdrenalineFinisher.mVictim;
        return true;
    }

    bool CharacterController::hasBrutalOffhandDagger() const
    {
        if (!brutalDualWield() || mPtr != getPlayer() || !mAnimation || !brutalDmFirstPerson() || !mPtr.getClass().hasInventoryStore(mPtr))
            return false;
        const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        return left != inv.end() && left->getType() == ESM::Weapon::sRecordId
            && left->get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::ShortBladeOneHand;
    }

    void CharacterController::normalizeBrutalDualDaggers()
    {
        // A second short blade lives in the left slot only beside a first one. Equipment
        // can change through the UI, scripts or combat, so keep the rule in one place.
        if (mPtr != getPlayer() || !mPtr.getClass().hasInventoryStore(mPtr))
            return;
        auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto isShortBlade = [](const MWWorld::ConstPtr& item) {
            return item.getType() == ESM::Weapon::sRecordId
                && item.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::ShortBladeOneHand;
        };
        const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (left == inv.end() || left->getType() != ESM::Weapon::sRecordId)
            return;
        const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (!brutalDualWield() || !brutalDmFirstPerson() || !isShortBlade(*left) || (right != inv.end() && !isShortBlade(*right)))
            inv.unequipSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        else if (right == inv.end())
        {
            const auto moved = inv.unequipSlot(MWWorld::InventoryStore::Slot_CarriedLeft, false);
            inv.equip(MWWorld::InventoryStore::Slot_CarriedRight, moved);
        }
    }

    ESM::RefNum CharacterController::getWeaponWipeItem(bool manual) const
    {
        const bool bladed = mWeaponTypeId == ESM::WeaponType::LongBladeOneHand
            || mWeaponTypeId == ESM::WeaponType::ShortBladeOneHand;
        if (!bladed || mUpperBodyState != UpperBodyState::WeaponEquipped
            || !brutalDmFirstPerson() || (!manual && !Settings::game().mBrutalWeaponBlood) || mWeapon.isEmpty()
            || mInJump || isKnockedDown() || isKnockedOut() || isRecovery() || isScriptedAnimPlaying()
            || mBrutalBlock != BrutalBlock::None || mBrutalCombo != BrutalCombo::None
            || mGroundFinisher || mBackstab.mPhase != BrutalBackstabPhase::None
            || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None
            || getAttackingOrSpell() || !mAnimation->hasAnimation(sSwordWipe)
            || mAnimation->isPlaying("brutal_kick1h") || mAnimation->isPlaying("brutal_kick1h_low"))
            return {};

        const auto world = MWBase::Environment::get().getWorld();
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const DrawState requiredState = manual ? DrawState::Weapon : DrawState::Nothing;
        if (stats.getDrawState() != requiredState || stats.isDead() || stats.isParalyzed()
            || stats.inPairedAnimation() || stats.mBrutalCarryingObject || stats.mBrutalSlidePhase != 0
            || stats.mBrutalBlockRequested || !world->isFirstPerson() || !world->isOnGround(mPtr)
            || world->isSwimming(mPtr) || world->isFlying(mPtr)
            || (!manual && world->getPlayer().isInCombat()))
            return {};
        if (manual)
        {
            const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(mPtr);
            if (controls && controls->mUse != AttackType::NoAttack)
                return {};
        }

        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto right = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (right == inventory.end() || *right != mWeapon)
            return {};
        const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (left != inventory.end() && left->getType() != ESM::Armor::sRecordId)
            return {};
        return mWeapon.getCellRef().getRefNum();
    }

    bool CharacterController::updateBrutalWeaponWipe(int requestKind)
    {
        const auto request = static_cast<MWWorld::Player::WeaponWipeRequest>(requestKind);
        if (request == MWWorld::Player::WeaponWipeRequest::None && !mBrutalWipeWeapon.isSet())
            return false;
        const bool manual = mBrutalWipeWeapon.isSet()
            ? mBrutalWipeManual
            : (request == MWWorld::Player::WeaponWipeRequest::Manual);
        const auto item = getWeaponWipeItem(manual);
        if (mBrutalWipeWeapon.isSet())
        {
            if (item == mBrutalWipeWeapon && mAnimation->isPlaying(sSwordWipe))
                return true;
            cancelBrutalWeaponWipe();
            return false;
        }

        auto* blood = MWRender::BrutalBlood::get();
        auto* animation = dynamic_cast<MWRender::NpcAnimation*>(mAnimation);
        if (!item.isSet() || !animation || (!manual && (!blood || !blood->isBloody(item))))
            return false;

        MWRender::Animation::AnimPriority priority = Priority_Weapon;
        priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
        mBrutalWipeWeapon = item;
        mBrutalWipeManual = manual;
        playBlendedAnimation(sSwordWipe, priority, MWRender::BlendMask_All, true, 1.f, "start", "stop", 0.f, 0);
        if (mAnimation->isPlaying(sSwordWipe))
        {
            animation->setSwordWipeItem(item);
            return true;
        }
        cancelBrutalWeaponWipe();
        return false;
    }

    void CharacterController::cancelBrutalWeaponWipe()
    {
        if (!mBrutalWipeWeapon.isSet())
            return;
        mBrutalWipeWeapon = {};
        mBrutalWipeManual = false;
        if (auto* animation = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
            animation->setSwordWipeItem({});
        if (mAnimation)
            mAnimation->disable(sSwordWipe);
    }

    bool CharacterController::updateWeaponState()
    {
        if (mPtr == getPlayer()
            && updateBrutalWeaponWipe(
                static_cast<int>(MWBase::Environment::get().getWorld()->getPlayer().takeWeaponWipeRequest())))
            return false;

        auto& inputStats = mPtr.getClass().getCreatureStats(mPtr);
        if (mPtr == getPlayer())
        {
            // Read the controls rather than our masked attack state: cancellation
            // must survive both a held button and a controller/settings refresh.
            const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(mPtr);
            const bool heldUse = controls ? controls->mUse != AttackType::NoAttack : inputStats.getAttackingOrSpell();
            if (!heldUse)
                mBrutalAttackCancelled = false;
            const bool freshBlock = inputStats.mBrutalBlockRequested && !mBrutalCancelBlockHeld;
            mBrutalCancelBlockHeld = inputStats.mBrutalBlockRequested;
            const bool canCancelRanged = (mWeaponTypeId == ESM::WeaponType::MarksmanBow
                    && mUpperBodyState <= UpperBodyState::AttackEnd)
                || ((mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow || mWeaponTypeId == ESM::WeaponType::MarksmanThrown)
                    && mUpperBodyState <= UpperBodyState::AttackWindUp);
            if (freshBlock && Settings::game().mBrutalEnabled && canCancelRanged
                && inputStats.getDrawState() == DrawState::Weapon && !inputStats.isDead() && !inputStats.isParalyzed()
                && mUpperBodyState >= UpperBodyState::WeaponEquipped && !mCastingScriptedSpell
                && (mUpperBodyState > UpperBodyState::WeaponEquipped || inputStats.getAttackingOrSpell())
                && !mGroundFinisher && mBackstab.mPhase == BrutalBackstabPhase::None
                && mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::None
                && mBrutalCombo == BrutalCombo::None && !isScriptedAnimPlaying())
            {
                cancelBrutalAttackForBlock();
                mAnimation->setPitchFactor(0.f);
                mAnimation->setAccurateAiming(false);
                return false;
            }
        }
        // The normal guard-attack keeps the input's age. A cancelled attack is
        // masked until Use is released, so it cannot charge again under the guard.
        const bool use = getAttackingOrSpell();
        const bool freshPress = use && !mBrutalUseButton;
        const float previousUseHeld = mBrutalUseHeld;
        mBrutalUseHeld = use && mBrutalUseButton
            ? mBrutalUseHeld + MWBase::Environment::get().getFrameDuration() : 0.f;
        mBrutalUseButton = use;
        if (!mPtr.getClass().getCreatureStats(mPtr).mBrutalBlockRequested)
            mBrutalGuardCharge = false;
        normalizeBrutalDualDaggers();
        if (updateGroundFinisher())
            return false;
        if (updateAdrenalineFinisher(MWBase::Environment::get().getFrameDuration()))
            return false;
        if (updateBackstab())
            return false;
        // Count the continuation allowance in simulation time; pauses cannot
        // consume it. Guard, scripted actions and a changed set discard it.
        if (mBrutalFastGrace > 0.f)
        {
            mBrutalFastGrace = std::max(0.f,
                mBrutalFastGrace - MWBase::Environment::get().getFrameDuration());
            if (mBrutalFastGrace == 0.f)
                mBrutalFastResumeIndex = 0;
        }
        if (mPtr.getClass().getCreatureStats(mPtr).mBrutalBlockRequested || isScriptedAnimPlaying()
            || mAnimation->isPlaying("brutal_kick1h") || mAnimation->isPlaying("brutal_kick1h_low"))
            resetBrutalFastContinuation();
        bool sliding = mPtr == getPlayer()
            && mPtr.getClass().getCreatureStats(mPtr).mBrutalSlidePhase != 0;
        if (sliding && mPtr.getClass().hasInventoryStore(mPtr))
        {
            ESM::RefId currentType;
            auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
            auto current = getActiveWeapon(mPtr, &currentType);
            if (inputStats.getDrawState() == DrawState::Spell)
                current = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            const MWWorld::Ptr currentWeapon = current == inventory.end() ? MWWorld::Ptr() : *current;
            // A hotkey can change the equipped item before the controller's
            // weapon cache. End the old slide before Lua can assign its foot
            // contact to a new blade whose animation has not been installed.
            if (currentType != mWeaponTypeId || currentWeapon != mWeapon)
            {
                cancelAttackForKick();
                cancelBrutalSlide();
                sliding = false;
            }
        }
        if (sliding && !isBrutalOneHanded(mWeaponTypeId))
            return false;
        // If the current animation is scripted, we can't do anything here.
        if (isScriptedAnimPlaying())
        {
            mBrutalBowRepeatUntil = -1.;
            mBrutalBowRepeatQueued = false;
            return false;
        }

        if ((sliding || mPtr.getClass().getCreatureStats(mPtr).mBrutalSlideAttack) && !getAttackingOrSpell())
            mBrutalComboRelease = false;

        // Dark Messiah combos replace the swing that starts while sprinting or airborne.
        if (!sliding && !mPtr.getClass().getCreatureStats(mPtr).mBrutalSlideAttack && updateBrutalCombo(freshPress))
            return false;

        const auto world = MWBase::Environment::get().getWorld();
        auto& prng = world->getPrng();
        MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();

        const MWWorld::Class& cls = mPtr.getClass();
        CreatureStats& stats = cls.getCreatureStats(mPtr);
        ESM::RefId weaponTypeId;
        if (stats.getDrawState() == DrawState::Weapon)
            weaponTypeId = ESM::WeaponType::HandToHand;
        else if (stats.getDrawState() == DrawState::Spell)
            weaponTypeId = ESM::WeaponType::Spell;

        const bool isWerewolf = cls.isNpc() && cls.getNpcStats(mPtr).isWerewolf();

        const ESM::RefId* downSoundId = nullptr;
        bool weaponChanged = false;
        bool ammunition = true;
        float weapSpeed = 1.f;
        if (cls.hasInventoryStore(mPtr))
        {
            MWWorld::InventoryStore& inv = cls.getInventoryStore(mPtr);
            MWWorld::ContainerStoreIterator weapon = getActiveWeapon(mPtr, &weaponTypeId);
            if (stats.getDrawState() == DrawState::Spell)
                weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);

            MWWorld::Ptr newWeapon;
            if (weapon != inv.end())
            {
                newWeapon = *weapon;
                if (isWeaponOrToolType(mWeaponTypeId))
                    downSoundId = &newWeapon.getClass().getDownSoundId(newWeapon);
            }
            // weapon->HtH switch: weapon is empty already, so we need to take sound from previous weapon
            else if (!mWeapon.isEmpty() && weaponTypeId == ESM::WeaponType::HandToHand
                && mWeaponTypeId != ESM::WeaponType::Spell)
                downSoundId = &mWeapon.getClass().getDownSoundId(mWeapon);

            if (mWeapon != newWeapon)
            {
                mWeapon = newWeapon;
                weaponChanged = true;
                resetBrutalFastContinuation();
                finalizeMeleeStroke(true);
            }
            if (mActiveStroke.mActive && mActiveStroke.mOffhand)
            {
                const auto leftSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                const MWWorld::Ptr leftWeapon
                    = (leftSlot != inv.end() && leftSlot->getType() == ESM::Weapon::sRecordId) ? *leftSlot
                                                                                               : MWWorld::Ptr();
                if (leftWeapon != mActiveStroke.mWeapon)
                    finalizeMeleeStroke(true);
            }

            if (stats.getDrawState() == DrawState::Weapon && !mWeapon.isEmpty()
                && mWeapon.getType() == ESM::Weapon::sRecordId)
            {
                weapSpeed = mWeapon.get<ESM::Weapon>()->mBase->mData.mSpeed;
                MWWorld::ConstContainerStoreIterator ammo = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
                const ESM::RefId ammotype = getWeaponType(mWeapon.get<ESM::Weapon>()->mBase->mData.mType)->mAmmoType;
                if (!ammotype.empty())
                    ammunition = ammo != inv.end() && ammo->get<ESM::Weapon>()->mBase->mData.mType == ammotype;
                // Cancel attack if we no longer have ammunition
                if (!ammunition)
                    setAttackingOrSpell(false);
            }

            MWWorld::ConstContainerStoreIterator torch = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            if (torch != inv.end() && torch->getType() == ESM::Light::sRecordId
                && updateCarriedLeftVisible(mWeaponTypeId))
            {
                if (mAnimation->isPlaying("shield"))
                    mAnimation->disable("shield");

                playBlendedAnimation("torch", Priority_Torch, MWRender::BlendMask_LeftArm, false, 1.0f, "start", "stop",
                    0.0f, std::numeric_limits<uint32_t>::max(), true);
            }
            else if (mAnimation->isPlaying("torch"))
            {
                mAnimation->disable("torch");
            }
        }

        MWRender::Animation::AnimPriority priorityWeapon(Priority_Default);
        if (cls.isBipedal(mPtr))
        {
            // For bipeds, blend weapon animations with lower body animations with higher priority
            // For non-bipeds, movement takes priority
            priorityWeapon = Priority_Weapon;
            priorityWeapon[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
        }
        // Keep a slide-origin sword swing on the arms even if the slide naturally
        // enters OUT or finishes before a long-held windup is released.
        // Imported sections carry their own source clocks, including the original
        // attack-rate multiplier where applicable. Morrowind's weapon speed must
        // not multiply them again or compress the independent item/arm fades.
        if (!sliding && brutalChargedAvailable())
            weapSpeed = 1.f;
        const int attackMask = sliding || stats.mBrutalSlideAttack
            ? MWRender::BlendMask_LeftArm | MWRender::BlendMask_RightArm : MWRender::BlendMask_All;

        bool forcestateupdate = false;

        // We should not play equipping animation and sound during weapon->weapon transition
        const bool isStillWeapon = isWeaponOrToolType(mWeaponTypeId) && isWeaponOrToolType(weaponTypeId);

        // If the current weapon type was changed in the middle of attack (e.g. by Equip console command or when bound
        // spell expires), we should force actor to the "weapon equipped" state, interrupt attack and update animations.
        // Morrowind does this at the end of the attack (see #4646 and PR 1972).
        // If we decide to cope with the resulting problems, the thrown weapon->H2H case below should be extended.
        if (isStillWeapon && mWeaponTypeId != weaponTypeId && mUpperBodyState > UpperBodyState::WeaponEquipped)
        {
            stats.mBrutalPowerCounter = {};
            finalizeMeleeStroke(true);
            forcestateupdate = true;
            if (!mCurrentWeapon.empty())
                mAnimation->disable(mCurrentWeapon);
            mUpperBodyState = UpperBodyState::WeaponEquipped;
            mReadyToHit = false;
            stats.mBrutalSlashRight = false;
            stats.mBrutalSlideAttack = false;
            setAttackingOrSpell(false);
            mAnimation->showWeapons(true);
        }

        if (!isKnockedOut() && !isKnockedDown() && !isRecovery())
        {
            if (mPtr == getPlayer() && stats.mBrutalCarryingObject && weaponTypeId == ESM::RefId{} && weaponTypeId != mWeaponTypeId)
            {
                stats.mBrutalPowerCounter = {};
                finalizeMeleeStroke(true);
                if (!mCurrentWeapon.empty())
                    mAnimation->disable(mCurrentWeapon);
                mAnimation->disable("shield");
                mAnimation->disable("torch");
                mAnimation->detachArrow();
                mAnimation->showWeapons(false);
                mAnimation->showCarriedLeft(false);
                mUpperBodyState = UpperBodyState::None;
                mReadyToHit = false;
                stats.mBrutalSlashRight = false;
                stats.mBrutalSlideAttack = false;
                mBrutalBlock = BrutalBlock::None;
                stats.mBrutalBlockRequested = stats.mBrutalBlockRaised = stats.mBrutalParry = false;
                mWeaponTypeId = weaponTypeId;
                mCurrentWeapon.clear();
            }
            std::string weapgroup;
            // When drawing a weapon or spell out of first-person storm cover, lower the
            // shielding arm briskly back to idle before entering unequip/equip so there
            // is no abrupt snap from the raised brow pose into the sheath/draw frame.
            if (mUpperBodyState == UpperBodyState::None && mWeaponTypeId.empty() && !weaponTypeId.empty()
                && !isStillWeapon && mPtr == getPlayer() && !isWerewolf && brutalDmFirstPerson()
                && world->isFirstPerson() && mAnimation->getNode("Brutal Camera Pivot") != nullptr
                && mAnimation->isPlaying("idlestorm"))
            {
                const float loopStop = mAnimation->getTextKeyTime("idlestorm: loop stop");
                if (loopStop >= 0.f)
                {
                    if (!mStormLoweringForWeapon)
                    {
                        const float curTime = mAnimation->getCurrentTime("idlestorm");
                        if (curTime >= loopStop)
                        {
                            mAnimation->setLoopingEnabled("idlestorm", false);
                            mAnimation->adjustSpeedMult("idlestorm", 2.2f);
                        }
                        else
                        {
                            MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
                            mAnimation->disable("idlestorm");
                            playBlendedAnimation("idlestorm", Priority_Storm, MWRender::BlendMask_RightArm,
                                true, 2.2f, "loop stop", "stop", 0.0f, 0, false);
                        }
                        mStormLoweringForWeapon = true;
                    }
                    return false;
                }
            }
            mStormLoweringForWeapon = false;

            if (((!isWerewolf && cls.isBipedal(mPtr)) || mWeaponTypeId != ESM::WeaponType::Spell)
                && weaponTypeId != mWeaponTypeId && mUpperBodyState <= UpperBodyState::AttackWindUp
                && mUpperBodyState != UpperBodyState::Unequipping && !isStillWeapon)
            {
                // We can not play un-equip animation if weapon changed since last update
                if (!weaponChanged)
                {
                    // Note: we do not disable the weapon unequipping animation automatically to avoid body desync
                    weapgroup = getWeaponAnimation(mWeaponTypeId);
                    int unequipMask = MWRender::BlendMask_All;
                    mUpperBodyState = UpperBodyState::Unequipping;
                    mReadyToHit = false;
                    stats.mBrutalSlashRight = false;
                    stats.mBrutalSlideAttack = false;
                    bool useShieldAnims = mAnimation->useShieldAnimations();
                    if (useShieldAnims && mWeaponTypeId != ESM::WeaponType::HandToHand
                        && mWeaponTypeId != ESM::WeaponType::Spell
                        && !(mWeaponTypeId.empty() && weaponTypeId == ESM::WeaponType::Spell))
                    {
                        unequipMask = unequipMask & ~MWRender::BlendMask_LeftArm;
                        mAnimation->disable("shield");
                        playBlendedAnimation("shield", Priority_Block, MWRender::BlendMask_LeftArm, true, 1.0f,
                            "unequip start", "unequip stop", 0.0f, 0);
                    }
                    else if (mWeaponTypeId == ESM::WeaponType::HandToHand)
                        mAnimation->showCarriedLeft(false);

                    mAnimation->disable(weapgroup);
                    playBlendedAnimation(
                        weapgroup, priorityWeapon, unequipMask, false, 1.0f, "unequip start", "unequip stop", 0.0f, 0);

                    mAnimation->detachArrow();

                    // If we do not have the "unequip detach" key, hide weapon manually.
                    if (mAnimation->getTextKeyTime(weapgroup + ": unequip detach") < 0)
                    {
                        mAnimation->showWeapons(false);
                        if (!useShieldAnims && !updateCarriedLeftVisible(weaponTypeId))
                            mAnimation->showCarriedLeft(false);
                    }
                }

                if (downSoundId && !downSoundId->empty())
                {
                    sndMgr->playSound3D(mPtr, *downSoundId, 1.0f, 1.0f);
                }
            }

            float complete;
            bool animPlaying = mAnimation->getInfo(mCurrentWeapon, &complete);
            if (mUpperBodyState == UpperBodyState::Unequipping && animPlaying && complete < 1.0f
                && mAnimation->getCarriedLeftShown() && !mAnimation->useShieldAnimations()
                && !updateCarriedLeftVisible(weaponTypeId))
            {
                const float unequipStart = mAnimation->getTextKeyTime(mCurrentWeapon + ": unequip start");
                const float unequipStop = mAnimation->getTextKeyTime(mCurrentWeapon + ": unequip stop");
                const float unequipDetach = mAnimation->getTextKeyTime(mCurrentWeapon + ": unequip detach");
                const float span = unequipStop - unequipStart;
                float hideTime = unequipDetach;
                if (mPtr == getPlayer() && brutalDmFirstPerson() && span > 0.f)
                {
                    // Dark Messiah first-person unequip clips append a 0.2s return-to-unarmed
                    // tail after the hands tuck off-screen. If unequip detach fires early while
                    // the shield/offhand is still lowering in view, defer hiding carried-left
                    // until the tucked bottom so it lowers cleanly with the arm and never
                    // reappears as the empty hands rise back up.
                    const float tuckTime = std::max(unequipStart + span * 0.5f, unequipStop - 0.2f);
                    if (hideTime < unequipStart || hideTime < tuckTime)
                        hideTime = tuckTime;
                }
                if (hideTime >= 0.f && mAnimation->getCurrentTime(mCurrentWeapon) >= hideTime)
                    mAnimation->showCarriedLeft(false);
            }
            if (!animPlaying || complete >= 1.0f)
            {
                // Weapon is changed, no current animation (e.g. unequipping or attack).
                // Start equipping animation now.
                if (weaponTypeId != mWeaponTypeId && mUpperBodyState <= UpperBodyState::WeaponEquipped)
                {
                    forcestateupdate = true;
                    bool useShieldAnims = mAnimation->useShieldAnimations();
                    if (!useShieldAnims)
                        mAnimation->showCarriedLeft(updateCarriedLeftVisible(weaponTypeId));

                    weapgroup = getWeaponAnimation(weaponTypeId);

                    // Note: controllers for ranged weapon should use time for beginning of animation to play shooting
                    // properly, for other weapons they should use absolute time. Some mods rely on this behaviour (to
                    // rotate throwing projectiles, for example)
                    ESM::WeaponType::Class weaponClass = getWeaponType(weaponTypeId)->mWeaponClass;
                    bool useRelativeDuration = weaponClass == ESM::WeaponType::Ranged;
                    mAnimation->setWeaponGroup(weapgroup, useRelativeDuration);

                    // A weapon can be replaced while its draw is still in progress.
                    // Retire that completed track before overwriting its name, or
                    // its final frame overrides every following idle and grip.
                    if (animPlaying)
                        mAnimation->disable(mCurrentWeapon);
                    if (!isStillWeapon)
                    {
                        if (!weaponTypeId.empty())
                        {
                            mAnimation->showWeapons(false);
                            int equipMask = MWRender::BlendMask_All;
                            mUpperBodyState = UpperBodyState::Equipping;
                            mResetIdleOnAttackEnd = true;
                            if (useShieldAnims && weaponTypeId != ESM::WeaponType::Spell)
                            {
                                equipMask = equipMask & ~MWRender::BlendMask_LeftArm;
                                mAnimation->disable("shield");
                                playBlendedAnimation("shield", Priority_Block, MWRender::BlendMask_LeftArm, true, 1.0f,
                                    "equip start", "equip stop", 0.0f, 0);
                            }

                            if (weaponTypeId != ESM::WeaponType::Spell || cls.isBipedal(mPtr))
                            {
                                playBlendedAnimation(weapgroup, priorityWeapon, equipMask, false, 1.0f, "equip start",
                                    "equip stop", 0.0f, 0);
                            }

                            // If we do not have the "equip attach" key, show weapon manually.
                            if (weaponTypeId != ESM::WeaponType::Spell
                                && mAnimation->getTextKeyTime(weapgroup + ": equip attach") < 0)
                            {
                                mAnimation->showWeapons(true);
                            }

                            if (!mWeapon.isEmpty() && mWeaponTypeId != ESM::WeaponType::HandToHand
                                && isWeaponOrToolType(weaponTypeId))
                            {
                                const ESM::RefId& upSoundId = mWeapon.getClass().getUpSoundId(mWeapon);
                                if (!upSoundId.empty())
                                    sndMgr->playSound3D(mPtr, upSoundId, 1.0f, 1.0f);
                            }
                        }
                    }

                    if (isWerewolf && !weaponTypeId.empty())
                    {
                        const MWWorld::ESMStore& store = world->getStore();
                        const ESM::Sound* sound = store.get<ESM::Sound>().searchRandom("WolfEquip", prng);
                        if (sound)
                        {
                            sndMgr->playSound3D(mPtr, sound->mId, 1.0f, 1.0f);
                        }
                    }

                    mWeaponTypeId = weaponTypeId;
                    mCurrentWeapon = weapgroup;
                }

                // Make sure that we disabled unequipping animation
                if (mUpperBodyState == UpperBodyState::Unequipping)
                {
                    resetCurrentWeaponState();
                    mWeaponTypeId = {};
                }
            }
        }

        brutalBounce();
        // The visible parry recovery can continue after Source accepts the
        // next attack. Dagger left-idle has its own later readiness marker.
        if (mBrutalBlock == BrutalBlock::Lowering && getAttackingOrSpell()
            && mAnimation->activeSourceHasTextKey("brutal_block: start", "brutal_block: attack ready")
            && mAnimation->getCurrentTime("brutal_block")
                >= mAnimation->getTextKeyTime("brutal_block: attack ready"))
        {
            mAnimation->disable("brutal_block");
            mBrutalBlock = BrutalBlock::None;
        }
        if (brutalChargedAvailable())
            brutalGuardAttack();
        // Dark Messiah attacks straight out of the sword parry (Parry_Idle + attack); the
        // held guard rises again once the swing is over.
        else if (getAttackingOrSpell() && mBrutalBlock != BrutalBlock::None && stats.mBrutalParry
            && mUpperBodyState == UpperBodyState::WeaponEquipped)
        {
            mAnimation->disable("brutal_block");
            mBrutalBlock = BrutalBlock::None;
            stats.mBrutalBlockRaised = stats.mBrutalParry = false;
            stats.mBrutalBlockLoweredAt = brutalSimulationTime();
        }

        float complete = 0.f;
        bool animPlaying = false;
        ESM::WeaponType::Class weapclass = getWeaponType(mWeaponTypeId)->mWeaponClass;
        const bool canRepeatBow = mPtr == getPlayer() && mWeaponTypeId == ESM::WeaponType::MarksmanBow
            && weaponTypeId == mWeaponTypeId && ammunition && brutalDmFirstPerson();
        const double bowTime = canRepeatBow ? brutalSimulationTime() : 0.;
        if (!canRepeatBow || weaponChanged || (mBrutalBowRepeatUntil >= 0. && bowTime > mBrutalBowRepeatUntil))
        {
            mBrutalBowRepeatUntil = -1.;
            mBrutalBowRepeatQueued = false;
        }
        const bool repeatBow = canRepeatBow && mBrutalBowRepeatUntil >= bowTime;
        if (canRepeatBow && freshPress && (mUpperBodyState == UpperBodyState::AttackRelease
                                             || mUpperBodyState == UpperBodyState::AttackEnd))
            mBrutalBowRepeatQueued = true;
        const bool bufferedBow = repeatBow && mBrutalBowRepeatQueued;
        if (getAttackingOrSpell() || bufferedBow)
        {
            mResetIdleOnAttackEnd = true;
            if (mUpperBodyState == UpperBodyState::WeaponEquipped && !mBrutalGuardPress
                && (mHitState == CharState_None || mHitState == CharState_Block) && !isBrutalShieldBlocking()
                // A sword must not advance and emit hit keys beneath the scripted kick pose.
                && !(mPtr == getPlayer()
                    && (mAnimation->isPlaying("brutal_kick") || mAnimation->isPlaying("brutal_kick1h")
                        || mAnimation->isPlaying("brutal_kick1h_low"))))
            {
                // A reservation can span several interrupted swings. A counter cannot.
                if (mPtr == getPlayer())
                    stats.mBrutalPowerCounter = {};
                mAttackStrength = mAttackWindUp = -1.f;
                mReadyToHit = mBrutalBoltHeld = false;
                mBrutalChargedHold = mBrutalGuardCharge = false;
                stats.mBrutalSlashRight = false;
                stats.mBrutalSlideAttack = false;
                mBrutalBowFastDraw = repeatBow;
                mBrutalBowRepeatUntil = -1.;
                mBrutalBowRepeatQueued = false;

                // Randomize attacks for non-bipedal creatures
                if (!cls.isBipedal(mPtr)
                    && (!mAnimation->hasAnimation(mCurrentWeapon) || isRandomAttackAnimation(mCurrentWeapon)))
                {
                    mCurrentWeapon = chooseRandomAttackAnimation();
                }

                if (mWeaponTypeId == ESM::WeaponType::Spell)
                {
                    // Unset casting flag, otherwise pressing the mouse button down would
                    // continue casting every frame if there is no animation
                    setAttackingOrSpell(false);
                    if (mPtr == getPlayer())
                    {
                        // For the player, set the spell we want to cast
                        // This has to be done at the start of the casting animation,
                        // *not* when selecting a spell in the GUI (otherwise you could change the spell mid-animation)
                        const ESM::RefId& selectedSpell
                            = MWBase::Environment::get().getWindowManager()->getSelectedSpell();
                        stats.getSpells().setSelectedSpell(selectedSpell);
                    }
                    ESM::RefId spellid = stats.getSpells().getSelectedSpell();
                    bool isMagicItem = false;

                    // Play hand VFX and allow castSpell use (assuming an animation is going to be played) if
                    // spellcasting is successful. Scripted spellcasting bypasses restrictions.
                    MWWorld::SpellCastState spellCastResult = MWWorld::SpellCastState::Success;
                    if (!mCastingScriptedSpell)
                        spellCastResult = world->startSpellCast(mPtr);
                    mCanCast = spellCastResult == MWWorld::SpellCastState::Success;

                    if (spellid.empty())
                    {
                        const MWWorld::ContainerStore& inv = cls.getContainerStore(mPtr);
                        if (inv.getSelectedEnchantItem() != inv.end())
                        {
                            const MWWorld::ConstPtr& enchantItem = *inv.getSelectedEnchantItem();
                            spellid = enchantItem.getClass().getEnchantment(enchantItem);
                            isMagicItem = true;
                        }
                    }

                    if (isMagicItem && !Settings::game().mUseMagicItemAnimations)
                    {
                        world->breakInvisibility(mPtr);
                        // Enchanted items by default do not use casting animations
                        world->castSpell(mPtr);
                        // Spellcasting animation needs to "play" for at least one frame to reset the aiming factor
                        animPlaying = true;
                        mUpperBodyState = UpperBodyState::Casting;
                        // But idle should not be reset
                        mResetIdleOnAttackEnd = false;
                    }
                    // Play the spellcasting animation/VFX if the spellcasting was successful or failed due to
                    // insufficient magicka. Used up powers are exempt from this from some reason.
                    else if (!spellid.empty() && spellCastResult != MWWorld::SpellCastState::PowerAlreadyUsed)
                    {
                        world->breakInvisibility(mPtr);
                        MWMechanics::CastSpell cast(mPtr, {}, false, mCastingScriptedSpell);

                        const std::vector<ESM::IndexedENAMstruct>* effects{ nullptr };
                        const MWWorld::ESMStore& store = world->getStore();
                        if (isMagicItem)
                        {
                            const ESM::Enchantment* enchantment = store.get<ESM::Enchantment>().find(spellid);
                            effects = &enchantment->mEffects.mList;
                            cast.playSpellCastingEffects(enchantment);
                        }
                        else
                        {
                            const ESM::Spell* spell = store.get<ESM::Spell>().find(spellid);
                            effects = &spell->mEffects.mList;
                            cast.playSpellCastingEffects(spell);
                        }
                        if (!effects->empty())
                        {
                            if (mCanCast)
                            {
                                const ESM::MagicEffect* effect = store.get<ESM::MagicEffect>().find(
                                    effects->back().mData.mEffectID); // use last effect of list for color of VFX_Hands

                                const ESM::Static* castStatic
                                    = world->getStore().get<ESM::Static>().find(ESM::RefId::stringRefId("VFX_Hands"));

                                const VFS::Path::Normalized castStaticModel
                                    = Misc::ResourceHelpers::correctMeshPath(castStatic->mModel.getNormalized());

                                if (mAnimation->getNode("Bip01 L Hand"))
                                    mAnimation->addEffect(castStaticModel.value(), "", false, "Bip01 L Hand",
                                        effect->mParticle.getOriginal());

                                if (mAnimation->getNode("Bip01 R Hand"))
                                    mAnimation->addEffect(castStaticModel.value(), "", false, "Bip01 R Hand",
                                        effect->mParticle.getOriginal());
                            }
                            // first effect used for casting animation
                            const ESM::ENAMstruct& firstEffect = effects->front().mData;

                            std::string startKey;
                            std::string stopKey;
                            if (!isRandomAttackAnimation(mCurrentWeapon))
                            {
                                switch (firstEffect.mRange)
                                {
                                    case 0:
                                        mAttackType = "self";
                                        break;
                                    case 1:
                                        mAttackType = "touch";
                                        break;
                                    case 2:
                                        mAttackType = "target";
                                        break;
                                }

                                startKey = mAttackType + " start";
                                stopKey = mAttackType + " stop";

                                if (!cls.isBipedal(mPtr))
                                {
                                    const float startTime
                                        = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + startKey);
                                    const float stopTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + stopKey);
                                    if (startTime == -1.f || stopTime < startTime)
                                        mCurrentWeapon = chooseRandomAttackAnimation();
                                }
                            }

                            if (isRandomAttackAnimation(mCurrentWeapon))
                            {
                                startKey = "start";
                                stopKey = "stop";
                                if (mCanCast)
                                    world->castSpell(mPtr,
                                        mCastingScriptedSpell); // No "release" text key to use, so cast immediately
                                mCastingScriptedSpell = false;
                                mCanCast = false;
                            }

                            playBlendedAnimation(mCurrentWeapon, priorityWeapon, MWRender::BlendMask_All, false, 1,
                                startKey, stopKey, 0.0f, 0);
                            mUpperBodyState = UpperBodyState::Casting;
                        }
                    }
                }
                else
                {
                    std::string startKey = "start";
                    std::string stopKey = "stop";

                    MWBase::LuaManager::ActorControls* actorControls
                        = MWBase::Environment::get().getLuaManager()->getActorControls(mPtr);
                    const bool aiInactive
                        = actorControls->mDisableAI || !MWBase::Environment::get().getMechanicsManager()->isAIActive();
                    if (mWeaponTypeId != ESM::WeaponType::PickProbe && !isRandomAttackAnimation(mCurrentWeapon))
                    {
                        if (weapclass == ESM::WeaponType::Ranged || weapclass == ESM::WeaponType::Thrown)
                            mAttackType = "shoot";
                        else if (sliding && mCurrentWeapon == "weapononehand")
                        {
                            // The low hand strike always uses the real source _L
                            // slash, independently of strafe, aim height or best-attack.
                            mAttackType = "slash";
                            stats.mBrutalSlideAttack = true;
                        }
                        else if (mPtr == getPlayer())
                        {
                            if (Settings::game().mBestAttack)
                            {
                                if (!mWeapon.isEmpty() && mWeapon.getType() == ESM::Weapon::sRecordId)
                                {
                                    mAttackType = getBestAttack(mWeapon.get<ESM::Weapon>()->mBase);
                                }
                                else
                                {
                                    // There is no "best attack" for Hand-to-Hand
                                    mAttackType = getRandomAttackType();
                                }
                            }
                            else
                            {
                                mAttackType = getMovementBasedAttackType();
                            }
                        }
                        else if (aiInactive)
                        {
                            const auto requested = getDesiredAttackType();
                            if (Settings::game().mDarkMessiahNpcCombat && actorControls->mBrutalExternalAiManaged
                                && !actorControls->mBrutalExternalAiSuppress && mAnimation->hasNpcPairedFamily() && !mWeapon.isEmpty()
                                && mWeapon.getType() == ESM::Weapon::sRecordId)
                                setAIAttackType(NpcPairedCombat::chooseStroke(
                                    mPtr, *mWeapon.get<ESM::Weapon>()->mBase, stats.mBrutalAttackKind, requested));
                            else if (mAnimation->hasNpcPairedFamily())
                                setAIAttackType(requested.empty() ? getRandomAttackType() : requested);
                            else
                                mAttackType = requested.empty() ? getRandomAttackType() : requested;
                        }

                        // else if (mPtr != getPlayer()) use mAttackType set by AiCombat
                        // Alternate shoulders across chops and slashes on this actor.
                        // Latch the range for the whole attack. Thrusts and sets
                        // without a return stroke leave the next side untouched.
                        mNpcReverseSwing = false;
                        if (mPtr != getPlayer() && mAnimation->hasNpcPairedFamily()
                            && (mAttackType == "chop" || mAttackType == "slash"))
                        {
                            const std::string prefix = mCurrentWeapon + ": " + mAttackType;
                            if (mAnimation->activeSourceHasTextKey(prefix + " start", prefix + "right start")
                                && mAnimation->activeSourceHasTextKey(prefix + " start", prefix + "right max attack")
                                && mAnimation->activeSourceHasTextKey(prefix + " start", prefix + "right hit"))
                            {
                                mNpcReverseSwing = mNpcNextReverseSwing;
                                mNpcNextReverseSwing = !mNpcNextReverseSwing;
                            }
                        }

                        // Default mapping keeps Brutal Morrowind's established left->source _R,
                        // right/stationary->source _L convention; mBrutalSwapSideAttacks swaps
                        // left/right to match Dark Messiah (left->_L, right->_R). Capture it
                        // once: changing direction during a held windup cannot splice
                        // into the opposite release or reverse its hit metadata.
                        const float sideMove = cls.getMovementSettings(mPtr).mPosition[0];
                        const bool selectSlashRight = Settings::game().mBrutalSwapSideAttacks
                            ? sideMove > .1f : sideMove < -.1f;
                        stats.mBrutalSlashRight = mPtr == getPlayer()
                            && (mCurrentWeapon == "weapononehand" || usesBrutalPairedWeapon())
                            && !stats.mBrutalSlideAttack && mAttackType == "slash"
                            && selectSlashRight
                            && mAnimation->activeSourceHasTextKey(
                                mCurrentWeapon + ": slash start", mCurrentWeapon + ": slashright start")
                            && mAnimation->getTextKeyTime(mCurrentWeapon + ": slashright start") >= 0.f
                            && mAnimation->getTextKeyTime(mCurrentWeapon + ": slashright max attack") >= 0.f
                            && mAnimation->getTextKeyTime(mCurrentWeapon + ": slashright hit") >= 0.f;
                        mBrutalNeutralAttack = false;
                        const bool spear = mPtr == getPlayer() && mWeaponTypeId == ESM::WeaponType::SpearTwoWide
                            && brutalDmFirstPerson()
                            && brutalActiveKey("brutal spear grip");
                        if (brutalChargedAvailable() || spear)
                        {
                            chooseBrutalChargedAttack();
                            mBrutalSpearStrafe = getBrutalSpearStrafe();
                        }
                        const std::string attackAnimation = getAttackAnimationType();
                        startKey = attackAnimation + ' ' + startKey;
                        stopKey = attackAnimation + " max attack";
                    }

                    // Latch eligibility at the fresh press, rather than after
                    // the click's short windup. The normal hold threshold still
                    // decides whether release is fast or charged.
                    mBrutalFastWindupIndex = brutalFastAvailable() && mBrutalFastGrace > 0.f
                        ? mBrutalFastResumeIndex : 0;
                    mBrutalFastGrace = 0.f;
                    mBrutalFastResumeIndex = 0;
                    mUpperBodyState = UpperBodyState::AttackWindUp;

                    // Reset the attack results when the attack starts.
                    // Strictly speaking this should probably be done when the attack ends,
                    // but the attack animation might be cancelled in a myriad different ways.
                    mAttackSuccess = false;
                    mAttackVictim = MWWorld::Ptr();
                    mAttackHitPos = osg::Vec3f();
                    mAttackContactPart = -1;

                    const float drawSpeed = mBrutalBowFastDraw && startKey == "shoot start" ? weapSpeed * 1.6f : weapSpeed;
                    playBlendedAnimation(mCurrentWeapon, priorityWeapon, attackMask, false, drawSpeed,
                        startKey, stopKey, 0.0f, 0);
                }
            }
        }

        // Source has a distinct charged idle after the windup. Some are real
        // loops, others settle once and then retain their final pose.
        if (mUpperBodyState == UpperBodyState::AttackWindUp && getAttackingOrSpell()
            && !mBrutalChargedHold && brutalChargedAvailable())
        {
            const float end = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + getAttackAnimationType() + " max attack");
            if (end >= 0.f && mAnimation->getCurrentTime(mCurrentWeapon) >= end)
                startBrutalChargedHold();
        }

        // Random attack and pick/probe animations never have wind up and are played to their end.
        // Other animations must be released when the attack state is unset.
        if (mUpperBodyState == UpperBodyState::AttackWindUp
            && (mWeaponTypeId == ESM::WeaponType::PickProbe || isRandomAttackAnimation(mCurrentWeapon)
                || !getAttackingOrSpell()))
        {
            const bool fullyCharged = mBrutalChargedHold || calculateWindUp() >= 1.f;
            if (!getAttackingOrSpell() && fullyCharged && startGroundFinisher())
                return false;
            if (!getAttackingOrSpell() && fullyCharged && startAdrenalineFinisher())
                return false;
            if (!getAttackingOrSpell() && fullyCharged && mPtr == getPlayer() && !mWeapon.isEmpty()
                && getWeaponType(mWeaponTypeId)->mWeaponClass == ESM::WeaponType::Melee)
            {
                const auto& powerStats = mPtr.getClass().getCreatureStats(mPtr);
                if (!powerStats.mPowerStrike.token.empty()
                    && powerStats.mPowerStrike.weapon.ptrOrEmpty() == mWeapon
                    && powerStats.mBrutalPowerCounter.token != powerStats.mPowerStrike.token)
                    tryBeginInFlightAdrenalineCounter();
            }
            const auto& releasePowerCounter = mPtr.getClass().getCreatureStats(mPtr).mBrutalPowerCounter;
            const bool pendingAdrenalineCounter = mPtr == getPlayer()
                && releasePowerCounter.outcome == CreatureStats::BrutalPowerCounter::Outcome::Countered
                && !releasePowerCounter.token.empty()
                && releasePowerCounter.token == mPtr.getClass().getCreatureStats(mPtr).mPowerStrike.token;
            if (!getAttackingOrSpell() && fullyCharged && !pendingAdrenalineCounter && startBrutalRush())
                return false;
            if (!getAttackingOrSpell() && canPlayBackstab(false))
            {
                if (const MWWorld::Ptr backstabTarget = findBackstabTarget(false); !backstabTarget.isEmpty())
                {
                    MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
                    mAnimation->disable(mCurrentWeapon);
                    mReadyToHit = false;
                    mBrutalChargedHold = false;
                    mUpperBodyState = UpperBodyState::WeaponEquipped;
                    enterBackstabStance(backstabTarget);
                    mBackstab.mAttackQueued = true;
                    return false;
                }
            }
            if (mBrutalChargedHold)
            {
                // Return to the release marker without playing the authored
                // windup history. The visible held pose remains the blend source.
                const std::string attack = getAttackAnimationType();
                mAnimation->disable(mCurrentWeapon);
                playBlendedAnimation(mCurrentWeapon, priorityWeapon, attackMask, false, 1.f,
                    attack + " max attack", attack + " max attack", 0.f, 0);
                mBrutalChargedHold = false;
            }
            // In Dark Messiah a release before the windup clip ends is a click: it strikes the
            // first fast attack instead of a partly charged swing.
            const std::string prefix = mCurrentWeapon + ": " + getAttackAnimationType();
            const float clickEnd = brutalFastAvailable() ? mAnimation->getTextKeyTime(prefix + " max attack") : -1.f;
            // Count time spent leaving a guard or finishing the preceding stroke.
            // A new windup may have started well after the player pressed Use.
            const bool brutalClick = clickEnd >= 0.f && mAnimation->getCurrentTime(mCurrentWeapon) < clickEnd - 1e-3f
                && (!usesBrutalStrikeSet() || previousUseHeld < brutalChargeThreshold());
            mUpperBodyState = UpperBodyState::AttackRelease;
            world->breakInvisibility(mPtr);
            if (brutalClick)
            {
                mBrutalFastIndex = mBrutalFastWindupIndex;
                mBrutalFastQueued = 0;
                mBrutalFastButton = false;
                mBrutalFastHeld = 0.f;
                mUpperBodyState = UpperBodyState::AttackEnd;
                startBrutalFastNext();
            }
            else if (mWeaponTypeId == ESM::WeaponType::PickProbe)
            {
                // TODO: this will only work for the player, and needs to be fixed if NPCs should ever use
                // lockpicks/probes.
                MWWorld::Ptr target = world->getFocusObject();

                if (!target.isEmpty())
                {
                    std::string_view resultMessage, resultSound;
                    if (mWeapon.getType() == ESM::Lockpick::sRecordId)
                        Security(mPtr).pickLock(target, mWeapon, resultMessage, resultSound);
                    else if (mWeapon.getType() == ESM::Probe::sRecordId)
                        Security(mPtr).probeTrap(target, mWeapon, resultMessage, resultSound);
                    if (!resultMessage.empty())
                        MWBase::Environment::get().getWindowManager()->messageBox(resultMessage);
                    if (!resultSound.empty())
                        sndMgr->playSound3D(target, ESM::RefId::stringRefId(resultSound), 1.0f, 1.0f);
                }
            }
            // Evaluate the attack results and play the swish sound.
            // Attack animations with no hit key do this earlier.
            else
            {
                prepareHit();
            }

            if (mWeaponTypeId == ESM::WeaponType::PickProbe || isRandomAttackAnimation(mCurrentWeapon))
                mUpperBodyState = UpperBodyState::AttackEnd;
        }

        // Finish a vetoed shot outside the text-key callback. The bolt
        // is still on the rail, so skip the recoil and reload entirely.
        if (mUpperBodyState == UpperBodyState::AttackRelease && mBrutalBoltHeld)
        {
            mBrutalBoltHeld = false;
            mAnimation->disable(mCurrentWeapon);
            mUpperBodyState = UpperBodyState::WeaponEquipped;
        }
        if (mUpperBodyState == UpperBodyState::AttackRelease)
        {
            // The release state might have been reached before reaching the wind-up section. We'll play the new section
            // only when the wind-up section is reached.
            float currentTime = mAnimation->getCurrentTime(mCurrentWeapon);
            const std::string attackAnimation = getAttackAnimationType();
            float minAttackTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attackAnimation + " min attack");
            float maxAttackTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attackAnimation + " max attack");
            const bool continuousPlayerSwordRelease = mPtr == getPlayer() && world->isFirstPerson()
                && MWMechanics::brutalDmFirstPerson() && (mCurrentWeapon == "weapononehand" || usesBrutalPairedWeapon())
                && mAnimation->getNode("Brutal Camera Pivot") != nullptr;
            const bool continuousNpcSwordRelease = mPtr != getPlayer() && usesNpcMeleeRig()
                && (mCurrentWeapon == "weapononehand" || mAnimation->hasNpcPairedFamily())
                && mAnimation->getTextKeyTime(mCurrentWeapon + ": brutal continuous release") >= 0.f;
            const bool continuousMissileRelease = (mCurrentWeapon == "throwweapon"
                || (mCurrentWeapon == "crossbow" && mPtr != getPlayer()))
                && mAnimation->getTextKeyTime(mCurrentWeapon + ": brutal continuous release") >= 0.f;
            const bool continuousRelease
                = continuousPlayerSwordRelease || continuousNpcSwordRelease || continuousMissileRelease;
            if (continuousRelease && currentTime < maxAttackTime)
            {
                // prepareHit captured strength at release. Preserve the authored
                // windup speed for four-strike sets. Other continuous attacks
                // accelerate through the remaining windup before the strike.
                if (!continuousPlayerSwordRelease || !usesBrutalStrikeSet())
                    mAnimation->adjustSpeedMult(mCurrentWeapon, weapSpeed * (continuousNpcSwordRelease
                        && mAnimation->hasNpcPairedFamily() ? 1.35f : 3.f));
            }
            if (minAttackTime <= currentTime && currentTime <= maxAttackTime
                && (!continuousRelease || currentTime >= maxAttackTime))
            {
                std::string hit = mAttackType != "shoot" ? "hit" : "release";

                float startPoint = 0.f;

                // Skip a bit of the pre-hit section based on the attack strength
                if (!continuousRelease && minAttackTime != -1.f && minAttackTime < maxAttackTime)
                {
                    startPoint = 1.f - mAttackStrength;
                    float minHitTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attackAnimation + " min hit");
                    float hitTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attackAnimation + ' ' + hit);
                    if (maxAttackTime <= minHitTime && minHitTime < hitTime)
                        startPoint *= (minHitTime - maxAttackTime) / (hitTime - maxAttackTime);
                }

                mAnimation->disable(mCurrentWeapon);
                playBlendedAnimation(mCurrentWeapon, priorityWeapon, attackMask, false, weapSpeed,
                    attackAnimation + " max attack", attackAnimation + ' ' + hit, startPoint, 0);
            }

            animPlaying = mAnimation->getInfo(mCurrentWeapon, &complete);

            // Try playing the "follow" section if the attack animation ended naturally or didn't play at all.
            if (!animPlaying || (currentTime >= maxAttackTime && complete >= 1.f))
            {
                std::string start = "follow start";
                std::string stop = "follow stop";

                // After the last bolt, finish recoil without spanning an
                // empty crossbow. Let combat AI choose the next weapon.
                if (!ammunition && mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow && mPtr != getPlayer()
                    && mAnimation->getTextKeyTime("crossbow: shoot empty stop") >= 0.f)
                    stop = "empty stop";
                else if (mAttackType != "shoot")
                {
                    std::string strength = mAttackStrength < 0.33f ? "small"
                        : mAttackStrength < 0.66f                  ? "medium"
                                                                   : "large";
                    start = strength + ' ' + start;
                    stop = strength + ' ' + stop;
                }

                mReadyToHit = false;

                if (animPlaying)
                    mAnimation->disable(mCurrentWeapon);
                playBlendedAnimation(mCurrentWeapon, priorityWeapon, attackMask, false, weapSpeed,
                    attackAnimation + ' ' + start, attackAnimation + ' ' + stop, 0.0f, 0);
                mUpperBodyState = UpperBodyState::AttackEnd;

                animPlaying = mAnimation->getInfo(mCurrentWeapon, &complete);
            }
        }

        if (!animPlaying)
            animPlaying = mAnimation->getInfo(mCurrentWeapon, &complete);

        if (mBrutalFast != BrutalFast::None)
            updateBrutalFast(animPlaying, complete);

        // The staff's regrip and the bow's recovery can hand off at their chain marker.
        if (animPlaying && mUpperBodyState == UpperBodyState::AttackEnd && mPtr == getPlayer()
            && mBrutalFast == BrutalFast::None && mAttackStrength >= 0.f
            && (stats.getAttackingOrSpell() || bufferedBow))
        {
            const float chain = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + getAttackAnimationType() + " chain");
            if (chain >= 0.f && mAnimation->getCurrentTime(mCurrentWeapon) >= chain)
                complete = 1.f;
        }

        if (!animPlaying || complete >= 1.f)
        {
            if (mUpperBodyState == UpperBodyState::Equipping || mUpperBodyState == UpperBodyState::AttackEnd
                || mUpperBodyState == UpperBodyState::Casting)
            {
                if (ammunition && mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow)
                    mAnimation->attachArrow();

                // Cancel stagger animation at the end of an attack to avoid abrupt transitions
                // in favor of a different abrupt transition, like Morrowind. Brutal NPC hurt
                // reactions keep playing: a blow landing as an attack ends must still show.
                const bool brutalNpcReaction
                    = mPtr != getPlayer() && Settings::game().mNpcHurtHealthFraction > 0.f;
                if (mUpperBodyState != UpperBodyState::Equipping && isRecovery() && !brutalNpcReaction)
                    mAnimation->disable(mCurrentHit);

                if (animPlaying)
                    mAnimation->disable(mCurrentWeapon);

                // Skip Thrown->H2H idle transition (e.g., if we've run out of ammo)
                // In Morrowind this isn't actually specific to this transition
                // See the weapon->weapon mid-attack skip logic above
                if (mUpperBodyState == UpperBodyState::AttackEnd)
                {
                    mBrutalStrokeInterrupted = false;
                    mBrutalBowFastDraw = false;
                    if (!repeatBow)
                        mBrutalBowRepeatQueued = false;
                    stats.mBrutalSlashRight = false;
                    stats.mBrutalSlideAttack = false;
                    if (weapclass == ESM::WeaponType::Thrown && weaponTypeId == ESM::WeaponType::HandToHand)
                    {
                        forcestateupdate = true;
                        mWeaponTypeId = weaponTypeId;
                        mCurrentWeapon = getWeaponAnimation(mWeaponTypeId);
                        mAnimation->showWeapons(false);
                    }
                }
                if (mUpperBodyState == UpperBodyState::Equipping && isWeaponOrToolType(mWeaponTypeId)
                    && !mAnimation->getWeaponsShown())
                {
                    mAnimation->showWeapons(true);
                    if (mAnimation->useShieldAnimations())
                    {
                        mAnimation->disable("shield");
                        mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
                    }
                }

                // We should not break swim, sneak, or first-person crossbow idle loops on reload completion.
                if (mResetIdleOnAttackEnd && mIdleState != CharState_IdleSneak && mIdleState != CharState_IdleSwim
                    && !(mPtr == getPlayer() && mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow && brutalDmFirstPerson()
                        && mUpperBodyState == UpperBodyState::AttackEnd))
                {
                    resetCurrentIdleState();
                }

                mUpperBodyState = UpperBodyState::WeaponEquipped;
            }
            else if (mUpperBodyState == UpperBodyState::Unequipping)
            {
                if (animPlaying)
                    mAnimation->disable(mCurrentWeapon);
                if (mAnimation->getWeaponsShown())
                    mAnimation->showWeapons(false);
                if (!mAnimation->useShieldAnimations())
                    mAnimation->showCarriedLeft(updateCarriedLeftVisible(ESM::RefId{}));
                mUpperBodyState = UpperBodyState::None;
                mWeaponTypeId = ESM::RefId{};
            }
        }

        // The normal equipment refresh restores the current item after
        // either completion or interruption of an open-palm shove.
        if (mUpperBodyState == UpperBodyState::WeaponEquipped && isWeaponOrToolType(mWeaponTypeId) && weaponTypeId == mWeaponTypeId
            && !stats.mBrutalCarryingObject && !mAnimation->getWeaponsShown()
            && mBrutalNpcActionGroup != brutalNpcActionGroupName(BrutalNpcAction::Shove))
        {
            mAnimation->showWeapons(true);
            mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
        }

        mAnimation->setPitchFactor(0.f);
        if (mUpperBodyState > UpperBodyState::WeaponEquipped
            && (weapclass == ESM::WeaponType::Ranged || weapclass == ESM::WeaponType::Thrown))
        {
            mAnimation->setPitchFactor(1.f);

            // A smooth transition can be provided if a pre-wind-up section is defined. Random attack animations never
            // have one.
            if (mUpperBodyState == UpperBodyState::AttackWindUp && !isRandomAttackAnimation(mCurrentWeapon))
            {
                float currentTime = mAnimation->getCurrentTime(mCurrentWeapon);
                const std::string attack = getAttackAnimationType();
                float minAttackTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attack + " min attack");
                float startTime = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attack + " start");
                if (startTime <= currentTime && currentTime < minAttackTime)
                    mAnimation->setPitchFactor((currentTime - startTime) / (minAttackTime - startTime));
            }
            else if (mUpperBodyState == UpperBodyState::AttackEnd)
            {
                // technically we do not need a pitch for crossbow reload animation,
                // but we should avoid abrupt repositioning
                if (mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow)
                    mAnimation->setPitchFactor(std::max(0.f, 1.f - complete * 10.f));
                else
                    mAnimation->setPitchFactor(1.f - complete);
            }
        }

        mAnimation->setAccurateAiming(mUpperBodyState > UpperBodyState::WeaponEquipped);

        return forcestateupdate;
    }

    void CharacterController::updateAnimQueue()
    {
        if (mAnimQueue.empty())
            return;

        if (!mAnimation->isPlaying(mAnimQueue.front().mGroup))
        {
            // Playing animations through mwscript is weird. If an animation is
            // a looping animation (idle or other cyclical animations), then they
            // will end as expected. However, if they are non-looping animations, they
            // will stick around forever or until another animation appears in the queue.
            bool shouldPlayOrRestart = mAnimQueue.size() > 1;
            if (shouldPlayOrRestart || !mAnimQueue.front().mScripted
                || (mAnimQueue.front().mLoopCount == 0 && mAnimQueue.front().mLooping))
            {
                mAnimation->setPlayScriptedOnly(false);
                mAnimation->disable(mAnimQueue.front().mGroup);
                mAnimQueue.pop_front();
                shouldPlayOrRestart = true;
            }
            else
                // A non-looping animation will stick around forever, so only restart if the animation
                // actually was removed for some reason.
                shouldPlayOrRestart = !mAnimation->getInfo(mAnimQueue.front().mGroup)
                    && mAnimation->hasAnimation(mAnimQueue.front().mGroup);

            if (shouldPlayOrRestart)
            {
                // Move on to the remaining items of the queue
                playAnimQueue();
            }
        }
        else
        {
            float complete;
            uint32_t loopcount;
            mAnimation->getInfo(mAnimQueue.front().mGroup, &complete, nullptr, &loopcount);
            mAnimQueue.front().mLoopCount = loopcount;
            mAnimQueue.front().mTime = complete;
        }

        if (!mAnimQueue.empty())
            mAnimation->setLoopingEnabled(mAnimQueue.front().mGroup, mAnimQueue.size() <= 1);
    }

    void CharacterController::playAnimQueue(bool loopStart)
    {
        if (!mAnimQueue.empty())
        {
            clearStateAnimation(mCurrentIdle);
            clearStateAnimation(mCurrentThrownLeftIdle);
            mIdleState = CharState_SpecialIdle;
            auto priority = mAnimQueue.front().mScripted ? Priority_Scripted : Priority_Default;
            mAnimation->setPlayScriptedOnly(mAnimQueue.front().mScripted);
            if (mAnimQueue.front().mScripted)
                mAnimation->play(mAnimQueue.front().mGroup, priority, MWRender::BlendMask_All, false,
                    mAnimQueue.front().mSpeed, (loopStart ? "loop start" : mAnimQueue.front().mStartKey),
                    mAnimQueue.front().mStopKey, mAnimQueue.front().mTime, mAnimQueue.front().mLoopCount,
                    mAnimQueue.front().mLooping);
            else
                playBlendedAnimation(mAnimQueue.front().mGroup, priority, MWRender::BlendMask_All, false,
                    mAnimQueue.front().mSpeed, (loopStart ? "loop start" : mAnimQueue.front().mStartKey),
                    mAnimQueue.front().mStopKey, mAnimQueue.front().mTime, mAnimQueue.front().mLoopCount,
                    mAnimQueue.front().mLooping);
        }
    }

    void CharacterController::update(float duration)
    {
        mBrutalSprintTail = false;
        if (!mAnimation)
        {
            mBrutalSprinting = false;
            return;
        }
        const MWWorld::Class& cls = mPtr.getClass();
        if (!cls.isActor())
        {
            // Objects still advance scripted animations, effects and container
            // callbacks, including when a container is opened while paused.
            updateAnimQueue();
            mAnimation->runAnimation(mSkipAnim && !isScriptedAnimPlaying() ? 0.f : duration);
            mSkipAnim = false;
            mAnimation->enableHeadAnimation(false);
            return;
        }

        MWBase::World* world = MWBase::Environment::get().getWorld();
        MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();
        const auto clearThreatOnAbort = [&] {
            if (auto* weaponAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(mAnimation))
                weaponAnim->clearLiveWeaponThreat(true);
        };
        if (mAnimation->isRagdollPose() && mPtr != getPlayer())
        {
            const auto& stats = cls.getCreatureStats(mPtr);
            if (stats.isDead() && !mGroundFinisher && mBackstab.mPhase == BrutalBackstabPhase::None
                && mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::None
                && !stats.inPairedAnimation())
            {
                if (mDeathState != CharState_None && !stats.isDeathAnimationFinished())
                    mBrutalSummonDeathElapsed += duration;
                if (mActiveStroke.mActive)
                    finalizeMeleeStroke(true);
                clearThreatOnAbort();
                if (stats.getActiveSpells().begin() != stats.getActiveSpells().end())
                    updateMagicEffects();
                mBrutalSprinting = false;
                return;
            }
        }
        osg::Vec3f movement(0.f, 0.f, 0.f);
        bool isMoving = false;
        float speed = 0.f;
        float stationaryDmPoseYaw = 0.f;
        float strafingDmPoseYaw = 0.f;

        updateMagicEffects();
        // Paralysis can skip weapon updates, and teleport's flag is cleared
        // below. Release a captured victim before either can hide cancellation.
        if (mGroundFinisher && !canPlayGroundFinisher())
            cancelGroundFinisher();
        if (cls.isActor())
        {
            auto& stats = cls.getCreatureStats(mPtr);
            if (stats.isParalyzed() || stats.wasTeleported())
            {
                if (mBackstab.mPhase != BrutalBackstabPhase::None)
                    cancelBackstab(false);
                if (mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None)
                    cancelAdrenalineFinisher();
            }
            stats.mBrutalClinchBlendOut = std::max(0.f, stats.mBrutalClinchBlendOut - std::max(duration, 0.f));
        }
        // A living falling ragdoll owns all body motion, without a canned fall
        // or a latent weapon hit. Magic/death updates above remain live.
        if (updatePairedAnimation(duration) || updateBackstabVictim(duration)
            || updateAdrenalineFinisherVictim(duration) || updateGroundFinisherVictim()
            || (mAnimation->isRagdollPose() && !cls.getCreatureStats(mPtr).isDead()))
        {
            if (mActiveStroke.mActive)
                finalizeMeleeStroke(true);
            clearThreatOnAbort();
            mBrutalSprinting = false;
            if (mPtr == getPlayer() && cls.isActor())
            {
                auto& movementSettings = cls.getMovementSettings(mPtr);
                movementSettings.mPosition[0] = movementSettings.mPosition[1] = movementSettings.mPosition[2] = 0.f;
                movementSettings.mRotation[0] = movementSettings.mRotation[1] = movementSettings.mRotation[2] = 0.f;
            }
            return;
        }
        if (cls.isActor() && (cls.getCreatureStats(mPtr).mBrutalParried
                || cls.getCreatureStats(mPtr).mBrutalGuardBreakRecoil))
        {
            auto& stats = cls.getCreatureStats(mPtr);
            const bool parried = stats.mBrutalParried;
            stats.mBrutalParried = stats.mBrutalGuardBreakRecoil = false;
            stagger("brutal_parrybroken", parried ? 0.f : BrutalNpcCombat::GuardBreakReaction);
        }
        // Both NPCs and armed humanoid creatures can be struck out of a leap.
        // Consume the hit once, before the next approach or landing key.
        if (cls.isActor() && cls.getCreatureStats(mPtr).mBrutalWoundedFall.length2() > 0.f)
        {
            auto& stats = cls.getCreatureStats(mPtr);
            const osg::Vec3f push = stats.mBrutalWoundedFall;
            const MWWorld::Ptr attacker = stats.mBrutalWoundedFallAttacker.ptrOrEmpty();
            stats.mBrutalWoundedFall = osg::Vec3f();
            stats.mBrutalWoundedFallAttacker = {};
            if (!stats.isDead() && !stats.getKnockedDown() && stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
                MWBase::Environment::get().getWorld()->applyNpcKick(mPtr, push, attacker, true);
            if (mAnimation->isRagdollPose())
            {
                if (mActiveStroke.mActive)
                    finalizeMeleeStroke(true);
                clearThreatOnAbort();
                return;
            }
        }
        if (cls.isNpc() && mPtr != MWMechanics::getPlayer())
        {
            updateBrutalWounded();
            if (mAnimation->isRagdollPose())
            {
                if (mActiveStroke.mActive)
                    finalizeMeleeStroke(true);
                clearThreatOnAbort();
                return;
            }
            const auto& wound = cls.getCreatureStats(mPtr).mWristWound;
            if (wound.active())
            {
                mBrutalPickupItem = {};
                mBrutalPickupGroup.clear();
                if (wound.mDeadline != mWristReactionDeadline)
                {
                    mWristReactionDeadline = wound.mDeadline;
                    if (brutalSimulationTime() - wound.mStart < .25)
                        stagger("brutal_npc_disarmed");
                }
            }
            else
                updateBrutalPickup();
        }

        bool isPlayer = mPtr == MWMechanics::getPlayer();
        bool playerKnockdownRecovering = isPlayer && cls.isActor() && !cls.getCreatureStats(mPtr).isDead()
            && mAnimation && !mAnimation->isRagdollPose()
            && dynamic_cast<MWRender::NpcAnimation*>(mAnimation)
            && static_cast<MWRender::NpcAnimation*>(mAnimation)->hasPlayerDeathView();
        if (playerKnockdownRecovering)
        {
            mBrutalSprinting = false;
            auto& movementSettings = cls.getMovementSettings(mPtr);
            movementSettings.mPosition[0] = movementSettings.mPosition[1] = movementSettings.mPosition[2] = 0.f;
            movementSettings.mRotation[0] = movementSettings.mRotation[1] = movementSettings.mRotation[2] = 0.f;
        }
        if (isPlayer && cls.isActor())
        {
            auto& stats = cls.getCreatureStats(mPtr);
            const bool kicking = isBrutalPlayerKicking();
            if (kicking && !mBrutalWasKicking)
                ++stats.mBrutalKickAttempt;
            mBrutalWasKicking = kicking;
            if (std::exchange(stats.mBrutalInterruptMelee, false) && isBrutalMeleeAttackActive()
                && !mGroundFinisher && mBackstab.mPhase == BrutalBackstabPhase::None
                && mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::None
                && (mBrutalCombo == BrutalCombo::None || mBrutalCombo == BrutalCombo::Rush)
                && !stats.inPairedAnimation())
            {
                // A released swing keeps its authored recovery but loses all pending contacts/queue.
                // A still-held charge has no released recovery to preserve.
                mBrutalStrokeInterrupted = true;
                stats.mBrutalPowerCounter = {};
                if (mBrutalCombo == BrutalCombo::Rush)
                    cancelBrutalCombo();
                else
                    finalizeMeleeStroke(true);
                if (mUpperBodyState == UpperBodyState::AttackWindUp)
                    cancelAttackForKick();
                mReadyToHit = false;
                mBrutalOffhandType = -1;
                mBrutalFastQueued = 0;
                mBrutalFastHeld = 0.f;
                resetBrutalFastContinuation();
                mBrutalAttackCancelled = true;
                setAttackingOrSpell(false);
            }
        }
        if (isPlayer && cls.isActor() && cls.getCreatureStats(mPtr).mBrutalCarryingObject)
        {
            auto& st = cls.getCreatureStats(mPtr);
            if (st.getDrawState() != DrawState::Nothing)
                st.setDrawState(DrawState::Nothing);
            setAttackingOrSpell(false);
            st.mBrutalBlockRequested = st.mBrutalBlockRaised = st.mBrutalParry = false;
            mBrutalBlock = BrutalBlock::None;
            if (mUpperBodyState > UpperBodyState::WeaponEquipped)
                cancelAttackForKick();
        }
        if (isPlayer && mBrutalFast != BrutalFast::Attack)
            cls.getCreatureStats(mPtr).mBrutalAttackKind = mAttackType == "chop" ? 0 : mAttackType == "thrust" ? 2 : 1;
        if (isPlayer && !cls.getCreatureStats(mPtr).mPowerStrike.token.empty())
        {
            auto& inventory = cls.getInventoryStore(mPtr);
            auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            auto& armed = cls.getCreatureStats(mPtr).mPowerStrike;
            if (equipped == inventory.end() || *equipped != armed.weapon.ptrOrEmpty() || cls.getCreatureStats(mPtr).isDead())
                armed = {};
        }

        const bool kineticPlayer = isPlayer && Settings::game().mKineticPlayerMovement;
        const bool forcedWalk = kineticPlayer && cls.getNormalizedEncumbrance(mPtr) > 1.f;
        bool isFirstPersonPlayer = isPlayer && MWBase::Environment::get().getWorld()->isFirstPerson();
        bool godmode = isPlayer && MWBase::Environment::get().getWorld()->getGodModeState();
        CharacterState brutalPlayerStepMove = CharState_None;
        bool brutalPlayerStepGrounded = false;
        MWPhysics::PlayerKinetics::GroundMotion groundMotion{};

        float scale = mPtr.getCellRef().getScale();
        if (kineticPlayer)
            scale = 1.f;

        if (!kineticPlayer && !Settings::game().mNormaliseRaceSpeed && cls.isNpc())
        {
            const ESM::NPC* npc = mPtr.get<ESM::NPC>()->mBase;
            const ESM::Race* race = world->getStore().get<ESM::Race>().find(npc->mRace);
            float weight = npc->isMale() ? race->mData.mMaleWeight : race->mData.mFemaleWeight;
            scale *= weight;
        }

        if (cls.isActor() && cls.getCreatureStats(mPtr).wasTeleported())
        {
            if (isPlayer)
            {
                if (playerKnockdownRecovering)
                {
                    // Preserve the destination's facing instead of restoring the pre-teleport yaw.
                    if (auto* camera = world->getCamera())
                        camera->endPlayerKnockdownView();
                    finishPlayerKnockdownRecovery();
                    playerKnockdownRecovering = false;
                }
                if (cls.getCreatureStats(mPtr).mBrutalSlideAttack)
                    cancelAttackForKick();
                cancelBrutalSlide();
                cancelBrutalCombo();
            }
            finalizeMeleeStroke(true);
            mSmoothedSpeed = osg::Vec2f();
            world->clearActorExternalVelocity(mPtr);
            cls.getCreatureStats(mPtr).setTeleported(false);
        }

        if (isPlayer)
        {
            if (forcedWalk)
                mBrutalSprinting = false;
            updateBrutalSlide(duration);
        }

        if (!cls.getCreatureStats(mPtr).isDead())
        {
            bool onground = world->isOnGround(mPtr);
            bool inwater = world->isSwimming(mPtr);
            bool flying = world->isFlying(mPtr);
            bool solid = world->isActorCollisionEnabled(mPtr);
            // Can't run and sneak while flying (see speed formula in Npc/Creature::getSpeed)
            bool sneak
                = cls.getCreatureStats(mPtr).getStance(MWMechanics::CreatureStats::Stance_Sneak) && !flying && !inwater;
            if (isPlayer && isBrutalPlayerKicking())
                sneak = false;
            if (isPlayer && cls.getCreatureStats(mPtr).mBrutalSlideBlocked)
                sneak = true;
            bool isrunning = cls.getCreatureStats(mPtr).getStance(MWMechanics::CreatureStats::Stance_Run) && !flying;
            CreatureStats& stats = cls.getCreatureStats(mPtr);
            // A Lua-selected Dark Messiah gait replaces Morrowind's run stance.
            const int inputGait = (kineticPlayer || Settings::game().mBrutalSlide) ? stats.mBrutalGait : 0;
            const int gait = forcedWalk ? MWPhysics::PlayerKinetics::Gait_Walk : inputGait;
            if (gait != MWPhysics::PlayerKinetics::Gait_Stance)
                isrunning = gait != MWPhysics::PlayerKinetics::Gait_Walk && !flying;
            Movement& movementSettings = cls.getMovementSettings(mPtr);
            if (isPlayer && (mGroundFinisher || mBackstab.mPhase == BrutalBackstabPhase::Executing
                    || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None))
            {
                std::fill(std::begin(movementSettings.mPosition), std::end(movementSettings.mPosition), 0.f);
                movementSettings.mSpeedFactor = 0.f;
            }

            // Force Jump Logic

            isMoving = (std::abs(movementSettings.mPosition[0]) > .5 || std::abs(movementSettings.mPosition[1]) > .5);
            if (!inwater && !flying)
            {
                // Force Jump
                if (stats.getMovementFlag(MWMechanics::CreatureStats::Flag_ForceJump))
                    movementSettings.mPosition[2] = onground ? 1.f : 0.f;
                // Force Move Jump, only jump if they're otherwise moving
                if (stats.getMovementFlag(MWMechanics::CreatureStats::Flag_ForceMoveJump) && isMoving)
                    movementSettings.mPosition[2] = onground ? 1.f : 0.f;
            }

            osg::Vec3f rot = cls.getRotationVector(mPtr);
            osg::Vec3f vec(movementSettings.asVec3());
            // The two source movement events carry the rush; walking input must not steer
            // their retained world momentum while grounded. Matching Dark Messiah, jumping
            // (or falling off a ledge at >= mm_player_speed_to_active_fall = 125) cancels
            // the rush at any point, restores normal friction, and allows chaining straight
            // into a falling attack.
            if (mBrutalCombo == BrutalCombo::Rush)
            {
                const float z = mPtr.getRefData().getPosition().pos[2];
                const float verticalSpeed = duration > 1e-4f ? std::abs(z - mBrutalRushLastZ) / duration : 0.f;
                mBrutalRushLastZ = z;
                constexpr float rushFallCancelSpeed = 125.f * MWPhysics::PlayerKinetics::DmScale;
                const bool rushJumpCancel = vec.z() > 0.f && onground && mJumpState != JumpState_InAir
                    && !sneak && !inwater && !flying && solid && cls.getJump(mPtr) > 0.f
                    && stats.mBrutalSlidePhase == 0
                    && !isKnockedOut() && !isKnockedDown() && !(isRecovery() && !isUpperBodyRecovery())
                    && !isScriptedAnimPlaying() && mBrutalNpcAction == BrutalNpcAction::None;
                const bool rushFallCancel = !onground && !inwater && !flying && solid
                    && verticalSpeed >= rushFallCancelSpeed;
                if (rushJumpCancel || rushFallCancel)
                {
                    cancelBrutalCombo();
                    mBrutalComboRelease = false;
                    // Jump-cancelling a rush must not carry the Source lunge impulse into
                    // mid-air and launch the player forward faster than a normal sprint jump.
                    if (rushJumpCancel)
                    {
                        const float attribute = stats.getAttribute(ESM::Attribute::Speed).getModified();
                        stats.mBrutalRushJumpSpeedCap
                            = kineticPlayer ? MWPhysics::PlayerKinetics::sprintMotion(attribute).mSpeed : 0.f;
                    }
                }
                else
                    vec.x() = vec.y() = 0.f;
            }
            if (kineticPlayer && !inwater && !flying)
            {
                const float jumpInput = vec.z();
                vec.z() = 0.f;
                movementSettings.mSpeedFactor = std::min(vec.length(), 1.f);
                vec.normalize();
                vec.z() = jumpInput;
            }
            else
            {
                movementSettings.mSpeedFactor = std::min(vec.length(), 1.f);
                vec.normalize();
            }

            const bool smoothMovement = Settings::game().mSmoothMovement && !kineticPlayer;
            if (smoothMovement)
            {
                float angle = mPtr.getRefData().getPosition().rot[2];
                osg::Vec2f targetSpeed
                    = Misc::rotateVec2f(osg::Vec2f(vec.x(), vec.y()), -angle) * movementSettings.mSpeedFactor;
                osg::Vec2f delta = targetSpeed - mSmoothedSpeed;
                float speedDelta = movementSettings.mSpeedFactor - mSmoothedSpeed.length();
                float deltaLen = delta.length();

                float maxDelta;
                if (isFirstPersonPlayer)
                    maxDelta = 1;
                else if (std::abs(speedDelta) < deltaLen / 2)
                    // Turning is smooth for player and less smooth for NPCs (otherwise NPC can miss a path point).
                    maxDelta = duration * (isPlayer ? 1.0f / Settings::game().mSmoothMovementPlayerTurningDelay : 6.f);
                else if (isPlayer && speedDelta < -deltaLen / 2)
                    // As soon as controls are released, mwinput switches player from running to walking.
                    // So stopping should be instant for player, otherwise it causes a small twitch.
                    maxDelta = 1;
                else // In all other cases speeding up and stopping are smooth.
                    maxDelta = duration * 3.f;

                if (deltaLen > maxDelta)
                    delta *= maxDelta / deltaLen;
                mSmoothedSpeed += delta;

                osg::Vec2f newSpeed = Misc::rotateVec2f(mSmoothedSpeed, angle);
                movementSettings.mSpeedFactor = newSpeed.normalize();
                vec.x() = newSpeed.x();
                vec.y() = newSpeed.y();

                const float eps = 0.001f;
                if (movementSettings.mSpeedFactor < eps)
                {
                    movementSettings.mSpeedFactor = 0;
                    vec.x() = 0;
                    vec.y() = 1;
                }
                else if ((vec.y() < 0) != mIsMovingBackward)
                {
                    if (targetSpeed.length() < eps || (movementSettings.mPosition[1] < 0) == mIsMovingBackward)
                        vec.y() = mIsMovingBackward ? -eps : eps;
                }
                vec.normalize();
            }

            float effectiveRotation = rot.z();
            const float maxSpeed = cls.getMaxSpeed(mPtr);
            const bool canMove = maxSpeed > 0.f;
            // A melee fighter may approach a free flank while still facing its
            // target. Turn the walking legs with that diagonal movement too.
            const bool dmNpcMeleeMovement = usesBrutalNpcMeleeMovement() && !inwater && !flying;
            const bool dmMoving = movementSettings.mSpeedFactor > 0.f && (vec.x() != 0.f || vec.y() != 0.f);
            const bool turnToMovementDirection = Settings::game().mTurnToMovementDirection || dmNpcMeleeMovement;
            if (!dmNpcMeleeMovement)
            {
                mBrutalNpcMovementStopAge = 0.f;
                mBrutalNpcStrafePose = false;
            }
            const bool isBiped = mPtr.getClass().isBipedal(mPtr);
            if (!isBiped || !turnToMovementDirection || isFirstPersonPlayer)
            {
                movementSettings.mIsStrafing = std::abs(vec.x()) > std::abs(vec.y()) * 2;
                stats.setSideMovementAngle(0);
            }
            else if (dmNpcMeleeMovement)
            {
                // The physical side-speed rule must not inherit visual hysteresis.
                movementSettings.mIsStrafing = std::abs(vec.x()) > std::abs(vec.y()) * 2;
                // Flanking changes the pose, not the AI's requested speed or
                // actor turn. Keep the stance through brief navigation stops.
                if (canMove)
                {
                    float targetYaw = stats.getSideMovementAngle();
                    if (dmMoving)
                    {
                        mBrutalNpcMovementStopAge = 0.f;
                        const float movementAngle
                            = vec.y() >= 0 ? std::atan2(-vec.x(), vec.y()) : std::atan2(vec.x(), -vec.y());
                        const float strafeThreshold
                            = osg::DegreesToRadians(mBrutalNpcStrafePose ? 50.f : 70.f);
                        mBrutalNpcStrafePose = std::abs(movementAngle) > strafeThreshold;
                        targetYaw = mBrutalNpcStrafePose ? 0.f : movementAngle;
                    }
                    else
                    {
                        mBrutalNpcMovementStopAge = std::min(.15f, mBrutalNpcMovementStopAge + duration);
                        if (mBrutalNpcMovementStopAge >= .15f)
                            targetYaw = 0.f;
                    }
                    const float delta = targetYaw - stats.getSideMovementAngle();
                    const float maxDelta = osg::PIf * duration * (2.5f - std::cos(delta));
                    stats.setSideMovementAngle(
                        stats.getSideMovementAngle() + std::clamp(delta, -maxDelta, maxDelta));
                }
            }
            else if (canMove)
            {
                float targetMovementAngle
                    = vec.y() >= 0 ? std::atan2(-vec.x(), vec.y()) : std::atan2(vec.x(), -vec.y());
                movementSettings.mIsStrafing = (stats.getDrawState() != MWMechanics::DrawState::Nothing || inwater)
                    && std::abs(targetMovementAngle) > osg::DegreesToRadians(60.0f);
                if (movementSettings.mIsStrafing)
                    targetMovementAngle = 0;
                float delta = targetMovementAngle - stats.getSideMovementAngle();
                float cosDelta = cosf(delta);

                if ((vec.y() < 0) == mIsMovingBackward)
                    movementSettings.mSpeedFactor
                        *= std::min(std::max(cosDelta, 0.f) + 0.3f, 1.f); // slow down when turn
                if (std::abs(delta) < osg::DegreesToRadians(20.0f))
                    mIsMovingBackward = vec.y() < 0;

                float maxDelta = osg::PIf * duration * (2.5f - cosDelta);
                delta = std::clamp(delta, -maxDelta, maxDelta);
                stats.setSideMovementAngle(stats.getSideMovementAngle() + delta);
                effectiveRotation += delta;
            }

            mAnimation->setLegsYawRadians(stats.getSideMovementAngle());
            const bool strafePose = dmNpcMeleeMovement ? mBrutalNpcStrafePose : movementSettings.mIsStrafing;
            if (dmNpcMeleeMovement && !dmMoving)
                stationaryDmPoseYaw = stats.getSideMovementAngle();
            else if (dmNpcMeleeMovement && strafePose)
                strafingDmPoseYaw = stats.getSideMovementAngle();
            if (stats.getDrawState() == MWMechanics::DrawState::Nothing || inwater)
                mAnimation->setUpperBodyYawRadians(stats.getSideMovementAngle() / 2);
            else
                mAnimation->setUpperBodyYawRadians(stats.getSideMovementAngle() / 4);
            if (smoothMovement && !isPlayer && !inwater)
                mAnimation->setUpperBodyYawRadians(mAnimation->getUpperBodyYawRadians() + mAnimation->getHeadYaw() / 2);
            if (Settings::game().mBrutalEnabled && !isPlayer && !inwater && std::abs(stats.mBrutalSqueezeYaw) > 0.001f
                && stats.getDrawState() == MWMechanics::DrawState::Nothing && !stats.getAiSequence().isInCombat()
                && !stats.isDead() && !stats.getKnockedDown())
            {
                mAnimation->setUpperBodyYawRadians(
                    std::clamp(mAnimation->getUpperBodyYawRadians() + stats.mBrutalSqueezeYaw,
                        -osg::DegreesToRadians(35.f), osg::DegreesToRadians(35.f)));
            }
            else if (!Settings::game().mBrutalEnabled)
                stats.mBrutalSqueezeYaw = 0.f;

            // Turning changes the speed factor and strafing, but not the gait maximum.
            speed = movementSettings.getSpeed(maxSpeed, kineticPlayer);
            if (kineticPlayer && !inwater && !flying && canMove)
            {
                // Dark Messiah picks a speed per pressed direction (slow backpedal, no
                // sideways sprint); vec is already the normalized local input.
                const int effective = gait != MWPhysics::PlayerKinetics::Gait_Stance
                    ? gait
                    : (isrunning ? MWPhysics::PlayerKinetics::Gait_Run : MWPhysics::PlayerKinetics::Gait_Walk);
                groundMotion = MWPhysics::PlayerKinetics::directionalMotion(effective, sneak, vec.x(), vec.y(),
                    stats.getAttribute(ESM::Attribute::Speed).getModified(), movementSettings.mSpeedFactor);
                speed = groundMotion.mSpeed * movementSettings.mSpeedFactor;
            }
            mBrutalSprinting = (kineticPlayer || Settings::game().mBrutalSlide)
                && gait == MWPhysics::PlayerKinetics::Gait_Sprint && !sneak && !inwater && !flying && speed > 0.f
                && MWPhysics::PlayerKinetics::sprintDirection(vec.x(), vec.y());
            if (kineticPlayer && !inwater && !flying && canMove)
            {
                vec.x() = groundMotion.mVelocityX * movementSettings.mSpeedFactor;
                vec.y() = groundMotion.mVelocityY * movementSettings.mSpeedFactor;
            }
            else
            {
                vec.x() *= speed;
                vec.y() *= speed;
            }
            // The physics channel retains the sprint's world momentum throughout a
            // slide. Movement input must neither steer it nor start a jumping attack.
            if (isPlayer && stats.mBrutalSlidePhase != 0)
            {
                vec = osg::Vec3f();
                mBrutalSprinting = false;
            }

            if (isKnockedOut() || isKnockedDown() || (isRecovery() && !isUpperBodyRecovery())
                || isScriptedAnimPlaying() || mBrutalNpcAction != BrutalNpcAction::None)
            {
                vec = osg::Vec3f();
                mBrutalSprinting = false;
            }

            CharacterState movestate = CharState_None;
            CharacterState idlestate = CharState_None;
            JumpingState jumpstate = JumpState_None;

            const MWWorld::Store<ESM::GameSetting>& gmst = world->getStore().get<ESM::GameSetting>();
            if (vec.x() != 0.f || vec.y() != 0.f)
            {
                // advance athletics
                if (isPlayer)
                {
                    if (inwater)
                    {
                        mSecondsOfSwimming += duration;
                        while (mSecondsOfSwimming > 1)
                        {
                            cls.skillUsageSucceeded(mPtr, ESM::Skill::Athletics, ESM::Skill::Athletics_SwimOneSecond);
                            mSecondsOfSwimming -= 1;
                        }
                    }
                    else if (isrunning && !sneak)
                    {
                        mSecondsOfRunning += duration;
                        while (mSecondsOfRunning > 1)
                        {
                            cls.skillUsageSucceeded(mPtr, ESM::Skill::Athletics, ESM::Skill::Athletics_RunOneSecond);
                            mSecondsOfRunning -= 1;
                        }
                    }
                }

                const auto& game = Settings::game();
                const bool brutalSprintDrains = isPlayer && mBrutalSprinting && game.mBrutalEnabled
                    && game.mKineticPlayerMovement && (!game.mBrutalStamina || game.mBrutalStaminaSprint);
                const bool skipVanillaMovementFatigue = isPlayer && game.mBrutalEnabled
                    && ((game.mBrutalStamina && !game.mBrutalStaminaVanillaMovement) || brutalSprintDrains);
                if (!godmode && !skipVanillaMovementFatigue)
                {
                    // reduce fatigue
                    float fatigueLoss = 0.f;
                    static const float fFatigueRunBase = gmst.find("fFatigueRunBase")->mValue.getFloat();
                    static const float fFatigueRunMult = gmst.find("fFatigueRunMult")->mValue.getFloat();
                    static const float fFatigueSwimWalkBase = gmst.find("fFatigueSwimWalkBase")->mValue.getFloat();
                    static const float fFatigueSwimRunBase = gmst.find("fFatigueSwimRunBase")->mValue.getFloat();
                    static const float fFatigueSwimWalkMult = gmst.find("fFatigueSwimWalkMult")->mValue.getFloat();
                    static const float fFatigueSwimRunMult = gmst.find("fFatigueSwimRunMult")->mValue.getFloat();
                    static const float fFatigueSneakBase = gmst.find("fFatigueSneakBase")->mValue.getFloat();
                    static const float fFatigueSneakMult = gmst.find("fFatigueSneakMult")->mValue.getFloat();

                    if (cls.getEncumbrance(mPtr) <= cls.getCapacity(mPtr))
                    {
                        const float encumbrance = cls.getNormalizedEncumbrance(mPtr);
                        if (sneak)
                            fatigueLoss = fFatigueSneakBase + encumbrance * fFatigueSneakMult;
                        else
                        {
                            if (inwater)
                            {
                                if (!isrunning)
                                    fatigueLoss = fFatigueSwimWalkBase + encumbrance * fFatigueSwimWalkMult;
                                else
                                    fatigueLoss = fFatigueSwimRunBase + encumbrance * fFatigueSwimRunMult;
                            }
                            else if (isrunning)
                                fatigueLoss = fFatigueRunBase + encumbrance * fFatigueRunMult;
                        }
                    }
                    fatigueLoss *= duration;
                    fatigueLoss *= movementSettings.mSpeedFactor;
                    DynamicStat<float> fatigue = cls.getCreatureStats(mPtr).getFatigue();
                    fatigue.setCurrent(fatigue.getCurrent() - fatigueLoss, fatigue.getCurrent() < 0);
                    cls.getCreatureStats(mPtr).setFatigue(fatigue);
                }
            }

            // getCurrentSpeed multiplies the gait maximum by this fraction.
            // Report the requested direction, including backpedal and diagonal Shift.
            if (kineticPlayer && !inwater && !flying && canMove)
                movementSettings.mSpeedFactor = speed / maxSpeed;

            bool wasInJump = mInJump;
            mInJump = false;
            // Preserve buffered vertical input until physics consumes it. Most
            // actors have neither a vertical component nor a pending jump.
            const bool checkJump = !sneak && !inwater && !flying && solid
                && (vec.z() != 0.f || movementSettings.mPosition[2] != 0.f);
            const float jumpHeight = checkJump ? cls.getJump(mPtr) : 0.f;
            if (jumpHeight <= 0.f)
            {
                vec.z() = 0.f;
                // Following code might assign some vertical movement regardless, need to reset this manually
                // This is used for jumping detection
                movementSettings.mPosition[2] = 0;
            }

            if (!inwater && !flying && solid)
            {
                // In the air (either getting up —ascending part of jump— or falling).
                if (!onground)
                {
                    mInJump = true;
                    jumpstate = JumpState_InAir;

                    static const float fJumpMoveBase = gmst.find("fJumpMoveBase")->mValue.getFloat();
                    static const float fJumpMoveMult = gmst.find("fJumpMoveMult")->mValue.getFloat();
                    float factor = fJumpMoveBase
                        + fJumpMoveMult * mPtr.getClass().getSkill(mPtr, ESM::Skill::Acrobatics) / 100.f;
                    factor = kineticPlayer ? 1.f : std::min(1.f, factor);
                    vec.x() *= factor;
                    vec.y() *= factor;
                    vec.z() = 0.0f;
                }
                // Started a jump.
                else if (mJumpState != JumpState_InAir && vec.z() > 0.f)
                {
                    if (isPlayer && !wasInJump)
                        BrutalFootsteps::playJump(mPtr);
                    mInJump = true;
                    if (kineticPlayer || (vec.x() == 0 && vec.y() == 0))
                        vec.z() = jumpHeight;
                    else
                    {
                        osg::Vec3f lat(vec.x(), vec.y(), 0.0f);
                        lat.normalize();
                        vec = osg::Vec3f(lat.x(), lat.y(), 1.0f) * jumpHeight * 0.707f;
                    }
                }
            }

            if (!mInJump)
            {
                if (mJumpState == JumpState_InAir && !flying && solid && wasInJump)
                {
                    float height = cls.getCreatureStats(mPtr).land(isPlayer);
                    float healthLost = 0.f;
                    if (!inwater)
                        healthLost = getFallDamage(mPtr, height);

                    if (healthLost > 0.0f)
                    {
                        const float fatigueTerm = cls.getCreatureStats(mPtr).getFatigueTerm();

                        // inflict fall damages
                        if (!godmode)
                        {
                            DynamicStat<float> health = cls.getCreatureStats(mPtr).getHealth();
                            float realHealthLost = healthLost * (1.0f - 0.25f * fatigueTerm);
                            health.setCurrent(health.getCurrent() - realHealthLost);
                            cls.getCreatureStats(mPtr).setHealth(health);
                            sndMgr->playSound3D(mPtr, ESM::RefId::stringRefId("Health Damage"), 1.0f, 1.0f);
                            if (isPlayer)
                                MWBase::Environment::get().getWindowManager()->activateHitOverlay(realHealthLost);
                        }

                        const float acrobaticsSkill = cls.getSkill(mPtr, ESM::Skill::Acrobatics);
                        if (healthLost > (acrobaticsSkill * fatigueTerm))
                        {
                            if (!godmode)
                                cls.getCreatureStats(mPtr).setKnockedDown(true);
                        }
                        else
                        {
                            // report acrobatics progression
                            if (isPlayer)
                                cls.skillUsageSucceeded(mPtr, ESM::Skill::Acrobatics, ESM::Skill::Acrobatics_Fall);
                        }
                    }

                    if (onground && !inwater)
                        if (auto* blood = MWRender::BrutalBlood::get())
                        {
                            blood->queueStep(mPtr, true);
                            blood->queueStep(mPtr, false);
                        }

                    if (mPtr.getClass().isNpc()
                        && !BrutalFootsteps::play(
                            mPtr, true, true, static_cast<BrutalFootsteps::Gait>(isPlayer ? mBrutalStepGait : 0)))
                    {
                        std::string_view sound;
                        osg::Vec3f pos(mPtr.getRefData().getPosition().asVec3());
                        if (world->isUnderwater(mPtr.getCell(), pos) || world->isWalkingOnWater(mPtr))
                            sound = "DefaultLandWater";
                        else if (onground)
                            sound = "DefaultLand";

                        if (!sound.empty())
                            sndMgr->playSound3D(mPtr, ESM::RefId::stringRefId(sound), 1.f, 1.f, MWSound::Type::Foot,
                                MWSound::PlayMode::NoPlayerLocal);
                    }
                }

                if (mAnimation->isPlaying(mCurrentJump))
                    jumpstate = JumpState_Landing;

                vec.z() = 0.0f;

                if (strafePose && (vec.x() != 0.f || vec.y() != 0.f))
                {
                    if (vec.x() > 0.0f)
                        movestate = (inwater ? (isrunning ? CharState_SwimRunRight : CharState_SwimWalkRight)
                                             : (sneak ? CharState_SneakRight
                                                      : (isrunning ? CharState_RunRight : CharState_WalkRight)));
                    else if (vec.x() < 0.0f)
                        movestate = (inwater
                                ? (isrunning ? CharState_SwimRunLeft : CharState_SwimWalkLeft)
                                : (sneak ? CharState_SneakLeft : (isrunning ? CharState_RunLeft : CharState_WalkLeft)));
                }
                else if (vec.length2() > 0.0f)
                {
                    if (vec.y() >= 0.0f)
                        movestate = (inwater ? (isrunning ? CharState_SwimRunForward : CharState_SwimWalkForward)
                                             : (sneak ? CharState_SneakForward
                                                      : (isrunning ? CharState_RunForward : CharState_WalkForward)));
                    else
                        movestate = (inwater
                                ? (isrunning ? CharState_SwimRunBack : CharState_SwimWalkBack)
                                : (sneak ? CharState_SneakBack : (isrunning ? CharState_RunBack : CharState_WalkBack)));
                }
                else
                {
                    // It seems only bipedal actors use turning animations.
                    // Also do not use turning animations in the first-person view and when sneaking.
                    if (!sneak && !isFirstPersonPlayer && isBiped)
                    {
                        if (effectiveRotation > 0.f)
                            movestate = inwater ? CharState_SwimTurnRight : CharState_TurnRight;
                        else if (effectiveRotation < 0.f)
                            movestate = inwater ? CharState_SwimTurnLeft : CharState_TurnLeft;
                    }
                }
            }

            if (turnToMovementDirection && !isFirstPersonPlayer && isBiped
                && (movestate == CharState_SwimRunForward || movestate == CharState_SwimWalkForward
                    || movestate == CharState_SwimRunBack || movestate == CharState_SwimWalkBack))
            {
                float swimmingPitch = mAnimation->getBodyPitchRadians();
                float targetSwimmingPitch = -mPtr.getRefData().getPosition().rot[0];
                float maxSwimPitchDelta = 3.0f * duration;
                swimmingPitch += std::clamp(targetSwimmingPitch - swimmingPitch, -maxSwimPitchDelta, maxSwimPitchDelta);
                mAnimation->setBodyPitchRadians(swimmingPitch);
            }
            else
                mAnimation->setBodyPitchRadians(0);

            if (inwater && isPlayer && !isFirstPersonPlayer && Settings::game().mSwimUpwardCorrection)
            {
                const float swimUpwardCoef = Settings::game().mSwimUpwardCoef;
                vec.z() = std::abs(vec.y()) * swimUpwardCoef;
                vec.y() *= std::sqrt(1.0f - swimUpwardCoef * swimUpwardCoef);
            }

            if (isBiped)
            {
                if (mTurnAnimationThreshold > 0)
                    mTurnAnimationThreshold -= duration;

                if (movestate == CharState_TurnRight || movestate == CharState_TurnLeft
                    || movestate == CharState_SwimTurnRight || movestate == CharState_SwimTurnLeft)
                {
                    mTurnAnimationThreshold = 0.05f;
                }
                else if (movestate == CharState_None && isTurning() && mTurnAnimationThreshold > 0)
                {
                    movestate = mMovementState;
                }
            }

            if (movestate != CharState_None)
            {
                clearAnimQueue();
                jumpstate = JumpState_None;
            }

            bool dmArmTailMove = false;
            if (isPlayer)
            {
                brutalPlayerStepMove = movestate;
                brutalPlayerStepGrounded = !mInJump && onground && !inwater && !flying;
                if (auto* npc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                {
                    MWRender::NpcAnimation::FirstPersonLocomotionInput dmInput;
                    dmInput.mValid = true;
                    dmInput.mCadence = groundMotion.mCadence;
                    dmInput.mStride = groundMotion.mStride;
                    const float rawX = movementSettings.mPosition[0];
                    const float rawY = movementSettings.mPosition[1];
                    dmInput.mMoveX = rawX;
                    dmInput.mMoveY = rawY;
                    dmInput.mHasMoveInput = (movestate != CharState_None)
                        && (std::abs(rawX) > 0.01f || std::abs(rawY) > 0.01f);
                    if (sneak)
                        dmInput.mGait = 3;
                    else if (mBrutalSprinting && rawY > 0.01f)
                        dmInput.mGait = 2;
                    else if (isrunning)
                        dmInput.mGait = 1;
                    else
                        dmInput.mGait = 0;
                    dmInput.mGrounded = !mInJump && onground && !inwater && !flying;
                    const bool attackOrCast = mUpperBodyState == UpperBodyState::AttackWindUp
                        || mUpperBodyState == UpperBodyState::AttackRelease
                        || mUpperBodyState == UpperBodyState::AttackEnd
                        || mUpperBodyState == UpperBodyState::Casting
                        || stats.getAttackingOrSpell();
                    dmInput.mActionBlocked = attackOrCast || mBrutalCombo != BrutalCombo::None
                        || stats.mBrutalSlidePhase != 0 || stats.mBrutalSlideBlocked || stats.mBrutalSlideBlend > 0.f
                        || stats.inPairedAnimation() || stats.mBrutalClinchBlendOut > 0.f
                        || stats.mBrutalCarryingObject || isKnockedDown() || isKnockedOut()
                        || isScriptedAnimPlaying();
                    dmInput.mBlocking = stats.mBrutalBlockRaised || stats.mBrutalParry;
                    dmInput.mCameraYaw = mPtr.getRefData().getPosition().rot[2];
                    dmInput.mCameraPitch = mPtr.getRefData().getPosition().rot[0];
                    npc->setFirstPersonLocomotionInput(dmInput);

                    // Keep first-person arm locomotion synchronized with the DM body's
                    // half-step tail and key-spam grace so arms do not snap back to idle
                    // and twitch on brief taps or rapid movement key spam.
                    int dmGait = 0;
                    int dmSector = 0;
                    if (movestate == CharState_None && dmInput.mGrounded && !dmInput.mActionBlocked
                        && npc->getDmBodyArmMoveState(dmGait, dmSector))
                    {
                        dmArmTailMove = true;
                        groundMotion.mCadence = npc->getLocomotionCadence();
                        const int s = dmSector & 7;
                        if (dmGait == 3) // Sneak
                            movestate = (s == 2) ? CharState_SneakLeft
                                : (s == 6)       ? CharState_SneakRight
                                : (s == 3 || s == 4 || s == 5) ? CharState_SneakBack
                                                               : CharState_SneakForward;
                        else if (dmGait == 0) // Walk
                            movestate = (s == 2) ? CharState_WalkLeft
                                : (s == 6)       ? CharState_WalkRight
                                : (s == 3 || s == 4 || s == 5) ? CharState_WalkBack
                                                               : CharState_WalkForward;
                        else // Run / Sprint
                        {
                            movestate = (s == 2) ? CharState_RunLeft
                                : (s == 6)       ? CharState_RunRight
                                : (s == 3 || s == 4 || s == 5) ? CharState_RunBack
                                                               : CharState_RunForward;
                            if (dmGait == 2 && s == 0)
                                mBrutalSprintTail = true;
                        }
                    }
                }
            }

            updateAnimQueue();
            if (!mAnimQueue.empty())
                idlestate = CharState_SpecialIdle;
            else if (sneak && !mInJump)
                idlestate = CharState_IdleSneak;
            else
                idlestate = CharState_Idle;

            if (inwater)
                idlestate = CharState_IdleSwim;

            if (!mSkipAnim)
            {
                // A paired sprint frees the left hand. Keep its displayed pose until
                // the next gait or idle is ready to blend it back onto the grip.
                std::optional<MWRender::Animation::ScopedDeferActiveGroupReset> sprintReset;
                const bool sprinting = (mBrutalSprinting || mBrutalSprintTail) && movestate == CharState_RunForward;
                if (sprinting != mBrutalSprintRequested && usesBrutalPairedWeapon())
                    sprintReset.emplace(*mAnimation);
                const bool forceWeapon = updateWeaponState();
                // Keep the planted stance while tracking a target. The fallback
                // turn rotates the pelvis under the bow, moving the nock and
                // arrow origin off the shot line. Actual steps still play.
                if ((movestate == CharState_TurnLeft || movestate == CharState_TurnRight)
                    && mUpperBodyState >= UpperBodyState::AttackWindUp && mUpperBodyState <= UpperBodyState::AttackEnd
                    && (mAnimation->hasNpcPairedFamily()
                        || (!isPlayer && ArcherTactics::supports(mWeaponTypeId)
                            && mAnimation->hasAnimation(rangedSearchGroup(mWeaponTypeId)))))
                    movestate = CharState_None;
                refreshCurrentAnims(idlestate, movestate, jumpstate, forceWeapon);
                sprintReset.reset();
                updateBrutalNpcAction();
                updateBrutalShieldBlock(duration);
                updateIdleStormState(inwater);
            }

            if (isTurning())
            {
                if (duration > 0)
                {
                    float turnSpeed = std::min(1.5f, std::abs(rot.z()) / duration / static_cast<float>(osg::PI));
                    mAnimation->adjustSpeedMult(mCurrentMovement, turnSpeed);
                }
            }
            else if (mMovementState != CharState_None && mAdjustMovementAnimSpeed)
            {
                if (dmArmTailMove)
                    mAnimation->adjustSpeedMult(mCurrentMovement, groundMotion.mCadence);
                else
                {
                    // Vanilla caps the played animation speed.
                    const float maxSpeedMult = 10.f;
                    // The imported sprint uses a longer stride for magical speed.
                    // Only retime the movement track, never a competing combat action.
                    const float stride = isFirstPersonPlayer && brutalDmFirstPerson() ? groundMotion.mStride : 1.f;
                    const float speedMult = speed / (mMovementAnimSpeed * stride);
                    mAnimation->adjustSpeedMult(mCurrentMovement, std::min(maxSpeedMult, speedMult));
                    // Make sure the actual speed is the "expected" speed even though the animation is slower
                    if (isMovementAnimationControlled())
                        scale *= std::max(1.f, speedMult / maxSpeedMult);
                }
            }

            if (!mSkipAnim)
            {
                if (isPlayer)
                {
                    // During a slide the body reclines along the floor. Smoothly cap
                    // downward look pitch so the camera cannot pitch vertically down
                    // onto the supine torso and detach from the body, while leaving
                    // upward pitch, yaw and normal crouch/standing unrestricted.
                    const float slideMaxDownPitch = osg::DegreesToRadians(28.f);
                    const auto& slideStats = cls.getCreatureStats(mPtr);
                    const bool slidePitchPose = brutalDmFirstPerson() && !slideStats.isDead()
                        && slideStats.mBrutalSlideLow && slideStats.mBrutalSlidePhase != 0;
                    const float curPitch = mPtr.getRefData().getPosition().rot[0];
                    if (slidePitchPose)
                    {
                        const int phase = slideStats.mBrutalSlidePhase;
                        if (mBrutalSlidePitchPhase == 0)
                        {
                            mBrutalSlidePitchEntry = std::clamp(curPitch, slideMaxDownPitch, osg::PI_2f);
                            mBrutalSlidePitchLimit = mBrutalSlidePitchEntry;
                        }
                        if (phase == 3)
                        {
                            if (mBrutalSlidePitchPhase != 3)
                                mBrutalSlidePitchExitStart = mBrutalSlidePitchLimit;
                            const float u = std::clamp(mBrutalSlideExitAge / 0.36666667f, 0.f, 1.f);
                            const float s = u * u * (3.f - 2.f * u);
                            mBrutalSlidePitchLimit
                                = mBrutalSlidePitchExitStart + (osg::PI_2f - mBrutalSlidePitchExitStart) * s;
                        }
                        else
                        {
                            const float u = std::clamp(slideStats.mBrutalSlideBlend, 0.f, 1.f);
                            const float s = u * u * (3.f - 2.f * u);
                            mBrutalSlidePitchLimit
                                = mBrutalSlidePitchEntry + (slideMaxDownPitch - mBrutalSlidePitchEntry) * s;
                        }
                        mBrutalSlidePitchPhase = phase;
                    }
                    else
                    {
                        mBrutalSlidePitchPhase = 0;
                        if (mBrutalSlidePitchLimit < osg::PI_2f)
                        {
                            const float releaseRate = (osg::PI_2f - slideMaxDownPitch) / 0.30f;
                            mBrutalSlidePitchLimit
                                = std::min(osg::PI_2f, mBrutalSlidePitchLimit + std::max(duration, 0.f) * releaseRate);
                        }
                    }
                    if (mBrutalSlidePitchLimit < osg::PI_2f && curPitch + rot.x() > mBrutalSlidePitchLimit)
                        rot.x() = mBrutalSlidePitchLimit - curPitch;
                }
                if (isPlayer && (mGroundFinisher || mBackstab.mPhase == BrutalBackstabPhase::Executing
                        || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None
                        || playerKnockdownRecovering))
                    rot = {};
                if (!isKnockedDown() && !isKnockedOut())
                {
                    if (rot != osg::Vec3f())
                        world->rotateObject(mPtr, rot, true);
                }
                else // avoid z-rotating for knockdown
                {
                    if (rot.x() != 0 && rot.y() != 0)
                    {
                        rot.z() = 0.0f;
                        world->rotateObject(mPtr, rot, true);
                    }
                }

                updateHeadTracking(duration);
            }

            movement = vec;
            movementSettings.mPosition[0] = movementSettings.mPosition[1] = 0;

            // Can't reset jump state (mPosition[2]) here in full; we don't know for sure whether the PhysicsSystem will
            // actually handle it in this frame due to the fixed minimum timestep used for the physics update. It will
            // be reset in PhysicsSystem::move once the jump is handled.
            if (movement.z() == 0.f)
                movementSettings.mPosition[2] = 0;
        }
        else if (cls.getCreatureStats(mPtr).isDead())
        {
            if (mDeathState != CharState_None && mAnimation && mAnimation->isRagdollPose()
                && !cls.getCreatureStats(mPtr).isDeathAnimationFinished())
                mBrutalSummonDeathElapsed += duration;
            // initial start of death animation for actors that started the game as dead
            // not done in constructor since we need to give scripts a chance to set the mSkipAnim flag
            if (!mSkipAnim && mDeathState != CharState_None && mCurrentDeath.empty())
            {
                // Fast-forward death animation to end for persisting corpses or corpses after end of death animation
                if (cls.isPersistent(mPtr) || cls.getCreatureStats(mPtr).isDeathAnimationFinished())
                    playDeath(1.f, mDeathState);
            }
        }

        // Sample the weapon clock across this frame. A seek or an interrupted
        // attack must never move the player through a skipped section.
        const bool spearStep = isPlayer && mWeaponTypeId == ESM::WeaponType::SpearTwoWide
            && !mSkipAnim && duration > 0.f && world->isFirstPerson() && brutalDmFirstPerson()
            && (mBrutalFast == BrutalFast::Attack || mUpperBodyState == UpperBodyState::AttackRelease)
            && world->isOnGround(mPtr) && !world->isSwimming(mPtr) && !world->isFlying(mPtr)
            && !isKnockedDown() && !isKnockedOut() && !isScriptedAnimPlaying();
        const float strideFrom = spearStep ? mAnimation->getCurrentTime(mCurrentWeapon) : -1.f;
        const float rushFrom = mBrutalCombo == BrutalCombo::Rush ? mAnimation->getCurrentTime("brutal_rush") : -1.f;
        const float npcActionFrom = mBrutalNpcAction != BrutalNpcAction::None
            ? mAnimation->getCurrentTime(mBrutalNpcActionGroup) : -1.f;
        if (npcActionFrom >= 0.f && !mSkipAnim && mBrutalNpcActionTiming.active())
            mAnimation->adjustSpeedMult(mBrutalNpcActionGroup, mBrutalNpcActionTiming.advance(duration));
        if (npcActionFrom >= 0.f && !mSkipAnim && mBrutalApproach.launched && !mBrutalApproach.planted)
        {
            // Stretch only the airborne section. Hold the plant until
            // physics confirms support, including frames with no Jolt tick.
            auto& leap = mBrutalApproach;
            leap.airTime += duration;
            if (world->isOnGround(mPtr) && cls.getCreatureStats(mPtr).mBrutalLeapLaunch.z() == 0.f)
            {
                // A new obstruction can intercept the body after takeoff. Only
                // abort if we landed far from both the planned spot and the target.
                const MWWorld::Ptr actionTarget = mBrutalNpcActionTarget.ptrOrEmpty();
                const bool nearTarget = !actionTarget.isEmpty()
                    && !actionTarget.getClass().getCreatureStats(actionTarget).isDead()
                    && getDistanceToBounds(mPtr, actionTarget) <= 135.f;
                if (!nearTarget && (mPtr.getRefData().getPosition().asVec3() - leap.landing).length2() > 72.f * 72.f)
                    cancelBrutalNpcAction();
                else
                {
                    leap.planted = true;
                    mAnimation->adjustSpeedMult(mBrutalNpcActionGroup, 1.f);
                }
            }
            else if (leap.airTime > leap.flight + .35f || world->isFlying(mPtr))
                cancelBrutalNpcAction();
            else
            {
                constexpr float plant = 20.f / 24.f;
                const float rate = leap.flight > 1e-4f ? (7.f / 24.f) / leap.flight : 1.f;
                mAnimation->adjustSpeedMult(mBrutalNpcActionGroup,
                    std::clamp((plant - npcActionFrom) / std::max(duration, .0001f), 0.f, rate));
            }
        }
        osg::Vec3f movementFromAnimation
            = mAnimation->runAnimation(mSkipAnim && !isScriptedAnimPlaying() ? 0.f : duration);
        if (playerKnockdownRecovering)
        {
            const bool playingStandUp = mAnimation->isPlaying("brutal_standup_front")
                || mAnimation->isPlaying("brutal_standup_back");
            if (!playingStandUp && !mAnimation->isRagdollRecovering() && !mAnimation->isRagdollPose())
                finishPlayerKnockdownRecovery();
        }
        // The retained flanking pose must not rotate a stationary attack's
        // authored root travel away from the actor's actual facing.
        if (stationaryDmPoseYaw != 0.f)
            movementFromAnimation = osg::Quat(-stationaryDmPoseYaw, osg::Vec3f(0, 0, 1)) * movementFromAnimation;
        if (!mSkipAnim && duration > 0.f && rushFrom >= 0.f)
            updateBrutalRushMotion(rushFrom, mAnimation->getCurrentTime("brutal_rush"));
        if (isPlayer && !cls.getCreatureStats(mPtr).isDead())
        {
            updateBrutalPlayerSteps(duration, brutalPlayerStepMove, brutalPlayerStepGrounded, groundMotion.mCadence);
            updateBrutalPlayerKick(duration);
        }

        if (mPtr.getClass().isActor() && !isScriptedAnimPlaying())
        {
            if (isMovementAnimationControlled())
            {
                if (duration != 0.f && movementFromAnimation != osg::Vec3f())
                {
                    movementFromAnimation /= duration;

                    // Ensure we're moving in the right general direction.
                    // In vanilla, all horizontal movement is taken from animations, even when moving diagonally (which
                    // doesn't have a corresponding animation). So to achieve diagonal movement, we have to rotate the
                    // movement taken from the animation to the intended direction.
                    //
                    // Note that while a complete movement animation cycle will have a well defined direction, no
                    // individual frame will, and therefore we have to determine the direction based on the currently
                    // playing cycle instead.
                    if (speed > 0.f)
                    {
                        // Side clips retain their authored +/-90-degree axis
                        // while the flanking pose yaw finishes blending out.
                        float animMovementAngle = getAnimationMovementDirection() + strafingDmPoseYaw;
                        float targetMovementAngle = std::atan2(-movement.x(), movement.y());
                        float diff = targetMovementAngle - animMovementAngle;
                        movementFromAnimation = osg::Quat(diff, osg::Vec3f(0, 0, 1)) * movementFromAnimation;
                    }

                    movement = movementFromAnimation;
                }
                else
                {
                    movement = osg::Vec3f();
                }
            }
            else if (mSkipAnim)
            {
                movement = osg::Vec3f();
            }

            if (mFloatToSurface && world->isSwimming(mPtr))
            {
                if (cls.getCreatureStats(mPtr).isDead()
                    || (!godmode
                        && cls.getCreatureStats(mPtr)
                                .getMagicEffects()
                                .getOrDefault(ESM::MagicEffect::Paralyze)
                                .getModifier()
                            > 0))
                {
                    movement.z() = 1.0;
                }
            }

            movement.x() *= scale;
            movement.y() *= scale;
            if (spearStep && strideFrom >= 0.f)
            {
                const float strideTo = mAnimation->getCurrentTime(mCurrentWeapon);
                const bool quick = mBrutalFast == BrutalFast::Attack;
                const std::string prefix = mCurrentWeapon + ": " + (quick ? mBrutalFastClip : "thrust");
                const float begin = mAnimation->getTextKeyTime(prefix + " plant");
                const float end = mAnimation->getTextKeyTime(prefix + " weight forward");
                if (begin >= 0.f && end > begin && strideTo > strideFrom && strideTo > begin && strideFrom < end)
                {
                    const auto weight = [=](float t) {
                        const float u = std::clamp((t - begin) / (end - begin), 0.f, 1.f);
                        return u * u * (3.f - 2.f * u);
                    };
                    // Normal actor locomotion resolves walls, other actors, and slopes.
                    movement.y() += (quick ? 18.f : 32.f) * (weight(strideTo) - weight(strideFrom)) / duration;
                }
            }
            if (mGroundFinisher)
            {
                movement = {};
                const float toImpact = mAnimation->getTextKeyTime(sGroundFinisher + ": hit")
                    - mAnimation->getCurrentTime(sGroundFinisher);
                if (toImpact > .06f && !mGroundFinisher->mVictim.ptrOrEmpty().isEmpty())
                {
                    const auto& feet = mPtr.getRefData().getPosition();
                    auto direction = mGroundFinisher->mContact - feet.asVec3();
                    direction.z() = 0.f;
                    const auto strike = mGroundFinisher->mStrikeOffset;
                    const float stanceDistance = strike ? std::clamp(std::hypot(strike->x(), strike->y()), 23.f, 74.f) : 42.f;
                    const float gap = direction.normalize() - stanceDistance;
                    if (std::abs(gap) > 2.f)
                    {
                        // Set the feet for the weapon's reach before the drive, on supported ground.
                        const auto ahead = feet.asVec3() + direction * std::clamp(gap, -18.f, 18.f);
                        const auto floor = world->getRayCasting()->castRay(ahead + osg::Z_AXIS * 14.f,
                            ahead - osg::Z_AXIS * 20.f, sFinisherGround);
                        if (floor.mHit && floor.mHitNormal.z() >= .65f)
                        {
                            const osg::Quat toLocal(feet.rot[2], osg::Z_AXIS);
                            movement = (toLocal * direction) * std::clamp(gap * 7.f, -78.f, 165.f);
                        }
                    }
                }
            }
            if (mBrutalNpcAction != BrutalNpcAction::None)
            {
                movement = osg::Vec3f();
                if (!mSkipAnim && duration > 0.f && npcActionFrom >= 0.f && mAnimation->isPlaying(mBrutalNpcActionGroup))
                {
                    const float npcActionTo = mAnimation->getCurrentTime(mBrutalNpcActionGroup);
                    if (npcActionTo > npcActionFrom)
                    {
                        osg::Vec2f delta = sampleBrutalNpcActionPos(mBrutalNpcAction, npcActionTo)
                            - sampleBrutalNpcActionPos(mBrutalNpcAction, npcActionFrom);
                        if (!mBrutalNpcActionHit1Done && delta.y() > 0.f)
                            delta.y() *= mBrutalCounterStride;
                        if (mBrutalApproach.active())
                        {
                            const float advance = mBrutalApproach.travel(npcActionTo) - mBrutalApproach.travel(npcActionFrom);
                            const auto local = osg::Quat(mPtr.getRefData().getPosition().rot[2], osg::Z_AXIS)
                                * mBrutalApproach.direction;
                            delta.set(local.x() * advance, local.y() * advance);
                        }
                        if (isBrutalNpcActionOffensive() && delta.y() > 0.f)
                        {
                            const MWWorld::Ptr actionTarget = mBrutalNpcActionTarget.ptrOrEmpty();
                            if (!actionTarget.isEmpty() && !actionTarget.getClass().getCreatureStats(actionTarget).isDead())
                            {
                                const float dist = getDistanceToBounds(mPtr, actionTarget);
                                if (dist < 10.f)
                                    delta.y() = 0.f;
                                else if (dist < 26.f)
                                    delta.y() *= (dist - 10.f) / 16.f;
                            }
                        }
                        if (isBrutalNpcActionOffensive() && delta.length2() > 1e-6f)
                        {
                            // Authored attack travel must obey the same ledge
                            // safety as dodges. Recheck the next planted foot:
                            // the opponent can move/turn after action selection.
                            const auto& position = mPtr.getRefData().getPosition();
                            osg::Vec3f step(delta.x(), delta.y(), 0.f);
                            step = osg::Quat(position.rot[2], osg::Vec3f(0, 0, -1)) * step;
                            const float travel = step.normalize();
                            const auto half = world->getHalfExtents(mPtr);
                            const auto foot = position.asVec3()
                                + step * (travel + std::min(half.x(), half.y()) * .75f + 4.f);
                            const auto floor = world->getRayCasting()->castRay(
                                foot + osg::Z_AXIS * std::max(24.f, half.z() * 0.75f),
                                foot - osg::Z_AXIS * 48.f, sFinisherGround);
                            if (!floor.mHit || floor.mHitNormal.z() < .5f
                                || world->isUnderwater(mPtr.getCell(), floor.mHitPos + osg::Z_AXIS * half.z()))
                                delta = {};
                        }
                        movement.x() = delta.x() / duration;
                        movement.y() = delta.y() / duration;
                    }
                }
            }
            world->queueMovement(mPtr, movement);
        }

        if (isPlayer && cls.isActor())
        {
            auto& st = cls.getCreatureStats(mPtr);
            const bool weaponStrike = mWeaponTypeId != ESM::WeaponType::Spell
                && (mUpperBodyState == UpperBodyState::AttackWindUp
                    || mUpperBodyState == UpperBodyState::AttackRelease
                    || mUpperBodyState == UpperBodyState::AttackEnd);
            st.mBrutalStrikeCommitted = !st.isDead()
                && (weaponStrike || mBrutalCombo != BrutalCombo::None || mGroundFinisher.has_value()
                    || mBackstab.mPhase != BrutalBackstabPhase::None
                    || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None
                    || st.mBrutalSlideAttack);
            const bool kicking = mAnimation
                && (mAnimation->isPlaying("brutal_kick") || mAnimation->isPlaying("brutal_kick1h")
                    || mAnimation->isPlaying("brutal_kick1h_low"));
            st.mBrutalCombatAction = !st.isDead()
                && (st.mBrutalStrikeCommitted || mBrutalBlock != BrutalBlock::None || st.mBrutalBlockRequested
                    || st.mBrutalBlockRaised || st.mBrutalParry || st.mBrutalSlidePhase != 0 || kicking
                    || st.inPairedAnimation());
        }

        mSkipAnim = false;

        updateBrutalWallSweep(duration);
        mAnimation->enableHeadAnimation(!cls.getCreatureStats(mPtr).isDead());

        // Werewolf running sound logic
        if (isPlayer)
        {
            bool playWolfRun = false;
            if (movement != osg::Vec3f() && isMoving && mHitState == CharState_None)
            {
                if (mWeaponTypeId.empty() || mUpperBodyState == UpperBodyState::Unequipping)
                {
                    const NpcStats& stats = cls.getNpcStats(mPtr);
                    if (stats.isWerewolf() && !stats.isDead())
                    {
                        const bool sneaking = stats.getStance(MWMechanics::CreatureStats::Stance_Sneak);
                        const bool running = stats.getStance(MWMechanics::CreatureStats::Stance_Run);
                        playWolfRun = running && !sneaking && !world->isSwimming(mPtr);
                    }
                }
            }

            if (playWolfRun)
            {
                if (!sndMgr->getSoundPlaying(mPtr, wolfRun))
                    sndMgr->playSound3D(mPtr, wolfRun, 1.0f, 1.0f, MWSound::Type::Foot, MWSound::PlayMode::Loop);
            }
            else
            {
                if (sndMgr->getSoundPlaying(mPtr, wolfRun))
                    sndMgr->stopSound3D(mPtr, wolfRun);
            }
        }
    }

    void CharacterController::persistAnimationState() const
    {
        ESM::AnimationState& state = mPtr.getRefData().getAnimationState();

        state.mScriptedAnims.clear();
        for (AnimationQueue::const_iterator iter = mAnimQueue.begin(); iter != mAnimQueue.end(); ++iter)
        {
            // TODO: Probably want to presist lua animations too
            if (!iter->mScripted)
                continue;

            ESM::AnimationState::ScriptedAnimation anim;
            anim.mGroup = iter->mGroup;

            if (iter == mAnimQueue.begin() && mAnimation)
            {
                float complete;
                uint32_t loopcount;
                mAnimation->getInfo(anim.mGroup, &complete, nullptr, &loopcount);
                anim.mTime = complete;
                anim.mLoopCount = loopcount;
            }
            else
            {
                anim.mLoopCount = iter->mLoopCount;
                anim.mTime = 0.f;
            }

            state.mScriptedAnims.push_back(std::move(anim));
        }
    }

    void CharacterController::unpersistAnimationState()
    {
        const ESM::AnimationState& state = mPtr.getRefData().getAnimationState();

        if (!state.mScriptedAnims.empty())
        {
            clearAnimQueue();
            for (const ESM::AnimationState::ScriptedAnimation& animation : state.mScriptedAnims)
            {
                AnimationQueueEntry entry;
                entry.mGroup = animation.mGroup;
                entry.mLoopCount = static_cast<uint32_t>(
                    std::min<uint64_t>(animation.mLoopCount, std::numeric_limits<uint32_t>::max()));
                entry.mLooping = mAnimation->isLoopingAnimation(entry.mGroup);
                entry.mScripted = true;
                entry.mStartKey = "start";
                entry.mStopKey = "stop";
                entry.mSpeed = 1.f;
                entry.mTime = animation.mTime;
                if (animation.mAbsolute)
                {
                    float start = mAnimation->getTextKeyTime(animation.mGroup + ": start");
                    float stop = mAnimation->getTextKeyTime(animation.mGroup + ": stop");
                    float time = std::clamp(animation.mTime, start, stop);
                    entry.mTime = (time - start) / (stop - start);
                }

                mAnimQueue.push_back(std::move(entry));
            }

            playAnimQueue();
        }
    }

    void CharacterController::playBlendedAnimation(const std::string& groupname, const MWRender::AnimPriority& priority,
        int blendMask, bool autodisable, float speedmult, std::string_view start, std::string_view stop,
        float startpoint, uint32_t loops, bool loopfallback) const
    {
        if (mLuaAnimations)
            MWBase::Environment::get().getLuaManager()->playAnimation(mPtr, groupname, priority, blendMask, autodisable,
                speedmult, start, stop, startpoint, loops, loopfallback);
        else
            mAnimation->play(
                groupname, priority, blendMask, autodisable, speedmult, start, stop, startpoint, loops, loopfallback);
    }

    bool CharacterController::playGroup(std::string_view groupname, int mode, uint32_t count, bool scripted)
    {
        if (!mAnimation || !mAnimation->hasAnimation(groupname))
            return false;

        // We should not interrupt scripted animations with non-scripted ones
        if (isScriptedAnimPlaying() && !scripted)
            return true;

        bool looping = mAnimation->isLoopingAnimation(groupname);

        // If this animation is a looped animation that is already playing
        // and has not yet reached the end of the loop, allow it to continue animating with its existing loop count
        // and remove any other animations that were queued.
        // This emulates observed behavior from the original allows the script "OutsideBanner" to animate banners
        // correctly.
        if (!mAnimQueue.empty() && mAnimQueue.front().mGroup == groupname && looping
            && mAnimation->isPlaying(groupname))
        {
            float endOfLoop = mAnimation->getTextKeyTime(mAnimQueue.front().mGroup + ": loop stop");

            if (endOfLoop < 0) // if no Loop Stop key was found, use the Stop key
                endOfLoop = mAnimation->getTextKeyTime(mAnimQueue.front().mGroup + ": stop");

            if (endOfLoop > 0 && (mAnimation->getCurrentTime(mAnimQueue.front().mGroup) < endOfLoop))
            {
                mAnimQueue.resize(1);
                return true;
            }
        }

        // The loop count in vanilla is weird.
        // if played with a count of 0, all objects play exactly once from start to stop.
        // But if the count is x > 0, actors and non-actors behave differently. actors will loop
        // exactly x times, while non-actors will loop x+1 instead.
        if (mPtr.getClass().isActor() && count > 0)
            count--;

        AnimationQueueEntry entry;
        entry.mGroup = groupname;
        entry.mLoopCount = count;
        entry.mTime = 0.f;
        // "PlayGroup idle" is a special case, used to remove to stop scripted animations playing
        entry.mScripted = (scripted && groupname != "idle");
        entry.mLooping = looping;
        entry.mSpeed = 1.f;
        entry.mStartKey = ((mode == 2) ? "loop start" : "start");
        entry.mStopKey = "stop";

        bool playImmediately = false;

        if (mode != 0 || mAnimQueue.empty() || !isAnimPlaying(mAnimQueue.front().mGroup))
        {
            clearAnimQueue(scripted);

            playImmediately = true;
        }
        else
        {
            mAnimQueue.resize(1);
        }

        mAnimQueue.push_back(std::move(entry));

        if (playImmediately)
            playAnimQueue(mode == 2);

        return true;
    }

    bool CharacterController::playGroupLua(std::string_view groupname, float speed, std::string_view startKey,
        std::string_view stopKey, uint32_t loops, bool forceLoop)
    {
        // Note: In mwscript, "idle" is a special case used to clear the anim queue.
        // In lua we offer an explicit clear method instead so this method does not treat "idle" special.

        if (!mAnimation || !mAnimation->hasAnimation(groupname))
            return false;

        AnimationQueueEntry entry;
        entry.mGroup = groupname;
        // Note: MWScript gives one less loop to actors than non-actors.
        // But this is the Lua version. We don't need to reproduce this weirdness here.
        entry.mLoopCount = loops;
        entry.mStartKey = startKey;
        entry.mStopKey = stopKey;
        entry.mLooping = mAnimation->isLoopingAnimation(groupname) || forceLoop;
        entry.mScripted = true;
        entry.mSpeed = speed;
        entry.mTime = 0;

        if (mAnimQueue.size() > 1)
            mAnimQueue.resize(1);
        mAnimQueue.push_back(std::move(entry));

        if (mAnimQueue.size() == 1)
            playAnimQueue();

        return true;
    }

    void CharacterController::enableLuaAnimations(bool enable)
    {
        mLuaAnimations = enable;
    }

    void CharacterController::skipAnim()
    {
        mSkipAnim = true;
    }

    bool CharacterController::isScriptedAnimPlaying() const
    {
        // If the front of the anim queue is scripted, morrowind treats it as if it's
        // still playing even if it's actually done.
        if (!mAnimQueue.empty())
            return mAnimQueue.front().mScripted;

        return false;
    }

    bool CharacterController::isAnimPlaying(std::string_view groupName) const
    {
        if (mAnimation == nullptr)
            return false;
        return mAnimation->isPlaying(groupName);
    }

    bool CharacterController::isMovementAnimationControlled() const
    {
        if (mPtr == getPlayer() && Settings::game().mKineticPlayerMovement)
            return false;

        if ((mHitState != CharState_None && !isUpperBodyRecovery()) || mDeathState != CharState_None)
            return true;

        if (Settings::game().mPlayerMovementIgnoresAnimation && mPtr == getPlayer())
            return false;

        if (mInJump)
            return false;

        bool movementAnimationControlled = mIdleState != CharState_None;
        if (mMovementState != CharState_None)
            movementAnimationControlled = mMovementAnimationHasMovement;
        return movementAnimationControlled;
    }

    void CharacterController::clearAnimQueue(bool clearScriptedAnims)
    {
        // Do not interrupt scripted animations, if we want to keep them
        if (mAnimation && (!isScriptedAnimPlaying() || clearScriptedAnims) && !mAnimQueue.empty())
            mAnimation->disable(mAnimQueue.front().mGroup);

        if (clearScriptedAnims)
        {
            if (mAnimation)
                mAnimation->setPlayScriptedOnly(false);
            mAnimQueue.clear();
            return;
        }

        std::erase_if(mAnimQueue, [](const AnimationQueueEntry& entry) { return !entry.mScripted; });
    }

    bool CharacterController::hasPhysicalDeath() const
    {
        return Settings::game().mBrutalRagdoll && (mPtr != getPlayer() || brutalPlayerDeathScene())
            && (mPtr.getClass().isNpc() || MWPhysics::findCreatureRig(mPtr));
    }

    bool CharacterController::canSwordClinch() const
    {
        return mAnimation && mPtr.getClass().isNpc() && !isDead() && !mAnimation->isRagdollPose()
            && !isKnockedDown() && !isKnockedOut() && !isScriptedAnimPlaying()
            && mAnimation->hasAnimation("brutal_clinch")
            && mAnimation->hasAnimation("brutal_clinch_win")
            && mAnimation->hasAnimation("brutal_clinch_lose");
    }

    void CharacterController::playPairedAnimation(std::string_view group, float speed)
    {
        if (!mAnimation)
            return;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        cancelGroundFinisher();
        cancelBrutalCombo();
        cancelBrutalSlide();
        cancelBrutalNpcAction();
        finalizeMeleeStroke(true);
        if (!mCurrentWeapon.empty())
            mAnimation->disable(mCurrentWeapon);
        if (!mPairedGroup.empty())
            mAnimation->disable(mPairedGroup);
        if (!mBrutalNpcGuardGroup.empty())
            mAnimation->disable(mBrutalNpcGuardGroup);
        mBrutalNpcGuardGroup.clear();
        stats.mBrutalNpcGuardRequested = false;
        for (std::string_view old : { "brutal_block", "brutal_blockhit1", "brutal_blockhit2",
                 "brutal_blockhit3", "brutal_parrybreak" })
            mAnimation->disable(old);
        resetCurrentHitState();
        resetCurrentMovementState();
        resetCurrentJumpState();
        resetCurrentIdleState();
        mReadyToHit = false;
        mAttackVictim = MWWorld::Ptr();
        mAttackSuccess = false;
        mAttackStrength = mAttackWindUp = -1.f;
        mCanCast = mCastingScriptedSpell = false;
        setAttackingOrSpell(false);
        mUpperBodyState = UpperBodyState::WeaponEquipped;
        mResetIdleOnAttackEnd = false;
        mBrutalBlock = BrutalBlock::None;
        stats.mPowerStrike = {};
        stats.mBrutalBlockRaised = stats.mBrutalParry = stats.mBrutalBlockImpact = false;
        stats.mBrutalParryResult = BrutalParry_None;
        stats.mBrutalParried = stats.mBrutalGuardBreakRecoil = false;
        stats.mBrutalSlashRight = stats.mBrutalSlideAttack = false;
        stats.setHitRecovery(false);
        stats.setBlock(false);
        mPairedGroup = group;
        // The session is the sole animation owner. Autodisable would expose an
        // armed idle for one frame between a completed clip and the next phase.
        const bool npcRecovery = mPtr != getPlayer() && (group == "brutal_clinch_lose" || group == "brutal_npc_grab");
        mAnimation->play(mPairedGroup, Priority_Knockdown, MWRender::BlendMask_All,
            npcRecovery, speed, "start", "stop", 0.f, 0);
        mAnimation->enableHeadAnimation(false);
    }

    bool CharacterController::updatePairedAnimation(float duration)
    {
        if (mPairedGroup.empty() || !mPtr.getClass().isActor())
            return false;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!stats.inPairedAnimation())
            return false;
        auto world = MWBase::Environment::get().getWorld();
        auto& movement = mPtr.getClass().getMovementSettings(mPtr);
        std::fill(std::begin(movement.mPosition), std::end(movement.mPosition), 0.f);
        std::fill(std::begin(movement.mRotation), std::end(movement.mRotation), 0.f);
        movement.mSpeedFactor = 0.f;
        stats.setAttackingOrSpell(false);
        stats.mBrutalBlockRaised = stats.mBrutalParry = false;
        mAnimation->setLegsYawRadians(0.f);
        mAnimation->setUpperBodyYawRadians(0.f);
        mAnimation->setBodyPitchRadians(0.f);
        mAnimation->enableHeadAnimation(false);
        // The next mechanics step reads the displayed pose to spawn Jolt.
        // Never advance beyond release into the descending follow-through,
        // even at low frame rates.
        float step = std::max(duration, 0.f);
        if (stats.mBrutalGrab == CreatureStats::GrabPhase::Lift)
        {
            const float remaining = mAnimation->getTextKeyTime("brutal_npc_grab: grab release")
                - mAnimation->getCurrentTime(mPairedGroup);
            step = std::min(step, std::max(0.f, remaining));
        }
        const osg::Vec3f rootMotion = mAnimation->runAnimation(step);
        const float yaw = mPtr.getRefData().getPosition().rot[2];
        osg::Vec3f velocity;
        if (stats.mBrutalClinchActive)
            velocity = osg::Quat(yaw, osg::Vec3f(0, 0, 1)) * stats.mBrutalClinchVelocity;
        else if (stats.mBrutalGrab == CreatureStats::GrabPhase::Reach)
            velocity = osg::Quat(yaw, osg::Vec3f(0, 0, 1)) * stats.mBrutalGrabVelocity;
        // Preserve authored exit root motion through the usual collision solver.
        if (stats.mBrutalClinchActive && stats.mBrutalClinchPhase >= 3 && mPtr != getPlayer() && duration > 0.f)
            velocity += rootMotion / duration * mPtr.getCellRef().getScale();
        world->queueMovement(mPtr, velocity);
        mSkipAnim = false;
        return true;
    }

    void CharacterController::finishPairedAnimation(bool preserveRecovery)
    {
        if (mPairedGroup.empty())
            return;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        stats.mBrutalClinchBlendOut = .2f;
        if (preserveRecovery && mAnimation && mAnimation->isPlaying(mPairedGroup))
        {
            // Continue the existing NPC follow-through as genuine full-body
            // recovery, without replaying its first frame when the player exits.
            mCurrentHit = mPairedGroup;
            mHitState = CharState_Hit;
            stats.setHitRecovery(true);
        }
        else if (mAnimation)
            mAnimation->disable(mPairedGroup);
        mPairedGroup.clear();
        stats.setAttackingOrSpell(false);
        stats.mBrutalBlockLoweredAt = brutalSimulationTime();
        mBrutalComboRelease = true;
        mSmoothedSpeed = osg::Vec2f();
        if (mAnimation)
            mAnimation->enableHeadAnimation(!stats.isDead());
    }

    bool CharacterController::stagger(std::string_view preferred, float maximumDuration)
    {
        // The standing kick recoil lasts longer than the player's next boot. Finish the current
        // authored reaction instead of restarting it forever; every hit still owns damage/push.
        if (preferred.starts_with("brutal_push_") && isRecovery() && mCurrentHit.starts_with("brutal_push_"))
            return false;
        // A damage receipt can upgrade a small flinch once, but must not restart
        // a full-body reaction on every following hit. Named kicks remain separate.
        if (preferred.empty() && isRecovery() && !isUpperBodyRecovery())
            return false;
        if (mPtr.getClass().isActor()
            && (isPairedHitProtected(mPtr)
                || mPtr.getClass().getCreatureStats(mPtr).mBrutalGrab == CreatureStats::GrabPhase::Reach))
            return false; // The paired animation owns recovery until it releases this actor.
        const bool playerStandUp = mPtr == getPlayer()
            && (preferred == "brutal_standup_front" || preferred == "brutal_standup_back");
        if (!mAnimation || !mPtr.getClass().isActor() || (mPtr == getPlayer() && !playerStandUp)
            || mPtr.getClass().getCreatureStats(mPtr).isDead() || isDead()
            || mAnimation->isRagdollPose() || (!playerStandUp && (isKnockedDown() || isKnockedOut()))
            || isScriptedAnimPlaying())
            return false;

        std::string group{ preferred };
        if (group.empty() || !mAnimation->hasAnimation(group))
            group = usesNpcMeleeRig() ? "brutal_hit" : "";
        if (!mAnimation->hasAnimation(group))
            group = chooseRandomGroup(hitStateToAnimGroup(CharState_Hit));
        // Some creatures only own a knockdown: that is still their reaction to a blow.
        if (!mAnimation->hasAnimation(group) && !mPtr.getClass().isNpc())
            group = "knockdown";
        if (!mAnimation->hasAnimation(group))
            return false;

        // Disable the source of weapon/cast text keys before clearing its pending result.
        // Recovery is controller state, not an overlay that leaves a hidden attack running.
        cancelBrutalNpcAction();
        finalizeMeleeStroke(true);
        if (!mCurrentWeapon.empty())
            mAnimation->disable(mCurrentWeapon);
        mReadyToHit = false;
        mAttackVictim = MWWorld::Ptr();
        mAttackSuccess = false;
        mAttackStrength = mAttackWindUp = -1.f;
        mCanCast = false;
        mCastingScriptedSpell = false;
        mBrutalFast = BrutalFast::None;
        mBrutalFastQueued = 0;
        mBrutalFastIndex = 0;
        resetBrutalFastContinuation();
        setAttackingOrSpell(false);
        // The disabled weapon animation may be an equip or unequip that has not reached its
        // attach/detach key yet; that key will not come, so finish the change here.
        if (mUpperBodyState == UpperBodyState::Equipping)
        {
            mAnimation->showWeapons(true);
            if (mAnimation->useShieldAnimations())
            {
                mAnimation->disable("shield");
                mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
            }
        }
        if (mUpperBodyState == UpperBodyState::Unequipping)
        {
            mAnimation->showWeapons(false);
            if (!mAnimation->useShieldAnimations())
                mAnimation->showCarriedLeft(updateCarriedLeftVisible(ESM::RefId{}));
            mUpperBodyState = UpperBodyState::None;
            mWeaponTypeId = ESM::RefId{};
        }
        else if (mUpperBodyState != UpperBodyState::None)
            mUpperBodyState = UpperBodyState::WeaponEquipped;
        mResetIdleOnAttackEnd = false;

        resetCurrentHitState();
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!mBrutalNpcGuardGroup.empty())
            mAnimation->disable(mBrutalNpcGuardGroup);
        mBrutalNpcGuardGroup.clear();
        stats.mBrutalNpcGuardRequested = stats.mBrutalBlockRaised = stats.mBrutalParry = false;
        const bool adaptive = (usesNpcMeleeRig() || canCreatureSpecialGuard()) && Settings::game().mDarkMessiahNpcCombat;
        if (!adaptive)
            stats.mBrutalFastPressure = 0;
        stats.mBrutalGuardBreakingAttack = false;
        if (!adaptive)
            stats.mBrutalGuardCooldownUntil = std::max(stats.mBrutalGuardCooldownUntil, brutalSimulationTime() + .8);
        mBrutalBlock = BrutalBlock::None;
        stats.mBrutalSlashRight = false;
        stats.mBrutalSlideAttack = false;
        stats.setBlock(false);
        stats.setHitRecovery(true);
        mHitState = CharState_Hit;
        mCurrentHit = std::move(group);
        float speed = 1.f;
        if (maximumDuration > 0.f)
        {
            const float length = mAnimation->getTextKeyTime(mCurrentHit + ": stop")
                - mAnimation->getTextKeyTime(mCurrentHit + ": start");
            speed = std::max(1.f, length / maximumDuration);
        }
        if (mCurrentHit == "brutal_standup_front" || mCurrentHit == "brutal_standup_back")
            mAnimation->play(mCurrentHit, Priority_Knockdown, MWRender::BlendMask_All, true, 1.f, "start", "stop", 0.f, 0);
        else
            playBlendedAnimation(mCurrentHit, Priority_Knockdown, MWRender::BlendMask_All,
                true, speed, "start", "stop", 0.f, 0);
        return true;
    }

    namespace
    {
        constexpr std::string_view BrutalPickupGroup = "brutal_npc_pickup";
        constexpr std::string_view BrutalPickupTableGroup = "brutal_npc_pickup_table";

        bool hasPickupClip(const MWRender::Animation& animation, std::string_view group)
        {
            return animation.hasAnimation(group)
                && animation.getTextKeyTime(std::string(group) + ": pickup contact") >= 0.f;
        }
    }

    bool CharacterController::canBrutalPickup() const
    {
        return mAnimation && mPtr.getClass().isNpc() && mPtr != getPlayer()
            && hasPickupClip(*mAnimation, BrutalPickupGroup);
    }

    bool CharacterController::hasClearBrutalPickupLine(const MWWorld::Ptr& item) const
    {
        if (item.isEmpty() || !item.isInCell() || !mPtr.isInCell())
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        const osg::Vec3f itemPos = world->getLooseEquipmentPosition(item);
        const osg::Vec3f from = getMeleeAim(mPtr).first;
        const osg::Vec3f to = itemPos + osg::Vec3f(0.f, 0.f, 2.f);
        const auto* rays = world->getRayCasting();
        const auto obstruction = rays->castRay(from, to, { mPtr, item }, {}, sBackstabObstruction);
        if (!obstruction.mHit)
            return true;
        // Some loose items rest on a tabletop with their origin slightly below its surface.
        // Allow reaching just above that support, while still tracing against cover on the way.
        if (obstruction.mHitNormal.z() < .7f || (obstruction.mHitPos - itemPos).length2() > 8.f * 8.f)
            return false;
        const osg::Vec3f aboveSupport(itemPos.x(), itemPos.y(), obstruction.mHitPos.z() + 2.f);
        return !rays->castRay(from, aboveSupport, { mPtr, item }, {}, sBackstabObstruction).mHit;
    }

    bool CharacterController::hasClearBrutalPickupReach(const MWWorld::Ptr& item) const
    {
        if (item.isEmpty() || !item.isInCell() || !mPtr.isInCell())
            return false;
        const auto* actorCell = mPtr.getCell();
        const auto* itemCell = item.getCell();
        if (actorCell != itemCell && (!actorCell->isExterior() || !itemCell->isExterior()
                || actorCell->getCell()->getWorldSpace() != itemCell->getCell()->getWorldSpace()))
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        const osg::Vec3f actorPos = mPtr.getRefData().getPosition().asVec3();
        const osg::Vec3f itemPos = world->getLooseEquipmentPosition(item);
        const float height = itemPos.z() - actorPos.z();
        if (!canReachBrutalPickupHeight(height) || (itemPos - actorPos).length2() > 160.f * 160.f)
            return false;
        return hasClearBrutalPickupLine(item);
    }

    bool CharacterController::isBrutalPickingUp() const
    {
        return mHitState != CharState_None && !mBrutalPickupGroup.empty() && mCurrentHit == mBrutalPickupGroup
            && mAnimation && mAnimation->isPlaying(mBrutalPickupGroup);
    }

    namespace
    {
        bool isShove(BrutalNpcAction action)
        {
            return action == BrutalNpcAction::Shove || action == BrutalNpcAction::ShoulderBash;
        }

        // A drawn dagger, unlike a short sword, can turn out of the way
        // without sweeping across the target. TES3 groups both as short blades.
        bool isShoveDagger(const MWWorld::Ptr& weapon)
        {
            if (weapon.isEmpty() || weapon.getType() != ESM::Weapon::sRecordId)
                return false;
            const auto& record = *weapon.get<ESM::Weapon>()->mBase;
            if (record.mData.mType != ESM::WeaponType::ShortBladeOneHand)
                return false;
            const auto model = record.mModel.getNormalized();
            return model.value().find("dagger") != std::string_view::npos
                || model.value().find("tanto") != std::string_view::npos
                || (record.mData.mWeight <= 3.f && record.mData.mSpeed >= 2.f);
        }

        BrutalNpcAction shoveFor(const MWWorld::Ptr& actor, const ESM::RefId& type, const MWWorld::Ptr& weapon)
        {
            if (actor.getClass().hasInventoryStore(actor))
            {
                const auto& inv = actor.getClass().getInventoryStore(actor);
                const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                if (left != inv.end() && !(left->getType() == ESM::Armor::sRecordId
                        && (getWeaponType(type)->mFlags & ESM::WeaponType::TwoHanded)))
                    return BrutalNpcAction::None;
            }
            if (type == ESM::WeaponType::Spell || type == ESM::WeaponType::MarksmanThrown
                || isShoveDagger(weapon))
                return BrutalNpcAction::Shove;
            if (type != ESM::WeaponType::HandToHand && getWeaponType(type)->mWeaponClass != ESM::WeaponType::Melee)
                return BrutalNpcAction::None;
            if (actor.getClass().getCreatureStats(actor).getAttribute(ESM::Attribute::Strength).getModified() >= 75.f)
                return BrutalNpcAction::ShoulderBash;
            return type == ESM::WeaponType::HandToHand ? BrutalNpcAction::Shove : BrutalNpcAction::None;
        }

        std::string_view handShoveGroup(const ESM::RefId& type, const MWWorld::Ptr& weapon)
        {
            if (type == ESM::WeaponType::Spell || weapon.isEmpty())
                return "brutal_npc_shove";
            if (type == ESM::WeaponType::MarksmanThrown && weapon.getType() == ESM::Weapon::sRecordId)
            {
                // A knife pinched by its blade cannot stay between open
                // fingers. Use the same mesh classification as the thrower.
                const auto model = Misc::ResourceHelpers::correctMeshPath(
                    weapon.get<ESM::Weapon>()->mBase->mModel.getNormalized());
                const auto* mount = MWRender::getThrownWeaponModel(model);
                if (mount && mount->mKind == MWRender::ThrownWeaponModel::Grip::Blade)
                    return "brutal_npc_shove";
            }
            return "brutal_npc_shove_armed";
        }

        bool chooseShove(const CreatureStats& stats, BrutalNpcAction candidate, float chance)
        {
            const auto last = stats.mBrutalNpcCombat.mLastAction;
            if (last == candidate)
                chance *= .35f;
            else if (last == BrutalNpcAction::MeleeKick)
                chance = 1.f - (1.f - chance) * .35f;
            return Misc::Rng::rollClosedProbability(MWBase::Environment::get().getWorld()->getPrng()) < chance;
        }

        float guardBreakerReach(BrutalNpcAction action)
        {
            if (action == BrutalNpcAction::Shove)
                return 54.f;
            if (action == BrutalNpcAction::ShoulderBash)
                return 42.f;
            return action == BrutalNpcAction::WeaponCheck ? 56.f : 66.f;
        }

        std::optional<osg::Vec3f> bowKickDirection(const MWWorld::Ptr& attacker, const MWWorld::Ptr& target,
            float reach)
        {
            const auto world = MWBase::Environment::get().getWorld();
            if (target.isEmpty() || !target.getRefData().isEnabled() || !target.getRefData().getBaseNode()
                || !target.getClass().isMobile(target)
                || target.getClass().getCreatureStats(target).isDead()
                || !target.getClass().getCreatureStats(target).mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
                || !isInMeleeReach(attacker, target, reach) || !world->isOnGround(attacker)
                || world->isSwimming(attacker) || world->isFlying(attacker))
                return std::nullopt;
            const auto& pos = attacker.getRefData().getPosition();
            osg::Vec3f away = target.getRefData().getPosition().asVec3() - pos.asVec3();
            away.z() = 0.f;
            const osg::Vec3f forward(std::sin(pos.rot[2]), std::cos(pos.rot[2]), 0.f);
            if (away.normalize() < .001f || forward * away < .5f || !world->getLOS(attacker, target)
                || isNpcMeleeOccluded(attacker, target, getMeleeTorsoPosition(target)))
                return std::nullopt;
            // Eye-level visibility can miss low cover between the kicking leg and its target.
            const auto hip = [&](const MWWorld::Ptr& actor) {
                return actor.getRefData().getPosition().asVec3()
                    + osg::Vec3f(0, 0, world->getHalfExtents(actor).z() * .85f);
            };
            if (world->getRayCasting()->castRay(hip(attacker), hip(target), { attacker, target }, {},
                    sBackstabObstruction).mHit)
                return std::nullopt;
            return away;
        }
    }

    bool CharacterController::isBrutalBowKicking() const
    {
        return mAnimation && (mCurrentHit == sBowKick || mCurrentHit == sCrossbowKick)
            && mAnimation->isPlaying(mCurrentHit);
    }

    void CharacterController::updateRangedSearch(bool searching)
    {
        if (!mAnimation)
            return;
        const bool active = searching && ArcherTactics::supports(mWeaponTypeId)
            && mUpperBodyState == UpperBodyState::WeaponEquipped && mHitState == CharState_None;
        const auto group = rangedSearchGroup(mWeaponTypeId);
        for (std::string_view name : { "brutal_bow_search", "brutal_throw_search", "brutal_crossbow_search" })
            if ((!active || name != group) && mAnimation->isPlaying(name))
                mAnimation->disable(name);
        if (!active)
            return;
        if (mAnimation->hasAnimation(group) && !mAnimation->isPlaying(group))
            playBlendedAnimation(std::string(group), Priority_Weapon, MWRender::BlendMask_All, true, 1.f,
                "start", "stop", 0.f, 0);
    }

    void CharacterController::cancelMissileWindup()
    {
        if (mAnimation && mPtr != getPlayer() && ArcherTactics::supports(mWeaponTypeId)
            && mUpperBodyState == UpperBodyState::AttackWindUp)
        {
            mAnimation->disable(mCurrentWeapon);
            if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
                mAnimation->detachArrow();
            mReadyToHit = false;
            mUpperBodyState = UpperBodyState::WeaponEquipped;
            mPtr.getClass().getCreatureStats(mPtr).setAttackingOrSpell(false);
        }
    }

    bool CharacterController::startBrutalRangedDefense(const MWWorld::Ptr& target)
    {
        if (!Settings::game().mDarkMessiahNpcCombat || mPtr == getPlayer() || !mAnimation
            || mHitState != CharState_None || isBrutalNpcActionActive()
            || mUpperBodyState < UpperBodyState::WeaponEquipped || brutalSimulationTime() < mBrutalRangedDefenseReadyAt)
            return false;
        // Only between spells. Never consume a spell request, break a cast,
        // or switch to the weapon which may still be in the inventory slot.
        if (mWeaponTypeId == ESM::WeaponType::Spell)
        {
            const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            if (mUpperBodyState != UpperBodyState::WeaponEquipped || getAttackingOrSpell()
                || stats.getDrawState() != DrawState::Spell || !hasBrutalNpcAction(BrutalNpcAction::Shove)
                || stats.getFatigue().getCurrent() < stats.getFatigue().getModified() * .30f
                || !bowKickDirection(mPtr, target, 28.f)
                || !startBrutalNpcAction(BrutalNpcAction::Shove, target))
                return false;
            mBrutalRangedDefenseReadyAt = brutalSimulationTime() + 10.;
            return true;
        }
        const auto kick = mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow ? sCrossbowKick : sBowKick;
        if (!mPtr.getClass().isNpc() || !mAnimation->hasAnimation(kick))
            return false;
        const auto weaponClass = getWeaponType(mWeaponTypeId)->mWeaponClass;
        if ((weaponClass != ESM::WeaponType::Ranged && weaponClass != ESM::WeaponType::Thrown)
            || mWeapon.isEmpty())
            return false;
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto slot = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (slot == inventory.end() || *slot != mWeapon)
            return false;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isParalyzed() || stats.getKnockedDown() || stats.getHitRecovery()
            || stats.getDrawState() != DrawState::Weapon)
            return false;
        auto fatigue = stats.getFatigue();
        const float cost = std::max(1.f, fatigue.getBase() * .15f);
        const float minimumFatigue = std::max(cost, fatigue.getModified() * .30f);
        if (fatigue.getCurrent() < minimumFatigue || !bowKickDirection(mPtr, target, 28.f))
            return false;
        const double now = brutalSimulationTime();
        auto& pressure = target.getClass().getCreatureStats(target).mBrutalNpcCombat;
        if (target == getPlayer() && pressure.kickInProgress(now))
            return false;
        if (weaponClass == ESM::WeaponType::Thrown && mUpperBodyState == UpperBodyState::WeaponEquipped
            && shoveFor(mPtr, mWeaponTypeId, mWeapon) == BrutalNpcAction::Shove
            && chooseShove(stats, BrutalNpcAction::Shove, .70f)
            && startBrutalNpcAction(BrutalNpcAction::Shove, target))
        {
            mBrutalRangedDefenseReadyAt = now + 10.;
            return true;
        }
        if (!stagger(kick))
            return false;
        if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
            mAnimation->detachArrow();
        fatigue.setCurrent(fatigue.getCurrent() - cost);
        stats.setFatigue(fatigue);
        mBrutalBowKickTarget = MWWorld::SafePtr(target);
        mBrutalBowKickWeapon = mWeapon.getCellRef().getRefNum();
        mBrutalRangedDefenseReadyAt = now + 10.;
        if (target == getPlayer())
        {
            pressure.mLastIncomingKick = now;
            if (weaponClass == ESM::WeaponType::Thrown)
            {
                stats.mBrutalNpcCombat.mLastAction = BrutalNpcAction::MeleeKick;
                stats.mBrutalNpcCombat.mLastActionAt = now;
            }
        }
        ++stats.mBrutalKickAttempt;
        return true;
    }

    void CharacterController::hitBrutalBowKick()
    {
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const MWWorld::Ptr target = std::exchange(mBrutalBowKickTarget, {}).ptrOrEmpty();
        const ESM::RefNum weapon = std::exchange(mBrutalBowKickWeapon, {});
        if (target.isEmpty() || !weapon.isSet() || !isBrutalBowKicking() || stats.isDead() || stats.isParalyzed()
            || stats.getKnockedDown() || stats.getDrawState() != DrawState::Weapon)
            return;
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto slot = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        // Inventory transfers preserve RefNum but can leave another Ptr in the world registry.
        // Compare the equipped instance's identity directly; resolving a SafePtr can reject the same bow.
        if (slot == inventory.end() || slot->getCellRef().getRefNum() != weapon)
            return;
        const auto away = bowKickDirection(mPtr, target, 46.f);
        if (!away)
            return;
        auto& env = MWBase::Environment::get();
        if (target == getPlayer() && env.getWorld()->getGodModeState())
            return;
        if (target == getPlayer())
        {
            const bool exhaustedKnockdown = rollExhaustedPlayerGuardBreakerKnockdown(target);
            const float pushSpeed = exhaustedKnockdown ? 280.f : 250.f;
            const float liftFactor = exhaustedKnockdown ? .20f : .35f;
            env.getWorld()->applyNpcKick(
                target, *away * pushSpeed + osg::Vec3f(0.f, 0.f, pushSpeed * liftFactor), mPtr, exhaustedKnockdown);
        }
        else
            env.getWorld()->addActorExternalVelocity(target, *away * 250.f);
        if (Settings::game().mBrutalCombatSounds)
            env.getSoundManager()->playSound3D(target, ESM::RefId::stringRefId("Brutal Kick Hit"), 1.f, 1.f);
        env.getLuaManager()->onHit(mPtr, target, {}, {}, -1, 1.f, -1.f, 5.f, true,
            getMeleeTorsoPosition(target), true, DamageSourceType::Melee,
            0, false, false, -1, false, nullptr, false, false, Settings::game().mBrutalCombatSounds);
    }

    bool CharacterController::hasBrutalNpcAction(BrutalNpcAction action) const
    {
        if (!mAnimation || action == BrutalNpcAction::None)
            return false;
        if (action == BrutalNpcAction::ShoulderBash && !mWeapon.isEmpty()
            && (getWeaponType(mWeaponTypeId)->mFlags & ESM::WeaponType::TwoHanded))
            return hasPairedNpcAction(action);
        if (action == BrutalNpcAction::Shove)
            return mAnimation->hasAnimation(handShoveGroup(mWeaponTypeId, mWeapon));
        const std::string_view group = brutalNpcActionGroupName(action);
        return !group.empty() && mAnimation->hasAnimation(group);
    }

    bool CharacterController::hasPairedNpcAction(BrutalNpcAction action) const
    {
        return mAnimation && mAnimation->hasNpcPairedGroup(brutalNpcActionGroupName(action));
    }

    float CharacterController::getNpcPairedReach() const
    {
        if (!mAnimation || !Settings::game().mDarkMessiahNpcCombat)
            return 0.f;
        return NpcPairedCombat::reach(mPtr, *mAnimation);
    }

    bool CharacterController::isBrutalNpcDodging() const
    {
        switch (mBrutalNpcAction)
        {
            case BrutalNpcAction::DodgeLeft:
            case BrutalNpcAction::DodgeRight:
            case BrutalNpcAction::DodgeBackSmall:
            case BrutalNpcAction::DodgeBackMedium:
            case BrutalNpcAction::DodgeStrikeLeft:
            case BrutalNpcAction::DodgeStrikeRight:
                return true;
            default:
                return false;
        }
    }

    bool CharacterController::isBrutalNpcDodgeEscapePhase() const
    {
        if (!isBrutalNpcDodging() || !mAnimation || mBrutalNpcActionGroup.empty())
            return false;
        return mAnimation->getCurrentTime(mBrutalNpcActionGroup) < 0.42f;
    }

    bool CharacterController::isBrutalNpcActionOffensive() const
    {
        switch (mBrutalNpcAction)
        {
            case BrutalNpcAction::DodgeStrikeLeft:
            case BrutalNpcAction::DodgeStrikeRight:
            case BrutalNpcAction::ShieldBash:
            case BrutalNpcAction::MeleeKick:
            case BrutalNpcAction::Shove:
            case BrutalNpcAction::ShoulderBash:
            case BrutalNpcAction::BlockAttack:
            case BrutalNpcAction::AttackRight:
            case BrutalNpcAction::AttackFast:
            case BrutalNpcAction::AttackForward:
            case BrutalNpcAction::AttackLong:
            case BrutalNpcAction::AttackJump:
            case BrutalNpcAction::WeaponCheck:
            case BrutalNpcAction::WeaponCounter:
            case BrutalNpcAction::RetreatThrust:
            case BrutalNpcAction::KickSwing:
                return true;
            default:
                return false;
        }
    }

    bool CharacterController::isBrutalPlayerKicking() const
    {
        if (!mAnimation)
            return false;
        return mAnimation->isPlaying("brutal_kick") || mAnimation->isPlaying("brutal_kick1h")
            || mAnimation->isPlaying("brutal_kick1h_low");
    }

    void CharacterController::armBrutalPlayerKick(const MWBase::MechanicsManager::BrutalPlayerKickConfig& config)
    {
        MWBase::Environment::get().getWorld()->getPlayer().mKickContacts = {};
        mBrutalPlayerKick = {};
        mBrutalPlayerKick.mArmed = true;
        mBrutalPlayerKick.mConfig = config;
        if (mPtr.getClass().isActor() && !mBrutalWasKicking)
        {
            ++mPtr.getClass().getCreatureStats(mPtr).mBrutalKickAttempt;
            mBrutalWasKicking = true;
        }
    }

    void CharacterController::cancelBrutalPlayerKick()
    {
        mBrutalPlayerKick = {};
    }

    void CharacterController::updateBrutalPlayerKick(float duration)
    {
        if (!mBrutalPlayerKick.mArmed)
            return;
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || stats.isParalyzed() || stats.getKnockedDown()
            || stats.mBrutalClinchActive || stats.mBrutalCarryingObject
            || world->isSwimming(mPtr))
        {
            cancelBrutalPlayerKick();
            return;
        }
        if (!isBrutalPlayerKicking())
        {
            if (!world->getPlayer().mKickContacts.mResolved)
                MWBase::Environment::get().getLuaManager()->playerKickResolved(
                    mPtr, "miss", MWWorld::Ptr(), osg::Vec3f(), osg::Vec3f(), 0, false, false);
            cancelBrutalPlayerKick();
            return;
        }
        auto* npcAnim = dynamic_cast<MWRender::NpcAnimation*>(mAnimation);
        if (!npcAnim)
            return;

        osg::Vec3f currBoot, hipWorld;
        float kickTime = 0.f;
        float kickElev = 0.f;
        if (!npcAnim->sampleProceduralKickBoot(currBoot, hipWorld, kickTime, kickElev))
            return;

        if (kickTime > 0.46f)
        {
            if (!world->getPlayer().mKickContacts.mResolved)
            {
                world->getPlayer().mKickContacts.mResolved = true;
                MWBase::Environment::get().getLuaManager()->playerKickResolved(
                    mPtr, "miss", MWWorld::Ptr(), osg::Vec3f(), osg::Vec3f(), 0, false, false);
            }
            return;
        }

        if (!mBrutalPlayerKick.mHasPrevBoot)
        {
            // Start from an actual sample. A guessed path from the hip
            // would create a spurious impulse on a late first frame.
            mBrutalPlayerKick.mPrevBoot = currBoot;
            mBrutalPlayerKick.mPrevKickTime = kickTime;
            mBrutalPlayerKick.mHasPrevBoot = true;
            return;
        }

        if (kickTime >= 0.13f)
        {
            const float stepDt = std::max(kickTime - mBrutalPlayerKick.mPrevKickTime, std::max(duration, 1e-4f));
            MWBase::World::PlayerKickSweepInput input;
            input.mHipWorld = hipWorld;
            input.mPrevBoot = mBrutalPlayerKick.mPrevBoot;
            input.mCurrBoot = currBoot;
            input.mDt = stepDt;
            input.mKickTime = kickTime;
            input.mKickElevRad = kickElev;
            input.mPushSpeed = mBrutalPlayerKick.mConfig.mPushSpeed;
            input.mSuperKickSpeed = mBrutalPlayerKick.mConfig.mSuperKickSpeed;
            input.mRagdollKickSpeed = mBrutalPlayerKick.mConfig.mRagdollKickSpeed;
            input.mHealthDamage = mBrutalPlayerKick.mConfig.mHealthDamage;
            input.mSuperKickHealthDamage = mBrutalPlayerKick.mConfig.mSuperKickHealthDamage;
            input.mFatigueDamage = mBrutalPlayerKick.mConfig.mFatigueDamage;
            input.mSuperKickId = mBrutalPlayerKick.mConfig.mSuperKickId;
            input.mRagdollEnabled = mBrutalPlayerKick.mConfig.mRagdollEnabled;
            input.mDynamicProps = mBrutalPlayerKick.mConfig.mDynamicProps;
            input.mCombatSounds = mBrutalPlayerKick.mConfig.mCombatSounds;
            input.mKickAlwaysRagdoll = mBrutalPlayerKick.mConfig.mKickAlwaysRagdoll;
            if (world->executePlayerKickBootSweep(input))
                npcAnim->notifyKickContact();
        }

        mBrutalPlayerKick.mPrevBoot = currBoot;
        mBrutalPlayerKick.mPrevKickTime = kickTime;
    }

    bool CharacterController::isBrutalPlayerBashing() const
    {
        return mAnimation && mAnimation->isPlaying("brutal_shieldbash");
    }

    bool CharacterController::isBrutalPlayerChargingAttack() const
    {
        if (mWeaponTypeId == ESM::WeaponType::PickProbe || getWeaponType(mWeaponTypeId)->mWeaponClass != ESM::WeaponType::Melee)
            return false;
        if (mUpperBodyState != UpperBodyState::AttackWindUp)
            return false;
        return calculateWindUp() >= 0.65f;
    }

    void CharacterController::cancelBrutalNpcAction()
    {
        // The controller can be replaced while its transient brace lives in
        // CreatureStats. Clear it even if this controller owns no action.
        // During world teardown cleared CustomData must never be recreated.
        if (mPtr.getRefData().getCustomData() && mPtr.getClass().isActor())
        {
            mPtr.getClass().getCreatureStats(mPtr).mBrutalBlockAttackBracing = false;
            mPtr.getClass().getCreatureStats(mPtr).mBrutalHitReaction.mCounterUntil = 0.;
        }
        if (mBrutalApproach.active())
        {
            if (mPtr.getRefData().getCustomData())
            {
                auto& stats = mPtr.getClass().getCreatureStats(mPtr);
                stats.mBrutalNpcLeapDrop.reset();
                stats.mBrutalLeapLaunch = {};
            }
            mBrutalApproach = {};
        }
        if (mBrutalNpcAction == BrutalNpcAction::None && mBrutalNpcActionGroup.empty())
            return;
        if (mAnimation && !mBrutalNpcActionGroup.empty())
            mAnimation->disable(mBrutalNpcActionGroup);
        if (mActiveStroke.mNpcAction)
            finalizeMeleeStroke(true);
        mBrutalNpcAction = BrutalNpcAction::None;
        mBrutalNpcActionGroup.clear();
        mBrutalSpellShove = false;
        mBrutalCounterStride = 1.f;
        mBrutalNpcActionAdrenalineCounter = false;
        mBrutalNpcActionTarget = {};
        mBrutalNpcActionWeapon = {};
        mBrutalNpcActionShield = {};
        mBrutalNpcActionHit1Done = false;
        mBrutalNpcActionHit2Done = false;
        mBrutalNpcActionBraceEnded = false;
        mBrutalNpcActionTiming = {};
    }

    bool CharacterController::readyToDodgeBrutalKick() const
    {
        if (readyToStartAttack() || isUpperBodyRecovery())
            return true;
        if (!mAnimation || mBrutalNpcAction != BrutalNpcAction::None)
            return false;
        // The standing kick recoil outlasts the player's kick cooldown; allow
        // dodging out of its late recovery tail so repeated kicks cannot lock out dodges.
        if (mHitState == CharState_Hit && mCurrentHit.starts_with("brutal_push_")
            && mAnimation->isPlaying(mCurrentHit) && mAnimation->getCurrentTime(mCurrentHit) >= 0.55f)
            return true;
        // Post-hit sword follow-through (AttackEnd) has already resolved its strike;
        // allow an alert NPC to sidestep an incoming kick instead of eating it.
        if (mUpperBodyState == UpperBodyState::AttackEnd)
            return true;
        if (mUpperBodyState != UpperBodyState::AttackWindUp || mCurrentWeapon.empty())
            return false;
        const float start = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + getAttackAnimationType() + " start");
        const float time = mAnimation->getCurrentTime(mCurrentWeapon);
        return start >= 0.f && time >= start && time - start <= .60f;
    }

    BrutalNpcCombat::Group CharacterController::getBrutalNpcGroup(const MWWorld::Ptr& target) const
    {
        BrutalNpcCombat::Group group;
        if (target != getPlayer())
            return group;

        // Only sample at a decision, never while advancing an animation.
        const double now = brutalSimulationTime();
        const auto& own = mPtr.getClass().getCreatureStats(mPtr).mBrutalNpcCombat;
        if (now >= own.mLastActionAt && now - own.mLastActionAt <= 4.)
            group.previous = own.mLastAction;
        std::vector<MWWorld::Ptr> nearby;
        MWBase::Environment::get().getMechanicsManager()->getActorsInRange(
            target.getRefData().getPosition().asVec3(), 360.f, nearby);
        for (const auto& other : nearby)
        {
            if (other == mPtr || other == target || !usesNpcMelee(other))
                continue;
            const auto& stats = other.getClass().getCreatureStats(other);
            MWWorld::Ptr opponent;
            if (stats.isDead() || !stats.getAiSequence().getCombatTarget(opponent) || opponent != target)
                continue;
            const auto& policy = stats.mBrutalNpcCombat;
            group.observe(policy.mLastAction, now - policy.mLastActionAt,
                other.getCellRef().getRefNum() < mPtr.getCellRef().getRefNum());
        }
        return group;
    }

    bool CharacterController::startNpcApproach(
        const NpcApproach& plan, const MWWorld::Ptr& target, float retreatSpeed, bool forced)
    {
        // The corridor can be clear even when the capped lunge will fall
        // short. Use only travel up to the hit, never the recovery step.
        // Decline before paying stamina or reserving the target.
        if (plan.active() && !plan.jump() && hasPairedNpcAction(plan.action))
        {
            const float contact = mAnimation->getTextKeyTime(brutalNpcActionGroupName(plan.action), "hit");
            const float reach = getNpcPairedReach();
            if (contact > 0.f && reach > 0.f)
            {
                const float predicted = getDistanceToBounds(mPtr, target) + std::max(0.f, retreatSpeed) * contact;
                if (predicted > plan.travel(contact) + std::min(reach, getMeleeWeaponReach(mPtr, mWeapon)))
                    return false;
            }
        }
        if (!plan.active()
            || !startBrutalNpcAction(plan.action, target, BrutalNpcCombat::Intent::Ordinary, nullptr, forced))
            return false;
        mBrutalApproach = plan;
        return true;
    }

    bool CharacterController::startBrutalNpcAction(BrutalNpcAction action, const MWWorld::Ptr& target,
        BrutalNpcCombat::Intent intent, const BrutalNpcCombat::Group* attackers, bool forced)
    {
        const bool adrenalineCounter = intent == BrutalNpcCombat::Intent::AdrenalineCounter;
        // A dodge that still took the hit can flow into a counter.
        // Leave committed strikes and airborne actions alone.
        const bool interruptDodge = adrenalineCounter && isBrutalNpcDodging() && !mBrutalNpcActionHit1Done
            && (action == BrutalNpcAction::ShieldBash || action == BrutalNpcAction::MeleeKick
                || action == BrutalNpcAction::WeaponCheck);
        if (action == BrutalNpcAction::None || !Settings::game().mDarkMessiahNpcCombat
            || (!usesNpcMeleeRig() && !(usesCreatureSpecials()
                && (action == BrutalNpcAction::AttackJump || action == BrutalNpcAction::MeleeKick
                    || action == BrutalNpcAction::ShieldBash || isShove(action))))
            || mPtr == getPlayer()
            || (mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf()) || !mAnimation
            || (mBrutalNpcAction != BrutalNpcAction::None && !interruptDodge && !forced))
            return false;
        // A kick/bash cannot displace an immobile creature. Reject before
        // taking fatigue or replacing its weapon pose so AI can choose a blow.
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        // Share every melee decision and its cooldown with the kick. Never
        // substitute for a scripted move, a combo hit or an adrenaline counter.
        if (!forced && !adrenalineCounter && action == BrutalNpcAction::MeleeKick && !target.isEmpty()
            && !stats.mWristWound.active())
        {
            const auto candidate = shoveFor(mPtr, mWeaponTypeId, mWeapon);
            const bool shoulder = candidate == BrutalNpcAction::ShoulderBash;
            if (isShove(candidate) && getDistanceToBounds(mPtr, target) <= (shoulder ? 64.f : 66.f)
                && hasBrutalNpcAction(candidate) && chooseShove(stats, candidate, shoulder ? .55f : .60f))
                action = candidate;
        }
        const bool shove = isShove(action);
        const bool spellShove = action == BrutalNpcAction::Shove && mWeaponTypeId == ESM::WeaponType::Spell;
        if (shove && (shoveFor(mPtr, mWeaponTypeId, mWeapon) != action || stats.mWristWound.active()))
            return false;
        const bool kick = shove || action == BrutalNpcAction::MeleeKick || action == BrutalNpcAction::KickSwing;
        const bool breaker = kick || action == BrutalNpcAction::ShieldBash || action == BrutalNpcAction::WeaponCheck;
        if (breaker && (target.isEmpty() || !target.getClass().isMobile(target)))
            return false;
        std::string_view group = brutalNpcActionGroupName(action);
        if (action == BrutalNpcAction::Shove)
            group = handShoveGroup(mWeaponTypeId, mWeapon);
        const bool dodgeLeft = action == BrutalNpcAction::DodgeLeft;
        if (dodgeLeft || action == BrutalNpcAction::DodgeRight)
        {
            if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
                group = dodgeLeft ? "brutal_bow_dodge_left" : "brutal_bow_dodge_right";
            else if (mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow)
                group = dodgeLeft ? "brutal_crossbow_dodge_left" : "brutal_crossbow_dodge_right";
            else if (mWeaponTypeId == ESM::WeaponType::MarksmanThrown && mAnimation->hasAnimation("brutal_throw_search"))
                group = dodgeLeft ? "brutal_throw_dodge_left" : "brutal_throw_dodge_right";
        }
        if (group.empty() || !mAnimation->hasAnimation(group))
            return false;
        if (kick && target == getPlayer()
            && target.getClass().getCreatureStats(target).mBrutalNpcCombat.kickInProgress(brutalSimulationTime()))
            return false;
        const bool blockCounter = action == BrutalNpcAction::BlockAttack || action == BrutalNpcAction::WeaponCounter;
        if (action == BrutalNpcAction::WeaponCounter && intent != BrutalNpcCombat::Intent::Counter)
            return false;
        const bool dodge = action == BrutalNpcAction::DodgeLeft || action == BrutalNpcAction::DodgeRight
            || action == BrutalNpcAction::DodgeBackSmall || action == BrutalNpcAction::DodgeBackMedium;
        const bool defensiveDodge = dodge && (intent == BrutalNpcCombat::Intent::KickDodge
            || intent == BrutalNpcCombat::Intent::Recovery || adrenalineCounter);
        const bool kickPushTail = defensiveDodge && intent == BrutalNpcCombat::Intent::KickDodge
            && mHitState == CharState_Hit && mCurrentHit.starts_with("brutal_push_")
            && mAnimation->isPlaying(mCurrentHit) && mAnimation->getCurrentTime(mCurrentHit) >= 0.55f;
        const bool minorRecovery = ((blockCounter || defensiveDodge || adrenalineCounter) && isUpperBodyRecovery())
            || kickPushTail;
        const bool earlyWindup = defensiveDodge
            && (mUpperBodyState == UpperBodyState::AttackWindUp || mUpperBodyState == UpperBodyState::AttackEnd)
            && readyToDodgeBrutalKick();
        const bool wounded = isBrutalWoundedNpc(mPtr);
        if (!forced && wounded
            && (intent == BrutalNpcCombat::Intent::Ordinary || stats.mBrutalNpcCombat.mWoundedEscapeUsed))
            return false;
        if (stats.isDead() || stats.isParalyzed() || stats.getKnockedDown() || isDead()
            || isKnockedOut() || isKnockedDown() || isScriptedAnimPlaying()
            || stats.inPairedAnimation() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            || mAnimation->isRagdollPose()
            || (mHitState != CharState_None && mHitState != CharState_Block && !minorRecovery && !forced)
            || (stats.getHitRecovery() && !minorRecovery && !forced)
            || stats.getDrawState() != (spellShove ? DrawState::Spell : DrawState::Weapon)
            || (spellShove && (mUpperBodyState != UpperBodyState::WeaponEquipped || getAttackingOrSpell()))
            || (mUpperBodyState != UpperBodyState::WeaponEquipped && !earlyWindup && !adrenalineCounter && !forced))
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        if (!world->isOnGround(mPtr) || world->isSwimming(mPtr) || world->isFlying(mPtr))
            return false;

        const auto* wt = getWeaponType(mWeaponTypeId);
        const bool unarmed = mWeaponTypeId == ESM::WeaponType::HandToHand && mWeapon.isEmpty();
        const bool rangedDodge = ArcherTactics::supports(mWeaponTypeId) && (dodgeLeft || action == BrutalNpcAction::DodgeRight);
        const bool thrownShove = action == BrutalNpcAction::Shove && mWeaponTypeId == ESM::WeaponType::MarksmanThrown;
        if (!spellShove && ((!rangedDodge && !thrownShove && wt->mWeaponClass != ESM::WeaponType::Melee)
            || (!unarmed && mWeapon.isEmpty())))
            return false;
        const bool oneHanded = !unarmed && (wt->mFlags & ESM::WeaponType::TwoHanded) == 0;
        if (usesCreatureSpecials() && !usesNpcMeleeRig())
        {
            if (action == BrutalNpcAction::AttackJump && (unarmed || mWeaponTypeId == ESM::WeaponType::SpearTwoWide))
                return false;
            if (action == BrutalNpcAction::ShieldBash && !oneHanded)
                return false;
        }
        // A two-handed fighter can only borrow moves that were actually
        // baked for this grip. In particular there is no 1H combo fallback.
        const bool paired = !oneHanded && !unarmed && hasPairedNpcAction(action);
        const bool approach = action == BrutalNpcAction::AttackJump || action == BrutalNpcAction::AttackLong
            || action == BrutalNpcAction::AttackForward;
        if (approach && (unarmed || (mWeaponTypeId == ESM::WeaponType::SpearTwoWide
                && (!paired || action == BrutalNpcAction::AttackJump))))
            return false;
        if (!paired && (action == BrutalNpcAction::WeaponCounter || action == BrutalNpcAction::WeaponCheck
                || action == BrutalNpcAction::RetreatThrust || action == BrutalNpcAction::KickSwing))
            return false;
        if (!oneHanded && !paired && !approach && !dodge && action != BrutalNpcAction::MeleeKick
            && !(shove && (unarmed || spellShove || thrownShove)))
            return false;

        ESM::RefNum shieldRef;
        bool hasShield = false;
        if (mPtr.getClass().hasInventoryStore(mPtr))
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            if (!unarmed && !spellShove)
            {
                const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (right == inv.end() || *right != mWeapon)
                    return false;
            }
            const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            hasShield = left != inv.end() && left->getType() == ESM::Armor::sRecordId
                && updateCarriedLeftVisible(mWeaponTypeId);
            if (hasShield)
                shieldRef = left->getCellRef().getRefNum();
        }
        else if (!unarmed && !spellShove)
            return false;
        if ((action == BrutalNpcAction::ShieldBash || action == BrutalNpcAction::BlockAttack) && !hasShield)
            return false;

        // Fatigue checks & costs (DM Stamina_Dodge / melee effort).
        auto fatigue = stats.getFatigue();
        const bool combatCosts = Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat;
        float fatigueCost = 0.f;
        if (combatCosts)
        {
            if (action == BrutalNpcAction::DodgeLeft || action == BrutalNpcAction::DodgeRight
                || action == BrutalNpcAction::DodgeBackSmall || action == BrutalNpcAction::DodgeBackMedium)
                fatigueCost = std::max(1.f, fatigue.getBase() * (defensiveDodge ? .04f : .08f));
            else if (action == BrutalNpcAction::DodgeStrikeLeft || action == BrutalNpcAction::DodgeStrikeRight
                || action == BrutalNpcAction::ShieldBash || action == BrutalNpcAction::MeleeKick
                || action == BrutalNpcAction::BlockAttack || action == BrutalNpcAction::AttackFast)
                fatigueCost = std::max(1.f, fatigue.getBase() * 0.10f);
            if (shove)
                fatigueCost = std::max(1.f, fatigue.getBase() * (action == BrutalNpcAction::Shove ? .08f : .12f));
            else if (paired && !dodge && action != BrutalNpcAction::MeleeKick)
            {
                const float fraction = action == BrutalNpcAction::KickSwing || action == BrutalNpcAction::AttackJump
                    ? .15f : action == BrutalNpcAction::WeaponCheck ? .06f : .10f;
                fatigueCost = std::max(1.f, fatigue.getBase() * fraction);
            }
            else if (approach)
                fatigueCost = std::max(1.f, fatigue.getBase() * (action == BrutalNpcAction::AttackJump ? .15f : .10f));
        }
        if (!forced && !adrenalineCounter && (approach || (paired && !dodge)) && combatCosts
            && fatigue.getCurrent() < fatigueCost)
            return false;
        const bool lowReserveEscape = forced || adrenalineCounter
            || (defensiveDodge && intent == BrutalNpcCombat::Intent::KickDodge
                && stats.mBrutalKicksTaken >= 2 && brutalSimulationTime() - stats.mBrutalLastKickTakenAt <= 20.);
        if (!lowReserveEscape && Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat
            && fatigue.getCurrent() < std::max(1.f, fatigueCost * 0.5f))
            return false;

        // A sword can reach much farther than a planted boot or shield.
        // Size a single step from the initial gap and the clip's hit key.
        // Normal collision, ledge and contact checks still apply. The
        // step is fixed at commitment, so the player can still evade it.
        float stride = 1.f;
        if (adrenalineCounter && breaker)
        {
            constexpr float maxStep = 76.f;
            const float reach = guardBreakerReach(action);
            const float contact
                = mAnimation->getTextKeyTime(group, "hit") - mAnimation->getTextKeyTime(group, "start");
            const float travel = sampleBrutalNpcActionPos(action, std::max(0.05f, contact - 0.03f)).y();
            // The horizontal step cannot close a vertical gap. Leave room
            // for the physics tick preceding the impact key.
            constexpr float inset = 16.f;
            const float dz = mPtr.getRefData().getPosition().pos[2] - target.getRefData().getPosition().pos[2];
            if (travel <= 0.f || std::abs(dz) >= reach || !bowKickDirection(mPtr, target, reach + maxStep - inset))
                return false;
            const float advance = getDistanceToBounds(mPtr, target) - reach + inset;
            stride = std::max(1.f, std::min(advance, maxStep) / travel);
        }

        if (interruptDodge || (forced && mBrutalNpcAction != BrutalNpcAction::None))
            cancelBrutalNpcAction();
        finalizeMeleeStroke(true);
        mBrutalCounterStride = stride;
        mBrutalNpcActionAdrenalineCounter = adrenalineCounter;
        if (minorRecovery || forced || mHitState == CharState_Block)
        {
            // The stock shield recoil uses Priority_Block above the authored
            // full-body action. Its left-arm layer must not survive into bash
            // or Block_attack and pin the shield in the old pose.
            resetCurrentHitState();
            stats.setHitRecovery(false);
        }
        stats.setBlock(false);
        const bool twoHandedKick = action == BrutalNpcAction::MeleeKick && !oneHanded && !paired;
        if (!mCurrentWeapon.empty() && !twoHandedKick)
            mAnimation->disable(mCurrentWeapon);
        if (!mBrutalNpcGuardGroup.empty())
        {
            if (mBrutalNpcGuardGroup != "shield" || mHitState != CharState_Block || mCurrentHit != "shield")
                mAnimation->disable(mBrutalNpcGuardGroup);
            mBrutalNpcGuardGroup.clear();
        }
        stats.mBrutalNpcGuardRequested = false;
        stats.mBrutalBlockRaised = false;
        stats.mBrutalParry = false;
        stats.mBrutalGuardBreakingAttack = false;
        stats.setAttackingOrSpell(false);
        mBrutalBlock = BrutalBlock::None;
        mReadyToHit = false;
        mAttackStrength = mAttackWindUp = -1.f;
        mAttackVictim = MWWorld::Ptr();
        mAttackSuccess = false;
        mUpperBodyState = UpperBodyState::WeaponEquipped;

        if (fatigueCost > 0.f)
        {
            fatigue.setCurrent(std::max(0.f, fatigue.getCurrent() - fatigueCost));
            stats.setFatigue(fatigue);
        }

        if (thrownShove && group == brutalNpcActionGroupName(BrutalNpcAction::Shove))
            mAnimation->showWeapons(false);
        mBrutalNpcAction = action;
        mBrutalSpellShove = spellShove;
        if (kick)
            ++stats.mBrutalKickAttempt;
        if (!dodge && (!breaker || action == BrutalNpcAction::KickSwing))
        {
            const bool chop = action == BrutalNpcAction::AttackJump
                || (paired && mAnimation->getTextKeyTime(group, "brutal strike chop") >= 0.f);
            const bool thrust = paired && mAnimation->getTextKeyTime(group, "brutal strike thrust") >= 0.f;
            // Lock the attack to the committed clip for both impacts.
            // Another AI request can change the public attack hint.
            mBrutalNpcStrikeType = chop ? ESM::Weapon::AT_Chop
                : thrust ? ESM::Weapon::AT_Thrust : ESM::Weapon::AT_Slash;
            stats.mBrutalAttackKind = mBrutalNpcStrikeType;
        }
        mBrutalNpcActionGroup = std::string(group);
        mBrutalNpcActionTarget = MWWorld::SafePtr(target);
        mBrutalNpcActionWeapon = spellShove || mWeapon.isEmpty() ? ESM::RefNum() : mWeapon.getCellRef().getRefNum();
        mBrutalNpcActionShield = shieldRef;
        mBrutalNpcActionHit1Done = false;
        mBrutalNpcActionHit2Done = false;
        mBrutalNpcActionBraceEnded = false;
        mBrutalNpcActionTiming = {};
        if (target == getPlayer() && isBrutalNpcDodging())
        {
            const auto groupInfo = attackers ? *attackers : getBrutalNpcGroup(target);
            if (groupInfo.count > 1)
            {
                const float length = mAnimation->getTextKeyTime(group, "stop")
                    - mAnimation->getTextKeyTime(group, "start");
                mBrutalNpcActionTiming = BrutalNpcCombat::ActionTiming(length, groupInfo.rank, groupInfo.count);
            }
        }
        if (target == getPlayer())
        {
            stats.mBrutalNpcCombat.mLastAction = action;
            stats.mBrutalNpcCombat.mLastActionAt = brutalSimulationTime();
            if (kick)
                target.getClass().getCreatureStats(target).mBrutalNpcCombat.mLastIncomingKick
                    = stats.mBrutalNpcCombat.mLastActionAt;
        }
        stats.mBrutalBlockAttackBracing = hasShield
            && (action == BrutalNpcAction::BlockAttack || action == BrutalNpcAction::ShieldBash);
        stats.mBrutalNpcCombat.mFreeIdle = 0.f;
        if (wounded)
            stats.mBrutalNpcCombat.mWoundedEscapeUsed = true;
        if (breaker)
        {
            stats.mBrutalNpcCombat.mLightPressure = 0;
            if (fatigue.getCurrent() < fatigue.getBase() * .15f)
                stats.mBrutalNpcCombat.mLowReserveCounterUsed = true;
        }
        float actionSpeed = 1.f;
        if (adrenalineCounter && breaker)
        {
            const float contact
                = mAnimation->getTextKeyTime(group, "hit") - mAnimation->getTextKeyTime(group, "start");
            // Accelerate only the windup into the incoming adrenaline swing (~0.335s to impact);
            // handleBrutalNpcActionKey restores 1.0x at the hit key for natural recovery.
            if (contact > 0.335f)
                actionSpeed = std::clamp(contact / 0.335f, 1.f, 1.55f);
        }
        if ((intent == BrutalNpcCombat::Intent::Counter || intent == BrutalNpcCombat::Intent::KickDodge
                || adrenalineCounter) && !dodge)
        {
            const char* key = action == BrutalNpcAction::AttackFast ? ": hit1" : ": hit";
            const float contact = mAnimation->getTextKeyTime(std::string(group) + key)
                - mAnimation->getTextKeyTime(std::string(group) + ": start");
            stats.mBrutalHitReaction.mCounterUntil = brutalSimulationTime()
                + std::clamp<double>(contact / actionSpeed, 0., BrutalNpcCombat::CounterPoise);
        }

        const int mask = twoHandedKick ? MWRender::BlendMask_LowerBody | MWRender::BlendMask_Torso
                                       : MWRender::BlendMask_All;
        playBlendedAnimation(mBrutalNpcActionGroup, Priority_Weapon, mask,
            true, actionSpeed, "start", "stop", 0.f, 0);

        if (canUseWeaponSweep() && !mWeapon.isEmpty() && !spellShove && !dodge
            && (!breaker || action == BrutalNpcAction::KickSwing))
        {
            const auto params = brutalNpcActionStrikeParams(action);
            if (params.mStrength > 0.f)
            {
                const float startT = mAnimation->getTextKeyTime(mBrutalNpcActionGroup, "start");
                const float swingT = action == BrutalNpcAction::AttackFast
                    ? mAnimation->getTextKeyTime(mBrutalNpcActionGroup, "swing1")
                    : mAnimation->getTextKeyTime(mBrutalNpcActionGroup, "swing");
                const float fallbackSwing = mAnimation->getTextKeyTime(mBrutalNpcActionGroup, "swing");
                const float kickT = action == BrutalNpcAction::KickSwing
                    ? mAnimation->getTextKeyTime(mBrutalNpcActionGroup, "kick")
                    : -1.f;
                const float windowStart = swingT >= 0.f ? swingT
                    : fallbackSwing >= 0.f              ? fallbackSwing
                    : kickT >= 0.f                      ? (kickT + 0.05f)
                                                        : (std::max(0.f, startT) + 0.05f);
                beginMeleeStroke(makeNpcActionMeleeStroke(params.mStrength, params.mExtraPush, false, windowStart));
            }
        }
        return true;
    }

    bool CharacterController::hasBrutalNpcActionWeapon() const
    {
        if (!mBrutalNpcActionWeapon.isSet())
            return false;
        const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto right = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        return right != inv.end() && right->getCellRef().getRefNum() == mBrutalNpcActionWeapon
            && (!right->getClass().hasItemHealth(*right) || right->getClass().getItemHealth(*right) > 0);
    }

    void CharacterController::updateBrutalNpcAction()
    {
        if (mBrutalNpcAction == BrutalNpcAction::None)
            return;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const auto world = MWBase::Environment::get().getWorld();
        if (!mAnimation || !mAnimation->isPlaying(mBrutalNpcActionGroup)
            || (mBrutalNpcActionWeapon.isSet() && !hasBrutalNpcActionWeapon()) || stats.mWristWound.active()
            || stats.isDead() || stats.isParalyzed() || stats.getKnockedDown()
            || isDead() || isKnockedOut() || isKnockedDown() || isScriptedAnimPlaying()
            || stats.inPairedAnimation() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            || mAnimation->isRagdollPose()
            || stats.getDrawState() != (mBrutalSpellShove ? DrawState::Spell : DrawState::Weapon)
            || mUpperBodyState != UpperBodyState::WeaponEquipped
            || world->isSwimming(mPtr))
        {
            cancelBrutalNpcAction();
            return;
        }
        // Keep BlockAttack brace flag active only before "guard end".
        if (mBrutalNpcAction == BrutalNpcAction::BlockAttack || mBrutalNpcAction == BrutalNpcAction::ShieldBash)
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            const bool valid = shield != inv.end() && shield->getCellRef().getRefNum() == mBrutalNpcActionShield
                && shield->getClass().getItemHealth(*shield) > 0;
            stats.mBrutalBlockAttackBracing = valid && (mBrutalNpcAction == BrutalNpcAction::BlockAttack
                ? !mBrutalNpcActionBraceEnded : !mBrutalNpcActionHit1Done);
        }
        else
            stats.mBrutalBlockAttackBracing = false;
    }

    void CharacterController::handleBrutalNpcActionKey(std::string_view action)
    {
        if (mBrutalNpcAction == BrutalNpcAction::None)
            return;
        if (action == "takeoff" && mBrutalApproach.jump())
        {
            if (!mBrutalApproach.launch(mPtr, mBrutalNpcActionTarget.ptrOrEmpty()))
            {
                cancelBrutalNpcAction();
                return;
            }
            mPtr.getClass().getCreatureStats(mPtr).mBrutalNpcLeapDrop = mBrutalApproach.drop;
            return;
        }
        if (action == "guard end")
        {
            if (mBrutalNpcAction == BrutalNpcAction::BlockAttack)
            {
                mBrutalNpcActionBraceEnded = true;
                mPtr.getClass().getCreatureStats(mPtr).mBrutalBlockAttackBracing = false;
            }
            return;
        }
        if (action == "swing" || action == "swing1" || action == "swing2")
        {
            playSwishSound();
            if (canUseWeaponSweep() && !mWeapon.isEmpty() && hasBrutalNpcActionWeapon())
            {
                const bool isHit2 = (action == "swing2");
                const auto params = brutalNpcActionStrikeParams(mBrutalNpcAction, isHit2);
                if (params.mStrength > 0.f)
                {
                    if (!isHit2 && mActiveStroke.mActive && mActiveStroke.mUseSweep && mActiveStroke.mNpcAction
                        && mActiveStroke.mGroup == mBrutalNpcActionGroup && !mBrutalNpcActionHit1Done)
                    {
                        mActiveStroke.mWindowStart = mAnimation->getCurrentTime(mBrutalNpcActionGroup);
                        return;
                    }
                    if (isHit2 && mActiveStroke.mActive)
                        mActiveStroke.mQueueAttackFastSecond = false;
                    auto& stats = mPtr.getClass().getCreatureStats(mPtr);
                    const auto strike = mBrutalNpcStrikeType;
                    stats.mBrutalAttackKind = strike;
                    mAttackType = strike == ESM::Weapon::AT_Chop ? "chop"
                        : strike == ESM::Weapon::AT_Thrust       ? "thrust"
                                                                 : "slash";
                    beginMeleeStroke(makeNpcActionMeleeStroke(
                        params.mStrength, params.mExtraPush, isHit2, mAnimation->getCurrentTime(mBrutalNpcActionGroup)));
                }
            }
            return;
        }
        if (mBrutalNpcAction == BrutalNpcAction::KickSwing)
        {
            if (action == "kick" && !mBrutalNpcActionHit1Done)
            {
                mBrutalNpcActionHit1Done = true;
                hitBrutalNpcGuardBreaker();
            }
            else if (action == "hit" && mBrutalNpcActionHit1Done && !mBrutalNpcActionHit2Done)
            {
                mBrutalNpcActionHit2Done = true;
                if (mActiveStroke.mUseSweep && mActiveStroke.mNpcAction && mActiveStroke.mActive)
                    mActiveStroke.mHitKeySeen = true;
                else
                    hitBrutalNpcActionStrike(.78f, 0.f);
            }
            return;
        }
        if (mBrutalNpcAction == BrutalNpcAction::ShieldBash || mBrutalNpcAction == BrutalNpcAction::MeleeKick
            || mBrutalNpcAction == BrutalNpcAction::WeaponCheck || isShove(mBrutalNpcAction))
        {
            if (action == "hit" && !mBrutalNpcActionHit1Done)
            {
                mBrutalNpcActionHit1Done = true;
                mAnimation->adjustSpeedMult(mBrutalNpcActionGroup, 1.f);
                mPtr.getClass().getCreatureStats(mPtr).mBrutalBlockAttackBracing = false;
                hitBrutalNpcGuardBreaker();
            }
            return;
        }
        if (mBrutalNpcAction == BrutalNpcAction::AttackFast)
        {
            if (action == "hit1" && !mBrutalNpcActionHit1Done)
            {
                mBrutalNpcActionHit1Done = true;
                if (mActiveStroke.mUseSweep && mActiveStroke.mNpcAction && mActiveStroke.mActive)
                {
                    mActiveStroke.mHitKeySeen = true;
                    // If the AttackFast clip has no swing2 key, defer Stroke 2 until Stroke 1
                    // completes its apex hit frame & post-hit window (H5)!
                    if (mAnimation->getTextKeyTime(mBrutalNpcActionGroup, "swing2") < 0.f && canUseWeaponSweep()
                        && !mWeapon.isEmpty() && hasBrutalNpcActionWeapon())
                    {
                        mActiveStroke.mQueueAttackFastSecond = true;
                    }
                }
                else
                    hitBrutalNpcActionStrike(0.50f, 0.f);
            }
            else if (action == "hit2" && !mBrutalNpcActionHit2Done)
            {
                mBrutalNpcActionHit2Done = true;
                if (mActiveStroke.mUseSweep && mActiveStroke.mNpcAction && mActiveStroke.mActive
                    && mActiveStroke.mSecondStroke)
                {
                    mActiveStroke.mHitKeySeen = true;
                }
                else if (canUseWeaponSweep() && !mWeapon.isEmpty() && hasBrutalNpcActionWeapon())
                {
                    if (mActiveStroke.mActive && !mActiveStroke.mFinalized)
                    {
                        mActiveStroke.mQueueAttackFastSecond = false;
                        finalizeMeleeStroke(false);
                    }
                    const auto params = brutalNpcActionStrikeParams(mBrutalNpcAction, true);
                    beginMeleeStroke(makeNpcActionMeleeStroke(params.mStrength, params.mExtraPush, true, -1.f, true));
                }
                else
                    hitBrutalNpcActionStrike(0.55f, 0.f);
            }
            return;
        }
        if (action == "hit" && !mBrutalNpcActionHit1Done)
        {
            mBrutalNpcActionHit1Done = true;
            if (mActiveStroke.mUseSweep && mActiveStroke.mNpcAction && mActiveStroke.mActive)
            {
                if (mBrutalNpcAction == BrutalNpcAction::AttackJump
                    && (!mBrutalApproach.planted || !MWBase::Environment::get().getWorld()->isOnGround(mPtr)))
                    finalizeMeleeStroke(true);
                else
                    mActiveStroke.mHitKeySeen = true;
                return;
            }
            if (mBrutalNpcAction == BrutalNpcAction::AttackJump
                && (!mBrutalApproach.planted || !MWBase::Environment::get().getWorld()->isOnGround(mPtr)))
                return;
            const auto params = brutalNpcActionStrikeParams(mBrutalNpcAction, false);
            if (params.mStrength > 0.f)
                hitBrutalNpcActionStrike(params.mStrength, params.mExtraPush);
        }
    }

    void CharacterController::hitBrutalNpcGuardBreaker()
    {
        const auto impact = mBrutalNpcAction == BrutalNpcAction::ShieldBash ? GuardImpact::Shield
            : mBrutalNpcAction == BrutalNpcAction::Shove ? GuardImpact::Shove
            : mBrutalNpcAction == BrutalNpcAction::ShoulderBash ? GuardImpact::Shoulder
            : mBrutalNpcAction == BrutalNpcAction::WeaponCheck ? GuardImpact::Haft
            : mBrutalNpcAction == BrutalNpcAction::KickSwing ? GuardImpact::OpeningKick : GuardImpact::Kick;
        if ((impact == GuardImpact::Haft || impact == GuardImpact::OpeningKick) && !hasBrutalNpcActionWeapon())
            return;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const MWWorld::Ptr target = mBrutalNpcActionTarget.ptrOrEmpty();
        if (target.isEmpty() || stats.isDead() || stats.isParalyzed() || stats.getKnockedDown()
            || stats.inPairedAnimation() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            || stats.getDrawState() != (mBrutalSpellShove ? DrawState::Spell : DrawState::Weapon))
            return;
        if (isShove(mBrutalNpcAction) && (shoveFor(mPtr, mWeaponTypeId, mWeapon) != mBrutalNpcAction
                || (mBrutalNpcActionWeapon.isSet() && !hasBrutalNpcActionWeapon())))
            return;
        if (impact == GuardImpact::Shield)
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            if (left == inv.end() || !mBrutalNpcActionShield.isSet()
                || left->getCellRef().getRefNum() != mBrutalNpcActionShield)
                return;
        }
        const float reach = guardBreakerReach(mBrutalNpcAction);
        const auto away = bowKickDirection(mPtr, target, reach);
        if (!away)
            return;
        stats.mBrutalBlockedByTarget = 0;
        applyBrutalNpcGuardBreakerHit(mPtr, target, impact, *away, mBrutalNpcActionAdrenalineCounter);
    }

    void CharacterController::hitBrutalNpcActionStrike(float strength, float extraPush)
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || stats.isParalyzed() || stats.getKnockedDown() || stats.mBrutalParried
            || stats.inPairedAnimation() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            || stats.getDrawState() != DrawState::Weapon || mWeapon.isEmpty()
            || stats.mWristWound.active() || !hasBrutalNpcActionWeapon())
            return;
        const bool leap = mBrutalApproach.jump();
        const auto strike = mBrutalNpcStrikeType;
        stats.mBrutalAttackKind = strike;
        mAttackType = strike == ESM::Weapon::AT_Chop ? "chop" : strike == ESM::Weapon::AT_Thrust ? "thrust" : "slash";
        mAttackStrength = strength;
        mAttackWindUp = -1.f;
        mReadyToHit = false;
        ++mBrutalWallSwing;
        mBrutalWallBodyHit = false;
        mBrutalOffhandType = -1;
        const float previous = stats.mBrutalComboMultiplier;
        if (leap)
            stats.mBrutalComboMultiplier = 1.25f + std::clamp(mBrutalApproach.drop * .0035f, 0.f, .35f);
        applyMeleeImpact(strike);
        stats.mBrutalComboMultiplier = previous;
        mBrutalWallBodyHit = !mAttackVictim.isEmpty();
        mReadyToHit = false;
        if (extraPush > 0.f && mAttackSuccess && !mAttackVictim.isEmpty() && mAttackVictim == getPlayer())
        {
            auto world = MWBase::Environment::get().getWorld();
            const auto& victimStats = mAttackVictim.getClass().getCreatureStats(mAttackVictim);
            if (!world->getGodModeState() && !victimStats.inPairedAnimation()
                && victimStats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
            {
                osg::Vec3f away = mAttackVictim.getRefData().getPosition().asVec3()
                    - mPtr.getRefData().getPosition().asVec3();
                away.z() = 0.f;
                if (away.normalize() > 0.001f)
                    world->addActorExternalVelocity(mAttackVictim, away * extraPush);
            }
        }
    }

    bool CharacterController::startBrutalPickup(const MWWorld::Ptr& item)
    {
        if (!canBrutalPickup() || !hasClearBrutalPickupReach(item))
            return false;
        const auto position = MWBase::Environment::get().getWorld()->getLooseEquipmentPosition(item);
        const float height = position.z() - mPtr.getRefData().getPosition().pos[2];
        const std::string_view group
            = height > sBrutalPickupTableHeight && hasPickupClip(*mAnimation, BrutalPickupTableGroup)
            ? BrutalPickupTableGroup
            : BrutalPickupGroup;
        if (!stagger(group))
            return false;
        mBrutalPickupGroup = group;
        mBrutalPickupItem = MWWorld::SafePtr(item);
        mPtr.getClass().getCreatureStats(mPtr).mBrutalPickupTable = group == BrutalPickupTableGroup;
        Log(Debug::Info) << "Brutal pickup: " << mPtr.getCellRef().getRefId() << " plays " << group << " for "
                         << item.getCellRef().getRefId() << " " << height << " units over its feet";
        return true;
    }

    void CharacterController::updateBrutalPickup()
    {
        if (mBrutalPickupItem.ptrOrEmpty().isEmpty())
            return;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!isBrutalPickingUp() || stats.isDead() || stats.isParalyzed() || stats.getKnockedDown())
        {
            mBrutalPickupItem = {};
            return;
        }
        const MWWorld::Ptr pendingItem = mBrutalPickupItem.ptrOrEmpty();
        const bool allowPostCombat = !pendingItem.isEmpty()
            && stats.isBrutalOwnDroppedGear(pendingItem.getCellRef().getRefNum());
        if (!Settings::game().mBrutalNpcWeaponPickup
            || (!stats.getAiSequence().isInCombat() && !allowPostCombat))
        {
            mBrutalPickupItem = {};
            mBrutalPickupGroup.clear();
            resetCurrentHitState();
            stats.setHitRecovery(false);
            return;
        }
        const float contact = mAnimation->getTextKeyTime(mBrutalPickupGroup + ": pickup contact");
        if (mAnimation->getCurrentTime(mBrutalPickupGroup) < contact)
            return;
        const MWWorld::Ptr item = mBrutalPickupItem.ptrOrEmpty();
        mBrutalPickupItem = {};
        if (!takeBrutalPickup(item))
            Log(Debug::Verbose) << "Brutal pickup by " << mPtr.getCellRef().getRefId() << " found nothing to take";
    }

    bool CharacterController::takeBrutalPickup(const MWWorld::Ptr& item, bool allowWaterReach)
    {
        auto world = MWBase::Environment::get().getWorld();
        // The player may have taken or grabbed it, or it fell out of reach during the crouch.
        if (item.isEmpty() || !item.isInCell() || item.getCellRef().getCount() <= 0 || !item.getRefData().isEnabled()
            || !item.getRefData().getBaseNode() || world->getHeldObject() == item)
            return false;
        bool reachable = false;
        if (allowWaterReach)
        {
            const auto* actorCell = mPtr.getCell();
            const auto* itemCell = item.getCell();
            const bool sameSpace = actorCell && itemCell
                && (actorCell == itemCell
                    || (actorCell->isExterior() && itemCell->isExterior()
                        && actorCell->getCell()->getWorldSpace() == itemCell->getCell()->getWorldSpace()));
            if (sameSpace)
            {
                const osg::Vec3f delta = world->getLooseEquipmentPosition(item) - mPtr.getRefData().getPosition().asVec3();
                const float horiz2 = delta.x() * delta.x() + delta.y() * delta.y();
                reachable = horiz2 <= 125.f * 125.f && std::abs(delta.z()) <= 165.f && delta.length2() <= 185.f * 185.f
                    && hasClearBrutalPickupLine(item);
            }
        }
        else
            reachable = hasClearBrutalPickupReach(item);
        if (!reachable)
            return false;
        const bool shield = item.getType() == ESM::Armor::sRecordId;
        if ((!shield && item.getType() != ESM::Weapon::sRecordId)
            || (item.getClass().hasItemHealth(item) && item.getClass().getItemHealth(item) <= 0))
            return false;
        const ESM::RefNum itemRef = item.getCellRef().getRefNum();
        auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const MWWorld::ContainerStoreIterator taken
            = inventory.add(item, item.getCellRef().getCount(), false);
        if (taken == inventory.end())
            return false;
        world->deleteObject(item);
        const MWWorld::Ptr held = *taken;
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        stats.eraseBrutalDroppedGear(itemRef);
        if (shield)
        {
            const auto right = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            const bool twoHanded = right != inventory.end() && right->getType() == ESM::Weapon::sRecordId
                && getWeaponType(right->get<ESM::Weapon>()->mBase->mData.mType)->mFlags & ESM::WeaponType::TwoHanded;
            if (!twoHanded)
                inventory.equip(MWWorld::InventoryStore::Slot_CarriedLeft, taken);
        }
        else
        {
            const auto* weapInfo = getWeaponType(held.get<ESM::Weapon>()->mBase->mData.mType);
            if (weapInfo->mFlags & ESM::WeaponType::TwoHanded)
                inventory.unequipSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            inventory.equip(MWWorld::InventoryStore::Slot_CarriedRight, taken);
            // If picking up a bow or crossbow, equip matching ammunition from inventory when missing.
            if (weapInfo->mWeaponClass == ESM::WeaponType::Ranged && !weapInfo->mAmmoType.empty())
            {
                const auto ammoSlot = inventory.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
                const bool hasMatchingAmmo = ammoSlot != inventory.end()
                    && ammoSlot->getType() == ESM::Weapon::sRecordId
                    && ammoSlot->get<ESM::Weapon>()->mBase->mData.mType == weapInfo->mAmmoType;
                if (!hasMatchingAmmo)
                {
                    MWWorld::ContainerStoreIterator bestAmmo = inventory.end();
                    float bestDamage = -1.f;
                    for (auto it = inventory.begin(MWWorld::ContainerStore::Type_Weapon); it != inventory.end(); ++it)
                    {
                        const ESM::Weapon* ammoWeap = it->get<ESM::Weapon>()->mBase;
                        if (ammoWeap->mData.mType != weapInfo->mAmmoType)
                            continue;
                        const float dmg = (ammoWeap->mData.mChop[0] + ammoWeap->mData.mChop[1]) * 0.5f;
                        if (dmg > bestDamage)
                        {
                            bestDamage = dmg;
                            bestAmmo = it;
                        }
                    }
                    if (bestAmmo != inventory.end())
                        inventory.equip(MWWorld::InventoryStore::Slot_Ammunition, bestAmmo);
                }
            }
            const bool inCombat = stats.getAiSequence().isInCombat();
            if (inCombat || stats.getDrawState() == DrawState::Weapon)
            {
                // Straight into the hand: adopt the weapon as drawn, with no unequip/equip clips
                // after the crouch, as the weapon->weapon path does for a changed type.
                stats.setDrawState(DrawState::Weapon);
                ESM::RefId weaptype;
                const auto active = getActiveWeapon(mPtr, &weaptype);
                if (!mCurrentWeapon.empty())
                    mAnimation->disable(mCurrentWeapon);
                mWeapon = active != inventory.end() ? *active : MWWorld::Ptr();
                mWeaponTypeId = weaptype;
                mCurrentWeapon = getWeaponAnimation(weaptype);
                mAnimation->setWeaponGroup(
                    mCurrentWeapon, getWeaponType(weaptype)->mWeaponClass == ESM::WeaponType::Ranged);
                mUpperBodyState = UpperBodyState::WeaponEquipped;
                mReadyToHit = false;
                setAttackingOrSpell(false);
                resetBrutalFastContinuation();
                mAnimation->showWeapons(true);
            }
            else
            {
                mReadyToHit = false;
                setAttackingOrSpell(false);
                resetBrutalFastContinuation();
                mAnimation->showWeapons(false);
            }
        }
        mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
        const ESM::RefId& sound = held.getClass().getUpSoundId(held);
        if (!sound.empty())
            MWBase::Environment::get().getSoundManager()->playSound3D(mPtr, sound, 1.f, 1.f);
        ++stats.mBrutalPickups;
        Log(Debug::Info) << "Brutal pickup: " << mPtr.getCellRef().getRefId() << " took "
                         << held.getCellRef().getRefId() << (shield ? " (shield)" : "");
        return true;
    }

    void CharacterController::cancelAttackForKick()
    {
        // Dark Messiah lets a kick interrupt any sword phase. Disable the source of
        // weapon text keys before clearing its pending hit, as stagger does, so no
        // blow lands beneath the kick. Held attack input waits for the kick to end.
        if (!mAnimation || mPtr != getPlayer())
            return;
        const bool hasActiveWeaponAnim = !mCurrentWeapon.empty() && mAnimation->getInfo(mCurrentWeapon);
        const bool hasAttackState = mGroundFinisher || mBrutalCombo != BrutalCombo::None
            || mBackstab.mPhase != BrutalBackstabPhase::None
            || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None
            || mActiveStroke.mActive || mBrutalFast != BrutalFast::None
            || mBrutalChargedHold || mBrutalGuardCharge || mBrutalGuardPress || mBrutalNeutralAttack
            || mReadyToHit || mBrutalOffhandType != -1 || mUpperBodyState > UpperBodyState::WeaponEquipped
            || hasActiveWeaponAnim;
        if (!hasAttackState)
            return;
        cancelGroundFinisher();
        cancelBackstab(false);
        if (!mAdrenalineFinisher.mImpaled)
            cancelAdrenalineFinisher();
        cancelBrutalCombo();
        finalizeMeleeStroke(true);
        if (!mCurrentWeapon.empty())
            mAnimation->disable(mCurrentWeapon);
        if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
            mAnimation->detachArrow();
        else
            reattachCrossbowBoltIfReloading();
        resetTransientBrutalCombatState(false);
        setAttackingOrSpell(false);
        // The disabled weapon animation may be an equip or unequip that has not reached its
        // attach/detach key yet; that key will not come, so finish the change here.
        if (mUpperBodyState == UpperBodyState::Equipping)
        {
            if (isWeaponOrToolType(mWeaponTypeId))
                mAnimation->showWeapons(true);
            if (mAnimation->useShieldAnimations())
            {
                mAnimation->disable("shield");
                mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
            }
            mUpperBodyState = UpperBodyState::WeaponEquipped;
        }
        else if (mUpperBodyState == UpperBodyState::Unequipping)
        {
            mAnimation->showWeapons(false);
            if (!mAnimation->useShieldAnimations())
                mAnimation->showCarriedLeft(updateCarriedLeftVisible(ESM::RefId{}));
            mUpperBodyState = UpperBodyState::None;
            mWeaponTypeId = ESM::RefId{};
        }
        else if (mUpperBodyState != UpperBodyState::None)
            mUpperBodyState = UpperBodyState::WeaponEquipped;
    }

    void CharacterController::cancelBrutalSlide()
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        stats.mBrutalSlideRequested = stats.mBrutalSliding = stats.mBrutalSlideLow = false;
        stats.mBrutalSlideDownhill = false;
        stats.mBrutalSlideImpactStop = false;
        stats.mBrutalSlideEntryMultiplier = MWPhysics::PlayerKinetics::SlideEntrySpeedMultiplier;
        stats.mBrutalSlideBrakeScale = 1.f;
        stats.mBrutalSlideGroundNormal = osg::Vec3f();
        stats.mBrutalSlideGroundPoint = osg::Vec3f();
        stats.mBrutalSlidePhase = 0;
        stats.mBrutalSlideBlend = 0.f;
        mBrutalSlideAge = mBrutalSlideExitAge = mBrutalSlideTravelTime = 0.f;
        mBrutalSlideExitBlend = 1.f;
        mBrutalSlideStopped = false;
        if (mAnimation)
            mAnimation->disable("brutal_slide");
    }

    void CharacterController::updateBrutalSlide(float duration)
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const bool requested = std::exchange(stats.mBrutalSlideRequested, false);
        if ((stats.mBrutalSlidePhase == 1 || stats.mBrutalSlidePhase == 2) && !stats.mBrutalSliding)
        {
            if (stats.mBrutalSlideAttack)
                cancelAttackForKick();
            cancelBrutalSlide();
        }
        const bool isWerewolf = mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf();
        const bool able = Settings::game().mBrutalSlide && Settings::game().mBrutalEnabled && !isWerewolf
            && !stats.isDead() && !stats.isParalyzed()
            && !isKnockedDown() && !isKnockedOut() && !isScriptedAnimPlaying()
            && !world->isSwimming(mPtr) && !world->isFlying(mPtr);
        if (!able)
        {
            if (stats.mBrutalSlideAttack)
                cancelAttackForKick();
            cancelBrutalSlide();
            return;
        }
        static const std::string group = "brutal_slide";
        const auto position = mPtr.getRefData().getPosition().asVec3();
        if (requested && stats.mBrutalSlidePhase == 0
            && (mBrutalSprinting || (!Settings::game().mKineticPlayerMovement
                && stats.getStance(MWMechanics::CreatureStats::Stance_Run)
                && mPtr.getClass().getMovementSettings(mPtr).mPosition[1] > .3f)) && world->isOnGround(mPtr)
            && (mAnimation->hasAnimation(group) || !brutalDmFirstPerson())
            && !mAnimation->isPlaying("brutal_shieldbash")
            && !mAnimation->isPlaying("brutal_kick") && !mAnimation->isPlaying("brutal_kick1h")
            && !mAnimation->isPlaying("brutal_kick1h_low"))
        {
            cancelAttackForKick();
            cancelBrutalCombo();
            mBrutalComboRelease = true;
            mAnimation->disable("brutal_block");
            mBrutalBlock = BrutalBlock::None;
            stats.mBrutalBlockRaised = stats.mBrutalParry = false;
            stats.mBrutalSlidePhase = 1;
            stats.mBrutalSliding = stats.mBrutalSlideLow = true;
            stats.mBrutalSlideDownhill = false;
            stats.mBrutalSlideImpactStop = false;
            float entryMultiplier = MWPhysics::PlayerKinetics::SlideEntrySpeedMultiplier;
            if (Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat && !world->getGodModeState())
            {
                const auto fatigue = stats.getFatigue();
                const float required = fatigue.getBase() * (8.f / 27.f);
                if (required > 0.f && fatigue.getCurrent() < required)
                {
                    const float ratio = std::clamp(fatigue.getCurrent() / required, 0.f, 1.f);
                    // Low-stamina slide still launches (draining fatigue to 0),
                    // but loses the entry boost and trims initial momentum lightly.
                    entryMultiplier = 0.80f + 0.15f * ratio;
                }
            }
            stats.mBrutalSlideEntryMultiplier = entryMultiplier;
            stats.mBrutalSlideBrakeScale = 1.f;
            stats.mBrutalSlideGroundNormal = osg::Vec3f();
            stats.mBrutalSlideGroundPoint = osg::Vec3f();
            mBrutalSlideAge = mBrutalSlideExitAge = mBrutalSlideTravelTime = 0.f;
            mBrutalSlideExitBlend = 1.f;
            mBrutalSlideStopped = false;
            mBrutalSlideTravelStart = position;
            const bool rangedSlide = brutalDmFirstPerson()
                && (mWeaponTypeId == ESM::WeaponType::MarksmanBow || mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow
                    || mWeaponTypeId == ESM::WeaponType::MarksmanThrown);
            const int slideMask = rangedSlide
                ? (MWRender::BlendMask_LowerBody | MWRender::BlendMask_Torso) : MWRender::BlendMask_All;
            playBlendedAnimation(group, brutalSlidePriority(), slideMask, false, 1.f,
                "start", "loop stop", 0.f, std::numeric_limits<uint32_t>::max());
        }
        const float dt = std::max(duration, 0.f);
        if (stats.mBrutalSlidePhase == 0)
        {
            // A completed slide may have to remain crouched under an obstacle.
            // When clearance returns, raise the physical eye over the same exit
            // interval instead of snapping from the low eye to standing.
            stats.mBrutalSlideBlend = stats.mBrutalSlideBlocked ? 1.f
                : std::max(stats.mBrutalSlideBlend - dt / .36666667f, 0.f);
            return;
        }
        if (stats.mBrutalSlidePhase != 3)
        {
            const bool continueDownhill = stats.mBrutalSlideDownhill
                && mPtr.getClass().getMovementSettings(mPtr).mPosition[1] > .3f;
            // Entry and loop use the original Dishonored timing. A distance window
            // avoids treating repeated render positions as a physics collision.
            mBrutalSlideAge += dt;
            mBrutalSlideTravelTime += dt;
            if (mBrutalSlideTravelTime >= .12f)
            {
                osg::Vec3f travel = position - mBrutalSlideTravelStart;
                travel.z() = 0.f;
                const float stopSpeed = continueDownhill
                    ? 5.f
                    : (Settings::game().mKineticPlayerMovement
                        ? 100.f
                        : std::clamp(mPtr.getClass().getRunSpeed(mPtr) * 0.40f, 55.f, 100.f));
                mBrutalSlideStopped = mBrutalSlideStopped
                    || (mBrutalSlideAge > .34f
                        && travel.length() < stopSpeed * mBrutalSlideTravelTime);
                mBrutalSlideTravelStart = position;
                mBrutalSlideTravelTime = 0.f;
            }
            stats.mBrutalSlideBlend = std::min(mBrutalSlideAge / (.33333334f), 1.f);
            if (mBrutalSlideAge >= .33333334f)
                stats.mBrutalSlidePhase = 2;
            const bool bladePreparing = stats.mBrutalSlideAttack
                && (mUpperBodyState == UpperBodyState::AttackWindUp
                    || mUpperBodyState == UpperBodyState::AttackRelease);
            const bool handContactWindow = mBrutalSlideAge < .95f && !stats.mPowerStrike.token.empty()
                && stats.mPowerStrike.weapon.ptrOrEmpty() == mWeapon && isBrutalOneHanded(mWeaponTypeId);
            const bool impactStop = std::exchange(stats.mBrutalSlideImpactStop, false);
            // A front target can stop travel before the held blade lands. Keep
            // that collision in the low pose through the strike. Only supported
            // downhill travel with forward held can extend the ordinary timeout.
            if (impactStop || (mBrutalSlideAge >= .95f && !continueDownhill)
                || (mBrutalSlideStopped && !bladePreparing && !handContactWindow) || !world->isOnGround(mPtr))
            {
                stats.mBrutalSlidePhase = 3;
                stats.mBrutalSliding = false;
                stats.mBrutalSlideDownhill = false;
                // The low exit pose still follows fresh accepted ground support.
                mBrutalSlideExitAge = 0.f;
                mBrutalSlideExitBlend = stats.mBrutalSlideBlend;
                mAnimation->disable(group);
                const bool rangedSlide = brutalDmFirstPerson()
                    && (mWeaponTypeId == ESM::WeaponType::MarksmanBow || mWeaponTypeId == ESM::WeaponType::MarksmanCrossbow
                        || mWeaponTypeId == ESM::WeaponType::MarksmanThrown);
                const int slideMask = rangedSlide
                    ? (MWRender::BlendMask_LowerBody | MWRender::BlendMask_Torso) : MWRender::BlendMask_All;
                playBlendedAnimation(group, brutalSlidePriority(), slideMask, true, 1.f,
                    "out start", "stop", 0.f, 0);
            }
        }
        else
        {
            mBrutalSlideExitAge += dt;
            const float target = stats.mBrutalSlideBlocked ? 1.f
                : std::max(mBrutalSlideExitBlend * (1.f - mBrutalSlideExitAge / .36666667f), 0.f);
            stats.mBrutalSlideBlend = std::max(target, stats.mBrutalSlideBlend - dt / .36666667f);
            if (mBrutalSlideExitAge >= .36666667f && !mAnimation->isPlaying(group))
            {
                const float retainedBlend = stats.mBrutalSlideBlend;
                cancelBrutalSlide();
                stats.mBrutalSlideBlend = retainedBlend;
            }
        }
    }

    void CharacterController::prepareBrutalCombo()
    {
        mAnimation->disable(mCurrentWeapon);
        mReadyToHit = false;
        mBrutalChargedHold = mBrutalGuardCharge = false;
        mBrutalFast = BrutalFast::None;
        mBrutalFastQueued = 0;
        resetBrutalFastContinuation();
        mUpperBodyState = UpperBodyState::WeaponEquipped;
        mAttackVictim = {};
        mAttackSuccess = false;
        mAttackStrength = mAttackWindUp = -1.f;
    }

    bool CharacterController::canBrutalRush() const
    {
        const auto world = MWBase::Environment::get().getWorld();
        if (mPtr != getPlayer() || !Settings::game().mDarkMessiahComboAttacks || !brutalDmFirstPerson()
            || !mAnimation || mBrutalCombo != BrutalCombo::None || !mBrutalSprinting || mInJump
            || !world->isOnGround(mPtr) || world->isSwimming(mPtr) || world->isFlying(mPtr)
            || !mAnimation->hasAnimation("brutal_rush"))
            return false;
        // A missing two-handed clip must never fall back to the sword underneath.
        return isBrutalOneHanded(mWeaponTypeId)
            || (usesBrutalPairedWeapon()
                && mAnimation->activeSourceHasTextKey("brutal_rush: start", "brutal_rush: brutal paired grip"));
    }

    bool CharacterController::startBrutalRush()
    {
        if (!canBrutalRush())
            return false;
        // A charge begun before the sprint can still be held overhead.
        // Follow the authored transfer into the cut instead of crossing the wrists.
        const bool fromHigh = mBrutalNeutralAttack && usesBrutalPairedWeapon()
            && mAnimation->activeSourceHasTextKey("brutal_rush: start", "brutal_rush: high start");
        MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
        prepareBrutalCombo();
        playBlendedAnimation("brutal_rush", Priority_Knockdown, MWRender::BlendMask_All, true, 1.f,
            fromHigh ? "high start" : "start", "stop", 0.f, 0);
        mBrutalCombo = BrutalCombo::Rush;
        if (isBrutalHalberd() || usesBrutalPairedWeapon())
        {
            ++mBrutalWallSwing;
            mBrutalWallBodyHit = false;
        }
        if (canUseWeaponSweep())
        {
            const bool pairedRush = brutalPairedWeapon(mWeaponTypeId);
            const bool overhead = mWeaponTypeId == ESM::WeaponType::BluntTwoClose;
            ActiveMeleeStroke stroke;
            stroke.mActive = true;
            stroke.mUseSweep = true;
            stroke.mGroup = "brutal_rush";
            stroke.mAttackType = overhead ? ESM::Weapon::AT_Chop : ESM::Weapon::AT_Slash;
            stroke.mStrength = 1.f;
            stroke.mWindUp = -1.f;
            stroke.mComboMultiplier = pairedRush ? 1.f : (.5f / 1.5f);
            stroke.mComboPush = pairedRush ? brutalComboPush(1.5f) : 0.f;
            stroke.mRush = true;
            stroke.mSlashRight = pairedRush && mWeaponTypeId == ESM::WeaponType::AxeTwoHand;
            stroke.mMount = 0u;
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            stroke.mShieldRush = shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                && updateCarriedLeftVisible(mWeaponTypeId);
            stroke.mWeapon = mWeapon;
            if (!mWeapon.isEmpty() && mWeapon.getType() == ESM::Weapon::sRecordId)
                stroke.mWeaponType = mWeapon.get<ESM::Weapon>()->mBase->mData.mType;
            stroke.mWindowStart = mAnimation->getTextKeyTime("brutal_rush: swing");
            beginMeleeStroke(std::move(stroke));
        }
        mBrutalComboRelease = true;
        mBrutalRushPushes = 0;
        mBrutalRushLastZ = mPtr.getRefData().getPosition().pos[2];
        // Carry the run through the shoulder transfer until the drive impulse.
        if (mWeaponTypeId == ESM::WeaponType::SpearTwoWide || brutalPairedWeapon(mWeaponTypeId))
            mPtr.getClass().getCreatureStats(mPtr).mBrutalRushing = true;
        MWBase::Environment::get().getWorld()->breakInvisibility(mPtr);
        return true;
    }

    void CharacterController::updateBrutalRushMotion(float from, float to)
    {
        if (mBrutalCombo != BrutalCombo::Rush || to <= from || mWeaponTypeId == ESM::WeaponType::SpearTwoWide)
            return; // The adapted spear rush has its own start/drive impulses.
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        const bool shield = left != inventory.end() && left->getType() == ESM::Armor::sRecordId
            && updateCarriedLeftVisible(mWeaponTypeId);
        const bool daggers = isBrutalDaggerSet(), staff = isBrutalChainStaff();
        // Source event 2136 is separate from swing (2107) and contact (2102/2139).
        // Recipe 38 already preserves the latter clocks. Recover the missing
        // movement markers relative to them so existing imports remain usable.
        const float lead[] = { staff ? -1.f / 30.f : shield || daggers ? -2.f / 30.f : -2.f / 24.f,
            daggers ? 2.f / 30.f : staff || shield ? -2.f / 30.f : -2.f / 24.f };
        const float strength[] = { 500.f, daggers ? 200.f : staff ? 300.f : 500.f };
        // Text-key lookup can also see swing2 on the underlying sword set.
        const unsigned strokes = brutalPairedWeapon(mWeaponTypeId) ? 1 : 2;
        for (unsigned i = 0; i < strokes; ++i)
        {
            const float swing = mAnimation->getTextKeyTime(i == 0 ? "brutal_rush: swing" : "brutal_rush: swing2");
            const float at = swing + lead[i];
            if (swing < 0.f || at < from || at > to || (mBrutalRushPushes & (1u << i)))
                continue;
            mBrutalRushPushes |= 1u << i;
            // These are planted-foot lunges, not air acceleration. Consume a
            // missed marker too, so landing cannot replay a skipped impulse.
            const auto world = MWBase::Environment::get().getWorld();
            if (mInJump || !world->isOnGround(mPtr) || world->isSwimming(mPtr) || world->isFlying(mPtr))
                continue;
            const float yaw = mPtr.getRefData().getPosition().rot[2];
            // Let the collision solver follow the floor. Even a small upward
            // component skips its ground probe and launches a downhill rush.
            const osg::Vec3f impulse(std::sin(yaw), std::cos(yaw), 0.f);
            mPtr.getClass().getCreatureStats(mPtr).mBrutalRushing = true;
            world->addActorExternalVelocity(mPtr, impulse * (strength[i] * MWPhysics::PlayerKinetics::DmScale));
        }
    }

    bool CharacterController::updateBrutalCombo(bool freshPress)
    {
        if (mPtr != getPlayer() || !Settings::game().mDarkMessiahComboAttacks || !brutalDmFirstPerson() || !mAnimation)
        {
            cancelBrutalCombo();
            return false;
        }
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const CreatureStats& stats = mPtr.getClass().getCreatureStats(mPtr);
        static const std::string rush = "brutal_rush";
        static const std::string fall = "brutal_fallattack";
        if (mBrutalComboRelease && !getAttackingOrSpell())
            mBrutalComboRelease = false;
        const bool onGround = world->isOnGround(mPtr);
        const bool swimming = world->isSwimming(mPtr);
        const bool oneHanded = isBrutalOneHanded(mWeaponTypeId);
        const bool paired = usesBrutalPairedWeapon();
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto equipped = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        const bool armed = stats.getDrawState() == DrawState::Weapon && (oneHanded || paired)
            && equipped != inventory.end() && *equipped == mWeapon
            && !stats.isDead() && !swimming && !world->isFlying(mPtr)
            && (mHitState == CharState_None || mHitState == CharState_Block);
        if ((mBrutalCombo != BrutalCombo::None || mBrutalFallPreview) && !armed)
        {
            cancelBrutalCombo();
            return false;
        }
        // A combo owns the arms before updateWeapon reaches its ordinary
        // bounce check. Consume the last rendered contact before another hit.
        if (armed && (mBrutalCombo == BrutalCombo::Rush || mBrutalCombo == BrutalCombo::FallStrike)
            && (isBrutalHalberd() || (paired && mBrutalCombo == BrutalCombo::Rush)) && brutalBounce())
            return true;
        // A new jump can start as the previous strike ends. Recheck combo
        // eligibility immediately, before the ordinary attack starts a windup.
        if ((mBrutalCombo == BrutalCombo::Rush && !mAnimation->isPlaying(rush))
            || (mBrutalCombo == BrutalCombo::FallStrike && !mAnimation->isPlaying(fall)))
            cancelBrutalCombo();
        const float z = mPtr.getRefData().getPosition().pos[2];
        switch (mBrutalCombo)
        {
            case BrutalCombo::None:
                if (mBrutalComboRelease && armed)
                    return true; // A held combo input cannot start an ordinary windup either.
                if (!armed || mBrutalComboRelease || isBrutalShieldBlocking()
                    || mAnimation->isPlaying("brutal_kick1h") || mAnimation->isPlaying("brutal_kick1h_low"))
                {
                    cancelBrutalCombo();
                    return false;
                }
                // Airborne heavy windups (including a charge begun on the
                // ground) enter the falling attack before considering a rush.
                // Grounded sprint clicks keep the ordinary fast-attack path.
                // A requested jump sets mInJump before the physics step has
                // left the floor. Wait for actual air contact so a later
                // still-grounded sample cannot be mistaken for a landing.
                if (!onGround && mAnimation->hasAnimation(fall))
                {
                    if (paired && !mAnimation->activeSourceHasTextKey(
                                      "brutal_fallattack: start", "brutal_fallattack: brutal paired grip"))
                        return false;
                    const bool charging = mUpperBodyState == UpperBodyState::AttackWindUp
                        || mBrutalFast == BrutalFast::Transition || mBrutalFast == BrutalFast::TransitionHold;
                    // Show the airborne preparation from the first press, while
                    // the ordinary windup underneath still decides click strength
                    // and direction. It cannot hit until heavy input is accepted.
                    // The four-strike sets also finish a tap overhead. Keep the
                    // current raise, but never award a heavy falling hit for it.
                    if (freshPress && mUpperBodyState == UpperBodyState::WeaponEquipped
                        && mBrutalFast == BrutalFast::None && !stats.mBrutalBlockRequested)
                    {
                        playBlendedAnimation(fall, Priority_Knockdown, MWRender::BlendMask_All, false, 1.f,
                            "start", "loop start", 0.f, 0);
                        mBrutalFallPreview = true;
                    }
                    const bool strikes = usesBrutalStrikeSet();
                    const bool charged = mBrutalChargedHold || (charging && mBrutalUseHeld >= brutalChargeThreshold());
                    const bool tap = strikes && mBrutalFallPreview && charging && brutalFastAvailable()
                        && !getAttackingOrSpell() && !mBrutalChargedHold;
                    if (!tap && (!charging || !charged || (!getAttackingOrSpell() && !mBrutalChargedHold)))
                    {
                        if (mBrutalFallPreview && !getAttackingOrSpell())
                            cancelBrutalCombo();
                        return false;
                    }
                    MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
                    prepareBrutalCombo();
                    if (strikes)
                    {
                        // A held landing must keep the same overhead pose, even
                        // when the jump started in a lateral or forward windup.
                        mBrutalNeutralAttack = true;
                        mAttackType = "chop";
                        mPtr.getClass().getCreatureStats(mPtr).mBrutalSlashRight = false;
                    }
                    mBrutalFallQuick = tap;
                    if (tap || isBrutalHalberd())
                    {
                        ++mBrutalWallSwing;
                        mBrutalWallBodyHit = false;
                        mBrutalStrokeInterrupted = false;
                    }
                    // Falling_Attack_In_Sword: attacking in the air raises the weapon over the head.
                    mBrutalCombo = BrutalCombo::FallRaise;
                    if (!mBrutalFallPreview)
                        playBlendedAnimation(fall, Priority_Knockdown, MWRender::BlendMask_All, false, 1.f, "start",
                            "loop start", 0.f, 0);
                    else if (!mAnimation->isPlaying(fall))
                    {
                        playBlendedAnimation(fall, Priority_Knockdown, MWRender::BlendMask_All, false, 1.f,
                            "loop start", "loop stop", 0.f, std::numeric_limits<uint32_t>::max());
                        mBrutalCombo = BrutalCombo::FallHold;
                    }
                    // Continue the preview clock rather than replaying its raise.
                    mBrutalFallPreview = false;
                    mBrutalFallPeakZ = z;
                    mBrutalFallReleased = !getAttackingOrSpell();
                }
                else
                {
                    if (mBrutalFallPreview)
                        cancelBrutalCombo();
                    return false;
                }
                mBrutalComboRelease = true;
                world->breakInvisibility(mPtr);
                return true;
            case BrutalCombo::Rush:
            case BrutalCombo::FallStrike:
                return true;
            case BrutalCombo::FallRaise:
            case BrutalCombo::FallHold:
                mBrutalFallPeakZ = std::max(mBrutalFallPeakZ, z);
                mBrutalFallReleased = mBrutalFallReleased || !getAttackingOrSpell();
                // The authored raise can be longer than a standing jump. Preserve
                // its last frames instead of seeking straight to the overhead pose.
                if (onGround && mBrutalCombo == BrutalCombo::FallRaise && mAnimation->isPlaying(fall)
                    && usesBrutalStrikeSet())
                    return true;
                if (onGround && !mBrutalFallReleased)
                {
                    // Landing with Use still held returns to the captured
                    // ordinary charged direction without emitting a strike.
                    MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
                    cancelBrutalCombo();
                    mBrutalComboRelease = false;
                    if (!startBrutalChargedHold())
                    {
                        // Custom arm sets may have no authored charged idle.
                        // Retain their full windup pose until the button releases.
                        MWRender::Animation::AnimPriority priority(Priority_Weapon);
                        priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
                        const std::string maximum = getAttackAnimationType() + " max attack";
                        playBlendedAnimation(mCurrentWeapon, priority, MWRender::BlendMask_All, false,
                            1.f, maximum, maximum, 0.f, 0);
                        mUpperBodyState = UpperBodyState::AttackWindUp;
                    }
                    return true;
                }
                // A queued release still finishes the minimum raise; landing
                // may commit it immediately, but never substitutes for Use up.
                if (mBrutalFallReleased && (onGround || mBrutalCombo == BrutalCombo::FallHold
                        || !mAnimation->isPlaying(fall)))
                {
                    // Falling_Attack_Out_Sword: explicitly released attack.
                    mAnimation->disable(fall);
                    playBlendedAnimation(fall, Priority_Knockdown, MWRender::BlendMask_All, true, 1.f, "out start",
                        "stop", 0.f, 0);
                    mBrutalCombo = BrutalCombo::FallStrike;
                    if (canUseWeaponSweep())
                    {
                        const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
                        const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                        const bool hasShield = shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                            && updateCarriedLeftVisible(mWeaponTypeId);
                        ActiveMeleeStroke stroke;
                        stroke.mActive = true;
                        stroke.mUseSweep = true;
                        stroke.mGroup = fall;
                        stroke.mAttackType = ESM::Weapon::AT_Chop;
                        stroke.mStrength = 1.f;
                        stroke.mWindUp = -1.f;
                        stroke.mFast = mBrutalFallQuick;
                        stroke.mFalling = !mBrutalFallQuick;
                        stroke.mComboMultiplier = mBrutalFallQuick ? (.7f / 1.5f) : (hasShield ? 1.f : 2.f / 1.5f);
                        stroke.mComboPush = mBrutalFallQuick ? 0.f : brutalComboPush(hasShield ? 15.f : 2.f);
                        stroke.mMount = 0u;
                        stroke.mWeapon = mWeapon;
                        if (!mWeapon.isEmpty() && mWeapon.getType() == ESM::Weapon::sRecordId)
                            stroke.mWeaponType = mWeapon.get<ESM::Weapon>()->mBase->mData.mType;
                        const float swingTime = mAnimation->getTextKeyTime(fall + ": swing");
                        stroke.mWindowStart = swingTime >= 0.f ? swingTime : mAnimation->getTextKeyTime(fall + ": out start");
                        beginMeleeStroke(std::move(stroke));
                    }
                }
                else if (mBrutalCombo == BrutalCombo::FallRaise && !mAnimation->isPlaying(fall))
                {
                    playBlendedAnimation(fall, Priority_Knockdown, MWRender::BlendMask_All, false, 1.f, "loop start",
                        "loop stop", 0.f, std::numeric_limits<uint32_t>::max());
                    mBrutalCombo = BrutalCombo::FallHold;
                }
                return true;
        }
        return false;
    }

    bool CharacterController::brutalChargedAvailable() const
    {
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        // The fast-chain option only controls short clicks. Imported heavy
        // directions, source clocks and held poses remain part of the arm set.
        return mPtr == getPlayer() && mAnimation && brutalDmFirstPerson()
            && (mCurrentWeapon == "weapononehand" || usesBrutalPairedWeapon()) && !stats.mBrutalSlideAttack
            && brutalActiveKey("fasta start");
    }

    bool CharacterController::brutalFastAvailable() const
    {
        return Settings::game().mBrutalFastAttacks && brutalChargedAvailable();
    }

    void CharacterController::chooseBrutalChargedAttack()
    {
        // Spears thrust on either longitudinal step and standing still. Other sets use the
        // source _T and _B swings. Sideways stays the established mapping that the limb cuts rely on.
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const float* move = mPtr.getClass().getMovementSettings(mPtr).mPosition;
        mBrutalNeutralAttack = false;
        if (mBrutalFallPreview && usesBrutalStrikeSet())
        {
            mBrutalNeutralAttack = true;
            mAttackType = "chop";
            stats.mBrutalSlashRight = false;
            return;
        }
        if (canBrutalRush() && !brutalActiveKey("brutal spear grip"))
        {
            // Each rush starts on its held frame, independent of the side-swap option.
            mBrutalNeutralAttack = mWeaponTypeId == ESM::WeaponType::BluntTwoClose;
            mAttackType = mBrutalNeutralAttack ? "chop" : "slash";
            stats.mBrutalSlashRight = mWeaponTypeId == ESM::WeaponType::AxeTwoHand;
            return;
        }
        // Sideways takes priority on diagonal movement (matching Dark Messiah) rather than
        // falling through to the stationary neutral power attack.
        if (std::abs(move[0]) > 0.2f)
            mAttackType = "slash";
        else if (std::abs(move[1]) > 0.2f)
            mAttackType = move[1] > 0.f && !brutalActiveKey("brutal spear grip") ? "chop" : "thrust";
        else if (brutalActiveKey("brutal spear grip"))
            mAttackType = "thrust";
        else if (brutalActiveKey("neutral start"))
        {
            mBrutalNeutralAttack = true;
            // first_basic.qct: the sword's neutral swing is lateral (impactdirY +1, cutheadflag 1),
            // the dagger and staff ones come down and forward.
            const bool lateral = !usesBrutalStrikeSet() && !isBrutalChainStaff() && !isBrutalDaggerSet();
            mAttackType = lateral ? "slash" : "chop";
            stats.mBrutalSlashRight = lateral;
            return;
        }
        const bool selectSlashRight = Settings::game().mBrutalSwapSideAttacks
            ? move[0] > .1f : move[0] < -.1f;
        stats.mBrutalSlashRight = mAttackType == "slash" && selectSlashRight
            && brutalActiveKey("slashright start");
    }

    bool CharacterController::brutalActiveKey(const std::string& key) const
    {
        // The staff and dagger sets load over the sword's, so a section the top set lacks must
        // not resolve to the sword's clip underneath.
        return mAnimation->activeSourceHasTextKey(mCurrentWeapon + ": chop start", mCurrentWeapon + ": " + key);
    }

    bool CharacterController::isBrutalDaggerSet() const
    {
        return brutalActiveKey("fastendb start") && brutalActiveKey("faste start");
    }

    bool CharacterController::usesBrutalStrikeSet() const
    {
        return brutalActiveKey("brutal four strikes");
    }

    float CharacterController::brutalChargeThreshold() const
    {
        // mm_player_mintime_to_bigslash after time scaling. A single short
        // blade gets dagger timing only when the new set is actually mounted.
        return mWeaponTypeId == ESM::WeaponType::ShortBladeOneHand && (isBrutalDaggerSet() || usesBrutalStrikeSet())
            ? .18f
            : .36f;
    }

    bool CharacterController::isBrutalChainStaff() const
    {
        return brutalActiveKey("fastendb start") && !brutalActiveKey("faste start") && !usesBrutalStrikeSet();
    }

    bool CharacterController::usesBrutalPairedWeapon() const
    {
        return mAnimation && mPtr == getPlayer() && brutalDmFirstPerson() && brutalPairedWeapon(mWeaponTypeId)
            && brutalActiveKey("brutal paired grip");
    }

    bool CharacterController::isBrutalHalberd() const
    {
        return mWeaponTypeId == ESM::WeaponType::SpearTwoWide && brutalActiveKey("brutal halberd grip");
    }

    bool CharacterController::isBrutalWallWeapon() const
    {
        return mWeaponTypeId == ESM::WeaponType::LongBladeOneHand || mWeaponTypeId == ESM::WeaponType::ShortBladeOneHand
            || usesBrutalPairedWeapon() || isBrutalChainStaff()
            || isBrutalHalberd();
    }

    void CharacterController::startBrutalFastClip(const std::string& key, BrutalFast phase)
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        std::string start = key + " start";
        float startPoint = 0.f;
        const bool spear = mWeaponTypeId == ESM::WeaponType::SpearTwoWide && brutalActiveKey("brutal spear grip");
        if (spear && phase == BrutalFast::Attack)
        {
            // B and C recoil to shoulder height. A fresh click can also select C or D
            // from idle, or interrupt the descent at any point in the grace period.
            float height = 0.f;
            if ((mBrutalFast == BrutalFast::Attack || mBrutalFast == BrutalFast::End)
                && brutalActiveKey(mBrutalFastClip + " raised"))
            {
                height = 1.f;
                if (mBrutalFast == BrutalFast::End)
                {
                    const std::string end = mCurrentWeapon + ": fastend" + mBrutalFastClip.back();
                    const float lower = mAnimation->getTextKeyTime(end + " lower");
                    const float stop = mAnimation->getTextKeyTime(end + " stop");
                    if (stop > lower)
                        height = std::clamp((stop - mAnimation->getCurrentTime(mCurrentWeapon)) / (stop - lower), 0.f, 1.f);
                }
            }
            const bool lift = brutalActiveKey(key + " lift");
            const std::string entry = key + (lift ? " lift" : " lower");
            const float progress = lift ? height : 1.f - height;
            if (progress < 1.f && (lift || brutalActiveKey(entry)))
            {
                const std::string group = mCurrentWeapon + ": ";
                const float begin = mAnimation->getTextKeyTime(group + entry);
                const float ready = mAnimation->getTextKeyTime(group + start);
                const float stop = mAnimation->getTextKeyTime(group + key + " stop");
                if (begin < ready && ready < stop)
                {
                    start = entry;
                    startPoint = progress * (ready - begin) / (stop - begin);
                }
            }
        }
        if (phase == BrutalFast::Attack)
        {
            mBrutalStrokeInterrupted = false;
            stats.mBrutalPowerCounter = {};
            mBrutalFastClip = key;
            // Announce the authored stroke before its impact, rather than
            // leaving defenders to react to the preceding combo's hit key.
            for (const auto& [name, kind] : std::array<std::pair<const char*, int>, 4>{ {
                     { "chop", 0 }, { "slash", 1 }, { "slashright", 1 }, { "thrust", 2 } } })
                if (brutalActiveKey(key + " " + name + " hit") || brutalActiveKey(key + " " + name + " hit left"))
                {
                    stats.mBrutalAttackKind = kind;
                    break;
                }
        }
        const bool sliding = stats.mBrutalSlidePhase != 0;
        MWRender::Animation::AnimPriority priority(Priority_Weapon);
        priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
        // A queued continuation starts on the last pose of the preceding
        // stroke. Do not select an intervening idle as the blend source.
        const bool strikes = usesBrutalStrikeSet();
        std::optional<MWRender::Animation::ScopedDeferActiveGroupReset> join;
        if (strikes || spear)
            join.emplace(*mAnimation);
        const float speed = phase == BrutalFast::Attack && !strikes && usesBrutalPairedWeapon() ? .86f : 1.f;
        mAnimation->disable(mCurrentWeapon);
        playBlendedAnimation(mCurrentWeapon, priority,
            sliding ? MWRender::BlendMask_LeftArm | MWRender::BlendMask_RightArm : int(MWRender::BlendMask_All), false,
            speed, start, key + " stop", startPoint, 0);
        mBrutalFast = phase;
        if (phase == BrutalFast::Attack && canUseWeaponSweep())
        {
            int fastType = ESM::Weapon::AT_Slash;
            bool isSlashRight = false;
            bool isLeft = false;
            for (const auto& [name, at] : std::array<std::pair<const char*, int>, 4>{ {
                     { "chop", ESM::Weapon::AT_Chop }, { "slash", ESM::Weapon::AT_Slash },
                     { "slashright", ESM::Weapon::AT_Slash }, { "thrust", ESM::Weapon::AT_Thrust } } })
            {
                if (brutalActiveKey(key + " " + name + " hit"))
                {
                    fastType = at;
                    isSlashRight = std::string_view(name) == "slashright";
                    break;
                }
                if (brutalActiveKey(key + " " + name + " hit left"))
                {
                    fastType = at;
                    isSlashRight = std::string_view(name) == "slashright";
                    isLeft = true;
                    break;
                }
            }
            ActiveMeleeStroke stroke;
            stroke.mActive = true;
            stroke.mUseSweep = true;
            stroke.mFast = true;
            stroke.mGroup = mCurrentWeapon;
            stroke.mAttackType = fastType;
            stroke.mSlashRight = isSlashRight;
            stroke.mOffhand = isLeft && hasBrutalOffhandDagger();
            stroke.mMount = stroke.mOffhand ? 1u : 0u;
            stroke.mStrength = 1.f;
            stroke.mWindUp = -1.f;
            stroke.mComboMultiplier = .7f / 1.5f;
            auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto slot = inv.getSlot(stroke.mOffhand ? MWWorld::InventoryStore::Slot_CarriedLeft
                                                          : MWWorld::InventoryStore::Slot_CarriedRight);
            if (slot != inv.end() && slot->getType() == ESM::Weapon::sRecordId)
            {
                stroke.mWeapon = *slot;
                stroke.mWeaponType = slot->get<ESM::Weapon>()->mBase->mData.mType;
            }
            const float swingT = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + key + " swing");
            const float startT = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + key + " start");
            stroke.mWindowStart = swingT >= 0.f ? swingT : (startT >= 0.f ? startT : -1.f);
            mPtr.getClass().getCreatureStats(mPtr).mBrutalAttackKind = fastType;
            mAttackType = fastType == ESM::Weapon::AT_Thrust ? "thrust"
                : fastType == ESM::Weapon::AT_Chop         ? "chop"
                : isSlashRight                               ? "slashright"
                                                             : "slash";
            beginMeleeStroke(std::move(stroke));
        }
    }

    void CharacterController::resetBrutalFastContinuation()
    {
        mBrutalFastGrace = 0.f;
        mBrutalFastResumeIndex = 0;
        mBrutalFastWindupIndex = 0;
        mBrutalSpearStrafe = 0;
    }

    int CharacterController::getBrutalSpearStrafe() const
    {
        if (mWeaponTypeId != ESM::WeaponType::SpearTwoWide)
            return 0;
        const auto* move = mPtr.getClass().getMovementSettings(mPtr).mPosition;
        if (std::abs(move[0]) <= std::abs(move[1]) + .2f)
            return 0;
        const int side = move[0] < 0.f ? -1 : 1;
        return Settings::game().mBrutalSwapSideAttacks ? -side : side;
    }

    void CharacterController::startBrutalFastNext()
    {
        // Dark Messiah's attack chains:
        // sword A B C D E B C D E..., daggers A B C D E A..., staff A B C D A...
        const int last = brutalActiveKey("faste start") ? 5 : 4;
        const bool dagger = isBrutalDaggerSet();
        const std::string side = mBrutalSpearStrafe < 0 ? "faststrafeleft" : "faststraferight";
        const bool spearSweep = mBrutalSpearStrafe != 0 && brutalActiveKey(side + " start");
        const bool spear = mWeaponTypeId == ESM::WeaponType::SpearTwoWide && brutalActiveKey("fastloopa start");
        const int previous = spear && !spearSweep && mBrutalFastIndex == 0 ? mBrutalLastSpearJab : mBrutalFastIndex;
        int next = previous + 1;
        if (next > last)
            next = last == 5 && !dagger ? 2 : 1;
        const bool spearLoop = spear && next == 1 && previous == last;
        if (spear && !spearSweep)
            mBrutalLastSpearJab = next;
        mBrutalFastIndex = next;
        resetBrutalFastContinuation();
        if (mBrutalFastQueued > 0)
            --mBrutalFastQueued;
        mReadyToHit = false;
        ++mBrutalWallSwing;
        mBrutalWallBodyHit = false;
        mAttackSuccess = false;
        mAttackVictim = MWWorld::Ptr();
        const char letter = static_cast<char>('a' + next - 1);
        const std::string attack = spearSweep ? side : spearLoop ? "fastloopa" : std::string("fast") + letter;
        startBrutalFastClip(attack, BrutalFast::Attack);
    }

    void CharacterController::startBrutalWindup()
    {
        MWRender::Animation::AnimPriority priority(Priority_Weapon);
        priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
        const std::string attack = getAttackAnimationType();
        mAnimation->disable(mCurrentWeapon);
        playBlendedAnimation(mCurrentWeapon, priority, MWRender::BlendMask_All, false, 1.f,
            attack + " start", attack + " max attack", 0.f, 0);
        mBrutalFast = BrutalFast::None;
        mUpperBodyState = UpperBodyState::AttackWindUp;
    }

    bool CharacterController::startBrutalChargedHold()
    {
        if (!brutalChargedAvailable())
            return false;
        const std::string attack = getAttackAnimationType();
        if (!brutalActiveKey(attack + " hold start") || !brutalActiveKey(attack + " hold stop"))
            return false;
        const bool loop = brutalActiveKey(attack + " hold loop start")
            && brutalActiveKey(attack + " hold loop stop");
        MWRender::Animation::AnimPriority priority(Priority_Weapon);
        priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
        mAnimation->disable(mCurrentWeapon);
        playBlendedAnimation(mCurrentWeapon, priority, MWRender::BlendMask_All, false, 1.f,
            attack + " hold start", attack + " hold stop", 0.f,
            loop ? std::numeric_limits<uint32_t>::max() : 0, loop);
        mBrutalFast = BrutalFast::None;
        mBrutalFastIndex = 0;
        mBrutalFastQueued = 0;
        mReadyToHit = false;
        mBrutalChargedHold = true;
        resetBrutalFastContinuation();
        mUpperBodyState = UpperBodyState::AttackWindUp;
        return true;
    }

    void CharacterController::updateBrutalFast(bool& animPlaying, float& complete)
    {
        if (mUpperBodyState != UpperBodyState::AttackEnd || mPtr != getPlayer()
            || mAnimation->isPlaying("brutal_kick1h") || mAnimation->isPlaying("brutal_kick1h_low"))
        {
            if (mActiveStroke.mActive && mActiveStroke.mFast)
                finalizeMeleeStroke(true);
            mBrutalFast = BrutalFast::None;
            mBrutalFastIndex = 0;
            mBrutalFastQueued = 0;
            mBrutalFastHeld = 0.f;
            mBrutalStrokeInterrupted = false;
            resetBrutalFastContinuation();
            return;
        }
        const bool button = getAttackingOrSpell();
        const bool interrupted = mBrutalStrokeInterrupted && mBrutalFast == BrutalFast::Attack;
        const bool pressed = button && !mBrutalFastButton && !interrupted;
        if (pressed && !mBrutalFastQueued)
            mBrutalSpearStrafe = getBrutalSpearStrafe();
        mBrutalFastButton = button;
        const float dt = MWBase::Environment::get().getFrameDuration();
        mBrutalFastHeld = pressed || !button ? 0.f : mBrutalFastHeld + dt;
        const bool dagger = isBrutalDaggerSet();
        const bool strikes = usesBrutalStrikeSet();
        const bool recoverBeforeCharge = strikes || isBrutalChainStaff();
        const bool charged = button && !interrupted && mBrutalFastHeld >= brutalChargeThreshold();
        const bool finished = !animPlaying || complete >= 1.f;
        const std::string group = mCurrentWeapon + ": ";
        const char letter = static_cast<char>('a' + std::max(mBrutalFastIndex, 1) - 1);
        // Side sweeps share the combo counter but always finish in middle guard.
        const bool sweep = mBrutalFastClip.starts_with("faststrafe");
        const std::string endKey = std::string("fastend") + ((!recoverBeforeCharge && !dagger) || sweep ? 'a' : letter);
        const bool hasEnd = (recoverBeforeCharge || dagger || mBrutalFastIndex == 1)
            && brutalActiveKey(endKey + " start");
        const auto refresh = [&] { animPlaying = mAnimation->getInfo(mCurrentWeapon, &complete); };
        const auto fastPriority = [] {
            MWRender::Animation::AnimPriority priority(Priority_Weapon);
            priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
            return priority;
        };
        const auto finishChain = [&] {
            mBrutalStrokeInterrupted = false;
            mBrutalFast = BrutalFast::None;
            mBrutalFastIndex = 0;
            complete = 1.f;
        };

        switch (mBrutalFast)
        {
            case BrutalFast::Attack:
                if (pressed)
                {
                    // A long hammer stroke can span two clicks at the usual cadence.
                    // Keep the buffer short and clear it on a guard, hit or equipment change.
                    mBrutalFastQueued = std::min(mBrutalFastQueued + 1, strikes ? 2u : 1u);
                }
                // Never cut an authored stroke short when a queued press turns into a hold.
                if (charged && (finished || (!strikes && !dagger && !brutalActiveKey("fastloopa start"))))
                {
                    mBrutalFastQueued = 0;
                    if (recoverBeforeCharge)
                    {
                        if (hasEnd)
                        {
                            startBrutalFastClip(endKey, BrutalFast::Transition);
                            refresh();
                        }
                        else
                        {
                            mBrutalFast = BrutalFast::TransitionHold;
                            complete = 0.f;
                        }
                        return;
                    }
                    chooseBrutalChargedAttack();
                    if (dagger)
                    {
                        // State 0xa8: a dagger chain charges into the neutral swing whatever the keys.
                        mBrutalNeutralAttack = true;
                        mAttackType = "chop";
                        mPtr.getClass().getCreatureStats(mPtr).mBrutalSlashRight = false;
                    }
                    else if (startBrutalChargedHold())
                    {
                        // The sword enters its charged idle directly. Its MDL
                        // transition clips are not selected by the original handler.
                        refresh();
                        return;
                    }
                    const std::string transKey = std::string("trans") + letter;
                    if (brutalActiveKey(transKey + " start"))
                    {
                        startBrutalFastClip(transKey, BrutalFast::Transition);
                        refresh();
                    }
                    else
                    {
                        mBrutalFast = BrutalFast::TransitionHold;
                        complete = 0.f;
                    }
                    return;
                }
                if (!finished)
                    return;
                if (mBrutalFastQueued)
                {
                    startBrutalFastNext();
                    refresh();
                }
                else
                {
                    // Keep the original recovery/idle and playback rate. For
                    // .35 seconds after this fast clip, a fresh click keeps the
                    // chain instead of being swallowed by its early end clip.
                    mBrutalFastGrace = .35f;
                    mBrutalFastResumeIndex = mBrutalFastIndex;
                    if (hasEnd)
                    {
                        startBrutalFastClip(endKey, BrutalFast::End);
                        refresh();
                    }
                    else
                        finishChain();
                }
                return;
            case BrutalFast::End:
            {
                if (pressed && mBrutalFastGrace > 0.f && mBrutalFastResumeIndex > 0)
                {
                    mBrutalFastIndex = mBrutalFastResumeIndex;
                    startBrutalFastNext();
                    refresh();
                    return;
                }
                // Outside the added allowance, keep the original restart window on the original end clip's clock.
                // Dagger C/D can append the separately authored left-idle/item
                // recovery; that must not postpone the existing .6 threshold.
                const float restart = brutalActiveKey(endKey + " restart")
                    ? mAnimation->getTextKeyTime(group + endKey + " restart") : -1.f;
                const float restartStop = brutalActiveKey(endKey + " restart stop")
                    ? mAnimation->getTextKeyTime(group + endKey + " restart stop") : -1.f;
                const float now = mAnimation->getCurrentTime(mCurrentWeapon);
                const bool canRestart = (restart >= 0.f ? now >= restart : complete >= .6f)
                    && (restartStop < 0.f || now < restartStop);
                if (pressed && animPlaying && canRestart)
                {
                    mBrutalFastIndex = 0;
                    startBrutalFastNext();
                    refresh();
                }
                else if (finished)
                    finishChain();
                return;
            }
            case BrutalFast::Transition:
            case BrutalFast::TransitionHold:
                if (recoverBeforeCharge)
                {
                    if (!button)
                    {
                        // Let go during the end clip: the chain simply ends with it.
                        if (mBrutalFast == BrutalFast::Transition && !finished)
                            mBrutalFast = BrutalFast::End;
                        else
                            finishChain();
                        return;
                    }
                    if (finished || mBrutalFast == BrutalFast::TransitionHold)
                    {
                        // Observed live: the end clip, then a fresh windup still under the button.
                        mBrutalFastIndex = 0;
                        chooseBrutalChargedAttack();
                        startBrutalWindup();
                        refresh();
                    }
                    return;
                }
                if (mBrutalFast == BrutalFast::Transition && finished)
                {
                    if (button && startBrutalChargedHold())
                    {
                        refresh();
                        return;
                    }
                    mBrutalFast = BrutalFast::TransitionHold;
                }
                if (button)
                {
                    complete = 0.f; // Keep holding the pose: the state ends only at the release.
                    return;
                }
                {
                    // Release: the charged swing's out section, as from a full windup.
                    if (mBrutalFast == BrutalFast::TransitionHold && startGroundFinisher())
                    {
                        refresh();
                        return;
                    }
                    if (mBrutalFast == BrutalFast::TransitionHold && startAdrenalineFinisher())
                    {
                        refresh();
                        return;
                    }
                    if (mBrutalFast == BrutalFast::TransitionHold && mPtr == getPlayer() && !mWeapon.isEmpty()
                        && getWeaponType(mWeaponTypeId)->mWeaponClass == ESM::WeaponType::Melee)
                    {
                        const auto& powerStats = mPtr.getClass().getCreatureStats(mPtr);
                        if (!powerStats.mPowerStrike.token.empty()
                            && powerStats.mPowerStrike.weapon.ptrOrEmpty() == mWeapon
                            && powerStats.mBrutalPowerCounter.token != powerStats.mPowerStrike.token)
                            tryBeginInFlightAdrenalineCounter();
                    }
                    const auto& releasePowerCounter = mPtr.getClass().getCreatureStats(mPtr).mBrutalPowerCounter;
                    const bool pendingAdrenalineCounter = mPtr == getPlayer()
                        && releasePowerCounter.outcome == CreatureStats::BrutalPowerCounter::Outcome::Countered
                        && !releasePowerCounter.token.empty()
                        && releasePowerCounter.token == mPtr.getClass().getCreatureStats(mPtr).mPowerStrike.token;
                    if (mBrutalFast == BrutalFast::TransitionHold && !pendingAdrenalineCounter && startBrutalRush())
                    {
                        refresh();
                        return;
                    }
                    const std::string attack = getAttackAnimationType();
                    mAnimation->disable(mCurrentWeapon);
                    playBlendedAnimation(mCurrentWeapon, fastPriority(), MWRender::BlendMask_All, false, 1.f,
                        attack + " max attack", attack + " max attack", 0.f, 0);
                    mBrutalFast = BrutalFast::None;
                    mBrutalFastIndex = 0;
                    mUpperBodyState = UpperBodyState::AttackRelease;
                    prepareHit();
                    refresh();
                }
                return;
            case BrutalFast::None:
                return;
        }
    }

    namespace
    {
        bool rollSweepHitSuccess(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, const MWWorld::Ptr& weapon)
        {
            MWBase::World* world = MWBase::Environment::get().getWorld();
            const MWWorld::Class& cls = attacker.getClass();
            float chance = 100.f;
            if (cls.isNpc())
            {
                ESM::RefId weapskill = ESM::Skill::HandToHand;
                if (!weapon.isEmpty())
                    weapskill = weapon.getClass().getEquipmentSkill(weapon);
                const int skill = static_cast<int>(cls.getSkill(attacker, weapskill));
                chance = getHitChance(attacker, victim, skill);
            }
            else if (attacker.getType() == ESM::Creature::sRecordId)
            {
                chance = getHitChance(attacker, victim, attacker.get<ESM::Creature>()->mBase->mData.mCombat);
            }
            const bool rolledSuccess = Misc::Rng::roll0to99(world->getPrng()) < chance;
            return Settings::game().mMeleeContactAlwaysHits || rolledSuccess;
        }
    }

    bool CharacterController::canUseWeaponSweep(unsigned mount, const ESM::RefId& weaponTypeOverride) const
    {
        if (!Settings::game().mBrutalEnabled || !Settings::game().mBrutalMeleeGeometry || !mAnimation)
            return false;
        const auto* weaponAnim = dynamic_cast<const MWRender::WeaponActorAnimation*>(mAnimation);
        if (!weaponAnim)
            return false;
        if (getWeaponType(mWeaponTypeId)->mWeaponClass != ESM::WeaponType::Melee)
            return false;
        ESM::RefId effectiveType = weaponTypeOverride;
        if (effectiveType.empty() && !mWeapon.isEmpty() && mWeapon.getType() == ESM::Weapon::sRecordId)
            effectiveType = mWeapon.get<ESM::Weapon>()->mBase->mData.mType;
        return weaponAnim->canSampleWeaponSweep(mount, effectiveType);
    }

    struct CharacterController::ScopedStrokeFlags
    {
        CreatureStats& mStats;
        bool mPrevFast;
        bool mPrevOffhand;
        bool mPrevSlashRight;
        bool mPrevSlide;
        bool mPrevRush;
        bool mPrevFall;
        bool mPrevShieldRush;
        float mPrevComboMult;

        ScopedStrokeFlags(CreatureStats& stats, const ActiveMeleeStroke& stroke)
            : mStats(stats)
            , mPrevFast(std::exchange(stats.mBrutalFastStrike, stroke.mFast))
            , mPrevOffhand(std::exchange(stats.mBrutalOffhandStrike, stroke.mOffhand))
            , mPrevSlashRight(std::exchange(stats.mBrutalSlashRight, stroke.mSlashRight))
            , mPrevSlide(std::exchange(stats.mBrutalSlideAttack, stroke.mSlideAttack))
            , mPrevRush(std::exchange(stats.mBrutalRushStrike, stroke.mRush))
            , mPrevFall(std::exchange(stats.mBrutalFallStrike, stroke.mFalling))
            , mPrevShieldRush(std::exchange(stats.mBrutalShieldRush, stroke.mShieldRush))
            , mPrevComboMult(std::exchange(stats.mBrutalComboMultiplier, stroke.mComboMultiplier))
        {
        }

        ~ScopedStrokeFlags()
        {
            mStats.mBrutalComboMultiplier = mPrevComboMult;
            mStats.mBrutalShieldRush = mPrevShieldRush;
            mStats.mBrutalFallStrike = mPrevFall;
            mStats.mBrutalRushStrike = mPrevRush;
            mStats.mBrutalSlideAttack = mPrevSlide;
            mStats.mBrutalSlashRight = mPrevSlashRight;
            mStats.mBrutalOffhandStrike = mPrevOffhand;
            mStats.mBrutalFastStrike = mPrevFast;
        }

        ScopedStrokeFlags(const ScopedStrokeFlags&) = delete;
        ScopedStrokeFlags& operator=(const ScopedStrokeFlags&) = delete;
    };

    CharacterController::ActiveMeleeStroke CharacterController::makeMeleeStroke(
        std::string group, int attackType, float strength, float windUp, bool offhand)
    {
        ActiveMeleeStroke stroke;
        stroke.mActive = true;
        stroke.mUseSweep = true;
        stroke.mGroup = std::move(group);
        stroke.mAttackType = attackType;
        stroke.mStrength = strength;
        stroke.mWindUp = windUp;
        stroke.mOffhand = offhand;
        stroke.mMount = offhand ? 1u : 0u;
        if (offhand && mPtr.getClass().hasInventoryStore(mPtr))
        {
            auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto slot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            if (slot != inv.end() && slot->getType() == ESM::Weapon::sRecordId)
            {
                stroke.mWeapon = *slot;
                stroke.mWeaponType = slot->get<ESM::Weapon>()->mBase->mData.mType;
            }
        }
        else
        {
            stroke.mWeapon = mWeapon;
            if (!mWeapon.isEmpty() && mWeapon.getType() == ESM::Weapon::sRecordId)
                stroke.mWeaponType = mWeapon.get<ESM::Weapon>()->mBase->mData.mType;
        }
        return stroke;
    }

    CharacterController::ActiveMeleeStroke CharacterController::makeNpcActionMeleeStroke(
        float strength, float extraPush, bool secondStroke, float windowStart, bool hitKeySeen)
    {
        ActiveMeleeStroke stroke = makeMeleeStroke(mBrutalNpcActionGroup, mBrutalNpcStrikeType, strength, -1.f, false);
        stroke.mNpcAction = true;
        stroke.mSecondStroke = secondStroke;
        stroke.mNpcExtraPush = extraPush;
        if (!secondStroke && mBrutalApproach.jump())
            stroke.mComboMultiplier = 1.25f + std::clamp(mBrutalApproach.drop * .0035f, 0.f, .35f);
        stroke.mWindowStart = windowStart;
        stroke.mHitKeySeen = hitKeySeen;
        return stroke;
    }

    void CharacterController::beginMeleeStroke(ActiveMeleeStroke stroke)
    {
        if (mActiveStroke.mActive && !mActiveStroke.mFinalized)
            finalizeMeleeStroke(false);
        // All armed strokes use the same contact rules, including the second
        // hand and each separately authored strike. Fists stop at one body.
        if (!stroke.mWeaponType.empty())
        {
            if (mPtr == getPlayer())
                stroke.mAllowFollowThrough = true;
            else if (usesNpcMelee(mPtr))
            {
                // Scripted attacks without combat targets must not hit bystanders.
                std::vector<MWWorld::Ptr> enemies;
                mPtr.getClass().getCreatureStats(mPtr).getAiSequence().getCombatTargets(enemies);
                stroke.mAllowFollowThrough = enemies.size() > 1;
            }
        }
        stroke.mStrokeId = ++mBrutalWallSwing;
        if (mPtr.getRefData().getCustomData() && mPtr.getClass().isActor())
            ++mPtr.getClass().getCreatureStats(mPtr).mBrutalMeleeStrokeId;
        mBrutalWallBodyHit = false;
        mActiveStroke = std::move(stroke);
    }

    void CharacterController::finalizeMeleeStroke(bool cancelled)
    {
        // Immediately disarm animation sweep state WITHOUT resetting swingId / wall-bounce recoil IK (H1).
        if (auto* weapAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(mAnimation))
        {
            if (weapAnim->hasActiveWeaponSweep())
                weapAnim->disarmWeaponSweep();
        }
        if (!mActiveStroke.mActive && mActiveStroke.mFinalized)
        {
            mActiveStroke = {};
            return;
        }
        const ActiveMeleeStroke stroke = std::exchange(mActiveStroke, {});
        const auto queueDeferredAttackFastSecond = [&]() {
            if (!cancelled && stroke.mQueueAttackFastSecond && !stroke.mSecondStroke
                && mBrutalNpcAction == BrutalNpcAction::AttackFast && !mBrutalNpcActionHit2Done
                && mAnimation && mAnimation->isPlaying(mBrutalNpcActionGroup)
                && canUseWeaponSweep() && !mWeapon.isEmpty() && hasBrutalNpcActionWeapon())
            {
                beginMeleeStroke(makeNpcActionMeleeStroke(
                    0.55f, 0.f, true, mAnimation->getCurrentTime(mBrutalNpcActionGroup) + 0.04f));
            }
        };
        if (!cancelled && mPtr == getPlayer() && stroke.mUseSweep && !stroke.mPrimaryHitDone
            && !stroke.mFast && !stroke.mOffhand && mPtr.getRefData().getCustomData())
        {
            auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            auto& armed = stats.mPowerStrike;
            auto& counter = stats.mBrutalPowerCounter;
            if (!armed.token.empty() && counter.token == armed.token
                && counter.outcome == CreatureStats::BrutalPowerCounter::Outcome::Countered)
            {
                const std::string token = armed.token;
                const MWWorld::Ptr target = counter.target.ptrOrEmpty();
                stats.mLastConsumedPowerStrikeToken = token;
                armed = {};
                counter = {};
                MWBase::Environment::get().getLuaManager()->meleeResolved(mPtr, target, stroke.mWeapon,
                    nextCombatAttackId(), token, true, false, true, 0.f, stroke.mStrength,
                    mPtr.getRefData().getPosition().asVec3());
                return;
            }
        }
        if (!stroke.mUseSweep || stroke.mFinalized || stroke.mPrimaryHitDone || stroke.mWallBlocked || cancelled)
        {
            queueDeferredAttackFastSecond();
            return;
        }
        if (!mPtr.getRefData().getCustomData())
            return;
        const MWWorld::Class& cls = mPtr.getClass();
        auto& stats = cls.getCreatureStats(mPtr);
        if (stats.isDead())
            return;

        // Crosshair safety net ONLY for tiny loose props (e.g. cups on tables/shelves) or flat floor corpses
        // when the narrow blade arc passed slightly above them. Living actors are NEVER touched here.
        if (mPtr == getPlayer() && (stroke.mHitProps.empty() || stroke.mHitRagdolls.empty()))
        {
            auto world = MWBase::Environment::get().getWorld();
            const auto [eye, aim] = getMeleeAim(mPtr);
            const float baseReach = stroke.mWeapon.isEmpty()
                ? (world->getStore().get<ESM::GameSetting>().find("fCombatDistance")->mValue.getFloat()
                    * world->getStore().get<ESM::GameSetting>().find("fHandToHandReach")->mValue.getFloat())
                : getMeleeWeaponReach(mPtr, stroke.mWeapon);
            const float reach = baseReach + world->getHalfExtents(mPtr).y();
            const bool charged = isBrutalChargedAttack(mPtr, stroke.mStrength);
            const bool weak = isBrutalWeakMeleeStrike(mPtr);
            if (stroke.mHitRagdolls.empty() && Settings::game().mBrutalRagdoll)
                world->applyMeleeRagdollHit(mPtr, stroke.mWeapon, stroke.mAttackType, stroke.mStrength, charged, weak,
                    stroke.mSlashRight, eye, aim, reach);
            if (stroke.mHitProps.empty() && Settings::game().mBrutalDynamicProps)
                world->applyMeleePropHit(mPtr, stroke.mWeapon, stroke.mAttackType, stroke.mStrength, charged, weak,
                    stroke.mSlashRight, eye, aim, reach);
        }

        if (!stroke.mHitTextKey.empty())
            MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, stroke.mHitTextKey);
        if (mPtr == getPlayer())
            ++mBrutalAcceptedStrikes;

        {
            ScopedStrokeFlags scopedFlags(stats, stroke);
            MeleeSweepHitInfo missInfo;
            missInfo.mFromWeaponSweep = true;
            missInfo.mSkipEmptyWorldFallback = true;
            cls.hit(mPtr, stroke.mStrength, stroke.mWindUp, stroke.mAttackType, {}, {}, true, -1, false, nullptr, &missInfo);
        }

        if (Settings::game().mBrutalMeleeSweepDebug)
            Log(Debug::Info) << "SWEEP_DEBUG: MISS attacker=" << (mPtr == getPlayer() ? "player" : "npc")
                             << " stroke=" << stroke.mStrokeId << " group=" << stroke.mGroup
                             << " ragdolls=" << stroke.mHitRagdolls.size()
                             << " props=" << stroke.mHitProps.size();
        queueDeferredAttackFastSecond();
    }

    void CharacterController::onWeaponSweepSampled(
        std::uint64_t swing, const MWRender::WeaponSweepResult& result, bool wallBlocked)
    {
        if (!mActiveStroke.mUseSweep || !mActiveStroke.mActive || mActiveStroke.mFinalized
            || mActiveStroke.mStopSweeping || swing != mActiveStroke.mStrokeId || mBrutalStrokeInterrupted)
            return;

        const auto handleWallBlocked = [&]() {
            if (!mActiveStroke.mHitProps.empty() && !mActiveStroke.mHitTextKey.empty())
            {
                MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, mActiveStroke.mHitTextKey);
                mActiveStroke.mHitTextKey.clear();
            }
            mActiveStroke.mWallBlocked = true;
            mActiveStroke.mStopSweeping = true;
            mActiveStroke.mFinalized = true;
            if (mPtr.getClass().isActor())
                mPtr.getClass().getCreatureStats(mPtr).mBrutalPowerCounter = {};
            if (Settings::game().mBrutalMeleeSweepDebug && result.wallContact)
                Log(Debug::Info) << "SWEEP_DEBUG: WALL stroke=" << swing << " when=" << result.wallContact->when
                                 << " subSteps=" << result.subSteps << " segs=" << result.sweepSegments
                                 << " ms=" << result.sweepMilliseconds;
        };

        const bool hasWallBlock = wallBlocked || result.wallContact.has_value();
        if (hasWallBlock && result.actorContacts.empty())
        {
            handleWallBlocked();
            return;
        }

        // Apply swept corpse ragdoll & loose dynamic prop impacts IMMEDIATELY on the exact
        // frame of physical weapon contact using direct single-target impulse helpers (no whole-cell scans!).
        if (!hasWallBlock && mPtr == getPlayer() && !mActiveStroke.mPrimaryHitDone)
        {
            auto world = MWBase::Environment::get().getWorld();
            const bool charged = isBrutalChargedAttack(mPtr, mActiveStroke.mStrength);
            const bool weak = isBrutalWeakMeleeStrike(mPtr);
            const osg::Vec3f aimDir = getMeleeAim(mPtr).second;
            if (Settings::game().mBrutalRagdoll && mActiveStroke.mHitRagdolls.empty())
            {
                for (const auto& rc : result.ragdollContacts)
                {
                    if (rc.target.isEmpty()
                        || std::find(mActiveStroke.mHitRagdolls.begin(), mActiveStroke.mHitRagdolls.end(), rc.target)
                            != mActiveStroke.mHitRagdolls.end())
                        continue;
                    mActiveStroke.mHitRagdolls.push_back(rc.target);
                    world->applySingleMeleeRagdollHit(mPtr, mActiveStroke.mWeapon, rc.target, rc.position, rc.normal,
                        aimDir, mActiveStroke.mAttackType, mActiveStroke.mStrength, charged, weak,
                        mActiveStroke.mSlashRight);
                    if (Settings::game().mBrutalMeleeSweepDebug)
                        Log(Debug::Info) << "SWEEP_DEBUG: RAGDOLL target=" << rc.target.getCellRef().getRefId()
                                         << " when=" << rc.when;
                    break;
                }
            }
            if (Settings::game().mBrutalDynamicProps)
            {
                for (const auto& pc : result.propContacts)
                {
                    if (pc.target.isEmpty()
                        || std::find(mActiveStroke.mHitProps.begin(), mActiveStroke.mHitProps.end(), pc.target)
                            != mActiveStroke.mHitProps.end())
                        continue;
                    mActiveStroke.mHitProps.push_back(pc.target);
                    world->applySingleMeleePropHit(mPtr, mActiveStroke.mWeapon, pc.target, pc.position, aimDir,
                        mActiveStroke.mAttackType, mActiveStroke.mStrength, charged, weak, mActiveStroke.mSlashRight);
                    if (Settings::game().mBrutalMeleeSweepDebug)
                        Log(Debug::Info) << "SWEEP_DEBUG: PROP target=" << pc.target.getCellRef().getRefId()
                                         << " when=" << pc.when;
                }
            }
        }

        if (result.actorContacts.empty())
            return;

        const MWWorld::Class& cls = mPtr.getClass();
        auto& stats = cls.getCreatureStats(mPtr);
        if (stats.isDead() || stats.getHitRecovery() || stats.isParalyzed() || stats.getKnockedDown()
            || stats.mBrutalParried || stats.inPairedAnimation() || mBrutalStrokeInterrupted)
            return;

        bool anyActorHit = false;
        for (const auto& contact : result.actorContacts)
        {
            if (!mActiveStroke.mActive || mActiveStroke.mFinalized)
                break;
            if (contact.target.isEmpty() || !contact.target.getClass().isActor()
                || contact.target.getClass().getCreatureStats(contact.target).isDead())
                continue;
            if (std::find(mActiveStroke.mHitActors.begin(), mActiveStroke.mHitActors.end(), contact.target)
                != mActiveStroke.mHitActors.end())
                continue;
            if (mActiveStroke.mPrimaryHitDone && !mActiveStroke.mAllowFollowThrough)
                break;
            if (stats.isDead() || stats.getHitRecovery() || stats.isParalyzed() || stats.getKnockedDown()
                || stats.mBrutalParried || stats.inPairedAnimation() || mBrutalStrokeInterrupted
                || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
                break;
            if (mActiveStroke.mOffhand)
            {
                const auto& inv = cls.getInventoryStore(mPtr);
                const auto slot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                if (slot == inv.end() || *slot != mActiveStroke.mWeapon)
                    break;
            }
            else if (!mActiveStroke.mWeapon.isEmpty() && mWeapon != mActiveStroke.mWeapon)
                break;

            // Validate the same reach envelope enforced by Actor::hit()/Creature::hit() BEFORE
            // consuming/finalizing mActiveStroke so boundary contacts past sweepReachCap never
            // swallow a swing that will enter true reach on the next frame (H2).
            const bool isGuardContact = (contact.kind == MWRender::SweepContactKind::Guard);
            if (!isGuardContact)
            {
                const float reach = getMeleeWeaponReach(mPtr, mActiveStroke.mWeapon);
                const float sweepReachCap = reach * (mPtr == getPlayer() ? 1.15f : 1.05f);
                if (!isInMeleeReach(mPtr, contact.target, sweepReachCap))
                    continue;
            }

            anyActorHit = true;
            const bool isFollowThrough = mActiveStroke.mPrimaryHitDone;
            const bool successful = rollSweepHitSuccess(mPtr, contact.target, mActiveStroke.mWeapon);
            const float effectiveStrength = (!successful && !(mPtr == getPlayer() && Settings::game().mBrutalEnabled
                                                && Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat))
                ? 0.f
                : mActiveStroke.mStrength;

            mActiveStroke.mHitActors.push_back(contact.target);

            MeleeSweepHitInfo sweepInfo;
            sweepInfo.mFromWeaponSweep = true;
            sweepInfo.mHitGuardSurface = isGuardContact;
            sweepInfo.mSkipEmptyWorldFallback = true;
            sweepInfo.mHasSweepSegment = true;
            sweepInfo.mSweepFrom = contact.sweepFrom;
            sweepInfo.mSweepTo = contact.sweepTo;
            sweepInfo.mSweepDirection = contact.sweepDir;
            sweepInfo.mContactNormal = contact.normal;
            sweepInfo.mGuardWeapon = contact.guardWeapon;
            sweepInfo.mGuardTexture = contact.guardTexture;

            // Copy values needed after cls.hit() in case cls.hit() synchronously cancels/resets mActiveStroke.
            const float comboPush = mActiveStroke.mComboPush;
            const bool falling = mActiveStroke.mFalling;
            const float npcExtraPush = mActiveStroke.mNpcExtraPush;
            const MWWorld::Ptr followWeapon = mActiveStroke.mWeapon;
            const auto& victimStatsPre = contact.target.getClass().getCreatureStats(contact.target);
            const bool protectedBefore = isPairedHitProtected(contact.target);
            const bool wasBlockImpact = victimStatsPre.mBrutalBlockImpact;
            const auto prevParryResult = victimStatsPre.mBrutalParryResult;
            const auto prevBlockSerial = victimStatsPre.mBrutalLastBlockSerial;

            {
                ScopedStrokeFlags scopedFlags(stats, mActiveStroke);
                stats.mBrutalAttackKind = mActiveStroke.mAttackType;

                if (!isFollowThrough)
                {
                    if (!mActiveStroke.mHitTextKey.empty())
                    {
                        MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, mActiveStroke.mHitTextKey);
                        mActiveStroke.mHitTextKey.clear();
                    }
                    if (mPtr == getPlayer())
                        ++mBrutalAcceptedStrikes;
                    mAttackVictim = contact.target;
                    mAttackHitPos = contact.position;
                    mAttackContactPart = contact.hitPart;
                    mAttackSuccess = successful;
                    mBrutalWallBodyHit = true;
                    mActiveStroke.mPrimaryHitDone = true;
                }

                cls.hit(mPtr, effectiveStrength, mActiveStroke.mWindUp, mActiveStroke.mAttackType, contact.target,
                    contact.position, successful, contact.hitPart, false, isFollowThrough ? &followWeapon : nullptr,
                    &sweepInfo);
            }

            const auto& victimStatsPost = contact.target.getClass().getCreatureStats(contact.target);
            const bool blockedOrParried = isGuardContact
                || victimStatsPost.mBrutalLastBlockSerial != prevBlockSerial
                || (!wasBlockImpact && victimStatsPost.mBrutalBlockImpact)
                || (victimStatsPost.mBrutalParryResult != prevParryResult
                    && victimStatsPost.mBrutalParryResult != BrutalParry_None
                    && victimStatsPost.mBrutalParryResult != BrutalParry_Broken);

            if (!isFollowThrough && successful && !protectedBefore && !blockedOrParried)
            {
                if (comboPush > 0.f)
                    applyBrutalComboPush(contact.target, comboPush, falling);
                if (npcExtraPush > 0.f && contact.target == getPlayer())
                {
                    auto world = MWBase::Environment::get().getWorld();
                    if (!world->getGodModeState() && !victimStatsPost.inPairedAnimation()
                        && victimStatsPost.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
                    {
                        osg::Vec3f away = contact.target.getRefData().getPosition().asVec3()
                            - mPtr.getRefData().getPosition().asVec3();
                        away.z() = 0.f;
                        if (away.normalize() > 0.001f)
                            world->addActorExternalVelocity(contact.target, away * npcExtraPush);
                    }
                }
            }

            if (Settings::game().mBrutalMeleeSweepDebug)
                Log(Debug::Info) << "SWEEP_DEBUG: "
                                 << (isGuardContact ? "GUARD" : "HIT")
                                 << " attacker=" << (mPtr == getPlayer() ? "player" : "npc")
                                 << " target=" << contact.target.getCellRef().getRefId()
                                 << " part=" << contact.hitPart
                                 << " zone=" << static_cast<int>(contact.zone)
                                 << " when=" << contact.when
                                 << " follow=" << (isFollowThrough ? 1 : 0)
                                 << " subSteps=" << result.subSteps
                                 << " segs=" << result.sweepSegments
                                 << " ms=" << result.sweepMilliseconds;

            // Re-entrancy guard: cls.hit() may have synchronously cancelled, finalized, or replaced mActiveStroke.
            if (!mActiveStroke.mActive || mActiveStroke.mStrokeId != swing)
                break;

            if (!mActiveStroke.mAllowFollowThrough || blockedOrParried)
            {
                const bool queueSecond = mActiveStroke.mQueueAttackFastSecond && !mActiveStroke.mSecondStroke
                    && !blockedOrParried;
                mActiveStroke.mStopSweeping = true;
                mActiveStroke.mFinalized = true;
                if (auto* weapAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(mAnimation))
                    if (weapAnim->hasActiveWeaponSweep())
                        weapAnim->disarmWeaponSweep();
                if (queueSecond)
                    finalizeMeleeStroke(false);
                break;
            }
        }

        if (hasWallBlock)
        {
            if (anyActorHit)
            {
                if (auto* npcAnim = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                {
                    std::string discardedKey;
                    npcAnim->consumeSwordWallContact(swing, discardedKey);
                }
            }
            else if (mActiveStroke.mActive && mActiveStroke.mStrokeId == swing && !mActiveStroke.mFinalized)
            {
                handleWallBlocked();
            }
        }
    }

    void CharacterController::updateBrutalWallSweep(float duration)
    {
        if (!mAnimation)
            return;
        auto* weaponAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(mAnimation);
        if (!weaponAnim)
            return;
        const bool isPlayer = (mPtr == getPlayer());
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);

        // Publish clean attack phase & intent for defending NPC guard IK BEFORE the idle NPC fast-path
        // return so NPC attackers also publish windups and cleanly transition back to Idle on finish/death.
        const auto publishThreatPhase = [&] {
            using Phase = MWRender::WeaponActorAnimation::LiveWeaponThreat::Phase;
            const bool swingPreHit = mActiveStroke.mActive && mActiveStroke.mUseSweep
                && !mActiveStroke.mStopSweeping && !mActiveStroke.mPrimaryHitDone;
            const bool windupState = !swingPreHit
                && ((mUpperBodyState == UpperBodyState::AttackWindUp && mBrutalFast == BrutalFast::None)
                    || mBrutalCombo == BrutalCombo::FallHold);
            bool windingUp = false;
            if (windupState && !stats.isDead() && !stats.inPairedAnimation()
                && !stats.getHitRecovery() && !stats.isParalyzed() && !stats.getKnockedDown()
                && !stats.mBrutalParried && stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
                && !mWeaponTypeId.empty() && mWeaponTypeId != ESM::WeaponType::Spell
                && mWeaponTypeId != ESM::WeaponType::PickProbe)
            {
                windingUp = (mWeaponTypeId == ESM::WeaponType::HandToHand)
                    || (getWeaponType(mWeaponTypeId)->mWeaponClass == ESM::WeaponType::Melee);
            }
            Phase phase = Phase::Idle;
            std::uint64_t episodeId = 0;
            int kind = mBrutalCombo == BrutalCombo::FallHold ? 0 : stats.mBrutalAttackKind;
            bool slashRight = stats.mBrutalSlashRight;
            if (swingPreHit)
            {
                phase = Phase::Swing;
                episodeId = mActiveStroke.mStrokeId;
                kind = mActiveStroke.mAttackType == ESM::Weapon::AT_Chop ? 0
                    : mActiveStroke.mAttackType == ESM::Weapon::AT_Thrust ? 2 : 1;
                slashRight = mActiveStroke.mSlashRight;
            }
            else if (windingUp)
            {
                phase = Phase::Windup;
                episodeId = mBrutalWallSwing + 1000000ull;
            }
            weaponAnim->setLiveThreatPhase(phase, episodeId, kind, slashRight, duration);
        };

        // Ultra-fast idle NPC path: zero dynamic_cast<NpcAnimation*>, zero std::string allocs when idle!
        if (!isPlayer && !mActiveStroke.mActive && !Settings::game().mBrutalMeleeSweepDebug)
        {
            if (weaponAnim->hasActiveWeaponSweep())
                weaponAnim->disarmWeaponSweep();
            publishThreatPhase();
            return;
        }
        auto* npcAnim = isPlayer ? dynamic_cast<MWRender::NpcAnimation*>(mAnimation) : nullptr;
        if (npcAnim)
        {
            static constexpr std::string_view phases[] = { "none", "attack", "end", "transition", "transitionHold" };
            npcAnim->recordWeaponCycleForAudit({ phases[static_cast<unsigned>(mBrutalFast)], mBrutalFastIndex,
                static_cast<int>(mUpperBodyState), mBrutalFastQueued != 0, mBrutalFastButton, mReadyToHit,
                mBrutalFastHeld, mBrutalChargedHold, mBrutalGuardCharge, mBrutalUseHeld, mBrutalAcceptedStrikes });
        }

        // Advance active melee sweep stroke window (shared for player AND NPCs).
        bool meleeArmed = false;
        if (mActiveStroke.mActive && mActiveStroke.mUseSweep)
        {
            bool weaponMismatch = false;
            if (mActiveStroke.mOffhand)
            {
                const auto& cls = mPtr.getClass();
                if (!cls.hasInventoryStore(mPtr))
                    weaponMismatch = true;
                else
                {
                    const auto& inv = cls.getInventoryStore(mPtr);
                    const auto slot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                    weaponMismatch = (slot == inv.end() || *slot != mActiveStroke.mWeapon);
                }
            }
            else
            {
                weaponMismatch = (mWeapon != mActiveStroke.mWeapon);
                if (!weaponMismatch && !mActiveStroke.mWeapon.isEmpty() && mPtr.getClass().hasInventoryStore(mPtr))
                {
                    const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
                    const auto slot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                    weaponMismatch = (slot == inv.end() || *slot != mActiveStroke.mWeapon);
                }
            }
            const bool interrupted = stats.isDead() || stats.getHitRecovery() || stats.isParalyzed()
                || stats.getKnockedDown() || stats.mBrutalParried || stats.inPairedAnimation()
                || mBrutalStrokeInterrupted || weaponMismatch
                || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty();
            if (interrupted)
            {
                finalizeMeleeStroke(true);
            }
            else
            {
                const bool groupPlaying = !mActiveStroke.mGroup.empty() && mAnimation->isPlaying(mActiveStroke.mGroup);
                const bool stateValid = mActiveStroke.mGroup == "brutal_rush"
                    ? (mBrutalCombo == BrutalCombo::Rush)
                    : mActiveStroke.mGroup == "brutal_fallattack"
                        ? (mBrutalCombo == BrutalCombo::FallStrike)
                        : mActiveStroke.mFast
                            ? (mBrutalFast == BrutalFast::Attack)
                            : mActiveStroke.mNpcAction
                                ? (mBrutalNpcAction != BrutalNpcAction::None)
                                : (mUpperBodyState == UpperBodyState::AttackRelease
                                    || mUpperBodyState == UpperBodyState::AttackEnd);
                const float postHitWindow = mActiveStroke.mAllowFollowThrough ? 0.18f : 0.075f;
                // Never expire on the exact frame the clip reaches its hit key (groupPlaying can momentarily
                // turn false for one frame between `max attack..hit` ending and `follow start` beginning,
                // which would otherwise discard the final highest-reach sweep frame into the hit pose!).
                const bool graceHitFrame = mActiveStroke.mHitKeySeen && mActiveStroke.mPostHitAge <= 0.001f;
                if (mActiveStroke.mHitKeySeen)
                    mActiveStroke.mPostHitAge += std::max(duration, 0.f);
                const bool expired = !graceHitFrame
                    && ((!groupPlaying && mUpperBodyState != UpperBodyState::AttackRelease) || !stateValid
                        || (mActiveStroke.mHitKeySeen && mActiveStroke.mPostHitAge > postHitWindow));
                if (expired)
                {
                    finalizeMeleeStroke(false);
                }
                else
                {
                    const float curTime = mAnimation->getCurrentTime(mActiveStroke.mGroup);
                    const bool pastStart = mActiveStroke.mHitKeySeen || mActiveStroke.mWindowStart < 0.f
                        || curTime >= mActiveStroke.mWindowStart - 0.005f;
                    const bool jumpReady = !mActiveStroke.mNpcAction || mBrutalNpcAction != BrutalNpcAction::AttackJump
                        || (mBrutalApproach.planted && MWBase::Environment::get().getWorld()->isOnGround(mPtr));
                    meleeArmed = !mActiveStroke.mStopSweeping && pastStart && jumpReady
                        && (!mActiveStroke.mPrimaryHitDone || mActiveStroke.mAllowFollowThrough);
                }
            }
        }

        // Compute wall-bounce arming for player first-person wall weapons (existing rules preserved).
        std::string wallGroup = mActiveStroke.mActive ? mActiveStroke.mGroup : mCurrentWeapon;
        std::string wallKey;
        if (isPlayer && npcAnim)
        {
            const bool fast = mBrutalFast == BrutalFast::Attack;
            const bool released = mBrutalFast == BrutalFast::None && mAttackStrength >= 0.f
                && (mUpperBodyState == UpperBodyState::AttackRelease || mUpperBodyState == UpperBodyState::AttackEnd);
            const bool rush = mBrutalCombo == BrutalCombo::Rush;
            const bool falling = mBrutalCombo == BrutalCombo::FallStrike;
            const bool pairedRush = rush && brutalPairedWeapon(mWeaponTypeId);
            const bool wallCombo = pairedRush || ((rush || falling) && isBrutalHalberd());
            if ((fast || released || wallCombo) && Settings::game().mBrutalWallBounce && !mBrutalWallBodyHit
                && !stats.isDead() && !stats.inPairedAnimation() && !stats.mBrutalSlideAttack
                && stats.mBrutalSlidePhase == 0 && brutalDmFirstPerson() && isBrutalWallWeapon()
                && !isScriptedAnimPlaying())
            {
                if (wallCombo)
                {
                    wallGroup = rush ? "brutal_rush" : "brutal_fallattack";
                    const float time = mAnimation->getCurrentTime(wallGroup);
                    const bool second = rush && !pairedRush && time >= mAnimation->getTextKeyTime(wallGroup + ": swing2");
                    const float start = mAnimation->getTextKeyTime(wallGroup + (second ? ": swing2" : ": swing"));
                    const float hit = mAnimation->getTextKeyTime(wallGroup + (pairedRush || second ? ": hit2" : ": hit"));
                    const std::string key = pairedRush ? "bouncerush" : falling ? "bounce" : second ? "bouncer" : "bouncel";
                    if (start >= 0.f && time >= start && time <= hit + .08f && brutalActiveKey(key + " start"))
                        wallKey = key;
                }
                else
                {
                    wallGroup = mCurrentWeapon;
                    const bool strikes = usesBrutalStrikeSet();
                    const std::string attack = fast ? mBrutalFastClip : getAttackAnimationType();
                    const bool fastRight = attack == "faststrafeleft" || (attack != "faststraferight" && mBrutalFastIndex % 2 != 0);
                    const bool tagged = fast && strikes;
                    const bool right = fast ? (tagged ? brutalActiveKey(attack + " slashright hit") : fastRight)
                                             : attack == "slashright";
                    const bool left = fast ? (tagged ? brutalActiveKey(attack + " slash hit") : !fastRight)
                                            : attack == "slash";
                    const bool halberd = isBrutalHalberd();
                    const bool fromRight = halberd && (fast ? brutalActiveKey(attack + " thrust hit")
                                                             : attack == "thrust" || attack == "chop");
                    std::string key = right || fromRight ? "bouncer" : left ? "bouncel" : "bounce";
                    const bool jab = mWeaponTypeId == ESM::WeaponType::SpearTwoWide && brutalActiveKey("brutal spear grip")
                        && (fast ? brutalActiveKey(attack + " thrust hit") : attack == "thrust");
                    if (jab)
                        key = !fast || brutalActiveKey(attack + " lift") ? "bouncehigh" : "bouncejab";
                    const float time = mAnimation->getCurrentTime(mCurrentWeapon);
                    const char* begin = fast ? (halberd || jab ? " swing" : " start") : " max attack";
                    const float start = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attack + begin);
                    const float stop = mAnimation->getTextKeyTime(mCurrentWeapon + ": " + attack + (fast ? " stop" : " large follow stop"));
                    if (start >= 0.f && time >= start && stop > start && time < stop
                        && (brutalActiveKey(key + " start")
                            || (strikes && mAnimation->activeSourceHasTextKey(
                                    mCurrentWeapon + ": " + key + " start", mCurrentWeapon + ": " + key + " stop"))))
                        wallKey = key;
                }
            }
        }

        publishThreatPhase();

        // Fast-path idle actors: avoid per-frame WeaponSweepRequest string & vector allocations (M5).
        if (!meleeArmed && wallKey.empty() && !weaponAnim->hasActiveWeaponSweep())
        {
            if (Settings::game().mBrutalMeleeSweepDebug)
            {
                const ESM::RefId wType = (!mWeapon.isEmpty() && mWeapon.getType() == ESM::Weapon::sRecordId)
                    ? mWeapon.get<ESM::Weapon>()->mBase->mData.mType
                    : ESM::RefId();
                weaponAnim->setDebugWeaponType(wType);
            }
            return;
        }

        MWRender::WeaponSweepRequest req;
        req.swingId = mActiveStroke.mActive ? mActiveStroke.mStrokeId : mBrutalWallSwing;
        req.group = wallGroup;
        req.wallBounceKey = wallKey;
        req.wallActive = !wallKey.empty();
        req.meleeActive = meleeArmed;
        req.mount = mActiveStroke.mActive ? mActiveStroke.mMount : 0u;
        req.allowFollowThrough = mActiveStroke.mActive && mActiveStroke.mAllowFollowThrough;
        req.isHalberd = isBrutalHalberd();
        if (mActiveStroke.mActive)
        {
            req.weaponType = mActiveStroke.mWeaponType;
            req.alreadyHitActors = mActiveStroke.mHitActors;
            req.alreadyHitProps = mActiveStroke.mHitProps;
            req.alreadyHitRagdolls = mActiveStroke.mHitRagdolls;
        }
        else if (!mWeapon.isEmpty() && mWeapon.getType() == ESM::Weapon::sRecordId)
            req.weaponType = mWeapon.get<ESM::Weapon>()->mBase->mData.mType;
        else
            req.weaponType = ESM::RefId();

        if (!isPlayer && meleeArmed)
        {
            stats.getAiSequence().getCombatTargets(req.allowedTargets);
            req.restrictTargets = req.allowFollowThrough || !req.allowedTargets.empty();
        }

        weaponAnim->configureWeaponSweep(req);
    }

    bool CharacterController::brutalBounce()
    {
        // A receipt comes only from the evaluated visible blade meeting visible scenery.
        // Consume it outside text-key iteration: seeking there would fire intervening keys.
        auto* animation = dynamic_cast<MWRender::NpcAnimation*>(mAnimation);
        if (mPtr != getPlayer() || !animation)
            return false;
        std::string key;
        if (!animation->consumeSwordWallContact(mBrutalWallSwing, key))
            return false;
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || stats.inPairedAnimation() || stats.mBrutalSlidePhase != 0 || !isBrutalWallWeapon()
            || mBrutalWallBodyHit
            || (mBrutalCombo == BrutalCombo::None && mUpperBodyState != UpperBodyState::AttackRelease
                && mUpperBodyState != UpperBodyState::AttackEnd))
            return false;
        std::optional<MWRender::Animation::ScopedDeferActiveGroupReset> join;
        if (mBrutalCombo == BrutalCombo::Rush || isBrutalHalberd() || key == "bouncejab" || key == "bouncehigh")
        {
            join.emplace(*mAnimation);
            cancelBrutalCombo();
        }
        mReadyToHit = false;
        mAttackStrength = mAttackWindUp = -1.f;
        mBrutalOffhandType = -1;
        mBrutalFast = BrutalFast::None;
        mBrutalFastQueued = 0;
        mBrutalFastIndex = 0;
        mBrutalFastHeld = 0.f;
        resetBrutalFastContinuation();
        mPtr.getClass().getCreatureStats(mPtr).mBrutalSlashRight = false;
        mBrutalNeutralAttack = false;
        mUpperBodyState = UpperBodyState::AttackEnd;
        MWRender::Animation::AnimPriority priority(Priority_Weapon);
        priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
        mAnimation->disable(mCurrentWeapon);
        finalizeMeleeStroke(true);
        playBlendedAnimation(mCurrentWeapon, priority, MWRender::BlendMask_All, false, 1.f,
            key + " start", key + " stop", 0.f, 0);
        return true;
    }

    void CharacterController::brutalGuardAttack()
    {
        // Sword guard: a short click does nothing (with a shield the bash is
        // Lua's, on release); a long hold enters the charged idle before release.
        // Daggers and staff cannot attack while keeping the guard raised, even
        // on a long hold. Lowering it under a held button starts the ordinary windup.
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const bool raised = mBrutalBlock == BrutalBlock::Raising || mBrutalBlock == BrutalBlock::Holding;
        const bool button = getAttackingOrSpell();
        if (isBrutalChainStaff() || isBrutalDaggerSet() || !raised
            || mUpperBodyState != UpperBodyState::WeaponEquipped)
        {
            // A lowered guard under a held button starts the ordinary windup (live: parry_out,
            // then bigslash_in).
            mBrutalGuardPress = false;
            mBrutalGuardHeld = 0.f;
            return;
        }
        if (button)
        {
            mBrutalGuardPress = true;
            mBrutalGuardHeld = mBrutalUseHeld;
            if (mBrutalGuardHeld < .36f)
                return;
            // Source reads the current movement at charge eligibility, not
            // the direction of a short step made when Use was first pressed.
            chooseBrutalChargedAttack();
            // The new holds are single poses inside the take. Enter through
            // the windup so the hands do not jump directly out of the guard.
            const bool windup = usesBrutalStrikeSet();
            if (windup || startBrutalChargedHold())
            {
                mAnimation->disable("brutal_block");
                if (windup)
                    startBrutalWindup();
                mBrutalBlock = BrutalBlock::None;
                stats.mBrutalBlockRaised = stats.mBrutalParry = false;
                stats.mBrutalBlockLoweredAt = brutalSimulationTime();
                mBrutalGuardCharge = true;
                mBrutalGuardPress = false;
                mBrutalGuardHeld = 0.f;
                mAttackSuccess = false;
                mAttackVictim = MWWorld::Ptr();
            }
            return;
        }
        if (!mBrutalGuardPress)
            return;
        const bool charged = mBrutalGuardHeld >= .36f;
        mBrutalGuardPress = false;
        mBrutalGuardHeld = 0.f;
        if (!charged)
            return;
        mAnimation->disable("brutal_block");
        mBrutalBlock = BrutalBlock::None;
        stats.mBrutalBlockRaised = stats.mBrutalParry = false;
        stats.mBrutalBlockLoweredAt = brutalSimulationTime();
        const std::string attack = getAttackAnimationType();
        mAnimation->disable(mCurrentWeapon);
        MWRender::Animation::AnimPriority priority(Priority_Weapon);
        priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
        playBlendedAnimation(mCurrentWeapon, priority, MWRender::BlendMask_All, false, 1.f,
            attack + " max attack", attack + " max attack", 0.f, 0);
        mAttackSuccess = false;
        mAttackVictim = MWWorld::Ptr();
        mUpperBodyState = UpperBodyState::AttackRelease;
        MWBase::Environment::get().getWorld()->breakInvisibility(mPtr);
        prepareHit();
    }

    void CharacterController::brutalFastHit(std::string_view action, const std::string* swordKey)
    {
        const MWWorld::Class& cls = mPtr.getClass();
        CreatureStats& stats = cls.getCreatureStats(mPtr);
        if (stats.isDead())
            return;
        if (mActiveStroke.mUseSweep && mActiveStroke.mActive && mActiveStroke.mFast)
        {
            mActiveStroke.mHitKeySeen = true;
            if (swordKey)
            {
                if (mActiveStroke.mPrimaryHitDone)
                    MWBase::Environment::get().getLuaManager()->animationTextKey(mPtr, *swordKey);
                else
                    mActiveStroke.mHitTextKey = *swordKey;
            }
            return;
        }
        const bool right = action.find(" slashright hit") != std::string_view::npos;
        const bool thrust = action.find(" thrust hit") != std::string_view::npos;
        const bool chop = action.find(" chop hit") != std::string_view::npos;
        mAttackType = thrust ? "thrust" : chop ? "chop" : "slash";
        stats.mBrutalAttackKind = thrust ? 2 : chop ? 0 : 1;
        stats.mBrutalSlashRight = right;
        stats.mBrutalSlideAttack = false;
        mBrutalNeutralAttack = false;
        mAttackStrength = 1.f;
        mAttackWindUp = -1.f;
        // Two daggers take turns: each click is one complete native hit with that dagger's own
        // target, damage, wear, enchantment and effects. One dagger always strikes with itself.
        stats.mBrutalOffhandStrike = action.ends_with(" left") && hasBrutalOffhandDagger();
        stats.mBrutalComboMultiplier = .7f / 1.5f; // first_basic.qct HitPow against the charged swing.
        stats.mBrutalFastStrike = true;
        if (!swordKey)
            ++mBrutalAcceptedStrikes;
        applyMeleeImpact(thrust ? ESM::Weapon::AT_Thrust : chop ? ESM::Weapon::AT_Chop : ESM::Weapon::AT_Slash, swordKey);
        mBrutalWallBodyHit = !mAttackVictim.isEmpty();
        stats.mBrutalFastStrike = false;
        stats.mBrutalComboMultiplier = 1.f;
        stats.mBrutalOffhandStrike = false;
        stats.mBrutalSlashRight = false;
        mAttackVictim = MWWorld::Ptr();
        mAttackSuccess = false;
        mAttackStrength = mAttackWindUp = -1.f;
    }

    void CharacterController::cancelBrutalCombo()
    {
        // Loading a save can clear the actor's custom data before destroying
        // its controller. Do not recreate NPC data during that teardown.
        if (mPtr == getPlayer() && mPtr.getRefData().getCustomData())
            mPtr.getClass().getCreatureStats(mPtr).mBrutalRushing = false;
        if (std::exchange(mBrutalFallPreview, false) && mAnimation)
            mAnimation->disable("brutal_fallattack");
        if (mBrutalCombo == BrutalCombo::None)
            return;
        if (mActiveStroke.mRush || mActiveStroke.mFalling)
            finalizeMeleeStroke(true);
        if (mAnimation)
        {
            mAnimation->disable("brutal_rush");
            mAnimation->disable("brutal_fallattack");
        }
        mBrutalCombo = BrutalCombo::None;
        mBrutalFallReleased = false;
        mBrutalFallQuick = false;
        mBrutalRushPushes = 0;
    }

    void CharacterController::brutalComboHit(float ratio, float push, bool falling, bool slashRight)
    {
        const MWWorld::Class& cls = mPtr.getClass();
        CreatureStats& stats = cls.getCreatureStats(mPtr);
        if (stats.isDead())
            return;
        // A combo contact belongs to a fresh action, not the interrupted weapon stroke.
        mBrutalStrokeInterrupted = false;
        // The native melee hit: target choice, blocking, blood, receipts and adrenaline stay
        // those of an ordinary full-strength swing; only the damage ratio differs.
        // Diagonal rushes cross both the horizontal and vertical swing
        // areas. Only the hammer and falling attack go straight down.
        const bool pairedRush = !falling && brutalPairedWeapon(mWeaponTypeId);
        const bool overhead = falling || mWeaponTypeId == ESM::WeaponType::BluntTwoClose;
        mAttackType = overhead ? "chop" : "any";
        stats.mBrutalSlashRight = pairedRush ? mWeaponTypeId == ESM::WeaponType::AxeTwoHand : !falling && slashRight;
        stats.mBrutalRushStrike = !falling;
        stats.mBrutalFallStrike = falling;
        stats.mBrutalSlideAttack = false;
        mAttackStrength = 1.f;
        mAttackWindUp = -1.f;
        stats.mBrutalComboMultiplier = ratio;
        const auto& inv = cls.getInventoryStore(mPtr);
        const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        stats.mBrutalShieldRush = !falling && shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
            && updateCarriedLeftVisible(mWeaponTypeId);
        applyMeleeImpact(overhead ? ESM::Weapon::AT_Chop : ESM::Weapon::AT_Slash);
        if (pairedRush || isBrutalHalberd())
            mBrutalWallBodyHit = !mAttackVictim.isEmpty();
        stats.mBrutalShieldRush = false;
        stats.mBrutalRushStrike = false;
        stats.mBrutalFallStrike = false;
        stats.mBrutalSlashRight = false;
        stats.mBrutalComboMultiplier = 1.f;
        const MWWorld::Ptr victim = mAttackVictim;
        const bool success = mAttackSuccess;
        mAttackVictim = MWWorld::Ptr();
        mAttackSuccess = false;
        mAttackStrength = mAttackWindUp = -1.f;
        if (!success || victim.isEmpty() || !victim.getClass().isActor()
            || victim.getClass().getCreatureStats(victim).isDead())
            return;
        if (push <= 0.f || isBrutalWeakMeleeStrike(mPtr))
            return;
        applyBrutalComboPush(victim, push, falling);
    }

    void CharacterController::applyBrutalComboPush(const MWWorld::Ptr& victim, float push, bool falling) const
    {
        if (push <= 0.f || victim.isEmpty() || !victim.getClass().isActor()
            || victim.getClass().getCreatureStats(victim).isDead() || isBrutalWeakMeleeStrike(mPtr))
            return;
        // Pushing strikes. The falling attack knocks the target down (chancetofall 0.6) only after a
        // drop of PlayerVerticalAttackHeightToMakeNPCFall (50 inches).
        osg::Vec3f direction = victim.getRefData().getPosition().asVec3() - mPtr.getRefData().getPosition().asVec3();
        direction.z() = 0.f;
        if (direction.normalize() < 1e-3f)
            return;
        constexpr float inch = 1.84265547703229f;
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const float drop = mBrutalFallPeakZ - mPtr.getRefData().getPosition().pos[2];
        const bool knockDown
            = falling && drop >= 50.f * inch && Misc::Rng::rollClosedProbability(world->getPrng()) < .6f;
        world->applyNpcKick(victim, direction * push + osg::Vec3f(0, 0, knockDown ? push * .35f : 0.f), mPtr,
            knockDown);
    }

    void CharacterController::updateBrutalPlayerSteps(
        float duration, CharacterState movestate, bool grounded, float cadence)
    {
        // Dark Messiah's player legs (player_animations.mdl) play Walk, run, sprint and Crouch
        // at their own rate, whatever the arms do, with footstep events 2124 (right) and 2123
        // (left) at fixed points of each cycle.
        using Gait = BrutalFootsteps::Gait;
        if (auto* npc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
        {
            int dmGait = 0;
            float from = 0.f;
            float to = 0.f;
            bool leftFirst = false;
            if (npc->getDmBodyStepAdvance(dmGait, from, to, leftFirst))
            {
                if (!grounded || duration <= 0.f)
                {
                    mBrutalStepPhase = 0.f;
                    return;
                }
                const Gait gait = dmGait == 0 ? Gait::Walk
                    : dmGait == 2             ? Gait::Sprint
                    : dmGait == 3             ? Gait::Stealth
                                              : Gait::Run;
                mBrutalStepGait = static_cast<int>(gait);
                const float first = gait == Gait::Walk ? .292f : .333f;
                const float second = gait == Gait::Walk ? .792f : .75f;
                auto* blood = MWRender::BrutalBlood::get();
                const auto contact = [&](bool isLeft) {
                    if (blood)
                        blood->queueStep(mPtr, isLeft);
                    BrutalFootsteps::play(mPtr, isLeft, false, gait);
                };
                while (true)
                {
                    const float end = std::min(to, 1.f);
                    if (from < first && first <= end)
                        contact(leftFirst);
                    if (from < second && second <= end)
                        contact(!leftFirst);
                    if (to < 1.f)
                        break;
                    from = 0.f;
                    to -= 1.f;
                }
                mBrutalStepPhase = to;
                return;
            }
        }
        Gait gait;
        float cycle = 1.f;
        switch (movestate)
        {
            case CharState_WalkForward:
            case CharState_WalkBack:
            case CharState_WalkLeft:
            case CharState_WalkRight:
                gait = Gait::Walk;
                break;
            case CharState_RunForward:
                gait = mBrutalSprinting ? Gait::Sprint : Gait::Run;
                cycle = 20.f / 24.f; // a_RunN and a_sprintN are 21 frames at 24 fps
                break;
            case CharState_RunBack:
            case CharState_RunLeft:
            case CharState_RunRight:
                gait = Gait::Run;
                break;
            case CharState_SneakForward:
            case CharState_SneakBack:
            case CharState_SneakLeft:
            case CharState_SneakRight:
                gait = Gait::Stealth;
                break;
            default:
                mBrutalStepPhase = 0.f;
                return;
        }
        if (!grounded || duration <= 0.f)
        {
            mBrutalStepPhase = 0.f;
            return;
        }
        mBrutalStepGait = static_cast<int>(gait);
        const float right = gait == Gait::Walk ? .292f : .333f;
        const float left = gait == Gait::Walk ? .792f : .75f;
        auto* blood = MWRender::BrutalBlood::get();
        const auto contact = [&](bool isLeft) {
            if (blood)
                blood->queueStep(mPtr, isLeft);
            BrutalFootsteps::play(mPtr, isLeft, false, gait);
        };
        float from = mBrutalStepPhase;
        float to = from + duration * cadence / cycle;
        while (true)
        {
            const float end = std::min(to, 1.f);
            if (from < right && right <= end)
                contact(false);
            if (from < left && left <= end)
                contact(true);
            if (to < 1.f)
                break;
            from = 0.f;
            to -= 1.f;
        }
        mBrutalStepPhase = to;
    }

    void CharacterController::updateBrutalNpcGuardTarget(bool enabled, bool shield, float duration)
    {
        auto* npc = dynamic_cast<MWRender::WeaponActorAnimation*>(mAnimation);
        if (!npc)
            return;
        const auto disable = [&] {
            mBrutalGuardLatch.valid = false;
            mBrutalGuardLatch.opponent = {};
            npc->setNpcGuardTarget(false, shield, {}, {}, {}, false);
        };
        MWWorld::Ptr opponent;
        mPtr.getClass().getCreatureStats(mPtr).getAiSequence().getCombatTarget(opponent);
        if (!enabled || opponent.isEmpty() || !opponent.isInCell()
            || opponent.getClass().getCreatureStats(opponent).isDead())
        {
            disable();
            return;
        }
        auto world = MWBase::Environment::get().getWorld();
        auto [origin, aim] = getMeleeAim(opponent);
        // NPC melee hits target the torso even if the attacker is looking straight ahead.
        // Match the guard to that same line. Keep the actual aim for the player and missiles.
        if (opponent != getPlayer() && !mPtr.getClass().getCreatureStats(mPtr).mBrutalMissileGuard)
        {
            osg::Vec3f towardTorso = getMeleeTorsoPosition(mPtr) - origin;
            if (towardTorso.normalize() > .01f)
                aim = towardTorso;
        }
        const auto base = mPtr.getRefData().getPosition().asVec3();
        const auto half = world->getHalfExtents(mPtr, true);
        osg::Vec3f outward = origin - base;
        outward.z() = 0.f;
        if (outward.normalize() < .001f)
        {
            disable();
            return;
        }
        const osg::Vec3f facing = osg::Quat(mPtr.getRefData().getPosition().rot[2], osg::Vec3f(0, 0, -1))
            * osg::Vec3f(0, 1, 0);
        if (outward * facing < std::cos(osg::DegreesToRadians(70.f)))
        {
            disable();
            return;
        }
        const osg::Vec3f right = outward ^ osg::Vec3f(0, 0, 1);
        // The plane belongs to the torso, not the moving guard item. A raised
        // shield cannot pull its own goal ever closer with every blocked hit.
        const osg::Vec3f front = base + outward * (half.y() * .65f);
        osg::Vec3f point = front + osg::Vec3f(0, 0, half.z() * 1.35f);
        const float denominator = aim * outward;
        if (denominator < -.05f)
        {
            const float along = ((front - origin) * outward) / denominator;
            if (along > 0.f)
                point = origin + aim * along;
        }

        // Crisp 3-state WeaponSweep guard targeting:
        //   1. Idle / recovery -> calm, rock-steady neutral guard on aim line with ZERO stroke override
        //      (no horizontal scarecrow idle, no chasing player breathing or post-hit recovery!).
        //   2. Windup (>= 0.14s) -> single crisp, steady pre-parry stance matching attack direction & height.
        //   3. Active pre-hit swing -> snap immediately & LATCH per swingId so the blade intercepts cleanly
        //      and holds firm through impact (with a 0.14s crisp post-impact hold before returning to neutral).
        osg::Vec3f aimRight = aim ^ osg::Vec3f(0, 0, 1);
        if (aimRight.normalize() < .001f)
            aimRight = -right;
        const osg::Vec3f aimUp = aimRight ^ aim;

        float top = base.z() + 2.f * half.z();
        if (const auto head = mAnimation->getBoneWorldMatrix("Bip01 Head"))
            top = std::max(static_cast<float>(head->getTrans().z()) + 13.f, base.z() + half.z() * 1.65f);
        const float headGuardZ = std::max(top - 8.f, base.z() + half.z() * 1.55f);

        const auto clampGuardPoint = [&](const osg::Vec3f& raw) {
            const float lat = std::clamp((raw - front) * right, -half.x() * 1.15f, half.x() * 1.15f);
            const float z = std::clamp(raw.z(), base.z() + 14.f, top);
            return front + right * lat + osg::Vec3f(0, 0, z - base.z());
        };

        const osg::Vec3f neutralPoint = clampGuardPoint(point);
        const float neutralLat = (neutralPoint - front) * right;
        const float neutralRelZ = neutralPoint.z() - base.z();
        osg::Vec3f stroke;
        bool urgent = false;

        const auto* oppAnim = dynamic_cast<const MWRender::WeaponActorAnimation*>(world->getAnimation(opponent));
        const auto& oppStats = opponent.getClass().getCreatureStats(opponent);
        const bool meleeSweepMode = oppAnim && Settings::game().mBrutalMeleeGeometry
            && !mPtr.getClass().getCreatureStats(mPtr).mBrutalMissileGuard;
        if (meleeSweepMode)
        {
            using Phase = MWRender::WeaponActorAnimation::LiveWeaponThreat::Phase;
            const auto& threat = oppAnim->getLiveWeaponThreat();
            const double now = brutalSimulationTime();
            if (mBrutalGuardLatch.valid
                && (mBrutalGuardLatch.opponent.ptrOrEmpty() != opponent || now < mBrutalGuardLatch.latchedAt))
            {
                mBrutalGuardLatch.valid = false;
                mBrutalGuardLatch.opponent = {};
            }

            const bool activeSwing = threat.phase == Phase::Swing;
            const bool readyWindup = threat.phase == Phase::Windup && threat.windupTime >= 0.14f;

            const auto storeLatchStroke = [&](const osg::Vec3f& worldStroke) {
                if (worldStroke.length2() > 0.01f)
                {
                    mBrutalGuardLatch.strokeLat = worldStroke * right;
                    mBrutalGuardLatch.strokeUp = worldStroke * aimUp;
                    mBrutalGuardLatch.hasStroke = true;
                }
                else
                {
                    mBrutalGuardLatch.strokeLat = 0.f;
                    mBrutalGuardLatch.strokeUp = 0.f;
                    mBrutalGuardLatch.hasStroke = false;
                }
            };
            const auto reconstructLatch = [&]() {
                point = clampGuardPoint(front + right * mBrutalGuardLatch.lat
                    + osg::Vec3f(0.f, 0.f, mBrutalGuardLatch.relZ));
                stroke = mBrutalGuardLatch.hasStroke
                    ? (right * mBrutalGuardLatch.strokeLat + aimUp * mBrutalGuardLatch.strokeUp)
                    : osg::Vec3f();
            };
            const auto authoredStrokeFor = [&](int k, bool sr) -> osg::Vec3f {
                if (k == 0)
                    return -aimUp;
                if (k == 1)
                    // mBrutalSlashRight == true (slashright / bigslash_*_R) enters from attacker's RIGHT
                    // and sweeps LEFTWARD (-aimRight); false enters from attacker's LEFT and sweeps RIGHTWARD (+aimRight).
                    return sr ? -aimRight : aimRight;
                return osg::Vec3f(); // Thrust: clean authored cross-body diagonal parry.
            };
            const float safeDt = std::clamp(duration, 0.f, 0.05f);

            if (activeSwing)
            {
                urgent = true;
                const bool newSwing = !mBrutalGuardLatch.valid || mBrutalGuardLatch.phase != 2
                    || mBrutalGuardLatch.swingId != threat.swingId;
                const bool refineWindow = newSwing || (now - mBrutalGuardLatch.latchedAt <= 0.065);
                if (refineWindow)
                {
                    float targetLat = neutralLat;
                    float targetRelZ = neutralRelZ;
                    osg::Vec3f targetStroke = authoredStrokeFor(threat.attackKind, threat.slashRight);

                    if (threat.attackKind == 0)
                    {
                        // Overhead chop: lift both sword and shield decisively to crown/brow height!
                        targetLat = neutralLat * 0.35f;
                        targetRelZ = std::max(neutralPoint.z(), headGuardZ) - base.z();
                    }
                    else if (threat.attackKind == 1)
                    {
                        // Lateral slash: bias around aim ray toward incoming entry side at blade/chest height!
                        // `right = outward ^ Z` points to defender's right (= attacker's left).
                        // `slashRight == true` enters from attacker's right (-right) and sweeps leftward (+right).
                        const float sideSign = threat.slashRight ? -1.f : 1.f;
                        targetLat = std::clamp(neutralLat + sideSign * (half.x() * 0.30f),
                            -half.x() * 0.95f, half.x() * 0.95f);
                        float z = neutralPoint.z();
                        if (threat.valid)
                        {
                            const float bladeZ = std::clamp(threat.mid.z(), base.z() + 26.f, top - 2.f);
                            z = z * 0.45f + bladeZ * 0.55f;
                            if (threat.swinging && threat.hasMotion && threat.speed > 72.f)
                            {
                                const float velInto = threat.velocityDir * outward;
                                osg::Vec3f est = front + right * targetLat + osg::Vec3f(0.f, 0.f, z - base.z());
                                if (velInto < -0.15f)
                                {
                                    const float tPlane = ((front - threat.mid) * outward) / velInto;
                                    if (tPlane >= -6.f && tPlane <= 95.f)
                                        est = threat.mid + threat.velocityDir * std::max(tPlane, 0.f);
                                }
                                else
                                {
                                    const osg::Vec3f lead
                                        = threat.mid + threat.velocityDir * std::min(threat.speed * 0.033f, 14.f);
                                    est = lead - outward * ((lead - front) * outward);
                                }
                                const float estLat = std::clamp((est - front) * right, -half.x() * 0.90f, half.x() * 0.90f);
                                const float estZ = std::clamp(est.z(), base.z() + 24.f, top - 2.f);
                                targetLat = targetLat * 0.45f + estLat * 0.55f;
                                z = z * 0.40f + estZ * 0.60f;
                            }
                        }
                        targetRelZ = z - base.z();
                    }
                    else if (threat.valid)
                    {
                        // Thrust: center intercept on aim line, subtly matching real blade height.
                        const float bladeZ = std::clamp(threat.mid.z(), base.z() + 24.f, top - 4.f);
                        targetRelZ = (neutralPoint.z() * 0.60f + bladeZ * 0.40f) - base.z();
                    }

                    // Refine stroke angle with real 3D blade motion ONLY if coherent with authored stroke
                    // (within ~40 deg) so diagonal swings match accurately without ever flipping or spinning!
                    if (threat.valid && threat.swinging && threat.hasMotion && threat.speed > 90.f
                        && targetStroke.length2() > 0.01f)
                    {
                        osg::Vec3f velProj = threat.velocityDir - outward * (threat.velocityDir * outward);
                        if (velProj.normalize() > 0.25f)
                        {
                            osg::Vec3f authUnit = targetStroke;
                            authUnit.normalize();
                            const float alignment = velProj * authUnit;
                            if (alignment > 0.65f)
                            {
                                targetStroke = authUnit * 0.55f + velProj * 0.45f;
                                targetStroke.normalize();
                            }
                            else if (alignment < -0.65f)
                            {
                                targetStroke = authUnit * 0.55f - velProj * 0.45f;
                                targetStroke.normalize();
                            }
                        }
                    }

                    targetLat = std::clamp(targetLat, -half.x() * 1.15f, half.x() * 1.15f);
                    targetRelZ = std::clamp(targetRelZ, 14.f, top - base.z());
                    if (newSwing)
                    {
                        mBrutalGuardLatch.opponent = MWWorld::SafePtr(opponent);
                        mBrutalGuardLatch.swingId = threat.swingId;
                        mBrutalGuardLatch.phase = 2;
                        mBrutalGuardLatch.attackKind = threat.attackKind;
                        mBrutalGuardLatch.slashRight = threat.slashRight;
                        mBrutalGuardLatch.latchedAt = now;
                        mBrutalGuardLatch.lat = targetLat;
                        mBrutalGuardLatch.relZ = targetRelZ;
                        storeLatchStroke(targetStroke);
                        mBrutalGuardLatch.valid = true;
                    }
                    else
                    {
                        const float alpha = 1.f - std::exp(-safeDt / 0.025f);
                        mBrutalGuardLatch.lat += (targetLat - mBrutalGuardLatch.lat) * alpha;
                        mBrutalGuardLatch.relZ += (targetRelZ - mBrutalGuardLatch.relZ) * alpha;
                        if (targetStroke.length2() > 0.01f)
                            storeLatchStroke(targetStroke);
                    }
                }
                mBrutalGuardLatch.holdUntil = now + 0.14;
                reconstructLatch();
            }
            else if (readyWindup)
            {
                urgent = true;
                const bool newWindup = !mBrutalGuardLatch.valid || mBrutalGuardLatch.phase != 1
                    || mBrutalGuardLatch.swingId != threat.swingId
                    || mBrutalGuardLatch.attackKind != threat.attackKind
                    || mBrutalGuardLatch.slashRight != threat.slashRight;
                float targetLat = neutralLat;
                float targetRelZ = neutralRelZ;
                osg::Vec3f targetStroke = authoredStrokeFor(threat.attackKind, threat.slashRight);
                if (threat.attackKind == 0)
                {
                    // During held chop windup, pre-orient horizontally and bias modestly upward while
                    // keeping the aim ray covered; full lift to headGuardZ snaps on swing release.
                    const float desiredZ = std::max(neutralPoint.z(), headGuardZ);
                    targetRelZ = (neutralPoint.z() + std::min(desiredZ - neutralPoint.z(), 6.5f)) - base.z();
                }
                else if (threat.attackKind == 1)
                {
                    const float sideSign = threat.slashRight ? -1.f : 1.f;
                    targetLat = std::clamp(neutralLat + sideSign * std::min(half.x() * 0.25f, 6.f),
                        -half.x() * 1.0f, half.x() * 1.0f);
                }
                targetLat = std::clamp(targetLat, -half.x() * 1.15f, half.x() * 1.15f);
                targetRelZ = std::clamp(targetRelZ, 14.f, top - base.z());
                if (newWindup)
                {
                    mBrutalGuardLatch.opponent = MWWorld::SafePtr(opponent);
                    mBrutalGuardLatch.swingId = threat.swingId;
                    mBrutalGuardLatch.phase = 1;
                    mBrutalGuardLatch.attackKind = threat.attackKind;
                    mBrutalGuardLatch.slashRight = threat.slashRight;
                    mBrutalGuardLatch.latchedAt = now;
                    mBrutalGuardLatch.lat = targetLat;
                    mBrutalGuardLatch.relZ = targetRelZ;
                    storeLatchStroke(targetStroke);
                    mBrutalGuardLatch.valid = true;
                }
                else
                {
                    // During held charge, track player aim smoothly in guard-plane local coordinates
                    // so circling around the NPC rotates the pre-parry cleanly with zero jitter.
                    const float alpha = 1.f - std::exp(-safeDt / 0.065f);
                    mBrutalGuardLatch.lat += (targetLat - mBrutalGuardLatch.lat) * alpha;
                    mBrutalGuardLatch.relZ += (targetRelZ - mBrutalGuardLatch.relZ) * alpha;
                }
                mBrutalGuardLatch.holdUntil = now + 0.08;
                reconstructLatch();
            }
            else if (mBrutalGuardLatch.valid && now < mBrutalGuardLatch.holdUntil)
            {
                // Brief crisp post-impact hold (0.14s) in current torso frame so the parry holds firm
                // through the clash instead of twitching on the exact impact frame; never chases recovery!
                reconstructLatch();
                urgent = false;
            }
            else
            {
                // Calm, rock-steady neutral guard: pure aim ray + authored diagonal guard stance!
                mBrutalGuardLatch.valid = false;
                mBrutalGuardLatch.opponent = {};
                point = neutralPoint;
                stroke = osg::Vec3f();
                urgent = false;
            }
        }
        else
        {
            mBrutalGuardLatch.valid = false;
            mBrutalGuardLatch.opponent = {};
            point = neutralPoint;
            const int kind = oppStats.mBrutalAttackKind;
            stroke = kind == 0 ? -aimUp : kind == 1 ? aimRight : osg::Vec3f();
        }

        point = clampGuardPoint(point);

        constexpr int mask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR
            | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DYNAMIC_WORLD | MWPhysics::Layers::ACTOR;
        const auto cover = world->getRayCasting()->castRay(origin, point, { opponent, mPtr }, {}, mask);
        if (cover.mHit && (cover.mHitPos - origin).length() + .5f < (point - origin).length())
        {
            disable();
            return;
        }
        const osg::Vec3f incoming = point - origin;
        if (incoming.length2() < .001f * .001f)
        {
            disable();
            return;
        }
        if (stroke.length2() > 0.01f)
        {
            osg::Vec3f incomingDir = incoming;
            incomingDir.normalize();
            osg::Vec3f proj = stroke - incomingDir * (stroke * incomingDir);
            if (proj.normalize() > 0.15f)
                stroke = proj;
            else
                stroke = osg::Vec3f();
        }
        npc->setNpcGuardTarget(true, shield, point, incoming, stroke, urgent);
    }

    void CharacterController::updateBrutalNpcGuard(float duration)
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const bool wasRaised = stats.mBrutalBlockRaised;
        // The stock shield reaction also uses "shield". Without an adaptive
        // request or owned guard, leave that layer and the vanilla hit state alone.
        if (!stats.mBrutalNpcGuardRequested && !wasRaised && mBrutalNpcGuardGroup.empty())
        {
            updateBrutalNpcGuardTarget(false, false, duration);
            return;
        }
        const double now = brutalSimulationTime();
        const bool minorRecovery = isUpperBodyRecovery();
        bool hasShield = false;
        if (mPtr.getClass().hasInventoryStore(mPtr))
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            hasShield = shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                && updateCarriedLeftVisible(mWeaponTypeId);
        }
        const auto* guardWeapon = getWeaponType(mWeaponTypeId);
        const bool twoHandedGuard = guardWeapon->mWeaponClass == ESM::WeaponType::Melee
            && (guardWeapon->mFlags & ESM::WeaponType::TwoHanded);
        const std::string group = hasShield ? "shield" : twoHandedGuard
            ? (guardWeapon->mShortGroup == "2w" ? "brutal_weapon_guard_2w" : "brutal_weapon_guard_2c")
            : "brutal_weapon_guard";
        const bool hasGuardPose = mAnimation->hasAnimation(group)
            && mAnimation->getTextKeyTime(group + ": brutal guard hold") >= 0.f;
        const bool able = (usesNpcMeleeRig() || canCreatureSpecialGuard()) && Settings::game().mDarkMessiahNpcCombat
            && stats.mBrutalNpcGuardRequested && now < stats.mBrutalGuardUntil
            && now >= stats.mBrutalGuardBrokenUntil
            && !stats.isDead() && !stats.isParalyzed() && !stats.getKnockedDown()
            && !isKnockedOut() && !isKnockedDown() && !isScriptedAnimPlaying()
            && mBrutalNpcAction == BrutalNpcAction::None
            && !stats.inPairedAnimation() && !mAnimation->isRagdollPose()
            && (!stats.getHitRecovery() || minorRecovery)
            && stats.getAiSequence().isInCombat() && stats.getDrawState() == DrawState::Weapon
            && mWeaponTypeId != ESM::WeaponType::HandToHand
            && mWeaponTypeId != ESM::WeaponType::Spell && mWeaponTypeId != ESM::RefId{}
            // A guard must not replace the draw/holster before its attach key.
            // Equipping and Unequipping sort below WeaponEquipped in this enum.
            && mUpperBodyState >= UpperBodyState::WeaponEquipped
            && (mUpperBodyState == UpperBodyState::WeaponEquipped || minorRecovery)
            && hasGuardPose && !MWBase::Environment::get().getWorld()->isSwimming(mPtr)
            && (!(Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat)
                || (stats.getFatigue().getCurrent() > 0.f && (wasRaised
                    || stats.mBrutalMissileGuard || stats.getFatigue().getCurrent()
                        >= stats.getFatigue().getBase() * BrutalNpcCombat::GuardReserve)));
        if (able)
        {
            // A small reaction may yield to a deliberate defence; a kick, knockdown
            // or full-body stagger must finish first. Both defensive poses come
            // from their own DM source, with the holding key recorded by the importer.
            if (minorRecovery)
            {
                resetCurrentHitState();
                stats.setHitRecovery(false);
                if (!mCurrentWeapon.empty())
                    mAnimation->disable(mCurrentWeapon);
                mUpperBodyState = UpperBodyState::WeaponEquipped;
                mReadyToHit = false;
                mAttackStrength = mAttackWindUp = -1.f;
                stats.mBrutalGuardBreakingAttack = false;
                stats.setAttackingOrSpell(false);
            }
            if (!wasRaised || mBrutalNpcGuardGroup != group || !mAnimation->isPlaying(group))
            {
                MWRender::Animation::ScopedDeferActiveGroupReset deferReset(*mAnimation);
                if (mHitState == CharState_Block && mCurrentHit == "shield")
                {
                    // This stock reaction is being replaced by our held pose.
                    // It must not retain ownership of the same group name and
                    // later make cleanup preserve a frozen adaptive layer.
                    resetCurrentHitState();
                    stats.setBlock(false);
                }
                if (!mBrutalNpcGuardGroup.empty())
                    mAnimation->disable(mBrutalNpcGuardGroup);
                mAnimation->disable(group);
                // Paired clips raise once and then cycle above the current gait.
                // The shield and one-handed sources still have a single hold key.
                if (twoHandedGuard && !hasShield && mAnimation->hasNpcPairedGroup(group))
                    playBlendedAnimation(group, Priority_Block, MWRender::BlendMask_UpperBody, false, 1.f,
                        "start", "stop", 0.f, std::numeric_limits<uint32_t>::max());
                else
                    playBlendedAnimation(group, Priority_Block, MWRender::BlendMask_UpperBody,
                        false, 0.f, "brutal guard hold", hasShield ? "block stop" : "stop", 0.f, 0);
                mBrutalNpcGuardGroup = group;
            }
            if (!wasRaised)
                stats.mBrutalBlockRaisedAt = now;
            stats.mBrutalBlockRaised = true;
            stats.mBrutalParry = !hasShield;
            mBrutalBlock = BrutalBlock::Holding;
        }
        else
        {
            if (!mBrutalNpcGuardGroup.empty())
            {
                // A real stock block may already have replaced the held shield
                // during refreshHitRecoilAnims; do not remove that reaction.
                if (mBrutalNpcGuardGroup != "shield" || mHitState != CharState_Block || mCurrentHit != "shield")
                    mAnimation->disable(mBrutalNpcGuardGroup);
                mBrutalNpcGuardGroup.clear();
            }
            if (wasRaised)
                stats.mBrutalBlockLoweredAt = now;
            stats.mBrutalBlockRaised = stats.mBrutalParry = false;
            mBrutalBlock = BrutalBlock::None;
            // Clear any guard request the controller cannot currently fulfill.
            stats.mBrutalNpcGuardRequested = false;
            if (!hasGuardPose)
                stats.mBrutalFastPressure = 0;
        }
        stats.mBrutalBlockImpact = false;
        stats.mBrutalParryResult = BrutalParry_None;
        updateBrutalNpcGuardTarget(stats.mBrutalBlockRaised && stats.mBrutalNpcGuardRequested, hasShield, duration);
    }

    void CharacterController::updateBrutalShieldBlock(float duration)
    {
        static const std::string group = "brutal_block";
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (mPtr != getPlayer())
        {
            updateBrutalNpcGuard(duration);
            return;
        }
        if (!Settings::game().mPlayerActiveShieldBlock && !Settings::game().mDarkMessiahSwordParry)
        {
            if (stats.mBrutalBlockRaised && !brutalDmFirstPerson()) mAnimation->disable("shield");
            mAnimation->disable(group);
            mBrutalBlock = BrutalBlock::None;
            stats.mBrutalBlockRaised = stats.mBrutalBlockImpact = stats.mBrutalParry = false;
            stats.mBrutalParryResult = BrutalParry_None;
            return;
        }
        const BrutalBlock before = mBrutalBlock;

        if (mBrutalBlock != BrutalBlock::None && !mAnimation->isPlaying(group))
            mBrutalBlock = BrutalBlock::None; // Lowered, or cleared by another state change.

        bool hasShield = false;
        if (mPtr.getClass().hasInventoryStore(mPtr))
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            // Two-handed weapons retain the shield's inventory slot, but cannot
            // use it. A staff raises its own parry even when that slot is occupied.
            hasShield = shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                && updateCarriedLeftVisible(mWeaponTypeId);
        }
        const bool parry = !hasShield && Settings::game().mDarkMessiahSwordParry
            && (isBrutalOneHanded(mWeaponTypeId) || usesBrutalPairedWeapon());
        static const std::string parryBreak = "brutal_parrybreak";
        const bool able = (hasShield || parry) && !mAnimation->isPlaying(parryBreak) && !isBrutalComboActive()
            && brutalSimulationTime() >= stats.mBrutalGuardBrokenUntil
            && (!(Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat)
                || stats.getFatigue().getCurrent() > 0.f)
            && stats.mBrutalSlidePhase == 0 && !stats.mBrutalSlideAttack
            && !isDead() && !stats.isDead() && !stats.isParalyzed() && !isKnockedDown() && !isKnockedOut()
            && stats.getDrawState() == DrawState::Weapon && mWeaponTypeId != ESM::WeaponType::Spell && isReadyToBlock()
            && (mHitState == CharState_None || mHitState == CharState_Block) && !isScriptedAnimPlaying()
            && !MWBase::Environment::get().getWorld()->isSwimming(mPtr);
        const bool wanted = able && stats.mBrutalBlockRequested
            && (parry || (hasShield && Settings::game().mPlayerActiveShieldBlock));
        if (!brutalDmFirstPerson() || !mAnimation->hasAnimation(group))
        {
            // Classic hands can use the guard mechanics independently of imported clips.
            const bool wasRaised = stats.mBrutalBlockRaised;
            if (wanted && !wasRaised)
            {
                stats.mBrutalBlockRaisedAt = brutalSimulationTime();
                if (hasShield && mAnimation->hasAnimation("shield"))
                    playBlendedAnimation("shield", Priority_Block, MWRender::BlendMask_LeftArm, false,
                        0.f, "start", "stop", .5f, 0);
            }
            else if (!wanted && wasRaised)
            {
                stats.mBrutalBlockLoweredAt = brutalSimulationTime();
                mAnimation->disable("shield");
            }
            stats.mBrutalBlockRaised = wanted;
            stats.mBrutalParry = wanted && parry;
            stats.mBrutalBlockImpact = false;
            stats.mBrutalParryResult = BrutalParry_None;
            mBrutalBlock = wanted ? BrutalBlock::Holding : BrutalBlock::None;
            return;
        }

        const bool attacking = mUpperBodyState == UpperBodyState::AttackWindUp
            || mUpperBodyState == UpperBodyState::AttackRelease || mUpperBodyState == UpperBodyState::AttackEnd;
        const bool wallRecovery = mUpperBodyState == UpperBodyState::AttackEnd
            && mBrutalFast == BrutalFast::None && mAttackStrength < 0.f;
        if (wanted && brutalChargedAvailable() && attacking && !wallRecovery && !mBrutalGuardCharge)
        {
            // Source replaces even an in-flight attack with parry immediately.
            // Already delivered hits remain; fading attack layers must not emit
            // any further hit, offhand strike or queued continuation.
            cancelBrutalAttackForBlock();
        }

        const bool matchGuardPhase
            = !mAnimation->activeSourceHasTextKey("brutal_block: start", "brutal_block: dagger arm frame");
        const bool shieldOverlay
            = mAnimation->activeSourceHasTextKey("brutal_block: start", "brutal_block: shield overlay");
        const auto computeGuardStartPoint = [&](bool toRaise) {
            if (!matchGuardPhase)
                return 0.f;
            const float start = mAnimation->getTextKeyTime(group + ": start");
            const float loopStart = mAnimation->getTextKeyTime(group + ": loop start");
            const float cur = mAnimation->getCurrentTime(group);
            if (start < 0.f || loopStart <= start)
                return 0.f;
            if (toRaise)
            {
                if (shieldOverlay)
                {
                    const float stop = mAnimation->getTextKeyTime(group + ": stop");
                    return stop > start ? (loopStart - start) / (stop - start) : 0.f;
                }
                const float lowerStart = mAnimation->getTextKeyTime(group + ": lower start");
                const float stop = mAnimation->getTextKeyTime(group + ": stop");
                if (lowerStart < 0.f || stop <= lowerStart || cur < lowerStart)
                    return 0.f;
                const float lowerFrac = std::clamp((cur - lowerStart) / (stop - lowerStart), 0.f, 1.f);
                const float targetTime = start + (1.f - lowerFrac) * (loopStart - start);
                return std::clamp((targetTime - start) / (stop - start), 0.f, 1.f);
            }
            if (cur < start)
                return 0.f;
            const float raiseFrac = std::clamp((cur - start) / (loopStart - start), 0.f, 1.f);
            return 1.f - raiseFrac;
        };
        if (wanted && (mBrutalBlock == BrutalBlock::None || mBrutalBlock == BrutalBlock::Lowering)
            && mUpperBodyState == UpperBodyState::WeaponEquipped)
        {
            mBrutalGuardCharge = false;
            const float startPoint = mBrutalBlock == BrutalBlock::Lowering ? computeGuardStartPoint(true) : 0.f;
            MWRender::Animation::ScopedDeferActiveGroupReset deferReset(*mAnimation);
            mAnimation->disable(group);
            playBlendedAnimation(group, Priority_Block, MWRender::BlendMask_UpperBody, false, 1.f, "start", "stop",
                startPoint, std::numeric_limits<uint32_t>::max());
            mBrutalBlock = BrutalBlock::Raising;
        }
        else if (!wanted && (mBrutalBlock == BrutalBlock::Raising || mBrutalBlock == BrutalBlock::Holding))
        {
            if (able)
            {
                const float startPoint = !shieldOverlay && mBrutalBlock == BrutalBlock::Raising
                    ? computeGuardStartPoint(false) : 0.f;
                MWRender::Animation::ScopedDeferActiveGroupReset deferReset(*mAnimation);
                mAnimation->disable(group);
                playBlendedAnimation(group, Priority_Block, MWRender::BlendMask_UpperBody, true, 1.f, "lower start",
                    "stop", startPoint, 0);
                mBrutalBlock = BrutalBlock::Lowering;
            }
            else
            {
                mAnimation->disable(group);
                mBrutalBlock = BrutalBlock::None;
            }
        }

        if (mBrutalBlock == BrutalBlock::Raising
            && mAnimation->getCurrentTime(group) >= mAnimation->getTextKeyTime(group + ": loop start"))
            mBrutalBlock = BrutalBlock::Holding;

        bool raised = mBrutalBlock == BrutalBlock::Raising || mBrutalBlock == BrutalBlock::Holding;
        const bool wasRaised = before == BrutalBlock::Raising || before == BrutalBlock::Holding;
        if (raised && !wasRaised)
            stats.mBrutalBlockRaisedAt = brutalSimulationTime();
        else if (!raised && wasRaised)
            stats.mBrutalBlockLoweredAt = brutalSimulationTime();
        if (stats.mBrutalParryResult == BrutalParry_Broken)
        {
            // Parry_Break_Sword: the guard is knocked open and cannot rise until it recovers.
            if ((raised || wasRaised) && mAnimation->hasAnimation(parryBreak))
            {
                mAnimation->disable(group);
                playBlendedAnimation(parryBreak, Priority_Knockdown, MWRender::BlendMask_UpperBody, true, 1.f,
                    "start", "stop", 0.f, 0);
                mBrutalBlock = BrutalBlock::None;
                raised = false;
                stats.mBrutalBlockLoweredAt = brutalSimulationTime();
            }
        }
        else if (stats.mBrutalParryResult != BrutalParry_None)
            stats.mBrutalBlockImpact = true; // Parry_Parry_Sword plays A, B or C.
        stats.mBrutalParryResult = BrutalParry_None;
        if (stats.mBrutalBlockImpact && raised && mAnimation->hasAnimation("brutal_blockhit1"))
        {
            const std::string impact = chooseRandomGroup("brutal_blockhit");
            {
                MWRender::Animation::ScopedDeferActiveGroupReset deferReset(*mAnimation);
                for (int i = 1; i <= 3; ++i)
                    mAnimation->disable("brutal_blockhit" + std::to_string(i));
                playBlendedAnimation(impact, Priority_Knockdown, MWRender::BlendMask_UpperBody, true, 1.f, "start",
                    "stop", 0.f, 0);
            }
        }
        stats.mBrutalBlockImpact = false;
        stats.mBrutalBlockRaised = raised;
        stats.mBrutalParry = raised && !hasShield;
    }

    void CharacterController::cancelBrutalAttackForBlock()
    {
        finalizeMeleeStroke(true);
        if (mBrutalFallPreview)
            cancelBrutalCombo();
        if (mAnimation)
        {
            mAnimation->disable(mCurrentWeapon);
            if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
                mAnimation->detachArrow();
            else
                reattachCrossbowBoltIfReloading();
        }
        const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(mPtr);
        // A release may already have preceded the block. In that case the next
        // press is fresh immediately, without demanding an extra release frame.
        mBrutalAttackCancelled = controls ? controls->mUse != AttackType::NoAttack
                                         : mPtr.getClass().getCreatureStats(mPtr).getAttackingOrSpell();
        mUpperBodyState = UpperBodyState::WeaponEquipped;
        resetTransientBrutalCombatState(false);
    }

    void CharacterController::updateBrutalWounded()
    {
        auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || mAnimation->isRagdollPose())
            return;
        const bool wounded = isBrutalWoundedNpc(mPtr);
        // A claimed paired animation keeps its pose; the change waits until it ends.
        if (wounded == mBrutalWounded || stats.inPairedAnimation() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
            return;
        mBrutalWounded = wounded;
        if (mAnimation->setBrutalWounded(wounded))
            forceStateUpdate();
    }

    void CharacterController::forceStateUpdate()
    {
        if (mPtr.getClass().isActor() && (mPtr.getClass().getCreatureStats(mPtr).inPairedAnimation()
                || !mPtr.getClass().getCreatureStats(mPtr).mBrutalClinchOpponent.ptrOrEmpty().isEmpty()))
            return; // Equipment/control refreshes must not replace a claimed paired animation.
        if (!mAnimation)
            return;
        if (mAdrenalineFinisher.mImpaled && mAnimation->isPlaying(sImpaleSword))
            return; // Preserve an active impale finisher whose clip is still live.
        if (!Settings::game().mBrutalRagdoll && mPtr.getClass().getCreatureStats(mPtr).isDead()
            && mPtr.getClass().getCreatureStats(mPtr).isDeathAnimationFinished())
        {
            const auto saved = mPtr.getClass().getCreatureStats(mPtr).getDeathAnimation();
            playDeath(1.f, saved < 0 ? CharState_Death1 : static_cast<CharacterState>(CharState_Death1 + saved));
            return;
        }
        if (hasPhysicalDeath() && mPtr.getClass().getCreatureStats(mPtr).isDead()
            && (mPtr.getClass().isNpc() || (mAnimation && mAnimation->isRagdollPose())))
        {
            const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            if (!mAnimation->isRagdollPose() && stats.isDeathAnimationFinished())
            {
                // Equipment/skeleton rebuilds restore the saved static corpse
                // pose; they neither restart a random death nor touch live
                // ragdoll pose ownership, history or physical motion.
                CharacterState death = mDeathState;
                if (death == CharState_None)
                {
                    const signed char saved = stats.getDeathAnimation();
                    death = saved < 0 ? CharState_Death1
                        : static_cast<CharacterState>(CharState_Death1 + saved);
                }
                playDeath(1.f, death);
            }
            return;
        }
        // A reload discarded the former set's clips even when the right-hand
        // item and combo option stayed the same. No action may outlive them.
        cancelGroundFinisher();
        cancelBackstab(false);
        cancelAdrenalineFinisher();
        cancelBrutalCombo();
        cancelBrutalNpcAction();
        finalizeMeleeStroke(true);
        if (!Settings::game().mBrutalSlide
            || (mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf()))
            cancelBrutalSlide();
        clearAnimQueue();

        // A state refresh can keep the same animation sources (for example,
        // when changing combo options). Merely resetting the controller leaves
        // its old weapon clock alive: Animation::play would retain that group
        // when the next windup starts. End the interrupted action first, but
        // leave equipment attach/detach clips to their existing transition.
        if (mUpperBodyState > UpperBodyState::WeaponEquipped && !mCurrentWeapon.empty())
        {
            mAnimation->disable(mCurrentWeapon);
            if (mWeaponTypeId == ESM::WeaponType::MarksmanBow)
                mAnimation->detachArrow();
        }
        mCanCast = false;
        mCastingScriptedSpell = false;
        resetTransientBrutalCombatState(true);
        setAttackingOrSpell(false);
        if (mUpperBodyState > UpperBodyState::WeaponEquipped)
            mUpperBodyState = UpperBodyState::WeaponEquipped;

        refreshCurrentAnims(mIdleState, mMovementState, mJumpState, true);

        if (mUpperBodyState == UpperBodyState::Equipping
            && (mCurrentWeapon.empty() || !mAnimation->getInfo(mCurrentWeapon)))
        {
            if (isWeaponOrToolType(mWeaponTypeId))
                mAnimation->showWeapons(true);
            mAnimation->showCarriedLeft(updateCarriedLeftVisible(mWeaponTypeId));
            mUpperBodyState = UpperBodyState::WeaponEquipped;
        }
        else if (mUpperBodyState == UpperBodyState::Unequipping
            && (mCurrentWeapon.empty() || !mAnimation->getInfo(mCurrentWeapon)))
        {
            mAnimation->showWeapons(false);
            mAnimation->showCarriedLeft(updateCarriedLeftVisible(ESM::RefId{}));
            mUpperBodyState = UpperBodyState::None;
            mWeaponTypeId = ESM::RefId{};
        }

        if (mDeathState != CharState_None)
        {
            playRandomDeath();
        }

        updateAnimQueue();

        mAnimation->runAnimation(0.f);
    }

    CharacterController::KillResult CharacterController::kill()
    {
        if (mDeathState == CharState_None)
        {
            cancelBrutalCombo();
            cancelBackstab(false);
            cancelAdrenalineFinisher();
            cancelGroundFinisher();
            cancelBrutalNpcAction();
            cancelBrutalSlide();
            cancelBrutalPlayerKick();
            cancelBrutalWeaponWipe();
            finalizeMeleeStroke(true);
            resetTransientBrutalCombatState(true);
            resetBrutalGuardAndPairedState();
            auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            const osg::Vec3f deathPush = std::exchange(stats.mBrutalPlayerDeathPush, {});
            if (hasPhysicalDeath())
            {
                // Non-persistent references with zero health still go through
                // Started and JustFinished. Sample their endpoint like a persistent
                // corpse, then let the usual in-range restore fit the sleeping rig.
                // Simulating a live death from an unevaluated standing pose would
                // displace them before the player reaches the cell.
                if (mPtr != getPlayer() && isPlacedCorpse(mPtr) && mAnimation && !mAnimation->isRagdollPose())
                {
                    mFloatToSurface = false;
                    mDeathState = chooseRandomDeathState();
                    if (!mSkipAnim && !isScriptedAnimPlaying())
                        playDeath(1.f, mDeathState);
                    return Result_DeathAnimStarted;
                }
                // Capture the last evaluated pose before a death animation or
                // its idle/weapon resets can replace the rendered stance.
                // This base NPC death behavior also applies with enhancements
                // disabled; combat already delivered its native point impulse.
                const auto world = MWBase::Environment::get().getWorld();
                auto* playerAnimation = mPtr == getPlayer() ? dynamic_cast<MWRender::NpcAnimation*>(mAnimation) : nullptr;
                bool physical = mAnimation && mAnimation->isRagdollPose();
                if (!physical)
                {
                    try
                    {
                        if (playerAnimation)
                            playerAnimation->preparePlayerDeathPose();
                        physical = world->startNpcRagdoll(mPtr, deathPush);
                    }
                    catch (const std::exception& error)
                    {
                        Log(Debug::Warning) << "Death ragdoll rejected for " << mPtr.getCellRef().getRefId()
                            << ": " << error.what();
                    }
                    if (!physical && (mPtr == getPlayer() || !mPtr.getClass().isNpc()))
                    {
                        if (playerAnimation)
                            playerAnimation->restorePlayerDeathView();
                        // A player or creature with an unsupported rig can still use the normal death animation.
                        playRandomDeath();
                        resetCurrentIdleState();
                        return Result_DeathAnimStarted;
                    }
                    if (!physical)
                    {
                        // Unsupported skeletons keep their current pose. Never
                        // substitute a canned death or retry every update.
                        if (mAnimation)
                        {
                            mAnimation->beginRagdollPose();
                            world->releaseNpcRagdollEquipment(mPtr);
                        }
                        Log(Debug::Warning) << "NPC death retained its current pose without a supported ragdoll: "
                            << mPtr.getCellRef().getRefId();
                    }
                }
                // Retain native Started -> JustFinished -> Finished reporting
                // for dying words, death counts, scripts and spell cleanup.
                mDeathState = CharState_Death1;
                mBrutalSummonDeathElapsed = 0.f;
                mCurrentDeath = deathStateToAnimGroup(mDeathState);
                stats.setDeathAnimation(0);
                resetCurrentMovementState();
                resetCurrentWeaponState();
                resetCurrentHitState();
                resetCurrentIdleState();
                resetCurrentJumpState();
                return Result_DeathAnimStarted;
            }
            if (mPtr == getPlayer())
            {
                const auto world = MWBase::Environment::get().getWorld();
                world->enableActorCollision(mPtr, true);
                if (auto* camera = world->getCamera())
                    camera->setPlayerDeathTime(std::nullopt);
                if (auto* animation = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                    animation->restorePlayerDeathView();
            }
            playRandomDeath();
            resetCurrentIdleState();
            return Result_DeathAnimStarted;
        }

        MWMechanics::CreatureStats& cStats = mPtr.getClass().getCreatureStats(mPtr);
        // A ragdoll owns the pose immediately, but Actors must still receive
        // Started, then JustFinished exactly once for death counts, Died, spell
        // cleanup and corpse inventory. Never fast-forward the rendered pose.
        if (isAnimPlaying(mCurrentDeath) && !(mAnimation && mAnimation->isRagdollPose()))
            return Result_DeathAnimPlaying;
        // Let a slain summoned creature fall physically in ragdoll before finishing death
        // (which triggers VFX_Summon_End despawn and prevents looting during the fall).
        if (mAnimation && mAnimation->isRagdollPose() && !cStats.isDeathAnimationFinished()
            && MWBase::Environment::get().getMechanicsManager()->isSummonedCreature(mPtr)
            && mBrutalSummonDeathElapsed < 1.5f)
            return Result_DeathAnimPlaying;
        if (!cStats.isDeathAnimationFinished())
        {
            cStats.setDeathAnimationFinished(true);
            return Result_DeathAnimJustFinished;
        }
        return Result_DeathAnimFinished;
    }

    void CharacterController::resurrect()
    {
        if (mDeathState == CharState_None)
            return;

        // Ordinary physical removal already ends pose ownership. Unsupported
        // skeletons have no PhysicsSystem body, so release their frozen pose
        // here as well before normal living animations resume.
        if (mAnimation)
            mAnimation->endRagdollPose();
        cancelBrutalNpcAction();
        cancelBrutalCombo();
        cancelBackstab(false);
        cancelAdrenalineFinisher();
        cancelGroundFinisher();
        cancelBrutalSlide();
        cancelBrutalPlayerKick();
        cancelBrutalWeaponWipe();
        finalizeMeleeStroke(true);
        resetTransientBrutalCombatState(true);
        resetBrutalGuardAndPairedState();
        resetCurrentDeathState();
        mBrutalSummonDeathElapsed = 0.f;
        if (mPtr.getClass().isActor())
            mPtr.getClass().getCreatureStats(mPtr).mBrutalDeferredDeathVoiceTicks = 0;
        mWeaponTypeId = ESM::RefId{};
        if (mPtr == getPlayer())
        {
            const auto world = MWBase::Environment::get().getWorld();
            world->enableActorCollision(mPtr, true);
            if (auto* camera = world->getCamera())
                camera->setPlayerDeathTime(std::nullopt);
            if (auto* animation = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                animation->restorePlayerDeathView();
        }
    }

    void CharacterController::updateContinuousVfx() const
    {
        // Keeping track of when to stop a continuous VFX seems to be very difficult to do inside the spells code,
        // as it's extremely spread out (ActiveSpells, Spells, InventoryStore effects, etc...) so we do it here.

        // Stop any effects that are no longer active
        std::vector<std::string_view> effects = mAnimation->getLoopingEffects();

        for (std::string_view effectStr : effects)
        {
            auto effectId = ESM::RefId::deserializeText(effectStr);

            if (MWBase::Environment::get().getESMStore()->get<ESM::MagicEffect>().search(effectId)
                && (mPtr.getClass().getCreatureStats(mPtr).isDeathAnimationFinished()
                    || mPtr.getClass()
                            .getCreatureStats(mPtr)
                            .getMagicEffects()
                            .getOrDefault(MWMechanics::EffectKey(effectId))
                            .getMagnitude()
                        <= 0))
                mAnimation->removeEffect(effectStr);
        }
    }

    void CharacterController::updateMagicEffects() const
    {
        if (!mPtr.getClass().isActor())
            return;

        float light = mPtr.getClass()
                          .getCreatureStats(mPtr)
                          .getMagicEffects()
                          .getOrDefault(ESM::MagicEffect::Light)
                          .getMagnitude();
        mAnimation->setLightEffect(light);

        // If you're dead you don't care about whether you've started/stopped being a vampire or not
        if (mPtr.getClass().getCreatureStats(mPtr).isDead())
            return;

        bool vampire = mPtr.getClass()
                           .getCreatureStats(mPtr)
                           .getMagicEffects()
                           .getOrDefault(ESM::MagicEffect::Vampirism)
                           .getMagnitude()
            > 0.0f;
        mAnimation->setVampire(vampire);
    }

    void CharacterController::setVisibility(float visibility) const
    {
        if (!mAnimation)
            return;
        if (auto* actorAnim = dynamic_cast<MWRender::ActorAnimation*>(mAnimation))
            actorAnim->clearDetachedVisibility();

        float alpha = 1.f;

        // We should take actor's invisibility in account
        if (mPtr.getClass().isActor())
        {
            if (mPtr.getClass()
                    .getCreatureStats(mPtr)
                    .getMagicEffects()
                    .getOrDefault(ESM::MagicEffect::Invisibility)
                    .getModifier()) // Ignore base magnitude (see bug #3555).
            {
                if (mPtr == getPlayer())
                    alpha = 0.25f;
                else
                    alpha = 0.05f;
            }
            float chameleon = mPtr.getClass()
                                  .getCreatureStats(mPtr)
                                  .getMagicEffects()
                                  .getOrDefault(ESM::MagicEffect::Chameleon)
                                  .getMagnitude();
            if (chameleon)
            {
                alpha *= std::clamp(1.f - chameleon / 100.f, 0.25f, 0.75f);
            }
        }

        // TODO: implement a dithering shader rather than just change object transparency.
        mAnimation->setAlpha(visibility, alpha);
    }

    void CharacterController::setDetachedVisibility(
        float torsoVisibility, const MWWorld::DetachedFragmentValues& fragmentVisibilities) const
    {
        if (!mAnimation)
            return;
        auto* actorAnim = dynamic_cast<MWRender::ActorAnimation*>(mAnimation);
        if (!actorAnim)
        {
            setVisibility(torsoVisibility);
            return;
        }
        float magicAlpha = 1.f;
        if (mPtr.getClass().isActor())
        {
            if (mPtr.getClass()
                    .getCreatureStats(mPtr)
                    .getMagicEffects()
                    .getOrDefault(ESM::MagicEffect::Invisibility)
                    .getModifier())
                magicAlpha = (mPtr == getPlayer()) ? 0.25f : 0.05f;
            const float chameleon = mPtr.getClass()
                                        .getCreatureStats(mPtr)
                                        .getMagicEffects()
                                        .getOrDefault(ESM::MagicEffect::Chameleon)
                                        .getMagnitude();
            if (chameleon)
                magicAlpha *= std::clamp(1.f - chameleon / 100.f, 0.25f, 0.75f);
        }
        MWWorld::DetachedFragmentValues clamped;
        clamped.reserve(fragmentVisibilities.size());
        for (const auto& [frag, vis] : fragmentVisibilities)
            clamped.push_back({ frag, std::min(vis, magicAlpha) });
        actorAnim->setDetachedVisibility(std::min(torsoVisibility, magicAlpha), clamped);
    }

    std::string_view CharacterController::getMovementBasedAttackType() const
    {
        float* move = mPtr.getClass().getMovementSettings(mPtr).mPosition;
        if (std::abs(move[1]) > std::abs(move[0]) + 0.2f) // forward-backward
            return "thrust";
        if (std::abs(move[0]) > std::abs(move[1]) + 0.2f) // sideway
            return "slash";
        return "chop";
    }

    bool CharacterController::isRandomAttackAnimation(std::string_view group)
    {
        return (group == "attack1" || group == "swimattack1" || group == "attack2" || group == "swimattack2"
            || group == "attack3" || group == "swimattack3");
    }

    bool CharacterController::isAttackPreparing() const
    {
        return mUpperBodyState == UpperBodyState::AttackWindUp;
    }

    bool CharacterController::isCastingSpell() const
    {
        return mCastingScriptedSpell || mUpperBodyState == UpperBodyState::Casting;
    }

    bool CharacterController::isReadyToBlock() const
    {
        if (usesBrutalPairedWeapon())
            return true;
        if (mAnimation && mAnimation->useBrutalStaffSet() && brutalStaffWeapon(mWeaponTypeId))
            return true; // The staff guard is a two-handed parry, not a shield stance.
        return mAnimation && updateCarriedLeftVisible(mWeaponTypeId);
    }

    bool CharacterController::isKnockedDown() const
    {
        const auto* playerAnim = mPtr == getPlayer()
            ? dynamic_cast<const MWRender::NpcAnimation*>(mAnimation) : nullptr;
        return mHitState == CharState_KnockDown || mHitState == CharState_SwimKnockDown
            || (playerAnim && playerAnim->hasPlayerDeathView() && !isDead());
    }

    bool CharacterController::isKnockedOut() const
    {
        return mHitState == CharState_KnockOut || mHitState == CharState_SwimKnockOut;
    }

    bool CharacterController::isTurning() const
    {
        return mMovementState == CharState_TurnLeft || mMovementState == CharState_TurnRight
            || mMovementState == CharState_SwimTurnLeft || mMovementState == CharState_SwimTurnRight;
    }

    bool CharacterController::isRecovery() const
    {
        return mHitState == CharState_Hit || mHitState == CharState_SwimHit;
    }

    bool CharacterController::isUpperBodyRecovery() const
    {
        if (!mAnimation || !isRecovery() || mPtr == getPlayer())
            return false;
        if (usesNpcMeleeRig())
            return mAnimation->getTextKeyTime(mCurrentHit + ": brutal upper body") >= 0.f;
        if (usesCreatureSpecials())
            return mCurrentHit != "brutal_parrybroken" && mCurrentHit != "knockdown"
                && !mCurrentHit.starts_with("brutal_push");
        return false;
    }

    bool CharacterController::isAttackingOrSpell() const
    {
        return mUpperBodyState != UpperBodyState::None && mUpperBodyState != UpperBodyState::WeaponEquipped;
    }

    bool CharacterController::isMissileAttackActive() const
    {
        const auto weaponClass = getWeaponType(mWeaponTypeId)->mWeaponClass;
        return (weaponClass == ESM::WeaponType::Ranged || weaponClass == ESM::WeaponType::Thrown)
            && (mUpperBodyState == UpperBodyState::AttackWindUp || mUpperBodyState == UpperBodyState::AttackRelease
                || mUpperBodyState == UpperBodyState::AttackEnd);
    }

    bool CharacterController::isSneaking() const
    {
        return mIdleState == CharState_IdleSneak || mMovementState == CharState_SneakForward
            || mMovementState == CharState_SneakBack || mMovementState == CharState_SneakLeft
            || mMovementState == CharState_SneakRight;
    }

    bool CharacterController::isRunning() const
    {
        return mMovementState == CharState_RunForward || mMovementState == CharState_RunBack
            || mMovementState == CharState_RunLeft || mMovementState == CharState_RunRight
            || mMovementState == CharState_SwimRunForward || mMovementState == CharState_SwimRunBack
            || mMovementState == CharState_SwimRunLeft || mMovementState == CharState_SwimRunRight;
    }

    void CharacterController::setAttackingOrSpell(bool attackingOrSpell) const
    {
        mPtr.getClass().getCreatureStats(mPtr).setAttackingOrSpell(attackingOrSpell);
    }

    void CharacterController::castSpell(const ESM::RefId& spellId, bool scriptedSpell)
    {
        setAttackingOrSpell(true);
        mCastingScriptedSpell = scriptedSpell;
        ActionSpell action = ActionSpell(spellId);
        action.prepare(mPtr);
    }

    void CharacterController::setAIAttackType(std::string_view attackType)
    {
        mAttackType = attackType;
        mPtr.getClass().getCreatureStats(mPtr).mBrutalAttackKind
            = attackType == "chop" ? 0 : attackType == "thrust" ? 2 : 1;
    }

    std::string_view CharacterController::getRandomAttackType()
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        float random = Misc::Rng::rollProbability(world->getPrng());
        if (random >= 2 / 3.f)
            return "thrust";
        if (random >= 1 / 3.f)
            return "slash";
        return "chop";
    }

    bool CharacterController::readyToPrepareAttack() const
    {
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        return mBrutalNpcAction == BrutalNpcAction::None
            && !stats.inPairedAnimation() && stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            && !stats.mBrutalBackstabVictim && !stats.mBrutalGroundFinisherVictim
            && !stats.mBrutalAdrenalineFinisherVictim
            && (mHitState == CharState_None || mHitState == CharState_Block)
            && mUpperBodyState <= UpperBodyState::WeaponEquipped;
    }

    bool CharacterController::readyToStartBrutalGuard() const
    {
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!(usesNpcMeleeRig() || canCreatureSpecialGuard()) || !Settings::game().mDarkMessiahNpcCombat
            || mBrutalNpcAction != BrutalNpcAction::None
            || stats.isDead() || stats.isParalyzed() || stats.getKnockedDown()
            || isDead() || isKnockedOut() || isKnockedDown() || isScriptedAnimPlaying()
            || stats.inPairedAnimation() || !mAnimation || mAnimation->isRagdollPose()
            || (stats.getHitRecovery() && !isUpperBodyRecovery())
            || !stats.getAiSequence().isInCombat() || stats.getDrawState() != DrawState::Weapon
            || mWeaponTypeId == ESM::WeaponType::HandToHand
            || mWeaponTypeId == ESM::WeaponType::Spell || mWeaponTypeId == ESM::RefId{}
            || mUpperBodyState < UpperBodyState::WeaponEquipped || !mAnimation->getWeaponsShown()
            || !(readyToPrepareAttack() || isUpperBodyRecovery())
            || MWBase::Environment::get().getWorld()->isSwimming(mPtr))
            return false;
        bool hasShield = false;
        if (mPtr.getClass().hasInventoryStore(mPtr))
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            hasShield = shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                && updateCarriedLeftVisible(mWeaponTypeId);
        }
        const auto* guardWeapon = getWeaponType(mWeaponTypeId);
        const bool twoHandedGuard = guardWeapon->mWeaponClass == ESM::WeaponType::Melee
            && (guardWeapon->mFlags & ESM::WeaponType::TwoHanded);
        const std::string group = hasShield ? "shield" : twoHandedGuard
            ? (guardWeapon->mShortGroup == "2w" ? "brutal_weapon_guard_2w" : "brutal_weapon_guard_2c")
            : "brutal_weapon_guard";
        return mAnimation->hasAnimation(group)
            && mAnimation->getTextKeyTime(group + ": brutal guard hold") >= 0.f;
    }

    bool CharacterController::isBrutalMeleeAttackActive() const
    {
        return mWeaponTypeId != ESM::WeaponType::PickProbe
            && getWeaponType(mWeaponTypeId)->mWeaponClass == ESM::WeaponType::Melee
            && ((mUpperBodyState >= UpperBodyState::AttackWindUp && mUpperBodyState <= UpperBodyState::AttackEnd)
                || mBrutalFast != BrutalFast::None || mBrutalCombo != BrutalCombo::None
                || isBrutalNpcActionOffensive()
                || mGroundFinisher || mBackstab.mPhase == BrutalBackstabPhase::Executing
                || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None);
    }

    bool CharacterController::readyToStartAttack() const
    {
        if (mBrutalNpcAction != BrutalNpcAction::None)
            return false;
        if (mHitState != CharState_None && mHitState != CharState_Block)
            return false;

        return mUpperBodyState == UpperBodyState::WeaponEquipped;
    }

    float CharacterController::getAttackStrength() const
    {
        return mAttackStrength;
    }

    bool CharacterController::getAttackingOrSpell() const
    {
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        return stats.getAttackingOrSpell() && (!mBrutalAttackCancelled || mCastingScriptedSpell) && !stats.inPairedAnimation()
            && stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty() && !stats.mBrutalClinchReleaseUse;
    }

    std::string_view CharacterController::getDesiredAttackType() const
    {
        return mPtr.getClass().getCreatureStats(mPtr).getAttackType();
    }

    void CharacterController::setActive(int active) const
    {
        if (mAnimation)
            mAnimation->setActive(active);
    }

    void CharacterController::setHeadTrackTarget(const MWWorld::ConstPtr& target)
    {
        mHeadTrackTarget = target;
    }

    void CharacterController::playSwishSound() const
    {
        static ESM::RefId weaponSwish = ESM::RefId::stringRefId("Weapon Swish");
        const ESM::RefId* soundId = &weaponSwish;
        float volume = 0.98f + mAttackStrength * 0.02f;
        float pitch = 0.75f + mAttackStrength * 0.4f;

        const MWWorld::Class& cls = mPtr.getClass();
        if (cls.isNpc() && cls.getNpcStats(mPtr).isWerewolf())
        {
            MWBase::World* world = MWBase::Environment::get().getWorld();
            const MWWorld::ESMStore& store = world->getStore();
            const ESM::Sound* sound = store.get<ESM::Sound>().searchRandom("WolfSwing", world->getPrng());
            if (sound)
                soundId = &sound->mId;
        }

        if (!soundId->empty())
            MWBase::Environment::get().getSoundManager()->playSound3D(mPtr, *soundId, volume, pitch);
    }

    float CharacterController::getAnimationMovementDirection() const
    {
        if (!mAnimation)
            return 0.f;
        switch (mMovementState)
        {
            case CharState_RunLeft:
            case CharState_SneakLeft:
            case CharState_SwimWalkLeft:
            case CharState_SwimRunLeft:
            case CharState_WalkLeft:
                return osg::PI_2f;
            case CharState_RunRight:
            case CharState_SneakRight:
            case CharState_SwimWalkRight:
            case CharState_SwimRunRight:
            case CharState_WalkRight:
                return -osg::PI_2f;
            case CharState_RunForward:
            case CharState_SneakForward:
            case CharState_SwimRunForward:
            case CharState_SwimWalkForward:
            case CharState_WalkForward:
                return mAnimation->getLegsYawRadians();
            case CharState_RunBack:
            case CharState_SneakBack:
            case CharState_SwimWalkBack:
            case CharState_SwimRunBack:
            case CharState_WalkBack:
                return mAnimation->getLegsYawRadians() - osg::PIf;
            default:
                return 0.0f;
        }
    }

    void CharacterController::updateHeadTracking(float duration)
    {
        if (!mAnimation->hasNode("Bip01 Head"))
            return;

        float zAngleRadians = 0.f;
        float xAngleRadians = 0.f;

        if (!mHeadTrackTarget.isEmpty())
        {
            // Solve the gaze from the underlying pose. Feeding last frame's hit
            // recoil into the smoothed yaw pulls the head back against the blow.
            if (auto* actor = dynamic_cast<MWRender::ActorAnimation*>(mAnimation))
                actor->ActorAnimation::restoreTransientPose();
            const osg::Vec3f headPos = mAnimation->getNodeWorldTransform("Bip01 Head")->getTrans();

            osg::Vec3f direction;
            if (const MWRender::Animation* anim = MWBase::Environment::get().getWorld()->getAnimation(mHeadTrackTarget))
            {
                if (const std::optional<osg::Matrixf> targetHead = anim->getHeadWorldTransform())
                    direction = targetHead->getTrans() - headPos;
                else
                    // no head node to look at, fall back to look at center of collision box
                    direction = MWBase::Environment::get().getWorld()->aimToTarget(mPtr, mHeadTrackTarget, false);
            }
            direction.normalize();

            if (!mPtr.getRefData().getBaseNode())
                return;
            const osg::Vec3f actorDirection = mPtr.getRefData().getBaseNode()->getAttitude() * osg::Vec3f(0, 1, 0);

            zAngleRadians
                = std::atan2(actorDirection.x(), actorDirection.y()) - std::atan2(direction.x(), direction.y());
            zAngleRadians = static_cast<float>(
                Misc::normalizeAngle(zAngleRadians - mAnimation->getHeadYaw()) + mAnimation->getHeadYaw());
            zAngleRadians *= (1 - direction.z() * direction.z());
            xAngleRadians = std::asin(direction.z());
        }

        const float xLimit = osg::DegreesToRadians(40.f);
        const float zLimit = osg::DegreesToRadians(30.f);
        float zLimitOffset = mAnimation->getUpperBodyYawRadians();
        xAngleRadians = std::clamp(xAngleRadians, -xLimit, xLimit);
        zAngleRadians = std::clamp(zAngleRadians, -zLimit + zLimitOffset, zLimit + zLimitOffset);

        float factor = duration * 5;
        factor = std::min(factor, 1.f);
        xAngleRadians = (1.f - factor) * mAnimation->getHeadPitch() + factor * xAngleRadians;
        zAngleRadians = (1.f - factor) * mAnimation->getHeadYaw() + factor * zAngleRadians;

        mAnimation->setHeadPitch(xAngleRadians);
        mAnimation->setHeadYaw(zAngleRadians);
    }

    MWWorld::MovementDirectionFlags CharacterController::getSupportedMovementDirections() const
    {
        if (!mAnimation)
            return 0;
        using namespace std::string_view_literals;
        // There are fallbacks in the CharacterController::refreshMovementAnims for certain animations. Arrays below
        // represent them.
        constexpr std::array all = { ""sv };
        constexpr std::array walk = { "walk"sv };
        constexpr std::array swimWalk = { "swimwalk"sv, "walk"sv };
        constexpr std::array sneak = { "sneak"sv };
        constexpr std::array run = { "run"sv, "walk"sv };
        constexpr std::array swimRun = { "swimrun"sv, "run"sv, "walk"sv };
        constexpr std::array swim = { "swim"sv };
        switch (mMovementState)
        {
            case CharState_None:
            case CharState_SpecialIdle:
            case CharState_Idle:
            case CharState_IdleSwim:
            case CharState_IdleSneak:
                return mAnimation->getSupportedMovementDirections(all);
            case CharState_WalkForward:
            case CharState_WalkBack:
            case CharState_WalkLeft:
            case CharState_WalkRight:
                return mAnimation->getSupportedMovementDirections(walk);
            case CharState_SwimWalkForward:
            case CharState_SwimWalkBack:
            case CharState_SwimWalkLeft:
            case CharState_SwimWalkRight:
                return mAnimation->getSupportedMovementDirections(swimWalk);
            case CharState_RunForward:
            case CharState_RunBack:
            case CharState_RunLeft:
            case CharState_RunRight:
                return mAnimation->getSupportedMovementDirections(run);
            case CharState_SwimRunForward:
            case CharState_SwimRunBack:
            case CharState_SwimRunLeft:
            case CharState_SwimRunRight:
                return mAnimation->getSupportedMovementDirections(swimRun);
            case CharState_SneakForward:
            case CharState_SneakBack:
            case CharState_SneakLeft:
            case CharState_SneakRight:
                return mAnimation->getSupportedMovementDirections(sneak);
            case CharState_TurnLeft:
            case CharState_TurnRight:
                return mAnimation->getSupportedMovementDirections(all);
            case CharState_SwimTurnLeft:
            case CharState_SwimTurnRight:
                return mAnimation->getSupportedMovementDirections(swim);
            case CharState_Death1:
            case CharState_Death2:
            case CharState_Death3:
            case CharState_Death4:
            case CharState_Death5:
            case CharState_SwimDeath:
            case CharState_SwimDeathKnockDown:
            case CharState_SwimDeathKnockOut:
            case CharState_DeathKnockDown:
            case CharState_DeathKnockOut:
            case CharState_Hit:
            case CharState_SwimHit:
            case CharState_KnockDown:
            case CharState_KnockOut:
            case CharState_SwimKnockDown:
            case CharState_SwimKnockOut:
            case CharState_Block:
                return mAnimation->getSupportedMovementDirections(all);
        }
        return 0;
    }

}
