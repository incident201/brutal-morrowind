/*
 * OpenMW - The completely unofficial reimplementation of Morrowind
 *
 * This file (characterfinishers.cpp) is part of the OpenMW package.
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
#include "characterbrutalinternal.hpp"

#include "brutaloptions.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <limits>
#include <utility>

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/esm/records.hpp>
#include <components/misc/resourcehelpers.hpp>
#include <components/misc/rng.hpp>
#include <components/misc/strings/algorithm.hpp>
#include <components/settings/values.hpp>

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
#include "../mwworld/inventorystore.hpp"

#include "actorutil.hpp"
#include "combat.hpp"
#include "creaturestats.hpp"
#include "movement.hpp"
#include "npcstats.hpp"
#include "weapontype.hpp"

namespace MWMechanics::CharacterBrutal
{
    const std::string sGroundFinisher = "brutal_ground_finisher";
    const std::string sBackstabOut = "brutal_backstab_out";
    const std::string sImpaleSword = "brutal_impale_sword";
    const std::string sDaggerThrow = "brutal_dagger_throw";
}

namespace MWMechanics
{
    namespace
    {
        const std::string sBackstabIn = "brutal_backstab_in";
        const std::string sBackstabIdle = "brutal_backstab_idle";
        const std::string sBackstabCancel = "brutal_backstab_cancel";
        const std::string sBackstabVictim = "brutal_backstabbed";
        const std::string sDaggerThrowIn = "brutal_dagger_throw_in";
        const std::string sDaggerThrowIdle = "brutal_dagger_throw_idle";
        const std::string sDaggerThrowCancel = "brutal_dagger_throw_cancel";
        const std::string sDieImpaled = "brutal_die_impaled";
        const std::string sDieDaggersFront = "brutal_die_daggers_front";
        const std::string sDieDaggersBack = "brutal_die_daggers_back";

        bool isVictimBackFacing(const MWWorld::Ptr& player, const MWWorld::Ptr& victim, float minDot)
        {
            const auto& pPos = player.getRefData().getPosition();
            const auto& vPos = victim.getRefData().getPosition();
            osg::Vec2f toVictim(vPos.pos[0] - pPos.pos[0], vPos.pos[1] - pPos.pos[1]);
            if (toVictim.normalize() < 1e-3f)
                return false;
            const osg::Vec2f vFwd(std::sin(vPos.rot[2]), std::cos(vPos.rot[2]));
            return (vFwd * toVictim) >= minDot;
        }

        bool isFleeingLowHealthBackTarget(const MWWorld::Ptr& player, const MWWorld::Ptr& victim, bool maintain)
        {
            const auto& vStats = victim.getClass().getCreatureStats(victim);
            if (!vStats.getAiSequence().isInCombat(player))
                return false;
            const auto& health = vStats.getHealth();
            const float maxHp = health.getModified();
            if (maxHp <= 0.f)
                return false;
            const float threshold = std::max(0.30f, Settings::game().mBrutalNpcFleeHealthFraction.get());
            if (health.getCurrent() / maxHp > threshold)
                return false;
            if (!isVictimBackFacing(player, victim, maintain ? 0.f : 0.25f))
                return false;

            const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
            if (vStats.mBrutalAiFleeing || now < vStats.mBrutalFleeUntil)
                return true;

            // External Lua combat/AI mods (e.g. Mercy: CAO, Take Cover) manage retreat directly
            // while disabling native flee timers. Detect active away-from-player retreat motion
            // using the world-space movement intent captured before CharacterController clears mPosition.
            const auto* luaControls = MWBase::Environment::get().getLuaManager()->getActorControls(victim);
            if (luaControls && (luaControls->mBrutalExternalAiManaged || luaControls->mBrutalExternalAiSuppress))
            {
                const auto& pPos = player.getRefData().getPosition();
                const auto& vPos = victim.getRefData().getPosition();
                osg::Vec2f toVictim(vPos.pos[0] - pPos.pos[0], vPos.pos[1] - pPos.pos[1]);
                if (toVictim.normalize() > 1e-3f)
                {
                    const osg::Vec2f moveWorld(vStats.mBrutalLastMoveWorld.x(), vStats.mBrutalLastMoveWorld.y());
                    if ((moveWorld * toVictim) > 0.25f)
                        return true;
                }
            }
            return false;
        }

        osg::Vec3f daggerThrowAimPoint(const MWBase::World& world, const MWWorld::Ptr& victim, bool backHit)
        {
            osg::Vec3f fallback = victim.getRefData().getPosition().asVec3() + osg::Vec3f(0.f, 0.f, backHit ? 84.f : 96.f);
            if (const auto* vAnim = world.getAnimation(victim))
            {
                if (backHit)
                {
                    if (const auto spine2 = vAnim->getBoneWorldMatrix("Bip01 Spine2"))
                        return spine2->getTrans();
                    if (const auto spine1 = vAnim->getBoneWorldMatrix("Bip01 Spine1"))
                        return spine1->getTrans() + osg::Vec3f(0.f, 0.f, 8.f);
                }
                else
                {
                    if (const auto neck = vAnim->getBoneWorldMatrix("Bip01 Neck"))
                        return neck->getTrans() - osg::Vec3f(0.f, 0.f, 2.f);
                    if (const auto spine2 = vAnim->getBoneWorldMatrix("Bip01 Spine2"))
                        return spine2->getTrans() + osg::Vec3f(0.f, 0.f, 6.f);
                }
            }
            return fallback;
        }

        float backstabBlend(float fraction)
        {
            const float t = std::clamp(fraction, 0.f, 1.f);
            return t * t * (3.f - 2.f * t);
        }

        bool backstabPathClear(const MWBase::World& world, const osg::Vec3f& from, const osg::Vec3f& to,
            const osg::Vec3f& extent, int mask = CharacterBrutal::sBackstabObstruction)
        {
            if ((from - to).length2() < .01f)
                return true;
            const auto* rays = world.getRayCasting();
            const float radius = std::min(extent.x(), extent.y()) * .85f;
            for (float height : { extent.z() * .65f, extent.z() * 1.55f })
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
            const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();
            const osg::Vec3f from = victim.getRefData().getPosition().asVec3();
            const osg::Vec3f extent = world.getHalfExtents(victim);
            // The paired clip brings the bodies inside ordinary movement range.
            // Those larger collision hulls would leave the wrist beyond the neck.
            const auto* rays = world.getRayCasting();
            const osg::Vec3f side(forward.y(), -forward.x(), 0.f);
            const float probeTop = std::max(playerPos.z(), from.z()) + 32.f;
            const float probeBottom = std::min(playerPos.z(), from.z()) - 40.f;

            auto probe = [&](float separation) -> std::optional<osg::Vec3f> {
                osg::Vec3f to = playerPos + forward * separation;
                to.z() = playerPos.z();
                for (float lateral : { 0.f, -.6f, .6f })
                {
                    const osg::Vec3f foot = to + side * (extent.x() * lateral);
                    const auto ground = rays->castRay(osg::Vec3f(foot.x(), foot.y(), probeTop),
                        osg::Vec3f(foot.x(), foot.y(), probeBottom), CharacterBrutal::sFinisherGround);
                    if (!ground.mHit || ground.mHitNormal.z() < .55f)
                        return std::nullopt;
                    if (lateral == 0.f)
                        to.z() = ground.mHitPos.z() + 1.f;
                }
                if (std::abs(to.z() - playerPos.z()) > 36.f)
                    return std::nullopt;
                return backstabPathClear(world, from, to, extent) ? std::optional(to) : std::nullopt;
            };

            for (float separation : { 42.f, 48.f, 36.f, 56.f })
            {
                if (auto placed = probe(separation))
                    return placed;
            }
            return std::nullopt;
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
                        foot - osg::Vec3f(0.f, 0.f, 28.f), CharacterBrutal::sFinisherGround);
                    if (!ground.mHit || ground.mHitNormal.z() < .58f)
                        return std::nullopt;
                    if (lateral == 0.f)
                        candidate.z() = ground.mHitPos.z() + 1.f;
                }
                if (!backstabPathClear(world, from, candidate, extent, CharacterBrutal::sFinisherGround))
                    return std::nullopt;
                if (!backstabPathClear(world, playerPos, candidate, extent * .55f, CharacterBrutal::sFinisherGround))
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
                        foot - osg::Vec3f(0.f, 0.f, 28.f), CharacterBrutal::sFinisherGround);
                    if (!ground.mHit || ground.mHitNormal.z() < .58f)
                    {
                        groundOk = false;
                        break;
                    }
                    if (lateral == 0.f)
                        nudged.z() = ground.mHitPos.z() + 1.f;
                }
                if (groundOk && backstabPathClear(world, from, nudged, extent, CharacterBrutal::sFinisherGround))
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

        osg::Matrixf makeFlyingDaggerMatrix(const osg::Vec3f& pos, const osg::Vec3f& dir, float tumbleAngle, bool backward)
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
            // Tumble end-over-end around lateral X so the spinning dagger arrives point-first.
            return osg::Matrixf::rotate(tumbleAngle, osg::X_AXIS) * basis * osg::Matrixf::translate(pos);
        }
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
        if (!groundedRagdoll)
        {
            // Recovering from a living ragdoll clears the knockdown flag before
            // the stand-up clip starts. The torso test below decides when the
            // NPC is actually upright. The victim controller pauses either pose.
            const auto* animation = world->getAnimation(target);
            const bool gettingUp = animation && (animation->isPlaying("brutal_standup_front")
                || animation->isPlaying("brutal_standup_back"));
            if ((!stats.getKnockedDown() && !gettingUp) || !world->isOnGround(target) || world->isSwimming(target))
                return std::nullopt;
        }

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
        // Measure against the ragdoll's actual chest. Its standing actor bounds can be
        // several feet away when a kick moves the body.
        const osg::Vec2f horizontal(torso.x() - playerPose.pos[0], torso.y() - playerPose.pos[1]);
        const osg::Vec2f forward(std::sin(playerPose.rot[2]), std::cos(playerPose.rot[2]));
        const float distance = std::min(reach + playerBounds.y(), playerBounds.z() * 1.65f)
            + (lockedTarget ? playerBounds.y() : 0.f);
        // Looking down, the player may be straddling the chest. Allow the
        // overlap of the player's feet, without selecting a victim behind them.
        const bool underfoot = horizontal.length2() <= playerBounds.y() * playerBounds.y();
        if ((!lockedTarget && !underfoot && horizontal * forward < 0.f) || horizontal.length2() > distance * distance
            || torso.z() > origin.z() || torso.z() < playerPose.pos[2] - playerBounds.z())
            return std::nullopt;

        // A vertical hit refines the entry point, but a shield on the chest
        // or a low ceiling above it must not veto an otherwise clear strike.
        MWPhysics::RayCastingResult surface;
        const bool onBody = world->castRenderingRay(surface, torso + osg::Vec3f(0, 0, 44.f), torso,
            true, false, false, {}, true) && surface.mHitObject == target;
        const osg::Vec3f contact = onBody ? surface.mHitPos : torso;

        // Only actual cover or an intervening actor blocks the strike. Loose
        // items also occupy WORLD, including weapons that have come to rest.
        std::vector<MWWorld::ConstPtr> ignored{ mPtr, target };
        const auto* rays = world->getRayCasting();
        for (;;)
        {
            const auto hit = rays->castRay(origin, contact, ignored, {},
                MWPhysics::CollisionMask_Default | MWPhysics::Layers::DYNAMIC_WORLD);
            if (!hit.mHit)
                return contact;
            const auto& object = hit.mHitObject;
            const bool movableLight = !object.isEmpty() && object.getType() == ESM::REC_LIGH
                && world->canHoldObject(object);
            if (object.isEmpty() || (!object.getClass().isItem(object) && !movableLight))
                return std::nullopt;
            ignored.push_back(object);
        }
    }

    bool CharacterController::startGroundFinisher()
    {
        if (mGroundFinisher || !canPlayGroundFinisher() || !mAnimation->hasAnimation(CharacterBrutal::sGroundFinisher))
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        const auto& playerPose = mPtr.getRefData().getPosition();
        const osg::Vec3f origin = playerPose.asVec3();
        const float searchRadius = getMeleeWeaponReach(mPtr, mWeapon) * 2.f
            + MWBase::Environment::get().getWorld()->getHalfExtents(mPtr, true).z() * 2.f;
        std::vector<MWWorld::Ptr> actors;
        MWBase::Environment::get().getMechanicsManager()->getActorsInRange(origin, searchRadius, actors);
        // Ground finishers have their own dedicated execution strike rather than a directional swing,
        // so predict lethality using the weapon's strongest attack type.
        const auto& weaponData = mWeapon.get<ESM::Weapon>()->mBase->mData;
        int attackType = ESM::Weapon::AT_Chop;
        unsigned char bestMax = weaponData.mChop[1];
        if (weaponData.mSlash[1] > bestMax)
        {
            bestMax = weaponData.mSlash[1];
            attackType = ESM::Weapon::AT_Slash;
        }
        if (weaponData.mThrust[1] > bestMax)
            attackType = ESM::Weapon::AT_Thrust;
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
        playBlendedAnimation(CharacterBrutal::sGroundFinisher, Priority_Knockdown, MWRender::BlendMask_All,
            true, 1.f, "start", "stop", 0.f, 0);
        if (auto* npc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
        {
            mGroundFinisher->mStrikeOffset = npc->groundFinisherStrikeOffset(CharacterBrutal::sGroundFinisher, strikePitch);
            mGroundFinisher->mAuthoredDrop = npc->groundFinisherCameraDrop(
                CharacterBrutal::sGroundFinisher, mAnimation->getTextKeyTime(CharacterBrutal::sGroundFinisher + ": hit"));
            mGroundFinisher->mLowering = mGroundFinisher->mAuthoredDrop;
        }
        return true;
    }

    bool CharacterController::updateGroundFinisher()
    {
        if (!mGroundFinisher)
            return false;
        if (!canPlayGroundFinisher() || mGroundFinisher->mWeapon.ptrOrEmpty() != mWeapon
            || !mAnimation->isPlaying(CharacterBrutal::sGroundFinisher))
        {
            cancelGroundFinisher();
            return false;
        }
        auto& finisher = *mGroundFinisher;
        const auto& victim = finisher.mVictim.ptrOrEmpty();
        const auto world = MWBase::Environment::get().getWorld();
        const auto& playerPose = mPtr.getRefData().getPosition();
        const float time = mAnimation->getCurrentTime(CharacterBrutal::sGroundFinisher);
        const float hit = mAnimation->getTextKeyTime(CharacterBrutal::sGroundFinisher + ": hit");
        const float returning = mAnimation->getTextKeyTime(CharacterBrutal::sGroundFinisher + ": return start");
        const float end = mAnimation->getTextKeyTime(CharacterBrutal::sGroundFinisher + ": stop");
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
            // The yaw of an almost vertical target is unstable. Do not whip
            // the camera sideways as the chest rolls underneath the player.
            if (reach > world->getHalfExtents(mPtr, true).y())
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
                = authoredDrop > 1.f ? npc->groundFinisherCameraDrop(CharacterBrutal::sGroundFinisher, time) / authoredDrop : 0.f;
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
            mAnimation->disable(CharacterBrutal::sGroundFinisher);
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
            mPtr.getClass().hit(mPtr, 1.f, -1.f, mGroundFinisher->mAttackType, victim, *contact, true, -1, true);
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
            || !mAnimation->hasAnimation(sBackstabCancel) || !mAnimation->hasAnimation(CharacterBrutal::sBackstabOut))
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

    bool CharacterController::isBackstabVictimEligible(const MWWorld::Ptr& target) const
    {
        if (target.isEmpty() || !target.isInCell() || !target.getRefData().isEnabled()
            || !target.getClass().isActor() || target == mPtr)
            return false;
        const auto& stats = target.getClass().getCreatureStats(target);
        const bool isWerewolf = target.getClass().isNpc() && target.getClass().getNpcStats(target).isWerewolf();
        if (stats.isDead() || stats.getHealth().getCurrent() <= 0.f || isWerewolf
            || stats.getKnockedDown() || stats.inPairedAnimation() || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            || stats.mBrutalBackstabVictim || stats.mBrutalAdrenalineFinisherVictim)
            return false;
        if (!isTargetUnawareOfAttacker(mPtr, target, true))
            return false;

        const auto world = MWBase::Environment::get().getWorld();
        const auto* animation = world->getAnimation(target);
        if (!animation || !animation->hasAnimation(sBackstabVictim) || !animation->getBoneWorldMatrix("Bip01 Neck")
            || !world->isOnGround(target) || world->isSwimming(target) || world->isFlying(target)
            || world->isNpcGroundedRagdoll(target))
            return false;
        return true;
    }

    bool CharacterController::isValidBackstabTarget(const MWWorld::Ptr& target, bool maintain) const
    {
        if (target.isEmpty() || !target.isInCell() || !target.getRefData().isEnabled()
            || !target.getClass().isActor() || target == mPtr)
            return false;

        const auto& playerPosData = mPtr.getRefData().getPosition();
        const auto& targetPosData = target.getRefData().getPosition();
        const osg::Vec3f playerPos = playerPosData.asVec3();
        const osg::Vec3f targetPos = targetPosData.asVec3();
        const osg::Vec3f delta = targetPos - playerPos;
        if (std::abs(delta.z()) > (maintain ? 58.f : 48.f))
            return false;

        const float maxDist = maintain ? 170.f : 115.f;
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

        if (!isBackstabVictimEligible(target))
            return false;

        const auto world = MWBase::Environment::get().getWorld();
        const auto [origin, aim] = getMeleeAim(mPtr);
        const osg::Vec3f torso = getMeleeTorsoPosition(target);
        osg::Vec3f towardTorso = torso - origin;
        if (towardTorso.normalize() > .01f && aim * towardTorso < aimCos)
            return false;
        if (world->getRayCasting()->castRay(origin, torso, { mPtr, target }, {},
                CharacterBrutal::sBackstabObstruction | MWPhysics::Layers::ACTOR).mHit)
            return false;

        return true;
    }

    MWWorld::Ptr CharacterController::findBackstabTarget(bool maintain) const
    {
        if (!canPlayBackstab(false))
            return MWWorld::Ptr();
        const osg::Vec3f origin = mPtr.getRefData().getPosition().asVec3();
        const float searchRadius = maintain ? 180.f : 125.f;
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
        if (victim.isEmpty() || !canPlayBackstab(true) || !isBackstabVictimEligible(victim))
        {
            cancelBackstab(true);
            return false;
        }
        const auto world = MWBase::Environment::get().getWorld();
        auto* victimAnim = world->getAnimation(victim);
        const auto& playerPosition = mPtr.getRefData().getPosition();
        const auto& victimPosition = victim.getRefData().getPosition();
        osg::Vec3f forward = victimPosition.asVec3() - playerPosition.asVec3();
        forward.z() = 0.f;
        if (forward.normalize() < .01f || !victimAnim)
        {
            cancelBackstab(true);
            return false;
        }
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
        {
            cancelBackstab(true);
            return false;
        }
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
            mBackstab.mEyeLift = std::clamp(towardNeck.z() - 2.f, -16.f, 32.f);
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
            playBlendedAnimation(CharacterBrutal::sBackstabOut, Priority_Knockdown, MWRender::BlendMask_All,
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
            mAnimation->disable(CharacterBrutal::sBackstabOut);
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
        if (victim.isEmpty() || !victim.getClass().isActor())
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
                if (victim.getClass().isNpc())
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
                else
                {
                    const ESM::RefId hitSound = victim.getClass().getSoundIdFromSndGen(victim, "scream");
                    if (!hitSound.empty())
                        sndMgr->playSound3D(victim, hitSound, 1.f, 1.f, MWSound::Type::Voice);
                }
            }
        }

        osg::Vec3f outward = mPtr.getRefData().getPosition().asVec3() - victim.getRefData().getPosition().asVec3();
        outward.z() = 0.f;
        if (outward.normalize() < 1e-3f)
            outward = osg::Vec3f(0.f, 0.f, 1.f);
        auto* playerNpc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation);
        const osg::Vec3f contact = backstabContact(victim, playerNpc, step, outward);
        const int bloodType = victim.getClass().isNpc()
            ? victim.get<ESM::NPC>()->mBase->mBloodType
            : (victim.getType() == ESM::Creature::sRecordId ? victim.get<ESM::Creature>()->mBase->mBloodType : 0);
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
        if (victim.isEmpty() || !victim.getClass().isActor())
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
        if (!mPtr.getClass().isActor() || mPtr == getPlayer())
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
        cancelNpcAttackWindup();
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
                || !mAnimation->isPlaying(CharacterBrutal::sBackstabOut))
            {
                cancelBackstab(false);
                mBrutalComboRelease = true;
                return false;
            }
            const auto world = MWBase::Environment::get().getWorld();
            const auto& position = mPtr.getRefData().getPosition();
            const float time = mAnimation->getCurrentTime(CharacterBrutal::sBackstabOut);
            const float align = mAnimation->getTextKeyTime(CharacterBrutal::sBackstabOut + ": align");
            const float release = mAnimation->getTextKeyTime(CharacterBrutal::sBackstabOut + ": release");
            const float placed = backstabBlend((time - align) / .14f);
            const float raised = backstabBlend((time - .10f) / .27f);
            const float recovered = backstabBlend((time - release) / .34f);
            playerStats.mBrutalBackstabEyeLift = mBackstab.mEyeLift * raised * (1.f - recovered);
            MWWorld::Ptr victim = mBackstab.mVictim.ptrOrEmpty();
            if (!mBackstab.mReleased)
            {
                if (victim.isEmpty() || !victim.isInCell() || !victim.getRefData().isEnabled()
                    || victim.getClass().getCreatureStats(victim).isDead()
                    || (position.asVec3() - mBackstab.mPlayerOrigin).length2() > 14.f * 14.f)
                {
                    cancelBackstab(false);
                    return false;
                }
                const osg::Vec3f victimPos = victim.getRefData().getPosition().asVec3();
                const osg::Vec3f next = mBackstab.mVictimOrigin
                    + (mBackstab.mVictimGoal - mBackstab.mVictimOrigin) * placed;
                if (placed > 0.f && (next - victimPos).length2() > .04f)
                {
                    if (!backstabPathClear(*world, victimPos, next, world->getHalfExtents(victim)))
                    {
                        cancelBackstab(false);
                        return false;
                    }
                    victim = world->moveObject(victim, next, true, false);
                }
                const float yaw = mBackstab.mVictimYaw
                    + std::remainder(mBackstab.mPairYaw - mBackstab.mVictimYaw, 2.f * osg::PIf) * placed;
                if (std::abs(std::remainder(yaw - victim.getRefData().getPosition().rot[2], 2.f * osg::PIf)) > .001f)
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
            if (mUpperBodyState != UpperBodyState::WeaponEquipped)
            {
                cancelBackstab(true);
                return false;
            }
            const MWWorld::Ptr locked = mBackstab.mVictim.ptrOrEmpty();
            MWWorld::Ptr target = (!locked.isEmpty() && canPlayBackstab(false) && isValidBackstabTarget(locked, true))
                ? locked
                : findBackstabTarget(true);
            if (target.isEmpty())
            {
                // Grace relaxes geometry/alignment only; mandatory victim safety checks remain strict (H4).
                const bool canGrace = canPlayBackstab(false) && isBackstabVictimEligible(locked);
                bool withinGraceArc = false;
                if (canGrace)
                {
                    const auto& pPos = mPtr.getRefData().getPosition();
                    const auto& tPos = locked.getRefData().getPosition();
                    const osg::Vec3f delta = tPos.asVec3() - pPos.asVec3();
                    osg::Vec2f flat(delta.x(), delta.y());
                    const float dist = flat.length();
                    const osg::Vec2f pFwd(std::sin(pPos.rot[2]), std::cos(pPos.rot[2]));
                    const osg::Vec2f tFwd(std::sin(tPos.rot[2]), std::cos(tPos.rot[2]));
                    const osg::Vec2f dir = dist > 1e-3f ? flat / dist : osg::Vec2f();
                    withinGraceArc = dist > 1e-3f && dist <= 190.f && std::abs(delta.z()) <= 64.f
                        && (pFwd * dir) >= 0.35f && (tFwd * dir) >= 0.55f
                        && !MWBase::Environment::get().getWorld()->getRayCasting()->castRay(
                               getMeleeAim(mPtr).first, getMeleeTorsoPosition(locked), { mPtr, locked }, {},
                               CharacterBrutal::sBackstabObstruction | MWPhysics::Layers::ACTOR)
                               .mHit;
                }
                if (withinGraceArc)
                {
                    mBackstab.mAttackQueued |= getAttackingOrSpell();
                    if (mBackstab.mAttackQueued)
                        return startBackstabExecution(locked);
                    mBackstab.mLossGrace += MWBase::Environment::get().getFrameDuration();
                    if (mBackstab.mLossGrace < 0.22f)
                    {
                        syncStats();
                        return false;
                    }
                }
                cancelBackstab(true);
                return false;
            }
            mBackstab.mLossGrace = 0.f;
            mBackstab.mVictim = MWWorld::SafePtr(target);
            mBackstab.mAttackQueued |= getAttackingOrSpell();
            if (mBackstab.mAttackQueued)
                return startBackstabExecution(target);
            if (mBackstab.mPhase == BrutalBackstabPhase::Entering)
            {
                if (mAnimation->isPlaying(sBackstabIn))
                {
                    syncStats();
                    return false;
                }
                mBackstab.mPhase = BrutalBackstabPhase::Ready;
                MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
                mAnimation->disable(sBackstabIn);
                playBlendedAnimation(sBackstabIdle, Priority_Weapon, MWRender::BlendMask_All,
                    false, 1.f, "start", "stop", 0.f, std::numeric_limits<uint32_t>::max(), true);
            }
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

    bool CharacterController::canEnterDaggerThrowStance(bool* outHasAdrenaline) const
    {
        if (outHasAdrenaline)
            *outHasAdrenaline = false;
        const auto& settings = Settings::game();
        if (mPtr != getPlayer() || !settings.mBrutalEnabled || !brutalDmFirstPerson() || !mAnimation
            || (mPtr.getClass().isNpc() && mPtr.getClass().getNpcStats(mPtr).isWerewolf())
            || mWeapon.isEmpty() || mWeapon.getType() != ESM::Weapon::sRecordId
            || mWeaponTypeId != ESM::WeaponType::ShortBladeOneHand || !hasBrutalOffhandDagger())
            return false;
        if (!mAnimation->hasAnimation(CharacterBrutal::sDaggerThrow)
            || !mAnimation->hasAnimation(sDaggerThrowIn)
            || !mAnimation->hasAnimation(sDaggerThrowIdle)
            || !mAnimation->hasAnimation(sDaggerThrowCancel))
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (!world->isFirstPerson() || !world->isOnGround(mPtr) || world->isSwimming(mPtr) || world->isFlying(mPtr)
            || stats.isDead() || stats.isParalyzed() || stats.getKnockedDown() || stats.getHitRecovery()
            || stats.inPairedAnimation() || stats.mBrutalCarryingObject || stats.mBrutalBlockRequested
            || stats.mBrutalSlidePhase || stats.mBrutalSlideAttack || mGroundFinisher
            || mBackstab.mPhase != BrutalBackstabPhase::None
            || mAdrenalineFinisher.mKind != BrutalAdrenalineFinisherKind::None
            || isScriptedAnimPlaying() || stats.wasTeleported()
            || stats.getDrawState() != DrawState::Weapon
            || isBrutalPlayerKicking() || isBrutalComboActive() || isBrutalShieldBlocking())
            return false;
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto right = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (right == inventory.end() || *right != mWeapon || left == inventory.end())
            return false;
        if (outHasAdrenaline)
            *outHasAdrenaline = !stats.mPowerStrike.token.empty() && stats.mPowerStrike.weapon.ptrOrEmpty() == mWeapon;
        return true;
    }

    bool CharacterController::isDaggerThrowVictimEligible(
        const MWWorld::Ptr& victim, bool hasAdrenaline, bool maintain, bool* outFleeBack) const
    {
        if (outFleeBack)
            *outFleeBack = false;
        if (victim.isEmpty() || !victim.isInCell() || !victim.getRefData().isEnabled()
            || !victim.getClass().isNpc() || victim == mPtr)
            return false;
        const auto& vStats = victim.getClass().getCreatureStats(victim);
        const auto& vNpcStats = victim.getClass().getNpcStats(victim);
        if (vStats.isDead() || vStats.getHealth().getCurrent() <= 0.f || vNpcStats.isWerewolf()
            || vStats.getKnockedDown() || vStats.inPairedAnimation()
            || !vStats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty()
            || vStats.mBrutalBackstabVictim || vStats.mBrutalGroundFinisherVictim
            || vStats.mBrutalAdrenalineFinisherVictim || vStats.mWristWound.active())
            return false;
        const auto world = MWBase::Environment::get().getWorld();
        const auto* vAnim = world->getAnimation(victim);
        if (!vAnim || (!vAnim->hasAnimation(sDieDaggersFront) && !vAnim->hasAnimation(sDieDaggersBack))
            || !world->isOnGround(victim) || world->isSwimming(victim) || world->isFlying(victim)
            || world->isNpcGroundedRagdoll(victim))
            return false;
        const bool fleeBack = isFleeingLowHealthBackTarget(mPtr, victim, maintain);
        if (outFleeBack)
            *outFleeBack = fleeBack;
        return hasAdrenaline || fleeBack;
    }

    MWWorld::Ptr CharacterController::findDaggerThrowTarget(
        bool maintain, bool hasAdrenaline, const MWWorld::Ptr& preferred, bool* outFleeBack) const
    {
        if (outFleeBack)
            *outFleeBack = false;
        const auto world = MWBase::Environment::get().getWorld();
        const auto [eyeOrigin, aimDir] = getMeleeAim(mPtr);
        const osg::Vec3f playerPos = mPtr.getRefData().getPosition().asVec3();
        // Dark Messiah viable throw window with entry/exit hysteresis so slight motion does not flicker.
        const float minDist = maintain ? 92.f : 110.f;
        const float maxDist = maintain ? 960.f : 850.f;
        const float maxDeltaZ = maintain ? 270.f : 240.f;
        const float lateralScale = maintain ? 1.45f : 1.15f;
        const float lateralPad = maintain ? 12.f : 6.f;
        const float minAlignCos = maintain ? .968f : .985f;

        MWPhysics::RayCastingResult directHit;
        const std::array<MWWorld::Ptr, 1> ignorePlayer{ mPtr };
        const bool hasDirectHit = world->castRenderingRay(
            directHit, eyeOrigin, eyeOrigin + aimDir * (maxDist + 24.f), true, false, false, ignorePlayer, true, true);

        std::vector<MWWorld::Ptr> actors;
        MWBase::Environment::get().getMechanicsManager()->getActorsInRange(playerPos, maxDist + 24.f, actors);

        MWWorld::Ptr best;
        bool bestFleeBack = false;
        float bestScore = -1e9f;

        for (const auto& actor : actors)
        {
            bool actorFleeBack = false;
            if (!isDaggerThrowVictimEligible(actor, hasAdrenaline, maintain, &actorFleeBack))
                continue;
            const auto* vAnim = world->getAnimation(actor);

            const osg::Vec3f vPos = actor.getRefData().getPosition().asVec3();
            const osg::Vec3f delta = vPos - playerPos;
            if (std::abs(delta.z()) > maxDeltaZ)
                continue;
            const float dist = std::hypot(delta.x(), delta.y());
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
                if (lateral > extent.x() * lateralScale + lateralPad)
                    continue;
                osg::Vec3f toSample = samplePoint - eyeOrigin;
                if (toSample.normalize() < 1e-3f)
                    continue;
                alignCos = aimDir * toSample;
                if (alignCos < minAlignCos)
                    continue;
            }

            const float zFrac = (samplePoint.z() - feetZ) / height;
            if (zFrac < .15f || zFrac > 1.12f)
                continue;

            const bool backAim = actorFleeBack || isVictimBackFacing(mPtr, actor, 0.f);
            const osg::Vec3f aimPos = daggerThrowAimPoint(*world, actor, backAim);
            if (world->getRayCasting()->castRay(eyeOrigin, aimPos, { mPtr, actor }, {},
                    CharacterBrutal::sFinisherGround | MWPhysics::Layers::ACTOR).mHit)
                continue;

            const float score = (exactMeshHit ? 10.f : 0.f)
                + (actor == preferred ? 1.5f : 0.f)
                + alignCos * 4.f - dist * .002f;
            if (score > bestScore)
            {
                bestScore = score;
                best = actor;
                bestFleeBack = actorFleeBack;
            }
        }
        if (outFleeBack)
            *outFleeBack = bestFleeBack;
        return best;
    }

    void CharacterController::cancelDaggerThrowStance(bool playCancelAnim, bool resumeChargedHold)
    {
        if (mDaggerThrowStance.mPhase == BrutalDaggerThrowPhase::None)
            return;
        if (playCancelAnim && mAnimation && mDaggerThrowStance.mPhase != BrutalDaggerThrowPhase::Canceling
            && mAnimation->hasAnimation(sDaggerThrowCancel))
        {
            MWRender::Animation::AnimPriority priority(Priority_Weapon);
            priority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;
            MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
            mAnimation->disable(sDaggerThrowIn);
            mAnimation->disable(sDaggerThrowIdle);
            playBlendedAnimation(sDaggerThrowCancel, priority, MWRender::BlendMask_All, true, 1.f,
                "start", "stop", 0.f, 0);
            mDaggerThrowStance.mPhase = BrutalDaggerThrowPhase::Canceling;
            mDaggerThrowStance.mTarget = {};
            mDaggerThrowStance.mLossGrace = 0.f;
            mDaggerThrowStance.mThrowQueued = false;
            return;
        }
        if (mAnimation)
        {
            mAnimation->disable(sDaggerThrowIn);
            mAnimation->disable(sDaggerThrowIdle);
            mAnimation->disable(sDaggerThrowCancel);
        }
        mDaggerThrowStance = {};
        if (resumeChargedHold && getAttackingOrSpell() && !mCurrentWeapon.empty())
            startBrutalChargedHold();
    }

    bool CharacterController::updateDaggerThrowStance(float duration)
    {
        if (mPtr != getPlayer())
            return false;

        const auto world = MWBase::Environment::get().getWorld();
        MWRender::Animation::AnimPriority stancePriority(Priority_Weapon);
        stancePriority[MWRender::BoneGroup_LowerBody] = Priority_WeaponLowerBody;

        if (mDaggerThrowStance.mPhase != BrutalDaggerThrowPhase::None)
        {
            const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            // Jumping immediately supersedes throw stance with the airborne falling attack when available.
            if (!world->isOnGround(mPtr))
            {
                const bool holding = getAttackingOrSpell();
                const bool canFallAttack = Settings::game().mDarkMessiahComboAttacks
                    && mAnimation->hasAnimation("brutal_fallattack") && !mBrutalComboRelease;
                cancelDaggerThrowStance(false, holding && !canFallAttack);
                if (holding && canFallAttack)
                {
                    mUpperBodyState = UpperBodyState::AttackWindUp;
                    mBrutalChargedHold = true;
                }
                else if (!holding)
                {
                    mUpperBodyState = UpperBodyState::WeaponEquipped;
                    mBrutalChargedHold = false;
                }
                return false;
            }
            bool hasAdrenaline = false;
            if (!canEnterDaggerThrowStance(&hasAdrenaline) || mDaggerThrowStance.mWeapon.ptrOrEmpty() != mWeapon)
            {
                const bool canResumeHold = getAttackingOrSpell() && !stats.mBrutalBlockRequested
                    && !stats.isDead() && !stats.isParalyzed() && !stats.getKnockedDown() && !stats.getHitRecovery()
                    && !isScriptedAnimPlaying() && stats.getDrawState() == DrawState::Weapon
                    && mDaggerThrowStance.mWeapon.ptrOrEmpty() == mWeapon;
                cancelDaggerThrowStance(false, canResumeHold);
                if (!canResumeHold)
                {
                    mUpperBodyState = UpperBodyState::WeaponEquipped;
                    mBrutalChargedHold = false;
                }
                return false;
            }
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            if (left == inv.end() || mDaggerThrowStance.mOffhandWeapon.ptrOrEmpty() != *left)
            {
                cancelDaggerThrowStance(false, false);
                mUpperBodyState = UpperBodyState::WeaponEquipped;
                mBrutalChargedHold = false;
                return false;
            }

            if (mDaggerThrowStance.mPhase == BrutalDaggerThrowPhase::Canceling)
            {
                if (!getAttackingOrSpell())
                {
                    cancelDaggerThrowStance(false, false);
                    startBrutalChargedHold();
                    return false;
                }
                if (!mAnimation->isPlaying(sDaggerThrowCancel))
                {
                    cancelDaggerThrowStance(false, true);
                    return true;
                }
                return true;
            }

            const MWWorld::Ptr preferred = mDaggerThrowStance.mTarget.ptrOrEmpty();
            bool targetFleeBack = false;
            const MWWorld::Ptr target = findDaggerThrowTarget(true, hasAdrenaline, preferred, &targetFleeBack);
            auto validLaunchTarget = [&](bool& outUsesAdrenaline) -> MWWorld::Ptr {
                if (!target.isEmpty())
                {
                    // Preserve full adrenaline when finishing a fleeing low-HP enemy from behind.
                    outUsesAdrenaline = !targetFleeBack && hasAdrenaline;
                    return target;
                }
                bool prefFleeBack = false;
                if (!isDaggerThrowVictimEligible(preferred, hasAdrenaline, true, &prefFleeBack))
                    return MWWorld::Ptr();
                if (mPtr.getCell() != preferred.getCell()
                    && !(mPtr.getCell() && preferred.getCell() && mPtr.getCell()->isExterior()
                        && preferred.getCell()->isExterior()
                        && mPtr.getCell()->getCell()->getWorldSpace() == preferred.getCell()->getCell()->getWorldSpace()))
                    return MWWorld::Ptr();
                const osg::Vec3f delta = preferred.getRefData().getPosition().asVec3()
                    - mPtr.getRefData().getPosition().asVec3();
                const float dist = std::hypot(delta.x(), delta.y());
                if (dist < 92.f || dist > 960.f || std::abs(delta.z()) > 270.f)
                    return MWWorld::Ptr();
                const auto [eyeOrigin, aimDir] = getMeleeAim(mPtr);
                const bool backAim = prefFleeBack || isVictimBackFacing(mPtr, preferred, 0.f);
                const osg::Vec3f aimPos = daggerThrowAimPoint(*world, preferred, backAim);
                osg::Vec3f toAim = aimPos - eyeOrigin;
                if (toAim.normalize() < 1e-3f || (toAim * aimDir) < .92f)
                    return MWWorld::Ptr();
                if (world->getRayCasting()->castRay(eyeOrigin, aimPos, { mPtr, preferred }, {},
                        CharacterBrutal::sFinisherGround | MWPhysics::Layers::ACTOR).mHit)
                    return MWWorld::Ptr();
                outUsesAdrenaline = !prefFleeBack && hasAdrenaline;
                return preferred;
            };

            if (mDaggerThrowStance.mPhase == BrutalDaggerThrowPhase::Entering)
            {
                if (!getAttackingOrSpell() && !mDaggerThrowStance.mThrowQueued)
                {
                    const bool allowAdrenaline = mDaggerThrowStance.mUsesAdrenaline;
                    bool launchAdrenaline = false;
                    if (!validLaunchTarget(launchAdrenaline).isEmpty() && (allowAdrenaline || !launchAdrenaline))
                    {
                        mDaggerThrowStance.mThrowQueued = true;
                        mDaggerThrowStance.mUsesAdrenaline = launchAdrenaline;
                    }
                    else
                    {
                        cancelDaggerThrowStance(false, false);
                        startBrutalChargedHold();
                        return false;
                    }
                }
                if (!mDaggerThrowStance.mThrowQueued)
                {
                    if (!target.isEmpty())
                    {
                        mDaggerThrowStance.mTarget = MWWorld::SafePtr(target);
                        mDaggerThrowStance.mUsesAdrenaline = !targetFleeBack && hasAdrenaline;
                        mDaggerThrowStance.mLossGrace = 0.f;
                    }
                    else
                    {
                        mDaggerThrowStance.mLossGrace += std::max(duration, 0.f);
                        if (mDaggerThrowStance.mLossGrace >= .16f)
                        {
                            cancelDaggerThrowStance(true, false);
                            return true;
                        }
                    }
                }
                const bool playingIn = mAnimation->isPlaying(sDaggerThrowIn);
                const float inTime = playingIn ? mAnimation->getCurrentTime(sDaggerThrowIn) : 1.f;
                // Wait until the hand has flipped and caught the blade point (~0.36s) before firing a queued throw.
                if (!playingIn || (mDaggerThrowStance.mThrowQueued && inTime >= .36f))
                {
                    if (mDaggerThrowStance.mThrowQueued)
                    {
                        const bool allowAdrenaline = mDaggerThrowStance.mUsesAdrenaline;
                        bool launchAdrenaline = false;
                        const MWWorld::Ptr launchTarget = validLaunchTarget(launchAdrenaline);
                        cancelDaggerThrowStance(false, false);
                        if (!launchTarget.isEmpty() && (allowAdrenaline || !launchAdrenaline)
                            && startAdrenalineDaggerThrow(launchTarget, launchAdrenaline))
                            return true;
                        startBrutalChargedHold();
                        return false;
                    }
                    mDaggerThrowStance.mPhase = BrutalDaggerThrowPhase::Ready;
                    MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
                    mAnimation->disable(sDaggerThrowIn);
                    playBlendedAnimation(sDaggerThrowIdle, stancePriority, MWRender::BlendMask_All, false, 1.f,
                        "loop start", "loop stop", 0.f, std::numeric_limits<uint32_t>::max(), true);
                }
                return true;
            }

            // Phase::Ready
            if (!getAttackingOrSpell())
            {
                const bool allowAdrenaline = mDaggerThrowStance.mUsesAdrenaline;
                bool launchAdrenaline = false;
                const MWWorld::Ptr launchTarget = validLaunchTarget(launchAdrenaline);
                cancelDaggerThrowStance(false, false);
                if (!launchTarget.isEmpty() && (allowAdrenaline || !launchAdrenaline)
                    && startAdrenalineDaggerThrow(launchTarget, launchAdrenaline))
                    return true;
                startBrutalChargedHold();
                return false;
            }
            if (!target.isEmpty())
            {
                mDaggerThrowStance.mTarget = MWWorld::SafePtr(target);
                mDaggerThrowStance.mUsesAdrenaline = !targetFleeBack && hasAdrenaline;
                mDaggerThrowStance.mLossGrace = 0.f;
            }
            else
            {
                mDaggerThrowStance.mLossGrace += std::max(duration, 0.f);
                if (mDaggerThrowStance.mLossGrace >= .16f)
                {
                    cancelDaggerThrowStance(true, false);
                    return true;
                }
            }
            if (!mAnimation->isPlaying(sDaggerThrowIdle))
            {
                playBlendedAnimation(sDaggerThrowIdle, stancePriority, MWRender::BlendMask_All, false, 1.f,
                    "loop start", "loop stop", 0.f, std::numeric_limits<uint32_t>::max(), true);
            }
            return true;
        }

        // Phase::None — enter throw stance when holding a charged dual-dagger attack aimed at an
        // enemy with adrenaline ready, or aimed at the back of a fleeing low-health enemy.
        const bool holdingCharged = getAttackingOrSpell()
            && ((mUpperBodyState == UpperBodyState::AttackWindUp && mBrutalChargedHold)
                || mBrutalFast == BrutalFast::TransitionHold);
        bool hasAdrenaline = false;
        if (!holdingCharged || !canEnterDaggerThrowStance(&hasAdrenaline))
            return false;
        if (canPlayBackstab(false) && !findBackstabTarget(false).isEmpty())
            return false;
        bool targetFleeBack = false;
        const MWWorld::Ptr target = findDaggerThrowTarget(false, hasAdrenaline, MWWorld::Ptr(), &targetFleeBack);
        if (target.isEmpty())
            return false;

        auto& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (left == inv.end())
            return false;

        if (mBrutalFast == BrutalFast::TransitionHold)
        {
            mBrutalFast = BrutalFast::None;
            mBrutalFastIndex = 0;
            mBrutalFastQueued = 0;
            resetBrutalFastContinuation();
        }
        mUpperBodyState = UpperBodyState::AttackWindUp;
        mBrutalChargedHold = true;
        mDaggerThrowStance = {};
        mDaggerThrowStance.mPhase = BrutalDaggerThrowPhase::Entering;
        mDaggerThrowStance.mTarget = MWWorld::SafePtr(target);
        mDaggerThrowStance.mWeapon = MWWorld::SafePtr(mWeapon);
        mDaggerThrowStance.mOffhandWeapon = MWWorld::SafePtr(*left);
        mDaggerThrowStance.mUsesAdrenaline = !targetFleeBack && hasAdrenaline;
        {
            MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
            mAnimation->disable(mCurrentWeapon);
            playBlendedAnimation(sDaggerThrowIn, stancePriority, MWRender::BlendMask_All, true, 1.f,
                "start", "stop", 0.f, 0);
        }
        if (Settings::game().mBrutalCombatSounds)
            MWBase::Environment::get().getSoundManager()->playSound3D(
                mPtr, ESM::RefId::stringRefId("Brutal Dagger Throw Ready"), 1.f, 1.f);
        return true;
    }

    bool CharacterController::startAdrenalineDaggerThrow(const MWWorld::Ptr& victim, bool usesAdrenaline)
    {
        bool hasAdrenaline = false;
        if (!canEnterDaggerThrowStance(&hasAdrenaline))
            return false;
        bool fleeBack = false;
        if (!isDaggerThrowVictimEligible(victim, hasAdrenaline, true, &fleeBack))
            return false;
        if (fleeBack)
            usesAdrenaline = false;
        else if (!usesAdrenaline || !hasAdrenaline)
            return false;
        if (mPtr.getCell() != victim.getCell()
            && !(mPtr.getCell() && victim.getCell() && mPtr.getCell()->isExterior() && victim.getCell()->isExterior()
                && mPtr.getCell()->getCell()->getWorldSpace() == victim.getCell()->getCell()->getWorldSpace()))
            return false;

        const auto world = MWBase::Environment::get().getWorld();
        auto* victimAnim = world->getAnimation(victim);
        auto& victimStats = victim.getClass().getCreatureStats(victim);
        if (!victimAnim || victimStats.isDead() || victimStats.getHealth().getCurrent() <= 0.f)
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
        const auto leftSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (rightSlot == inv.end() || leftSlot == inv.end())
            return false;
        MWWorld::Ptr rightWeapon = *rightSlot;
        MWWorld::Ptr leftWeapon = *leftSlot;

        const auto& wData = rightWeapon.get<ESM::Weapon>()->mBase->mData;
        float baseDmg = static_cast<float>(std::max({ wData.mChop[1], wData.mSlash[1], wData.mThrust[1] }));
        MWMechanics::adjustWeaponDamage(baseDmg, rightWeapon, mPtr);
        MWMechanics::resistNormalWeapon(victim, mPtr, rightWeapon, baseDmg);
        MWMechanics::applyWerewolfDamageMult(victim, rightWeapon, baseDmg);

        auto& playerStats = mPtr.getClass().getCreatureStats(mPtr);
        const float victimHp = victimStats.getHealth().getCurrent();
        const float totalDamage = std::max(std::max(30.f, baseDmg) * 6.f + 160.f, victimHp + 5.f);
        const bool backHit = fleeBack || isVictimBackFacing(mPtr, victim, 0.f);
        const bool resisted = usesAdrenaline && isBrutalAdrenalineExecutionResisted(victim, mPtr);
        const uint64_t attackId = MWMechanics::nextCombatAttackId();

        // Keep adrenaline armed (when used) and do NOT trigger NPC response/crime/combat until impact.
        mAdrenalineFinisher = {};
        mAdrenalineFinisher.mKind = BrutalAdrenalineFinisherKind::DaggerThrow;
        mAdrenalineFinisher.mVictim = MWWorld::SafePtr(victim);
        mAdrenalineFinisher.mWeapon = MWWorld::SafePtr(rightWeapon);
        mAdrenalineFinisher.mOffhandWeapon = MWWorld::SafePtr(leftWeapon);
        mAdrenalineFinisher.mPlayerOrigin = playerPos.asVec3();
        mAdrenalineFinisher.mVictimOrigin = victimPos.asVec3();
        mAdrenalineFinisher.mVictimGoal = victimPos.asVec3();
        mAdrenalineFinisher.mPlayerYaw = playerPos.rot[2];
        mAdrenalineFinisher.mPlayerPitch = playerPos.rot[0];
        mAdrenalineFinisher.mVictimYaw = victimPos.rot[2];
        mAdrenalineFinisher.mPairYaw = std::atan2(forward.x(), forward.y());
        mAdrenalineFinisher.mTotalDamage = totalDamage;
        mAdrenalineFinisher.mLethal = !resisted;
        mAdrenalineFinisher.mUsesAdrenaline = usesAdrenaline;
        mAdrenalineFinisher.mBackHit = backHit;
        mAdrenalineFinisher.mToken = usesAdrenaline ? playerStats.mPowerStrike.token : std::string();
        mAdrenalineFinisher.mDaggerAttackId = attackId;

        {
            const osg::Vec3f aimPoint = daggerThrowAimPoint(*world, victim, backHit);
            const osg::Vec3f toward = aimPoint - getMeleeAim(mPtr).first;
            mAdrenalineFinisher.mTargetPitch = std::clamp(
                -std::atan2(toward.z(), std::hypot(toward.x(), toward.y())), -.45f, .45f);
        }

        playerStats.mBrutalAdrenalineFinisherKind = static_cast<int>(BrutalAdrenalineFinisherKind::DaggerThrow);
        playerStats.mBrutalAdrenalineFinisherTarget = MWWorld::SafePtr(victim);
        playerStats.mBrutalAdrenalineFinisherEyeLift = 0.f;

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
        captureBrutalAttackStealth();
        {
            const auto& effects = playerStats.getMagicEffects();
            if (effects.getOrDefault(ESM::MagicEffect::Invisibility).getMagnitude() > 0.f)
                mAdrenalineFinisher.mStealthInitiation = 2;
            else if (MWBase::Environment::get().getMechanicsManager()->isSneaking(mPtr)
                || effects.getOrDefault(ESM::MagicEffect::Chameleon).getMagnitude() >= 50.f)
                mAdrenalineFinisher.mStealthInitiation = 1;
            else
                mAdrenalineFinisher.mStealthInitiation = 0;
        }
        world->breakInvisibility(mPtr);

        {
            MWRender::Animation::ScopedDeferActiveGroupReset defer(*mAnimation);
            mAnimation->disable(mCurrentWeapon);
            playBlendedAnimation(CharacterBrutal::sDaggerThrow, Priority_Knockdown, MWRender::BlendMask_All,
                true, 1.f, "start", "stop", 0.f, 0);
        }
        Log(Debug::Info) << "Brutal adrenaline dagger throw (" << (resisted ? "resisted" : "lethal")
                         << "): initiating on " << victim.getCellRef().getRefId()
                         << " (dmg=" << totalDamage << ", hp=" << victimHp << ")";
        return true;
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
        // Dual daggers now enter throw stance explicitly during charged hold when aimed in viable range.
        if (dualDaggers && mAnimation->hasAnimation(sDaggerThrowIn))
            return MWWorld::Ptr();
        const bool oneHandBlade = mWeaponTypeId == ESM::WeaponType::LongBladeOneHand
            || (mWeaponTypeId == ESM::WeaponType::ShortBladeOneHand && !hasBrutalOffhandDagger());
        if (!dualDaggers && !oneHandBlade)
            return MWWorld::Ptr();

        const BrutalAdrenalineFinisherKind candidateKind = dualDaggers
            ? BrutalAdrenalineFinisherKind::DaggerThrow
            : BrutalAdrenalineFinisherKind::SwordImpale;
        const std::string& playerClip = dualDaggers ? CharacterBrutal::sDaggerThrow : CharacterBrutal::sImpaleSword;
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
                        CharacterBrutal::sFinisherGround | MWPhysics::Layers::ACTOR).mHit)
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
                        CharacterBrutal::sFinisherGround | MWPhysics::Layers::ACTOR).mHit)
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
        if (kind == BrutalAdrenalineFinisherKind::DaggerThrow)
            return startAdrenalineDaggerThrow(victim);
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
        // Strong enemies above their execution threshold resist instant-kill cutscenes:
        // ranged throws become defendable empowered projectiles, while melee falls through
        // cleanly to an ordinary charged adrenaline strike (2.5x or real physical defense).
        const bool ranged = kind == BrutalAdrenalineFinisherKind::DaggerThrow
            && distance > getMeleeWeaponReach(mPtr, rightWeapon) + world->getHalfExtents(victim).y();
        const bool executionResisted = isBrutalAdrenalineExecutionResisted(victim, mPtr);
        if (!ranged && executionResisted)
            return false;
        const bool resisted = ranged && executionResisted;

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

        const std::string& clip = kind == BrutalAdrenalineFinisherKind::SwordImpale ? CharacterBrutal::sImpaleSword : CharacterBrutal::sDaggerThrow;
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
        victimStats.mBrutalAdrenalineFinisherVictimBackHit = false;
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
                victimAnim->disable(sDieDaggersBack);
                victimAnim->enableHeadAnimation(true);
            }
        }
    }

    namespace
    {
        bool sameFinisherSpace(const MWWorld::Ptr& a, const MWWorld::Ptr& b)
        {
            if (a.isEmpty() || b.isEmpty() || !a.isInCell() || !b.isInCell())
                return false;
            const auto* cellA = a.getCell();
            const auto* cellB = b.getCell();
            if (cellA == cellB)
                return true;
            return cellA && cellB && cellA->isExterior() && cellB->isExterior()
                && cellA->getCell()->getWorldSpace() == cellB->getCell()->getWorldSpace();
        }
    }

    void CharacterController::cancelAdrenalineFinisher(bool applyWear)
    {
        if (mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::None)
            return;
        if (mAdrenalineFinisher.mKind == BrutalAdrenalineFinisherKind::DaggerThrow
            && !mAdrenalineFinisher.mResolvingDaggerThrowImpact)
            endBrutalAdrenalineClash(mPtr, "cancelled");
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
            mAnimation->disable(CharacterBrutal::sImpaleSword);
            mAnimation->disable(CharacterBrutal::sDaggerThrow);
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
            if (applyWear && mAnimation && !weapon.isEmpty())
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
        if (victim.isEmpty() || !victim.getClass().isNpc() || !sameFinisherSpace(mPtr, victim)
            || !victim.getRefData().isEnabled())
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
        const osg::Vec3f exitContact = contact - outward * 10.f;
        const int bloodType = victim.get<ESM::NPC>()->mBase->mBloodType;
        const bool redBlood = bloodType == 0;
        if (Settings::game().mBrutalEnabled && Settings::game().mBrutalBloodEffects)
        {
            world->spawnBrutalImpact("blood", contact, outward, 2.2f, true, bloodType, "stab");
            world->spawnBrutalImpact("blood", exitContact, -outward, 2.4f, true, bloodType, "stab");
        }
        if (auto* blood = MWRender::BrutalBlood::get(); blood && redBlood)
            blood->hit(victim, mPtr, contact, -outward, MWRender::BrutalBlood::Impact::Slash, true, false,
                mAdrenalineFinisher.mTotalDamage);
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
        if (victim.isEmpty() || !victim.getClass().isNpc() || !sameFinisherSpace(mPtr, victim)
            || !victim.getRefData().isEnabled())
            return;

        const auto world = MWBase::Environment::get().getWorld();
        const auto sndMgr = MWBase::Environment::get().getSoundManager();
        if (Settings::game().mBrutalCombatSounds)
            sndMgr->playSound3D(victim, ESM::RefId::stringRefId("Brutal Kick Hit"), 1.f, 1.f);

        const osg::Vec3f forward(std::sin(mAdrenalineFinisher.mPairYaw), std::cos(mAdrenalineFinisher.mPairYaw), 0.f);
        osg::Vec3f outward = -forward;
        const osg::Vec3f contact = adrenalineFinisherContact(victim, "Bip01 Spine1", outward);
        const osg::Vec3f exitContact = contact + forward * 10.f;
        const int bloodType = victim.get<ESM::NPC>()->mBase->mBloodType;
        const bool redBlood = bloodType == 0;
        if (Settings::game().mBrutalEnabled && Settings::game().mBrutalBloodEffects)
        {
            world->spawnBrutalImpact("blood", contact, outward, 2.6f, true, bloodType, "stab");
            world->spawnBrutalImpact("blood", exitContact, forward, 2.4f, true, bloodType, "stab");
        }

        auto& playerStats = mPtr.getClass().getCreatureStats(mPtr);
        auto& victimStats = victim.getClass().getCreatureStats(victim);
        const bool wasAlive = !victimStats.isDead();
        MWWorld::Ptr weapon = mAdrenalineFinisher.mWeapon.ptrOrEmpty();
        const float wear = mAdrenalineFinisher.mImpaled ? mAdrenalineFinisher.mTotalDamage * .2f : 0.f;
        const uint64_t attackId = mAdrenalineFinisher.mDaggerAttackId;
        const float totalDamage = mAdrenalineFinisher.mTotalDamage;

        if (!victimStats.isDead())
        {
            float remaining = std::max(0.f, mAdrenalineFinisher.mTotalDamage - mAdrenalineFinisher.mDealtDamage);
            if (mAdrenalineFinisher.mLethal)
                remaining = std::max(remaining, victimStats.getHealth().getCurrent() + 5.f);
            const ESM::RefId weaponId = weapon.isEmpty() ? ESM::RefId() : weapon.getCellRef().getRefId();
            victim.getClass().onHit(
                victim, { { "health", remaining } }, weaponId, mPtr, true, MWMechanics::DamageSourceType::Melee);
        }

        if (auto* blood = MWRender::BrutalBlood::get(); blood && redBlood)
            blood->hit(victim, mPtr, contact, forward, MWRender::BrutalBlood::Impact::Slash, true,
                victimStats.isDead(), totalDamage);

        if (victimStats.isDead())
        {
            ++playerStats.mBrutalAdrenalineFinisherKills;
            victimStats.mBrutalAdrenalineFinisherVictim = false;
            victimStats.mBrutalAdrenalineFinisherVictimKind = 0;
            if (wasAlive && attackId != 0)
                MWBase::Environment::get().getLuaManager()->adrenalineFinisherConfirmed(
                    mPtr, victim, weapon, attackId, std::max(1.f, totalDamage));
            const osg::Vec3f kickVelocity = forward * 460.f + osg::Vec3f(0.f, 0.f, 150.f);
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
        if (victim.isEmpty() || !victim.getClass().isNpc() || !sameFinisherSpace(mPtr, victim)
            || !victim.getRefData().isEnabled())
            return;

        auto& playerStats = mPtr.getClass().getCreatureStats(mPtr);
        if (mAdrenalineFinisher.mUsesAdrenaline
            && (mAdrenalineFinisher.mToken.empty() || playerStats.mPowerStrike.token != mAdrenalineFinisher.mToken))
        {
            cancelAdrenalineFinisher(false);
            return;
        }
        if (mAdrenalineFinisher.mUsesAdrenaline && mAdrenalineFinisher.mLethal
            && isBrutalAdrenalineExecutionResisted(victim, mPtr))
            mAdrenalineFinisher.mLethal = false;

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

        const osg::Vec3f targetPos = daggerThrowAimPoint(*world, victim, mAdrenalineFinisher.mBackHit);

        osg::Vec3f dir = targetPos - startPos;
        const float dist = dir.normalize();
        if (dist < 1e-3f)
            dir = aimDir;

        const bool willTryCounter = mAdrenalineFinisher.mUsesAdrenaline && !mAdrenalineFinisher.mLethal
            && shouldCounterBrutalAdrenalineDaggerThrow(mPtr, victim);
        mAdrenalineFinisher.mDaggerFlying = true;
        mAdrenalineFinisher.mDaggerStart = startPos;
        mAdrenalineFinisher.mDaggerPrevPos = startPos;
        mAdrenalineFinisher.mDaggerTarget = targetPos;
        mAdrenalineFinisher.mDaggerDir = dir;
        mAdrenalineFinisher.mDaggerElapsed = 0.f;
        mAdrenalineFinisher.mDaggerCounterPending = willTryCounter;
        mAdrenalineFinisher.mDaggerCounterChecked = !willTryCounter;
        mAdrenalineFinisher.mDaggerDodged = false;
        mAdrenalineFinisher.mDaggerShieldGuarded = false;
        mAdrenalineFinisher.mDaggerReleasedAtSim = world->getTimeManager()->getSimulationTime();
        if (willTryCounter)
        {
            // Enter 0.10x clash slow-motion at release and defer the strong NPC's shield raise or
            // real dodge animation until slow-mo dt is actually stepping (matching melee clash).
            beginBrutalAdrenalineClash(mPtr, victim);
            mAdrenalineFinisher.mDaggerDuration = std::clamp(dist / 1000.f, .18f, .32f);
        }
        else
        {
            mAdrenalineFinisher.mDaggerDuration = std::clamp(dist / 1450.f, .06f, .28f);
        }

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
        mAdrenalineFinisher.mDaggerCounterPending = false;

        if (auto* playerNpc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
            playerNpc->clearBrutalThrownDagger();

        const MWWorld::Ptr victim = mAdrenalineFinisher.mVictim.ptrOrEmpty();
        if (victim.isEmpty() || !victim.getClass().isNpc() || !sameFinisherSpace(mPtr, victim)
            || !victim.getRefData().isEnabled())
        {
            endBrutalAdrenalineClash(mPtr, "aborted");
            if (!victim.isEmpty() && mAdrenalineFinisher.mLethal && !mAdrenalineFinisher.mReleased)
                releaseAdrenalineFinisherVictim(victim);
            mAdrenalineFinisher.mDaggerHit = true;
            mAdrenalineFinisher.mReleased = true;
            return;
        }
        mAdrenalineFinisher.mDaggerHit = true;
        mAdrenalineFinisher.mReleased = true;
        auto& victimStats = victim.getClass().getCreatureStats(victim);
        if (victimStats.isDead())
        {
            endBrutalAdrenalineClash(mPtr, "dead");
            return;
        }

        const auto world = MWBase::Environment::get().getWorld();
        const auto sndMgr = MWBase::Environment::get().getSoundManager();
        const auto lua = MWBase::Environment::get().getLuaManager();
        auto& playerStats = mPtr.getClass().getCreatureStats(mPtr);
        auto* victimAnim = world->getAnimation(victim);

        osg::Vec3f flight = mAdrenalineFinisher.mDaggerDir;
        if (flight.normalize() < 1e-4f)
            flight = osg::Vec3f(std::sin(mAdrenalineFinisher.mPairYaw), std::cos(mAdrenalineFinisher.mPairYaw), 0.f);

        const bool usesAdrenaline = mAdrenalineFinisher.mUsesAdrenaline;
        const bool backHit = mAdrenalineFinisher.mBackHit;
        const uint64_t attackId = mAdrenalineFinisher.mDaggerAttackId;
        const std::string token = mAdrenalineFinisher.mToken;
        auto commitAdrenalineToken = [&] {
            if (!usesAdrenaline)
                return;
            if (!token.empty())
                playerStats.mLastConsumedPowerStrikeToken = token;
            playerStats.mPowerStrike = {};
        };

        if (usesAdrenaline && mAdrenalineFinisher.mLethal && isBrutalAdrenalineExecutionResisted(victim, mPtr))
            mAdrenalineFinisher.mLethal = false;

        if (!mAdrenalineFinisher.mLethal)
        {
            const auto weapon = mAdrenalineFinisher.mWeapon.ptrOrEmpty();
            if (weapon.isEmpty() || !sameFinisherSpace(mPtr, victim) || !victim.getRefData().isEnabled())
            {
                endBrutalAdrenalineClash(mPtr, "aborted");
                return;
            }
            const auto target = mAdrenalineFinisher.mDaggerTarget;
            const auto path = std::pair{ mAdrenalineFinisher.mDaggerStart, target };
            auto contact = victimAnim ? victimAnim->findProjectileContact(target, flight) : std::nullopt;
            if (mAdrenalineFinisher.mDaggerDodged && !contact)
            {
                // Clean animated slow-motion dodge cleared the trajectory: spend 50% (matching held guard),
                // keep the visual tumbling past the defender until it hits geometry, and notify combat at arrival.
                endBrutalAdrenalineClash(mPtr, "dodged");
                commitAdrenalineToken();
                lua->projectileFinisher(mPtr, victim, attackId, "daggerDefended", token);
                MWBase::Environment::get().getWindowManager()->setEnemy(victim);
                if (!victimStats.getAiSequence().isInCombat(mPtr))
                    MWBase::Environment::get().getMechanicsManager()->actorAttacked(victim, mPtr);
                mAdrenalineFinisher.mDaggerMissTail = true;
                mAdrenalineFinisher.mDaggerMissTailElapsed = 0.f;
                mAdrenalineFinisher.mDaggerPrevPos = target;
                return;
            }
            if (!mAdrenalineFinisher.mDaggerDodged && !contact)
                contact = MWRender::ProjectileContact{ target - flight * 3.5f, -flight, ESM::PRT_Head };

            struct ScopedResolvingDaggerImpact
            {
                bool& mFlag;
                explicit ScopedResolvingDaggerImpact(bool& flag) : mFlag(flag) { mFlag = true; }
                ~ScopedResolvingDaggerImpact() { mFlag = false; }
            };
            ProjectileOutcome outcome;
            {
                ScopedResolvingDaggerImpact resolving(mAdrenalineFinisher.mResolvingDaggerThrowImpact);
                outcome = projectileHit(mPtr, victim, weapon, weapon, target, 1.f, 1.f, &path,
                    attackId, true, contact ? &*contact : nullptr, false, 1.f, true, true,
                    mAdrenalineFinisher.mStealthInitiation);
            }
            const bool blocked = outcome == ProjectileOutcome::Shield
                || outcome == ProjectileOutcome::MetalShield || outcome == ProjectileOutcome::Parried;
            const char* clashReason = blocked ? "blocked"
                : outcome == ProjectileOutcome::Body ? "hit" : "missed";
            endBrutalAdrenalineClash(mPtr, clashReason);
            if (blocked)
            {
                commitAdrenalineToken();
                lua->projectileFinisher(mPtr, victim, attackId, "daggerDefended", token);
                if (!victimStats.getAiSequence().isInCombat(mPtr))
                    MWBase::Environment::get().getMechanicsManager()->actorAttacked(victim, mPtr);
            }
            else if (outcome == ProjectileOutcome::Body)
            {
                commitAdrenalineToken();
                lua->projectileFinisher(mPtr, victim, attackId, "daggerHit", token);
                if (!victimStats.getAiSequence().isInCombat(mPtr))
                    MWBase::Environment::get().getMechanicsManager()->actorAttacked(victim, mPtr);
            }
            return;
        }

        endBrutalAdrenalineClash(mPtr, "lethal");
        const char* woundBone = backHit ? "Bip01 Spine2" : "Bip01 Neck";
        const osg::Vec3f hitPos = daggerThrowAimPoint(*world, victim, backHit);

        // Stick the thrown right-hand dagger into the victim's back or neck bone.
        MWWorld::Ptr weapon = mAdrenalineFinisher.mWeapon.ptrOrEmpty();
        if (victimAnim && !weapon.isEmpty() && weapon.getType() == ESM::Weapon::sRecordId)
        {
            const auto* record = weapon.get<ESM::Weapon>()->mBase;
            if (record && !record->mModel.empty())
            {
                const auto model = Misc::ResourceHelpers::correctMeshPath(record->mModel.getNormalized());
                auto contact = victimAnim->findProjectileContact(hitPos, flight);
                if (!contact)
                    contact = MWRender::ProjectileContact{ hitPos - flight * 3.5f, -flight, -1 };
                // This is a visual copy. The real dagger stays in the player's hand.
                // An inventory-backed missile would be removed on the next loot sync.
                victimAnim->attachStuckProjectile(model, *contact, flight, ESM::RefId{}, nullptr, 9.5f);
            }
        }

        if (Settings::game().mBrutalCombatSounds)
        {
            sndMgr->playSound3D(victim, ESM::RefId::stringRefId("Brutal Dagger Throw Hit"), 1.f, 1.f);
            sndMgr->playSound3D(victim, ESM::RefId::stringRefId(adrenalineVoiceId(victim)), 1.f, 1.f, MWSound::Type::Voice);
        }

        osg::Vec3f outward = -flight;
        const osg::Vec3f contact = adrenalineFinisherContact(victim, woundBone, outward);
        if (usesAdrenaline)
        {
            commitAdrenalineToken();
            lua->meleeResolved(mPtr, victim, weapon, attackId, token,
                true, true, false, mAdrenalineFinisher.mTotalDamage, 1.f, contact);
        }
        MWBase::Environment::get().getWindowManager()->setEnemy(victim);

        const int bloodType = victim.get<ESM::NPC>()->mBase->mBloodType;
        const bool redBlood = bloodType == 0;
        if (Settings::game().mBrutalEnabled && Settings::game().mBrutalBloodEffects)
            world->spawnBrutalImpact("blood", contact, outward, 2.2f, true, bloodType, "stab");
        if (Settings::game().mBrutalEnabled && Settings::game().mNpcBloodDecals && redBlood)
        {
            if (auto* victimNpc = dynamic_cast<MWRender::NpcAnimation*>(victimAnim))
                if (victimNpc->addBloodDecal(contact, outward, "stab", true, -1))
                    lua->storeNpcBloodDecals(victim, victimNpc->getBloodDecalData());
        }

        // Freeze movement at impact. Only rotate front-hit victims to face the strike;
        // fleeing back-hit victims stumble forward in their running direction.
        world->queueMovement(victim, {});
        world->clearActorExternalVelocity(victim);
        if (!backHit)
        {
            const osg::Vec3f toAttacker = mPtr.getRefData().getPosition().asVec3() - victim.getRefData().getPosition().asVec3();
            if (std::hypot(toAttacker.x(), toAttacker.y()) > 1e-3f)
                world->rotateObject(victim, osg::Vec3f(0.f, 0.f, std::atan2(toAttacker.x(), toAttacker.y())));
        }

        // Drop the victim's weapon & shield so their hands react naturally.
        const osg::Vec3f dropVel = flight * 55.f + osg::Vec3f(0.f, 0.f, 40.f);
        world->disarmNpcWeapon(victim, dropVel);
        world->disarmNpcShield(victim, -flight * 35.f + osg::Vec3f(0.f, 0.f, 40.f));

        const std::string& dieClip = backHit ? sDieDaggersBack : sDieDaggersFront;
        const bool hasDieClip = victimAnim && victimAnim->hasAnimation(dieClip);
        if (hasDieClip)
        {
            victimAnim->play(dieClip, Priority_Knockdown, MWRender::BlendMask_All, false, 1.f, "start", "stop", 0.f, 0);
            victimAnim->enableHeadAnimation(false);
        }

        victimStats.mBrutalAdrenalineFinisherTarget = MWWorld::SafePtr(mPtr);
        victimStats.mBrutalSuppressDeathCry = true;
        // Commit the victim's death to the reaction clip before applying on-strike
        // magic. Both the initial spell and subsequent damage ticks can be lethal,
        // and CreatureStats::setHealth requires both Victim and VictimLethal flags.
        victimStats.mBrutalAdrenalineFinisherVictim = true;
        victimStats.mBrutalAdrenalineFinisherVictimKind = static_cast<int>(BrutalAdrenalineFinisherKind::DaggerThrow);
        victimStats.mBrutalAdrenalineFinisherVictimLethal = true;
        victimStats.mBrutalAdrenalineFinisherVictimBackHit = backHit;
        if (!weapon.isEmpty())
        {
            mPtr.getClass().skillUsageSucceeded(mPtr, ESM::Skill::ShortBlade, ESM::Skill::Weapon_SuccessfulHit);
            MWMechanics::applyOnStrikeEnchantment(mPtr, victim, weapon, contact, false, true);
        }

        const osg::Vec3f flatDir(std::sin(mAdrenalineFinisher.mPairYaw), std::cos(mAdrenalineFinisher.mPairYaw), 0.f);
        const osg::Vec3f collapsePush = backHit
            ? flatDir * 95.f + osg::Vec3f(0.f, 0.f, -15.f)
            : flatDir * 22.f + osg::Vec3f(0.f, 0.f, -15.f);
        const float totalDamage = mAdrenalineFinisher.mTotalDamage;
        auto finishDeadVictim = [&] {
            ++playerStats.mBrutalAdrenalineFinisherKills;
            victimStats.mBrutalAdrenalineFinisherVictim = false;
            victimStats.mBrutalAdrenalineFinisherVictimKind = 0;
            victimStats.mBrutalAdrenalineFinisherVictimDamage = 0.f;
            victimStats.mBrutalAdrenalineFinisherVictimLethal = false;
            victimStats.mBrutalAdrenalineFinisherVictimBackHit = false;
            victimStats.mBrutalAdrenalineFinisherVictimWeapon = {};
            if (auto* blood = MWRender::BrutalBlood::get(); blood && redBlood)
                blood->hit(victim, mPtr, contact, flight, MWRender::BrutalBlood::Impact::Slash, usesAdrenaline, true,
                    totalDamage);
            world->startNpcRagdoll(victim, collapsePush, std::nullopt);
            if (!weapon.isEmpty())
                MWMechanics::reduceWeaponCondition(totalDamage * .2f, true, weapon, mPtr);
        };
        if (victimStats.isDead())
        {
            finishDeadVictim();
            return;
        }

        if (!hasDieClip)
        {
            // Fallback when brutal_die_daggers_back is absent (e.g. older import): resolve lethal hit immediately.
            const float remaining = std::max(totalDamage, victimStats.getHealth().getCurrent() + 5.f);
            const ESM::RefId weaponId = weapon.isEmpty() ? ESM::RefId() : weapon.getCellRef().getRefId();
            victimStats.mBrutalAdrenalineFinisherVictim = false;
            victimStats.mBrutalAdrenalineFinisherVictimLethal = false;
            victimStats.mBrutalAdrenalineFinisherVictimBackHit = false;
            victim.getClass().onHit(
                victim, { { "health", remaining } }, weaponId, mPtr, true, MWMechanics::DamageSourceType::Melee);
            if (victimStats.isDead())
                finishDeadVictim();
            else
                releaseAdrenalineFinisherVictim(victim);
            return;
        }

        if (auto* blood = MWRender::BrutalBlood::get(); blood && redBlood)
            blood->hit(victim, mPtr, contact, flight, MWRender::BrutalBlood::Impact::Slash, usesAdrenaline, false,
                totalDamage);

        const float hp = victimStats.getHealth().getCurrent();
        float chunk = totalDamage * .35f;
        if (hp - chunk <= 1.f)
            chunk = std::max(0.f, hp - 1.f);
        if (chunk > 0.f)
        {
            const ESM::RefId weaponId = weapon.isEmpty() ? ESM::RefId() : weapon.getCellRef().getRefId();
            mAdrenalineFinisher.mDealtDamage += chunk;
            victim.getClass().onHit(
                victim, { { "health", chunk } }, weaponId, mPtr, true, MWMechanics::DamageSourceType::Melee);
        }
        else if (!victimStats.getAiSequence().isInCombat(mPtr))
        {
            MWBase::Environment::get().getMechanicsManager()->actorAttacked(victim, mPtr);
        }

        if (victimStats.isDead())
        {
            finishDeadVictim();
            return;
        }

        // Hand off lethal finish to the victim's independent death animation.
        victimStats.mBrutalAdrenalineFinisherVictimDamage
            = std::max(0.f, totalDamage - mAdrenalineFinisher.mDealtDamage);
        victimStats.mBrutalAdrenalineFinisherVictimWeapon = mAdrenalineFinisher.mWeapon;
        victimStats.mBrutalAdrenalineFinisherVictimPush = collapsePush;
        // The victim must own the complete payload before a broken dagger
        // changes the equipped set and resets the player's action.
        if (!weapon.isEmpty())
            MWMechanics::reduceWeaponCondition(totalDamage * .2f, true, weapon, mPtr);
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
            const std::string& dieClip = stats.mBrutalAdrenalineFinisherVictimBackHit ? sDieDaggersBack : sDieDaggersFront;
            const bool dyingPlaying = mAnimation && mAnimation->isPlaying(dieClip);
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
        cancelNpcAttackWindup();
        stats.mBrutalBlockRaised = stats.mBrutalParry = false;
        if (mAnimation)
        {
            mAnimation->setLegsYawRadians(0.f);
            mAnimation->setUpperBodyYawRadians(0.f);
            mAnimation->setBodyPitchRadians(0.f);
            mAnimation->enableHeadAnimation(false);
            mAnimation->runAnimation(std::max(duration, 0.f));
        }

        // Complete the independent death clip for DaggerThrow and hand off to ragdoll.
        if (stats.mBrutalAdrenalineFinisherVictimKind == static_cast<int>(BrutalAdrenalineFinisherKind::DaggerThrow)
            && (stats.mBrutalAdrenalineFinisherVictimLethal || stats.mBrutalAdrenalineFinisherVictimDamage > 0.f))
        {
            const std::string& dieClip = stats.mBrutalAdrenalineFinisherVictimBackHit ? sDieDaggersBack : sDieDaggersFront;
            float complete = 0.f;
            const bool playing = mAnimation && mAnimation->getInfo(dieClip, &complete);
            if (!playing || complete >= .97f)
            {
                const osg::Vec3f push = stats.mBrutalAdrenalineFinisherVictimPush;
                const bool backHit = stats.mBrutalAdrenalineFinisherVictimBackHit;
                const MWWorld::Ptr weapon = stats.mBrutalAdrenalineFinisherVictimWeapon.ptrOrEmpty();
                const ESM::RefId weaponId = weapon.isEmpty() ? ESM::RefId() : weapon.getCellRef().getRefId();
                float remaining = stats.mBrutalAdrenalineFinisherVictimDamage;
                if (stats.mBrutalAdrenalineFinisherVictimLethal)
                    remaining = std::max(remaining, stats.getHealth().getCurrent() + 5.f);

                stats.mBrutalAdrenalineFinisherVictim = false;
                stats.mBrutalAdrenalineFinisherVictimKind = 0;
                stats.mBrutalAdrenalineFinisherVictimDamage = 0.f;
                stats.mBrutalAdrenalineFinisherVictimLethal = false;
                stats.mBrutalAdrenalineFinisherVictimBackHit = false;
                stats.mBrutalAdrenalineFinisherVictimWeapon = {};

                mPtr.getClass().onHit(
                    mPtr, { { "health", remaining } }, weaponId, attacker, true, MWMechanics::DamageSourceType::Melee);

                if (stats.isDead())
                {
                    if (!attacker.isEmpty() && attacker.getClass().isActor())
                        ++attacker.getClass().getCreatureStats(attacker).mBrutalAdrenalineFinisherKills;
                    const int bloodType = mPtr.get<ESM::NPC>()->mBase->mBloodType;
                    if (auto* blood = MWRender::BrutalBlood::get(); blood && bloodType == 0)
                    {
                        osg::Vec3f dir = push;
                        dir.z() = 0.f;
                        if (dir.normalize() < 1e-3f)
                            dir = osg::Vec3f(0.f, 1.f, 0.f);
                        const osg::Vec3f pos = adrenalineFinisherContact(
                            mPtr, backHit ? "Bip01 Spine2" : "Bip01 Neck", dir);
                        blood->hit(mPtr, attacker, pos, dir, MWRender::BrutalBlood::Impact::Slash, false, true,
                            std::max(1.f, remaining));
                    }
                    // Uniform limp handoff (no point kick) so the body collapses naturally.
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
        const std::string& clip = isImpale ? CharacterBrutal::sImpaleSword : CharacterBrutal::sDaggerThrow;

        const auto world = MWBase::Environment::get().getWorld();
        const auto playerValidForDaggerImpact = [&] {
            return !playerStats.isDead() && !playerStats.getKnockedDown() && !playerStats.isParalyzed()
                && mPtr.isInCell() && !playerStats.wasTeleported()
                && !world->isSwimming(mPtr) && !world->isFlying(mPtr);
        };
        const auto canResolveEarlyDaggerImpact = [&] {
            if (!mAdrenalineFinisher.mDaggerFlying || mAdrenalineFinisher.mDaggerHit || !playerValidForDaggerImpact())
                return false;
            const MWWorld::Ptr target = mAdrenalineFinisher.mVictim.ptrOrEmpty();
            if (target.isEmpty() || !sameFinisherSpace(mPtr, target))
                return false;
            return !world->getRayCasting()->castRay(mAdrenalineFinisher.mDaggerPrevPos,
                mAdrenalineFinisher.mDaggerTarget, { mPtr, target }, {}, CharacterBrutal::sFinisherGround).mHit;
        };
        const auto resolveEarlyDaggerImpact = [&] {
            if (!canResolveEarlyDaggerImpact())
                return;
            if (mAdrenalineFinisher.mDaggerCounterPending)
            {
                const MWWorld::Ptr target = mAdrenalineFinisher.mVictim.ptrOrEmpty();
                mAdrenalineFinisher.mDaggerCounterPending = false;
                mAdrenalineFinisher.mDaggerCounterChecked = true;
                if (!target.isEmpty())
                {
                    const auto counter = tryCounterBrutalAdrenalineDaggerThrow(
                        mPtr, target, mAdrenalineFinisher.mDaggerPrevPos, mAdrenalineFinisher.mDaggerDir);
                    if (counter == BrutalRangedCounter::Dodge)
                        mAdrenalineFinisher.mDaggerDodged = true;
                    else if (counter == BrutalRangedCounter::ShieldGuard)
                        mAdrenalineFinisher.mDaggerShieldGuarded = true;
                }
            }
            onAdrenalineDaggerThrowImpact();
        };
        if (!canPlayAdrenalineFinisher(true) || mAdrenalineFinisher.mWeapon.ptrOrEmpty() != mWeapon
            || !mAnimation->isPlaying(clip))
        {
            resolveEarlyDaggerImpact();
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
                resolveEarlyDaggerImpact();
                cancelAdrenalineFinisher();
                return false;
            }
        }

        const auto& position = mPtr.getRefData().getPosition();
        const float time = mAnimation->getCurrentTime(clip);
        MWWorld::Ptr victim = mAdrenalineFinisher.mVictim.ptrOrEmpty();

        if (isImpale)
        {
            const float impaleTime = mAnimation->getTextKeyTime(CharacterBrutal::sImpaleSword + ": impale");
            const float kickHitTime = mAnimation->getTextKeyTime(CharacterBrutal::sImpaleSword + ": kick hit");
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
                // Align the victim before contact only. Once the blade is in, do not
                // re-run obstacle sweeps that could trip over the victim's own dropped
                // weapon/shield (DYNAMIC_WORLD) and abort the finisher mid-animation.
                if (!mAdrenalineFinisher.mImpaled)
                {
                    const osg::Vec3f victimPos = victim.getRefData().getPosition().asVec3();
                    const osg::Vec3f next = mAdrenalineFinisher.mVictimOrigin
                        + (mAdrenalineFinisher.mVictimGoal - mAdrenalineFinisher.mVictimOrigin) * placed;
                    if (placed > 0.f && (next - victimPos).length2() > .04f
                        && backstabPathClear(*world, victimPos, next, world->getHalfExtents(victim), CharacterBrutal::sFinisherGround))
                    {
                        victim = world->moveObject(victim, next, true, false);
                    }
                    const float victimGoalYaw = mAdrenalineFinisher.mPairYaw + osg::PIf;
                    const float vYaw = mAdrenalineFinisher.mVictimYaw
                        + std::remainder(victimGoalYaw - mAdrenalineFinisher.mVictimYaw, 2.f * osg::PIf) * placed;
                    if (std::abs(std::remainder(vYaw - victim.getRefData().getPosition().rot[2], 2.f * osg::PIf)) > .001f)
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
            const float throwTime = std::max(mAnimation->getTextKeyTime(CharacterBrutal::sDaggerThrow + ": throw"), .20f);
            const float aligned = backstabBlend(time / throwTime);
            if (!mAdrenalineFinisher.mDaggerHit)
            {
                if (victim.isEmpty() || !sameFinisherSpace(mPtr, victim)
                    || !victim.getRefData().isEnabled() || victim.getClass().getCreatureStats(victim).isDead())
                {
                    cancelAdrenalineFinisher();
                    return false;
                }
            }

            // Track the victim smoothly with the player's view during windup so the throw aims cleanly
            // without freezing or rotating the victim before impact.
            if (time <= throwTime + .12f && !victim.isEmpty())
            {
                const osg::Vec3f vPos = victim.getRefData().getPosition().asVec3();
                osg::Vec3f liveFwd = vPos - position.asVec3();
                liveFwd.z() = 0.f;
                if (liveFwd.normalize() > 1e-3f)
                    mAdrenalineFinisher.mPairYaw = std::atan2(liveFwd.x(), liveFwd.y());
                const osg::Vec3f aimPos = daggerThrowAimPoint(*world, victim, mAdrenalineFinisher.mBackHit);
                const osg::Vec3f toward = aimPos - getMeleeAim(mPtr).first;
                const float horiz = std::hypot(toward.x(), toward.y());
                if (horiz > 8.f)
                    mAdrenalineFinisher.mTargetPitch = std::clamp(-std::atan2(toward.z(), horiz), -.45f, .45f);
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
                const float previous = mAdrenalineFinisher.mDaggerElapsed;
                mAdrenalineFinisher.mDaggerElapsed += std::max(duration, 0.f);

                // Deferred slow-motion counter: only trigger the strong NPC's shield raise or real
                // dodge animation once slow-motion timescale (< 0.5x) and slow dt (<= 8ms) are active.
                if (mAdrenalineFinisher.mDaggerCounterPending && !victim.isEmpty())
                {
                    const float curScale = world->getTimeManager()->getSimulationTimeScale();
                    const double nowSim = world->getTimeManager()->getSimulationTime();
                    const float elapsedSinceRelease
                        = static_cast<float>(std::max(0.0, nowSim - mAdrenalineFinisher.mDaggerReleasedAtSim));
                    const bool slowMoStepping = curScale < 0.5f && (duration <= 0.008f || elapsedSinceRelease >= 0.012f);
                    if (slowMoStepping || elapsedSinceRelease >= 0.055f)
                    {
                        mAdrenalineFinisher.mDaggerCounterPending = false;
                        mAdrenalineFinisher.mDaggerCounterChecked = true;
                        const auto counter = tryCounterBrutalAdrenalineDaggerThrow(
                            mPtr, victim, mAdrenalineFinisher.mDaggerPrevPos, mAdrenalineFinisher.mDaggerDir);
                        if (counter == BrutalRangedCounter::Dodge)
                            mAdrenalineFinisher.mDaggerDodged = true;
                        else if (counter == BrutalRangedCounter::ShieldGuard)
                            mAdrenalineFinisher.mDaggerShieldGuarded = true;
                    }
                }

                if (mAdrenalineFinisher.mUsesAdrenaline && mAdrenalineFinisher.mLethal && !victim.isEmpty())
                {
                    // Spend the slow-motion window on the final approach and the impact.
                    const float cue = std::max(0.f, mAdrenalineFinisher.mDaggerDuration - .08f);
                    if (previous <= cue && mAdrenalineFinisher.mDaggerElapsed > cue)
                        MWBase::Environment::get().getLuaManager()->projectileFinisher(
                            mPtr, victim, mAdrenalineFinisher.mDaggerAttackId, "daggerApproach");
                }
                if (!mAdrenalineFinisher.mDaggerDodged && !victim.isEmpty())
                {
                    // Track the live back/neck until an active dodge breaks homing.
                    mAdrenalineFinisher.mDaggerTarget
                        = daggerThrowAimPoint(*world, victim, mAdrenalineFinisher.mBackHit);
                }

                const float frac = mAdrenalineFinisher.mDaggerDuration > 1e-4f
                    ? std::clamp(mAdrenalineFinisher.mDaggerElapsed / mAdrenalineFinisher.mDaggerDuration, 0.f, 1.f)
                    : 1.f;
                osg::Vec3f dir = mAdrenalineFinisher.mDaggerTarget - mAdrenalineFinisher.mDaggerStart;
                if (dir.normalize() > 1e-4f)
                    mAdrenalineFinisher.mDaggerDir = dir;
                const osg::Vec3f curPos = mAdrenalineFinisher.mDaggerStart
                    + (mAdrenalineFinisher.mDaggerTarget - mAdrenalineFinisher.mDaggerStart) * frac;

                // Stop cleanly on solid world geometry without spending adrenaline or alerting the victim.
                if ((curPos - mAdrenalineFinisher.mDaggerPrevPos).length2() > 1e-4f)
                {
                    const auto wall = world->getRayCasting()->castRay(
                        mAdrenalineFinisher.mDaggerPrevPos, curPos, { mPtr, victim }, {}, CharacterBrutal::sFinisherGround);
                    if (wall.mHit)
                    {
                        mAdrenalineFinisher.mDaggerFlying = false;
                        mAdrenalineFinisher.mDaggerHit = true;
                        mAdrenalineFinisher.mReleased = true;
                        endBrutalAdrenalineClash(mPtr, "obstructed");
                        if (auto* playerNpc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                            playerNpc->clearBrutalThrownDagger();
                        if (Settings::game().mBrutalCombatSounds)
                            MWBase::Environment::get().getSoundManager()->playSound3D(
                                wall.mHitPos, ESM::RefId::stringRefId("Brutal Arrow Stone"), 1.f, 1.f);
                        return true;
                    }
                }
                mAdrenalineFinisher.mDaggerPrevPos = curPos;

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
                            const float spins = std::max(1.f, std::round(mAdrenalineFinisher.mDaggerDuration * 8.f));
                            const float tumbleAngle = frac * spins * 2.f * osg::PIf;
                            if (auto* playerNpc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                                playerNpc->setBrutalThrownDagger(model,
                                    makeFlyingDaggerMatrix(curPos, mAdrenalineFinisher.mDaggerDir, tumbleAngle, backward));
                        }
                    }
                }
            }
            else if (mAdrenalineFinisher.mDaggerMissTail)
            {
                const float dt = std::max(duration, 0.f);
                mAdrenalineFinisher.mDaggerMissTailElapsed += dt;
                const osg::Vec3f nextPos = mAdrenalineFinisher.mDaggerPrevPos
                    + mAdrenalineFinisher.mDaggerDir * (1450.f * dt);
                const auto wall = world->getRayCasting()->castRay(
                    mAdrenalineFinisher.mDaggerPrevPos, nextPos, { mPtr, victim }, {}, CharacterBrutal::sFinisherGround);
                if (wall.mHit || mAdrenalineFinisher.mDaggerMissTailElapsed >= 0.35f)
                {
                    mAdrenalineFinisher.mDaggerMissTail = false;
                    if (auto* playerNpc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                        playerNpc->clearBrutalThrownDagger();
                    if (wall.mHit && Settings::game().mBrutalCombatSounds)
                        MWBase::Environment::get().getSoundManager()->playSound3D(
                            wall.mHitPos, ESM::RefId::stringRefId("Brutal Arrow Stone"), 1.f, 1.f);
                }
                else
                {
                    mAdrenalineFinisher.mDaggerPrevPos = nextPos;
                    const MWWorld::Ptr weapon = mAdrenalineFinisher.mWeapon.ptrOrEmpty();
                    if (!weapon.isEmpty() && weapon.getType() == ESM::Weapon::sRecordId)
                    {
                        const auto* record = weapon.get<ESM::Weapon>()->mBase;
                        if (record && !record->mModel.empty())
                        {
                            const auto model = Misc::ResourceHelpers::correctMeshPath(record->mModel.getNormalized());
                            const bool backward = MWRender::projectileModelFacesBackward(model);
                            const float tumbleAngle = mAdrenalineFinisher.mDaggerMissTailElapsed * 16.f * osg::PIf;
                            if (auto* playerNpc = dynamic_cast<MWRender::NpcAnimation*>(mAnimation))
                                playerNpc->setBrutalThrownDagger(model,
                                    makeFlyingDaggerMatrix(nextPos, mAdrenalineFinisher.mDaggerDir, tumbleAngle, backward));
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
}
