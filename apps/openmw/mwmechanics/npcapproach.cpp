#include "npcapproach.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include <components/esm3/loadweap.hpp>
#include <components/misc/constants.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwworld/class.hpp"

#include "character.hpp"
#include "creaturestats.hpp"
#include "weapontype.hpp"

namespace MWMechanics
{
    namespace
    {
        constexpr int solid = MWPhysics::Layers::SCENERY | MWPhysics::Layers::DYNAMIC_WORLD;
        constexpr float gravity = Constants::GravityUnits * NpcApproach::GravityMultiplier;
        const osg::Vec3f up(0.f, 0.f, 1.f);

        struct Corridor
        {
            const MWWorld::Ptr& actor;
            MWBase::World* world = MWBase::Environment::get().getWorld();
            const MWPhysics::RayCastingInterface* rays = world->getRayCasting();
            osg::Vec3f half = world->getHalfExtents(actor);
            float radius = std::max(half.x(), half.y());
            bool clear(const osg::Vec3f& from, const osg::Vec3f& to) const
            {
                return rays->isActorPathClear(actor, from, to);
            }

            bool supported(const osg::Vec3f& pos) const
            {
                for (const auto& off : { osg::Vec3f(), osg::Vec3f(radius, 0, 0), osg::Vec3f(-radius, 0, 0),
                         osg::Vec3f(0, radius, 0), osg::Vec3f(0, -radius, 0) })
                {
                    const auto floor = rays->castRay(pos + off + up * 28.f, pos + off - up * 32.f, solid);
                    if (!floor.mHit || floor.mHitNormal.z() < .60f
                        || (floor.mCollisionGroup & (MWPhysics::Layers::DYNAMIC_WORLD | MWPhysics::Layers::DOOR)))
                        return false;
                }
                return !world->isUnderwater(actor.getCell(), pos + up * 4.f);
            }

            bool safeGroundBetween(const osg::Vec3f& start, const osg::Vec3f& dir, float travel, float drop) const
            {
                // No shortcuts across missing floors, deep pits or water.
                const float down = std::max(0.f, drop) + 48.f;
                for (int i = 1; i < 6; ++i)
                {
                    const float frac = i / 6.f;
                    const auto pt = start + dir * (travel * frac);
                    const float stepZ = std::max(0.f, -drop * frac);
                    const float probeBase = stepZ + 28.f;
                    const float probeMax = std::max(probeBase + 4.f, std::max(120.f, stepZ + half.z() * 2.f));
                    const auto ceiling = rays->castRay(pt + up * probeBase, pt + up * probeMax, solid);
                    const float probeTop = ceiling.mHit
                        ? std::max(probeBase, ceiling.mHitPos.z() - pt.z() - 4.f)
                        : probeMax;
                    const auto below = rays->castRay(pt + up * probeTop, pt - up * down, solid);
                    if (!below.mHit || below.mHitNormal.z() < 0.55f
                        || world->isUnderwater(actor.getCell(), below.mHitPos + up * 4.f))
                        return false;
                }
                return true;
            }

            bool arc(NpcApproach& plan, const osg::Vec3f& start) const
            {
                const float dz = start.z() - plan.landing.z();
                const float fall = dz + plan.lift;
                if (fall < 0.f || calculateRagdollFallDamage(actor, fall * NpcApproach::GravityMultiplier) > 0.f)
                    return false;
                plan.flight = std::sqrt(2.f * plan.lift / gravity) + std::sqrt(2.f * fall / gravity);
                auto travel = plan.landing - start;
                travel.z() = 0.f;
                if (travel.length() > 580.f * plan.flight)
                    return false;
                const float vz = std::sqrt(2.f * gravity * plan.lift);
                auto prev = start + up * 2.f;
                for (int i = 1; i <= 10; ++i)
                {
                    const float t = i * .1f * plan.flight;
                    const auto next = start + travel * (i * .1f)
                        + up * (t * (vz - .5f * gravity * t) + (i < 10 ? 2.f : 0.f));
                    if (!clear(prev, next))
                        return false;
                    prev = next;
                }
                return true;
            }

            bool jump(NpcApproach& p, const osg::Vec3f& start, float travel, bool barrier,
                float twiceObstacleCenter, float skill) const
            {
                p.action = BrutalNpcAction::AttackJump;
                p.run = travel < 48.f ? 0.f : std::min(48.f, travel * .22f);
                if (barrier)
                    p.run = std::clamp(twiceObstacleCenter - travel, 0.f, p.run);
                while (p.run > 0.f && !supported(start + p.direction * p.run))
                    p.run = std::max(0.f, p.run - 10.f);
                const auto takeoff = start + p.direction * p.run;
                if (p.run > 0.f && !clear(start + up * 4.f, takeoff + up * 4.f))
                    return false;
                const float uphillMin = p.drop < 0.f ? (-p.drop + 30.f) : 0.f;
                if (barrier)
                {
                    const float maxLift = std::min(126.f, 90.f + .5f * skill);
                    for (p.lift = std::max(54.f, uphillMin); p.lift <= maxLift; p.lift += 16.f)
                        if (arc(p, takeoff))
                            return true;
                    return false;
                }
                // Open-ground and ledge warrior leaps use a driving athletic arc scaled
                // with horizontal travel, falling back to a lower arc only under low ceilings.
                const float desiredLift = std::max(std::clamp(38.f + travel * .10f, 42.f, 64.f), uphillMin);
                for (float candidate : { desiredLift, desiredLift + 16.f, std::max(34.f, uphillMin) })
                {
                    p.lift = candidate;
                    if (arc(p, takeoff))
                        return true;
                }
                return false;
            }
        };
    }

    bool NpcApproach::canOpenGroundLeap(
        bool isNpc, int level, float weaponSkill, float agility, float acrobatics)
    {
        if (isNpc)
        {
            // Trained warriors (often lacking Acrobatics as a class skill,
            // e.g. Umbra, Ordinators, Bloodmoon Reavers) OR agile skirmishers
            // (Assassins, Acrobats, Monks, Berserkers).
            return agility >= 60.f
                && (weaponSkill >= 60.f || (acrobatics >= 45.f && weaponSkill >= 50.f));
        }
        // Humanoid melee creatures (already gated by usesNpcMeleeRig()):
        // Dremora Lords, Golden Saints, Worm Lords, Bloodmoon/TR Skeleton Champions.
        return weaponSkill >= 80.f && (agility >= 70.f || level >= 15);
    }

    bool NpcApproach::canOpenGroundLeap(const MWWorld::Ptr& actor, const ESM::Weapon& weapon)
    {
        const auto* wt = getWeaponType(weapon.mData.mType);
        if (!wt || wt->mWeaponClass != ESM::WeaponType::Melee
            || weapon.mData.mType == ESM::WeaponType::SpearTwoWide)
            return false;
        const auto& cls = actor.getClass();
        const auto& stats = cls.getCreatureStats(actor);
        const float weaponSkill = wt->mSkill.empty() ? 0.f : cls.getSkill(actor, wt->mSkill);
        const float agility = stats.getAttribute(ESM::Attribute::Agility).getModified();
        const float acrobatics = cls.getSkill(actor, ESM::Skill::Acrobatics);
        return canOpenGroundLeap(cls.isNpc(), stats.getLevel(), weaponSkill, agility, acrobatics);
    }

    NpcApproach NpcApproach::plan(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float retreat,
        bool chasing, float reach, float roll, Leap leap)
    {
        const auto start = actor.getRefData().getPosition().asVec3();
        const auto dest = target.getRefData().getPosition().asVec3();
        NpcApproach p;
        p.direction = dest - start;
        p.direction.z() = 0.f;
        const float distance = p.direction.normalize();
        const float yaw = actor.getRefData().getPosition().rot[2];
        const bool forced = leap == Leap::Forced;
        if ((!forced && distance < MinDistance) || distance > MaxDistance || start.z() < dest.z() - 48.f
            || p.direction * osg::Vec3f(std::sin(yaw), std::cos(yaw), 0.f) < .85f)
            return {};

        const Corridor path{ actor };
        if (!path.world->isOnGround(actor) || !path.world->isOnGround(target)
            || path.world->isSwimming(actor) || path.world->isSwimming(target)
            || path.world->isFlying(actor) || path.world->isFlying(target))
            return {};

        const float skill = std::clamp(actor.getClass().getSkill(actor, ESM::Skill::Acrobatics), 0.f, 100.f);
        if (start.z() - dest.z() > 66.f + .75f * skill)
            return {};
        const auto probe = start + up * (Constants::sStepSizeUp + 2.f);
        const MWPhysics::RayCastingResult barrier
            = distance > 25.f ? path.rays->castRay(probe, probe + p.direction * (distance - 25.f), solid)
                              : MWPhysics::RayCastingResult{};
        const bool ledge = start.z() - dest.z() > 32.f;
        if (!ledge && !barrier.mHit && !chasing && leap == Leap::Situational)
            return {};

        const bool lunge = !ledge && !barrier.mHit && chasing && roll > .25f;
        p.openGround = !ledge && !barrier.mHit;
        if (p.openGround && leap == Leap::OpenGround && distance < MinOpenLeapDistance)
            return {};
        const auto targetHalf = path.world->getHalfExtents(target);
        const float minSeparation = path.radius + std::max(targetHalf.x(), targetHalf.y()) + 6.f;
        float strike = std::max(minSeparation, std::clamp(reach * .62f, 58.f, 84.f));
        float twiceObstacleCenter = 0.f;
        if (barrier.mHit)
        {
            // Centre the arc over the obstacle. A fixed landing offset can
            // clip the near corner even when a slightly shorter jump fits.
            strike = 60.f;
            const auto back = path.rays->castRay(probe + p.direction * (distance - 25.f), probe, solid);
            if (!ledge && back.mHit)
            {
                twiceObstacleCenter = (barrier.mHitPos - probe + (back.mHitPos - probe)) * p.direction;
                strike = std::clamp(distance - twiceObstacleCenter, 60.f, std::clamp(reach * .75f, 60.f, 88.f));
            }
        }
        const float ahead = std::clamp(retreat, 0.f, lunge ? 100.f : 38.f);
        const float travel = distance - strike + ahead;
        p.targetReach = reach;
        // A console jump can start in place. AI still needs forward travel.
        // On open ground, try landing a little short of the ideal point if
        // the fighter's hull clips the target or uneven terrain there.
        const bool openJump = p.openGround && !lunge;
        const float minimum = !openJump ? 48.f : (forced ? 0.f : 24.f);
        const float first = openJump ? std::clamp(travel, 0.f, 340.f) : travel;
        if (first < minimum || first > 340.f)
            return {};
        const auto tryLanding = [&](float advance) {
            const auto end = start + p.direction * advance;
            const auto floor = path.rays->castRay(end + up * (dest.z() - start.z() + 44.f),
                end + up * (dest.z() - start.z() - 48.f), solid);
            if (!floor.mHit || std::abs(floor.mHitPos.z() - dest.z()) > 36.f)
                return false;
            p.landing = floor.mHitPos + up;
            if (openJump)
            {
                // A centre ray can leave the uphill edge of the hull inside
                // the floor. Find clearance within a small step of the surface.
                const auto above = p.landing + up * 12.f;
                while (p.landing.z() < above.z() && !path.clear(above, p.landing))
                    p.landing += up * 2.f;
                if (p.landing.z() >= above.z())
                    return false;
            }
            p.drop = start.z() - p.landing.z();
            return p.drop <= 66.f + .75f * skill && p.drop >= -48.f && path.supported(p.landing)
                && path.safeGroundBetween(start, p.direction, advance, p.drop);
        };
        if (openJump)
        {
            for (float inset : { 0.f, 16.f, 32.f, 48.f })
            {
                const float advance = std::max(minimum, first - inset);
                if (tryLanding(advance) && path.jump(p, start, advance, false, 0.f, skill))
                    return p;
                if (advance <= minimum)
                    break;
            }
            return {};
        }
        if (!tryLanding(first))
            return {};
        if (lunge)
        {
            p.action = roll < .62f ? BrutalNpcAction::AttackForward : BrutalNpcAction::AttackLong;
            p.run = std::clamp(travel - ahead * .3f, 55.f, 155.f);
            // The retreating target may be in the path now. Ground specials
            // have normal actor collision and recheck support at each step.
            if (path.rays->castSphere(start + up * path.half.z(),
                    start + p.direction * p.run + up * path.half.z(), path.radius, solid).mHit)
                return {};
            return p;
        }
        if (path.jump(p, start, travel, barrier.mHit, twiceObstacleCenter, skill))
            return p;
        return {};
    }

    bool NpcApproach::launch(const MWWorld::Ptr& actor, const MWWorld::Ptr& target)
    {
        const Corridor path{ actor };
        const auto start = actor.getRefData().getPosition().asVec3();
        if (!path.world->isOnGround(actor))
            return false;

        // Re-acquire the live target at the actual takeoff frame so windup time
        // does not send the warrior leaping blindly to stale ground.
        if (!target.isEmpty() && target.isInCell() && target.getRefData().isEnabled()
            && !target.getClass().getCreatureStats(target).isDead()
            && path.world->isOnGround(target) && !path.world->isSwimming(target)
            && !path.world->isFlying(target) && path.world->getLOS(actor, target))
        {
            const auto liveDest = target.getRefData().getPosition().asVec3();
            osg::Vec3f toTarget = liveDest - start;
            toTarget.z() = 0.f;
            const float dist = toTarget.normalize();
            const float skill = std::clamp(actor.getClass().getSkill(actor, ESM::Skill::Acrobatics), 0.f, 100.f);
            if (dist >= 52.f && dist <= MaxDistance + 60.f && start.z() >= liveDest.z() - 48.f
                && start.z() - liveDest.z() <= 66.f + .75f * skill)
            {
                const auto targetHalf = path.world->getHalfExtents(target);
                const float minSeparation = path.radius + std::max(targetHalf.x(), targetHalf.y()) + 6.f;
                const float strike = std::max(minSeparation, std::clamp(targetReach * .60f, 54.f, 80.f));
                const float liveTravel = dist - strike;
                if (liveTravel >= 44.f && liveTravel <= 340.f)
                {
                    const auto liveEnd = start + toTarget * liveTravel;
                    const auto floor = path.rays->castRay(liveEnd + up * (liveDest.z() - start.z() + 44.f),
                        liveEnd + up * (liveDest.z() - start.z() - 48.f), solid);
                    if (floor.mHit && std::abs(floor.mHitPos.z() - liveDest.z()) <= 36.f)
                    {
                        const auto liveLanding = floor.mHitPos + up;
                        const float liveDrop = start.z() - liveLanding.z();
                        if (liveDrop <= 66.f + .75f * skill && liveDrop >= -48.f && path.supported(liveLanding)
                            && path.safeGroundBetween(start, toTarget, liveTravel, liveDrop))
                        {
                            NpcApproach updated = *this;
                            updated.direction = toTarget;
                            updated.landing = liveLanding;
                            updated.drop = liveDrop;
                            const float uphillMin = liveDrop < 0.f ? (-liveDrop + 30.f) : 0.f;
                            const float desiredLift = openGround
                                ? std::max(std::clamp(38.f + liveTravel * .10f, 42.f, 64.f), uphillMin)
                                : std::max(lift, uphillMin);
                            for (float candidate : { desiredLift, desiredLift + 16.f, std::max(34.f, uphillMin) })
                            {
                                updated.lift = candidate;
                                if (path.arc(updated, start))
                                {
                                    *this = updated;
                                    path.world->rotateObject(actor, { 0.f, 0.f, std::atan2(direction.x(), direction.y()) });
                                    break;
                                }
                            }
                        }
                    }
                }
            }
        }

        auto horizontal = landing - start;
        horizontal.z() = 0.f;
        // Recheck the real departure point after windup. A moving crate,
        // closing door or another actor can invalidate the original plan.
        if (!path.supported(landing) || !path.arc(*this, start))
            return false;
        auto& stats = actor.getClass().getCreatureStats(actor);
        drop = std::max(0.f, start.z() - landing.z());
        stats.mBrutalLeapLaunch = horizontal / flight + up * std::sqrt(2.f * gravity * lift);
        launched = true;
        return true;
    }

    float NpcApproach::travel(float time) const
    {
        // Preserve the approach rhythm. The long lunge plants much later
        // than the quick one. Shorten the recovery step in tight interiors.
        const float frame = time * 24.f;
        const auto sample = [frame](const auto& points, float interval) {
            const float f = std::clamp(frame / interval, 0.f, static_cast<float>(points.size() - 1));
            const auto idx = std::min(static_cast<std::size_t>(f), points.size() - 2);
            return std::lerp(points[idx], points[idx + 1], f - idx);
        };
        if (jump())
        {
            static constexpr std::array approach{ 0.f, 6.3f, 24.9f, 52.2f };
            return run * std::min(1.f, sample(approach, 5.f) / 41.28f);
        }
        static constexpr std::array quick{ 0.f, 7.6f, 50.6f, 86.6f, 102.8f, 117.2f, 120.f };
        static constexpr std::array slow{ 0.f, 2.9f, 11.3f, 22.8f, 43.7f, 78.f, 94.1f, 102.1f, 107.3f, 109.5f, 110.f };
        const bool forward = action == BrutalNpcAction::AttackForward;
        const float distance = forward ? sample(quick, 6.f) : sample(slow, 5.f);
        const float hit = forward ? 80.6f : 43.7f;
        const float end = forward ? quick.back() : slow.back();
        return run * std::min(distance / hit, 1.f) + 22.f * std::max(0.f, (distance - hit) / (end - hit));
    }
}
