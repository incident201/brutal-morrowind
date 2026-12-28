#include "mtphysics.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include <Jolt/Physics/Body/MassProperties.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ShapeCast.h>

#include <components/misc/brutalconstants.hpp>
#include <components/misc/constants.hpp>
#include <components/physicshelpers/rigidsurface.hpp>

#include "constants.hpp"
#include "dynamics.hpp"
#include "joltfilters.hpp"
#include "limbsevering.hpp"
#include "ragdollcontrol.hpp"
#include "ragdollenhancement.hpp"

namespace MWPhysics
{
    namespace
    {
        float transformError(const JPH::RMat44& actual, const JPH::RMat44& expected)
        {
            float error = JPH::Vec3(actual.GetTranslation() - expected.GetTranslation()).Abs().ReduceMax();
            for (unsigned i = 0; i < 3; ++i)
                error = std::max(error, (actual.GetColumn3(i) - expected.GetColumn3(i)).Abs().ReduceMax());
            return error;
        }

        struct RestingSurface final : JPH::ObjectLayerFilter
        {
            explicit RestingSurface(bool actors = false) : mActors(actors) {}
            bool ShouldCollide(JPH::ObjectLayer layer) const override
            {
                return (mActors && layer == ObjectLayers::ACTOR) || layer == ObjectLayers::RAGDOLL
                    || FixedScenery{}.ShouldCollide(layer);
            }
            bool mActors;
        };

        // The standing actor exists until all its new links are registered.
        // Its own cylinder must not displace the body being fitted.
        struct IgnoreOwner final : JPH::BodyFilter
        {
            IgnoreOwner(const PhysicsTaskScheduler& scheduler, const std::vector<JPH::Body*>& parts,
                bool separateFragments = false)
                : mScheduler(scheduler), mParts(parts), mOwner(scheduler.getUserPointer(parts.front()))
                , mSeparateFragments(separateFragments)
            {
            }
            bool isSibling(const JPH::Body* other) const
            {
                if (!mSeparateFragments || !mOwner || !other || other->GetObjectLayer() != ObjectLayers::RAGDOLL)
                    return false;
                const auto* holder = mScheduler.getUserPointer(other);
                return holder && holder->getPtr() == mOwner->getPtr();
            }

            bool ShouldCollideLocked(const JPH::Body& other) const override
            {
                if (mSeparateFragments && other.GetObjectLayer() == ObjectLayers::RAGDOLL)
                    return std::find(mParts.begin(), mParts.end(), &other) == mParts.end();
                if (other.GetObjectLayer() != ObjectLayers::ACTOR && other.GetObjectLayer() != ObjectLayers::RAGDOLL)
                    return true;
                // A registered body without a scene reference can still
                // appear in its own support sweep.
                if (!mOwner)
                    return std::find(mParts.begin(), mParts.end(), &other) == mParts.end();
                const auto* holder = mScheduler.getUserPointer(&other);
                return !holder || holder->getPtr() != mOwner->getPtr();
            }
            const PhysicsTaskScheduler& mScheduler;
            const std::vector<JPH::Body*>& mParts;
            const PtrHolder* mOwner;
            const bool mSeparateFragments;
        };

        // Sleeping bodies have no current manifold. A ray from the pelvis
        // misses stair edges and can mistake a gap under one part for a gap
        // under the entire body. Sweep all the actual shapes instead.
        float supportDistance(const JPH::NarrowPhaseQuery& query, const std::vector<JPH::Body*>& parts,
            JPH::Vec3Arg offset, const IgnoreOwner& owner, bool residentOnly, float reach = sStepSizeDown,
            const JPH::ObjectLayerFilter& surfaces = RestingSurface{}, JPH::Vec3* surfacePoint = nullptr,
            float highestSupport = std::numeric_limits<float>::max())
        {
            struct Support final : JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector>
            {
                float mLocalCeiling;
                void AddHit(const JPH::ShapeCastResult& hit) override
                {
                    if (hit.mContactPointOn2.GetZ() <= mLocalCeiling
                        && hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()).GetZ() < -.5f)
                        JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector>::AddHit(hit);
                }
            } support;
            const JPH::Vec3 travel(0, 0, -reach);
            JPH::ShapeCastSettings settings;
            settings.mUseShrunkenShapeAndConvexRadius = true;
            for (const auto* body : parts)
            {
                if (residentOnly && !body->IsInBroadPhase())
                    continue;
                auto pose = body->GetCenterOfMassTransform();
                pose.SetTranslation(pose.GetTranslation() + offset);
                // Cast contact points are relative to the per-link base offset.
                support.mLocalCeiling = highestSupport - static_cast<float>(pose.GetTranslation().GetZ());
                const float previous = support.GetEarlyOutFraction();
                query.CastShape(JPH::RShapeCast(body->GetShape(), JPH::Vec3::sReplicate(1.f), pose, travel),
                    settings, pose.GetTranslation(), support, {}, surfaces, owner);
                if (surfacePoint && support.HadHit() && support.GetEarlyOutFraction() < previous)
                    *surfacePoint = JPH::Vec3(pose.GetTranslation() + support.mHit.mContactPointOn2);
                if (support.HadHit() && support.mHit.mFraction <= 0.f)
                    return 0.f;
            }
            return support.HadHit() ? reach * support.mHit.mFraction : reach;
        }

        PhysicsSystemHelpers::SurfaceSide surfaceSide(const JPH::Body& body, const JPH::SubShapeID& id)
        {
            if (body.GetObjectLayer() == ObjectLayers::RIGID_SURFACE)
            {
                JPH::SubShapeID remainder;
                const auto* leaf = body.GetShape()->GetLeafShape(id, remainder);
                if (leaf && leaf->GetSubType() == JPH::EShapeSubType::Mesh)
                    return PhysicsSystemHelpers::getSurfaceSide(static_cast<const JPH::MeshShape&>(*leaf), remainder);
            }
            return PhysicsSystemHelpers::SurfaceSide::Single;
        }

        bool returningToAnchor(
            const JPH::PhysicsSystem& world, const JPH::ShapeCastResult& hit, JPH::RVec3Arg origin, JPH::Vec3Arg anchor)
        {
            const auto* other = world.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID2);
            if (!other || surfaceSide(*other, hit.mSubShapeID2) == PhysicsSystemHelpers::SurfaceSide::Single)
                return false;
            // A sphere cast has no supporting face in its result.
            const auto point = origin + hit.mContactPointOn2;
            const auto normal = other->GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, point);
            return normal.Dot(JPH::Vec3(JPH::RVec3(anchor) - point)) < 0.f;
        }

        JPH::Vec3 clipTranslation(const JPH::PhysicsSystem& world, const std::vector<JPH::Body*>& parts,
            JPH::Vec3 shift, std::optional<JPH::Vec3> safeAnchor, bool escapingOverlap = false,
            const JPH::BodyFilter* escape = nullptr)
        {
            const auto& query = world.GetNarrowPhaseQuery();
            // Only restrict motion into an obstacle. A boot touching the ground
            // must not prevent the entire rig moving away from that same ground.
            const FixedScenery scenery;
            const auto scale = JPH::Vec3::sReplicate(1.f);
            JPH::ShapeCastSettings settings;
            settings.mReturnDeepestPoint = true;
            settings.mUseShrunkenShapeAndConvexRadius = true;
            settings.mCollectFacesMode = JPH::ECollectFacesMode::CollectFaces;
            for (const auto* body : parts)
            {
                JPH::AllHitCollisionCollector<JPH::CastShapeCollector> obstacles;
                const auto pose = body->GetCenterOfMassTransform();
                const auto travel = shift;
                query.CastShape(JPH::RShapeCast(body->GetShape(), scale, pose, travel), settings, pose.GetTranslation(),
                    obstacles, {}, scenery);
                for (const auto& obstacle : obstacles.mHits)
                {
                    // An ESM pose may already straddle a thin surface. Let
                    // the overlap query choose which way clears it. Stop at
                    // any new surface encountered along the way.
                    if (escapingOverlap && obstacle.mFraction == 0.f)
                        continue;
                    if (escape && safeAnchor && !escape->ShouldCollide(obstacle.mBodyID2))
                    {
                        // Only the part of an initial obstruction below the
                        // actor can be traversed to reach the original room.
                        const auto point = pose.GetTranslation() + obstacle.mContactPointOn2;
                        if (point.GetZ() < safeAnchor->GetZ())
                            continue;
                        const auto* other = world.GetBodyLockInterfaceNoLock().TryGetBody(obstacle.mBodyID2);
                        if (other && surfaceSide(*other, obstacle.mSubShapeID2) == PhysicsSystemHelpers::SurfaceSide::Back)
                            continue;
                    }
                    // A newly animated limb can start wholly beyond an
                    // open sheet. Its second side must still let the limb
                    // return to the side occupied by the standing actor.
                    if (safeAnchor && returningToAnchor(world, obstacle, pose.GetTranslation(), *safeAnchor))
                        continue;
                    const auto& face = obstacle.mShape2Face;
                    if (face.size() == 3 && obstacle.mFraction == 0.f
                        && (face[1] - face[0]).Cross(face[2] - face[0]).Dot(shift) >= 0.f)
                        continue;
                    const auto n = obstacle.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
                    const auto excess = n.Dot(shift - obstacle.mFraction * travel);
                    if (excess > .001f)
                        shift -= n * excess;
                }
            }
            return shift;
        }

        // A 0.5.2 reference can already be underground. If a link is
        // wholly beyond a one-sided floor, a downward sweep of the saved
        // pose cannot see that floor. Trace across connected links only,
        // never from a previous cell or the top of the building.
        float straddledFloorLift(const JPH::PhysicsSystem& world,
            const std::vector<RagdollEnhancement::ConeTwist*>& joints)
        {
            const FixedScenery scenery;
            float lift = 0.f;
            for (const auto* joint : joints)
            {
                const auto* high = &joint->parent();
                const auto* low = &joint->child();
                if (high->GetCenterOfMassPosition().GetZ() < low->GetCenterOfMassPosition().GetZ())
                    std::swap(high, low);
                const auto start = high->GetCenterOfMassPosition();
                const auto center = low->GetCenterOfMassPosition();
                auto end = center;
                end.SetZ(shapeBottom(*low->GetShape(), low->GetCenterOfMassTransform()));
                const JPH::RRayCast ray(start, JPH::Vec3(end - start));
                JPH::RayCastResult hit;
                if (!world.GetNarrowPhaseQuery().CastRay(ray, hit, {}, scenery) || hit.mFraction <= 0.f)
                    continue;
                const auto* other = world.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID);
                if (!other)
                    continue;
                const auto point = ray.GetPointOnRay(hit.mFraction);
                const auto normal = other->GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, point);
                if (normal.GetZ() < .5f)
                    continue;
                const auto rotation = JPH::Quat::sFromTo(normal, JPH::Vec3::sAxisZ()) * low->GetRotation();
                const float support = shapeBottom(*low->GetShape(),
                    JPH::RMat44::sRotationTranslation(rotation, JPH::RVec3::sZero()));
                const float depth = normal.Dot(JPH::Vec3(point - center)) - support;
                if (depth > world.GetPhysicsSettings().mSpeculativeContactDistance)
                    lift = std::max(lift, depth / normal.GetZ());
            }
            return lift;
        }

        // A body under a standing actor often has a vertical separation
        // normal. Flattening it magnifies numerical noise or moves the body
        // further into the actor. Sweep back from the sides instead and keep
        // the shortest horizontal correction that clears every link.
        JPH::Vec3 clearStandingActor(const std::vector<JPH::Body*>& parts, JPH::Vec3Arg shift,
            const JPH::Body& actor, JPH::Vec3 normal, float reach, float margin)
        {
            const auto shape = actor.GetTransformedShape();
            const auto start = parts.front()->GetCenterOfMassPosition() + shift;
            auto away = JPH::Vec3(start - actor.GetCenterOfMassPosition());
            away.SetZ(0.f);
            const auto x = JPH::Vec3::sAxisX(), y = JPH::Vec3::sAxisY();
            JPH::Vec3 best = JPH::Vec3::sZero();
            JPH::ShapeCastSettings settings;
            settings.mUseShrunkenShapeAndConvexRadius = true;
            normal.SetZ(0.f);
            for (const auto& direction : { normal.NormalizedOr(x), away.NormalizedOr(x), x, -x, y, -y,
                     (x + y).Normalized(), (x - y).Normalized(), (-x + y).Normalized(), (-x - y).Normalized() })
            {
                const auto travel = direction * reach;
                JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> hit;
                for (const auto* body : parts)
                {
                    auto pose = body->GetCenterOfMassTransform();
                    pose.SetTranslation(pose.GetTranslation() + shift + travel);
                    shape.CastShape(JPH::RShapeCast(body->GetShape(), JPH::Vec3::sReplicate(1.f), pose, -travel),
                        settings, start, hit);
                    if (hit.HadHit() && hit.mHit.mFraction <= 0.f)
                        break;
                }
                if (!hit.HadHit() || hit.mHit.mFraction <= 0.f)
                    continue;
                const auto offset = direction * ((1.f - hit.mHit.mFraction) * reach + margin);
                if (best.IsNearZero() || offset.LengthSq() < best.LengthSq())
                    best = offset;
            }
            return best;
        }

        struct RestingPose
        {
            JPH::Vec3 mTranslation;
            bool mPinned;
        };

        // ESM death poses were authored against the standing actor's collision
        // bounds. Fit the connected body on the detailed surface before it goes
        // to sleep. Simulating a fall here would also let currents, gravity and
        // buoyancy carry a quest corpse away before it has ever been touched.
        RestingPose fitRestingPose(const JPH::PhysicsSystem& world, const std::vector<JPH::Body*>& parts,
            const IgnoreOwner& owner, std::optional<JPH::Vec3> safeAnchor, bool rebuilt = false,
            float reach = sStepSizeDown, bool resized = false,
            float highestSupport = std::numeric_limits<float>::max())
        {
            const bool clearActors = safeAnchor.has_value();
            // A 0.5.2 rigid assembly could have been captured airborne
            // during a solver failure. Find the first real support within
            // one body length before putting the rebuilt skeleton to sleep.
            if (rebuilt)
            {
                JPH::AABox bounds;
                for (const auto* body : parts)
                    bounds.Encapsulate(body->GetWorldSpaceBounds());
                reach = std::max(reach, bounds.GetSize().Length());
            }
            const auto& query = world.GetNarrowPhaseQuery();
            auto best = JPH::Vec3::sZero();
            // Prefer a supported pose clear of solid geometry. Only then
            // separate it from standing actors, who can also move away.
            bool buried = false;
            std::pair<float, float> bestDepth{ std::numeric_limits<float>::max(), 0.f };
            JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
            // Sleeping poses restored from a save need not be nudged closer
            // than Jolt's contact envelope. Re-fitting on every cell visit
            // would accumulate displacement from tiny changes in the skin.
            const auto& settings = world.GetPhysicsSettings();
            const float contactDistance = clearActors ? settings.mPenetrationSlop : settings.mSpeculativeContactDistance;
            JPH::IgnoreMultipleBodiesFilter initialOverlaps;
            bool straddled = false;
            const auto project = [&](JPH::Vec3 shift, const JPH::BodyFilter* escape = nullptr) {
                auto previous = shift;
                for (int attempt = 0; attempt < 2 * sMaxIterations; ++attempt)
                {
                    if (!shift.IsNearZero())
                        shift = clipTranslation(world, parts, shift, safeAnchor, true, escape);
                    if (attempt > 0 && (shift - previous).LengthSq() < 1.e-6f)
                        break;
                    previous = shift;
                    // A cut changes the collision surface at the joint. Free a new
                    // hull intersecting the floor without landing a flying fragment.
                    if (!resized)
                    {
                        const float distance = supportDistance(query, parts, shift, owner, false, reach);
                        if (distance == reach && !shift.IsNearZero())
                            break; // Do not move off a ledge to make room for an actor.
                        if (distance > contactDistance && distance < reach)
                            shift.SetZ(shift.GetZ() - distance);
                    }

                    // A standing actor can be inside the newly lowered
                    // hull of a large creature. Keep an already seated save
                    // anchored when an actor merely walks onto the corpse.
                    const RestingSurface surfaces(!resized && (clearActors || !shift.IsNearZero()));
                    hits.Reset();
                    for (const auto* body : parts)
                    {
                        auto pose = body->GetCenterOfMassTransform();
                        pose.SetTranslation(pose.GetTranslation() + shift);
                        query.CollideShape(body->GetShape(), JPH::Vec3::sReplicate(1.f), pose, {},
                            pose.GetTranslation(), hits, {}, surfaces, owner);
                    }
                    std::pair<float, float> depth{};
                    bool deepSibling = false;
                    bool belowSupport = false;
                    auto solid = JPH::Vec3::sZero();
                    const JPH::Body* actor = nullptr;
                    auto actorNormal = JPH::Vec3::sZero();
                    // Resolve the deepest plane first, then project the correction
                    // onto the other contact planes. A single contact can otherwise
                    // push a body back and forth in a corner or under a boulder.
                    hits.Sort();
                    for (const auto& hit : hits.mHits)
                    {
                        if (hit.mPenetrationDepth <= sCollisionMargin)
                            continue;
                        const auto* other = world.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID2);
                        if (other && other->GetObjectLayer() == ObjectLayers::ACTOR)
                        {
                            if (!actor && (clearActors || hit.mPenetrationDepth > settings.mMaxPenetrationDistance))
                            {
                                actor = other;
                                actorNormal = -hit.mPenetrationAxis;
                                depth.second = hit.mPenetrationDepth;
                            }
                            continue;
                        }
                        // A bent paw can be embedded in the belly when the
                        // two hulls first become independent. Separate them
                        // before the solver can drive the paw through the floor.
                        deepSibling |= hit.mPenetrationDepth > contactDistance && owner.isSibling(other);
                        depth.first = std::max(depth.first, hit.mPenetrationDepth);
                        const auto n = hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
                        belowSupport |= n.GetZ() < -.5f && hit.mPenetrationDepth > contactDistance;
                        if (clearActors && attempt == 0 && shift.IsNearZero() && other && other->IsStatic())
                        {
                            const auto id = hit.mBodyID2;
                            if (initialOverlaps.ShouldCollide(id))
                                initialOverlaps.IgnoreBody(id);
                            // An open floor can cut through a long pose. Detect both
                            // sides on the same mesh, not a separate ceiling above it.
                            if (!straddled && n.GetZ() > .5f
                                && surfaceSide(*other, hit.mSubShapeID2) == PhysicsSystemHelpers::SurfaceSide::Back)
                                straddled = std::any_of(
                                    hits.mHits.begin(), hits.mHits.end(), [&](const auto& opposite) {
                                        return opposite.mBodyID2 == id && opposite.mPenetrationDepth > sCollisionMargin
                                            && opposite.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()).GetZ() < -.5f;
                                    });
                        }
                        solid += n * std::max(0.f, hit.mPenetrationDepth - n.Dot(solid));
                    }
                    if (!clearActors && attempt == 0 && shift.IsNearZero() && !belowSupport && !deepSibling)
                    {
                        // An intact pose is already supported. Keep even deliberate overhead contacts.
                        bestDepth = {};
                        break;
                    }
                    if (depth < bestDepth || (depth == bestDepth && shift.LengthSq() < best.LengthSq()))
                    {
                        best = shift;
                        bestDepth = depth;
                        buried = belowSupport;
                    }
                    if (depth.first == 0.f && !actor)
                        break;
                    auto step = solid;
                    // The correction is subtracted below. Let gravity settle
                    // a resized piece downwards through normal contact steps.
                    if (resized && step.GetZ() > 0.f)
                        step.SetZ(0.f);
                    float limit = sStepSizeDown;
                    const bool separating = depth.first == 0.f && actor;
                    if (separating)
                    {
                        const auto extents = actor->GetWorldSpaceBounds().GetExtent();
                        limit += std::max(extents.GetX(), extents.GetY());
                        step = -clearStandingActor(parts, shift, *actor, actorNormal, limit, settings.mSpeculativeContactDistance);
                    }
                    // A legacy pose can straddle the floor by more than a
                    // step. Keep the search local in the horizontal plane,
                    // but allow the full correction out of a support face.
                    // clipTranslation still stops it at new obstacles.
                    auto search = shift - step;
                    if (separating || (!clearActors && belowSupport && search.GetZ() > 0.f))
                        search.SetZ(0.f);
                    if (step.IsNearZero() || search.LengthSq() > limit * limit)
                        break;
                    shift -= step;
                }
            };

            if (resized && reach > contactDistance)
            {
                // A new hull can grow through a thin, one-sided floor in a
                // single SetShape. From underneath, an overlap query can
                // miss that face entirely. Sweep just the added depth from
                // the old support side, respecting stairs and sloped ground.
                const float sweep = reach + 2.f * contactDistance;
                auto point = JPH::Vec3::sZero();
                const float gap = supportDistance(query, parts, JPH::Vec3(0, 0, sweep),
                    owner, true, sweep, FixedScenery{}, &point, highestSupport);
                if (gap > 0.f && gap + contactDistance < sweep)
                {
                    best.SetZ(sweep - gap);
                    // The replacement can be wholly under a double-sided floor.
                    // Let clipTranslation return it through that floor, but keep
                    // the ceiling and walls on the far side of the contact solid.
                    safeAnchor = point + JPH::Vec3(0, 0, contactDistance);
                }
            }
            project(best);
            // A corner can trap a limb below the supporting surface. Try
            // nearby approaches, always sweeping from the original pose.
            // Overhead objects can be intentional (a hanging trophy or an
            // anchored corpse). Do not move a body around or on top of them.
            if (!resized && (buried || (bestDepth.first == 0.f && bestDepth.second > 0.f)))
            {
                const auto x = JPH::Vec3::sAxisX(), y = JPH::Vec3::sAxisY();
                for (const auto& direction : { x, -x, y, -y, x + y, x - y, -x + y, -x - y })
                    project(direction.Normalized() * (Constants::sStepSizeUp * .5f));
            }
            // Escape the reverse of a floor in a cluster of rocks before
            // sweeping down. The ascent still respects authored surfaces,
            // including any overhang in the same mesh. The support sweep
            // and final overlap test consider both sides.
            if (straddled && buried && bestDepth.first > settings.mSpeculativeContactDistance)
                project(JPH::Vec3(0, 0, sStepSizeDown), &initialOverlaps);
            return { best, clearActors && buried && bestDepth.first > settings.mSpeculativeContactDistance };
        }

        // A wide, authored pose can have a limb under furniture while its
        // trunk intersects the floor. If translation alone failed, pivot the
        // assembly between the opposing contact points. The same transform
        // is applied to every link, preserving all the joint frames.
        void fitUnderOverhang(JPH::PhysicsSystem& world, const std::vector<JPH::Body*>& parts, const IgnoreOwner& owner)
        {
            const auto origin = parts.front()->GetCenterOfMassPosition();
            const auto& settings = world.GetPhysicsSettings();
            JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
            const auto collect = [&](JPH::RMat44Arg correction, float separation, bool actors) {
                hits.Reset();
                JPH::CollideShapeSettings options;
                options.mMaxSeparationDistance = separation;
                for (const auto* body : parts)
                    world.GetNarrowPhaseQuery().CollideShape(body->GetShape(), JPH::Vec3::sReplicate(1.f),
                        correction * body->GetCenterOfMassTransform(), options, origin, hits, {},
                        RestingSurface(actors), owner);
            };

            collect(JPH::RMat44::sIdentity(), 0.f, false);
            float lift = 0.f, lower = 0.f;
            JPH::Vec3 floor = JPH::Vec3::sZero(), ceiling = JPH::Vec3::sZero();
            for (const auto& hit : hits.mHits)
            {
                const float z = hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()).GetZ();
                if (z < -.5f && hit.mPenetrationDepth > -z * lift)
                {
                    lift = -hit.mPenetrationDepth / z;
                    floor = hit.mContactPointOn2;
                }
                else if (z > .5f && hit.mPenetrationDepth > z * lower)
                {
                    lower = hit.mPenetrationDepth / z;
                    ceiling = hit.mContactPointOn2;
                }
            }
            const auto span = ceiling - floor;
            if (lift <= 0.f || lower <= 0.f
                || span.GetX() * span.GetX() + span.GetY() * span.GetY() < (lift + lower) * (lift + lower))
                return;
            const auto turn
                = JPH::Quat::sFromTo(span, span - JPH::Vec3(0, 0, lift + lower + settings.mPenetrationSlop));
            const auto pivot = origin + floor;
            const auto correction = JPH::RMat44::sRotationTranslation(turn, pivot + JPH::Vec3(0, 0, lift))
                * JPH::RMat44::sTranslation(-pivot);
            // Bound the motion of the furthest tip, even on a long tentacle.
            for (const auto* body : parts)
            {
                const auto center = body->GetCenterOfMassPosition();
                const auto radius = body->GetWorldSpaceBounds().GetExtent().Length();
                if ((correction * center - center).Length() + 2.f * turn.GetXYZ().Length() * radius
                    > settings.mMaxPenetrationDistance)
                    return;
            }
            collect(correction, settings.mSpeculativeContactDistance, true);
            bool supported = false;
            for (const auto& hit : hits.mHits)
            {
                if (hit.mPenetrationDepth > sCollisionMargin)
                    return;
                supported |= hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()).GetZ() < -.5f;
            }
            if (supported)
                for (auto* body : parts)
                    world.GetBodyInterfaceNoLock().SetPositionAndRotation(body->GetID(), correction * body->GetPosition(),
                        (turn * body->GetRotation()).Normalized(), JPH::EActivation::DontActivate);
        }

        // Mutable order is required by Jolt's batch add/remove operations.
        std::vector<JPH::BodyID> bodyIds(const std::vector<JPH::Body*>& parts, bool residentOnly = false)
        {
            std::vector<JPH::BodyID> ids;
            ids.reserve(parts.size());
            for (const auto* body : parts)
                if (!residentOnly || body->IsInBroadPhase())
                    ids.push_back(body->GetID());
            return ids;
        }

        std::vector<JPH::Constraint*> jointConstraints(const std::vector<RagdollEnhancement::ConeTwist*>& joints)
        {
            std::vector<JPH::Constraint*> result;
            result.reserve(joints.size());
            for (const auto* joint : joints)
                result.push_back(joint->constraint());
            return result;
        }
    }

    void PhysicsTaskScheduler::changeRagdollVelocities(const std::vector<std::pair<JPH::Body*, JPH::Vec3>>& changes)
    {
        for (const auto& [body, change] : changes)
            if (body->IsDynamic())
                bodies().AddLinearVelocity(body->GetID(), change);
    }

    void PhysicsTaskScheduler::configureRagdoll(RagdollStepAction* action, const RagdollControlConfig& config)
    {
        action->configure(config, &mWorld);
    }

    bool PhysicsTaskScheduler::applyRagdollImpact(RagdollStepAction* action, const RagdollImpact& event)
    {
        return action->impact(event);
    }

    bool PhysicsTaskScheduler::applyRagdollKick(RagdollStepAction* action, std::size_t part,
        const JPH::Vec3& point, const JPH::Vec3& velocity, std::uint64_t id)
    {
        return action->kick(part, point, velocity, id);
    }

    bool PhysicsTaskScheduler::hasRagdollInBox(const JPH::AABox& box) const
    {
        JPH::AnyHitCollisionCollector<JPH::CollideShapeBodyCollector> collector;
        mWorld.GetBroadPhaseQuery().CollideAABox(box, collector,
            JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::MOVING),
            JPH::SpecifiedObjectLayerFilter(ObjectLayers::RAGDOLL));
        return collector.HadHit();
    }

    bool PhysicsTaskScheduler::applyRagdollCorpseImpulse(RagdollStepAction* action, std::size_t part,
        const JPH::Vec3& point, const JPH::Vec3& localDeltaV, const JPH::Vec3& carryDeltaV, bool isMelee)
    {
        if (!action)
            return false;
        return action->corpseImpulse(part, point, localDeltaV, carryDeltaV, isMelee);
    }

    bool PhysicsTaskScheduler::applyRagdollCorpseImpulseAtPoint(RagdollStepAction* action,
        const JPH::Vec3& point, const JPH::Vec3& localDeltaV, const JPH::Vec3& carryDeltaV, bool isMelee,
        unsigned ignoredFragmentMask)
    {
        if (!action)
            return false;
        return action->corpseImpulseAtPoint(
            point, localDeltaV, carryDeltaV, isMelee, ignoredFragmentMask);
    }

    bool PhysicsTaskScheduler::applyRagdollGroundFinisherImpulse(RagdollStepAction* action,
        const JPH::Vec3& point, float strength, bool pullOut)
    {
        if (!action)
            return false;
        return action->groundFinisherImpulse(point, strength, pullOut);
    }

    std::map<std::string, double> PhysicsTaskScheduler::readRagdollControl(
        RagdollStepAction* action, const std::vector<JPH::Body*>& bodies) const
    {
        auto result = action->snapshot();
        // Express mechanical energy as an equivalent fall height. On a
        // large creature a light foot can move much faster than the trunk.
        // Include angular energy in Jolt's principal frame as well.
        const auto gravity = mWorld.GetGravity();
        double totalMass = 0, potential = 0, kinetic = 0;
        double maxSpinSpeedSquared = 0;
        double penetration = 0;
        double actorPenetration = 0;
        unsigned footContacts = 0;
        unsigned slideContacts = 0;
        unsigned bodyPushes = 0;
        unsigned contacts = 0;
        double sceneryPenetration = 0;
        unsigned supports = 0, walls = 0;
        JPH::RVec3 support = JPH::RVec3::sZero();
        JPH::Vec3 supportSlip = JPH::Vec3::sZero();
        float deepestSupport = -std::numeric_limits<float>::max();
        // A diagnostic query measures real overlap even for two sleeping
        // islands, which no longer generate contact events each frame.
        JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
        JPH::CollideShapeSettings settings;
        settings.mMaxSeparationDistance = mWorld.GetPhysicsSettings().mPenetrationSlop * 2.f;
        for (std::size_t link = 0; link < bodies.size(); ++link)
        {
            const auto* body = bodies[link];
            if (!body->IsInBroadPhase())
                continue;
            if (body->IsDynamic())
            {
                const auto& motion = *body->GetMotionProperties();
                if (motion.GetInverseMass() > 0.f)
                {
                    const double mass = 1. / motion.GetInverseMass();
                    totalMass += mass;
                    const auto work = body->GetCenterOfMassPosition().Dot(JPH::RVec3(gravity));
                    potential -= mass * motion.GetGravityFactor() * work;
                    kinetic += .5 * mass * body->GetLinearVelocity().LengthSq();
                    const auto axes = body->GetRotation() * motion.GetInertiaRotation();
                    const auto omega = axes.Conjugated() * body->GetAngularVelocity();
                    const auto inverse = motion.GetInverseInertiaDiagonal();
                    double rotation = 0;
                    for (int i = 0; i < 3; ++i)
                        if (inverse[i] > 0.f)
                            rotation += static_cast<double>(omega[i]) * omega[i] / inverse[i];
                    kinetic += .5 * rotation;
                    // RMS linear speed due to rotation, per link. Unlike
                    // rad/s this distinguishes a spinning tip on a tiny
                    // animated mesh from the same spin of a massive limb.
                    maxSpinSpeedSquared = std::max(maxSpinSpeedSquared, rotation / mass);
                }
            }
            if (const auto it = mRagdollTransforms.find(body); it != mRagdollTransforms.end())
            {
                footContacts += it->second.steps;
                slideContacts += it->second.slides;
                bodyPushes += it->second.pushes;
            }
            // The original enhanced hand/foot proxy may no longer
            // exist after a cut. Report the live shell in the same pose
            // as its contacts, including paws resting on another piece.
            const auto bodyKey = "body" + std::to_string(link);
            result[bodyKey + ".bottom"] = shapeBottom(*body->GetShape(), body->GetCenterOfMassTransform());
            hits.Reset();
            mWorld.GetNarrowPhaseQuery().CollideShape(body->GetShape(), JPH::Vec3::sReplicate(1),
                body->GetCenterOfMassTransform(), settings, body->GetCenterOfMassPosition(), hits,
                {}, RestingSurface(true), JPH::IgnoreSingleBodyFilter(body->GetID()));
            for (const auto& hit : hits.mHits)
            {
                const auto* other = mWorld.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID2);
                if (!other)
                    continue;
                const auto normal = -hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
                const float up = normal.GetZ();
                const bool scenery = Layers::group(other->GetObjectLayer()) & Layers::SCENERY;
                // A folded limb can rest on another link even when the
                // knee is high above the hip. Report actual supports by
                // physical link index. Ignore overlapping joint neighbours
                // which the ragdoll collision filter excludes.
                if (up > .5f && (scenery || (other->GetObjectLayer() == ObjectLayers::RAGDOLL
                        && body->GetCollisionGroup().CanCollide(other->GetCollisionGroup()))))
                    result[bodyKey + (scenery ? ".ground" : ".bodySupport")] = 1;
                if (scenery)
                {
                    sceneryPenetration = std::max(sceneryPenetration, static_cast<double>(hit.mPenetrationDepth));
                    if (up > .5f)
                    {
                        ++supports;
                        if (hit.mPenetrationDepth > deepestSupport)
                        {
                            deepestSupport = hit.mPenetrationDepth;
                            support = body->GetCenterOfMassPosition() + hit.mContactPointOn2;
                            // Measure sliding at the link's contact, including
                            // rotation. A creature rolling over its feet can
                            // travel a long way with little slip on the floor.
                            const auto relative = body->GetPointVelocityCOM(hit.mContactPointOn1)
                                - other->GetPointVelocity(support);
                            supportSlip = relative - normal * relative.Dot(normal);
                        }
                    }
                    else if (std::abs(up) < .5f)
                        ++walls;
                    continue;
                }
                if (hit.mPenetrationDepth <= 0.f
                    || other->GetCollisionGroup().GetGroupID() == body->GetCollisionGroup().GetGroupID())
                    continue;
                if (other->GetObjectLayer() == ObjectLayers::ACTOR)
                {
                    actorPenetration = std::max(actorPenetration, static_cast<double>(hit.mPenetrationDepth));
                    continue;
                }
                penetration = std::max(penetration, static_cast<double>(hit.mPenetrationDepth));
                ++contacts;
            }
        }
        const double acceleration = gravity.Length();
        const double weight = totalMass * acceleration;
        if (weight > 0.)
        {
            result["gravity"] = acceleration;
            result["kineticHeight"] = kinetic / weight;
            result["mechanicalHeight"] = (potential + kinetic) / weight;
        }
        result["maxSpinRmsSpeed"] = std::sqrt(maxSpinSpeedSquared);
        result["sceneryPenetration"] = sceneryPenetration;
        result["wallContacts"] = walls;
        result["supportContacts"] = supports;
        result["supportPenetration"] = std::max(0.f, deepestSupport);
        result["supportDistance"] = supports || bodies.empty() ? 0.f
            : supportDistance(mWorld.GetNarrowPhaseQuery(), bodies, JPH::Vec3::sZero(), IgnoreOwner(*this, bodies), true);
        result["supportSlipSpeed"] = supportSlip.Length();
        result["supportX"] = support.GetX();
        result["supportY"] = support.GetY();
        result["supportZ"] = support.GetZ();
        result["actorPenetration"] = actorPenetration;
        result["footNudgeCount"] = footContacts;
        result["slideCorpseHitCount"] = slideContacts;
        result["bodyPushCount"] = bodyPushes;
        result["otherRagdollPenetration"] = penetration;
        result["otherRagdollContacts"] = contacts;
        return result;
    }

    void PhysicsTaskScheduler::sanitizeRagdollSpawn(
        const std::vector<JPH::Body*>& parts, JPH::Vec3Arg safeAnchor)
    {
        // An animation can place a limb on the other side of a thin wall
        // before its body exists. Continuous collision detection only covers
        // motion after registration. Sweep the fitted shapes out from the
        // actor and translate the whole rig, preserving every joint anchor.
        const auto& query = mWorld.GetNarrowPhaseQuery();
        const auto scale = JPH::Vec3::sReplicate(1);
        // Loose items (including equipment just dropped on death) yield
        // in the solver. A helmet must not block lifting a foot clear of
        // the floor, or count as the floor under a large creature.
        FixedScenery scenery;
        JPH::ShapeCastSettings settings;
        settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
        settings.mReturnDeepestPoint = true;
        settings.mUseShrunkenShapeAndConvexRadius = true;
        settings.mCollectFacesMode = JPH::ECollectFacesMode::CollectFaces;
        const JPH::RVec3 anchor(safeAnchor);
        JPH::Vec3 shift = JPH::Vec3::sZero();
        for (const auto* body : parts)
        {
            const auto travel = JPH::Vec3(body->GetCenterOfMassPosition() - anchor) + shift;
            if (travel.LengthSq() < 1.e-4f)
                continue;
            const auto start = JPH::RMat44::sRotationTranslation(body->GetRotation(), anchor);
            JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> hit;
            query.CastShape(JPH::RShapeCast(body->GetShape(), scale, start, travel), settings,
                anchor, hit, {}, scenery);
            if (!hit.HadHit() || hit.mHit.mFraction <= 0.f)
                continue;
            auto normal = hit.mHit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
            const auto& face = hit.mHit.mShape2Face;
            if (face.size() == 3)
            {
                const auto n = (face[1] - face[0]).Cross(face[2] - face[0]).NormalizedOr(JPH::Vec3::sZero());
                // Project onto the supporting plane, not the diagonal shared
                // by two coplanar triangles below the same foot.
                if (std::abs(normal.Dot(n)) > .5f)
                    normal = hit.mHit.mIsBackFaceHit ? n : -n;
            }
            const float distance = normal.Dot(travel) * (1.f - hit.mHit.mFraction);
            if (distance > .04f)
                shift -= normal * distance;
        }
        // A long limb can already span the floor at both ends of a
        // sweep from the actor. Check below its actual support point too.
        float lift = 0.f;
        for (const auto* body : parts)
        {
            const auto pose = body->GetCenterOfMassTransform();
            const auto lowest = shapeBottom(*body->GetShape(), pose);
            const float distance = safeAnchor.GetZ() - lowest + .5f;
            if (distance <= 0.f)
                continue;
            const auto center = pose.GetTranslation();
            const JPH::RRayCast ray(JPH::RVec3(center.GetX(), center.GetY(), anchor.GetZ()),
                JPH::Vec3(0, 0, -distance));
            JPH::RayCastResult floor;
            if (query.CastRay(ray, floor, {}, scenery))
            {
                const float overlap = distance * (1.f - floor.mFraction);
                lift = std::max(lift, overlap);
            }
        }
        shift.SetZ(std::max(shift.GetZ(), lift));

        // Two animations can occupy the same space on the frame of death.
        // Resolve deep overlaps once, before adding any links to the solver.
        if (!mRagdollTransforms.empty())
        {
            const auto initial = shift;
            for (int attempt = 0; attempt < 4; ++attempt)
            {
                JPH::ClosestHitCollisionCollector<JPH::CollideShapeCollector> deepest;
                for (const auto* body : parts)
                {
                    auto pose = body->GetCenterOfMassTransform();
                    pose.SetTranslation(pose.GetTranslation() + shift);
                    query.CollideShape(body->GetShape(), scale, pose, {}, anchor, deepest,
                        JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::MOVING),
                        JPH::SpecifiedObjectLayerFilter(ObjectLayers::RAGDOLL));
                }
                if (!deepest.HadHit() || deepest.mHit.mPenetrationDepth <= 1.f)
                    break;
                const auto n = deepest.mHit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
                shift -= n * (deepest.mHit.mPenetrationDepth - .2f);
                shift.SetZ(std::max(shift.GetZ(), lift));
                const auto correction = shift - initial;
                if (correction.LengthSq() >= 64.f * 64.f)
                {
                    shift = initial + 64.f * correction.Normalized();
                    break;
                }
            }
        }
        if (shift.LengthSq() < 1.e-4f)
            return;

        shift = clipTranslation(mWorld, parts, shift, safeAnchor);
        for (auto* body : parts)
            bodies().SetPosition(body->GetID(), body->GetPosition() + shift, JPH::EActivation::DontActivate);
    }

    void PhysicsTaskScheduler::addRagdollBodies(const std::vector<JPH::Body*>& bodies,
        const std::vector<RagdollEnhancement::ConeTwist*>& constraints, RagdollStepAction* action,
        JPH::Vec3Arg safeAnchor, RagdollStart placement, std::optional<float> savedBottom, bool startAsleep)
    {
        if (bodies.empty())
            return;
        float reach = sStepSizeDown;
        constexpr float maxPlausibleSavedBottomGap = 512.f;
        if (savedBottom && std::isfinite(*savedBottom))
        {
            // The final compound hulls follow the restored animation. A
            // bind-pose estimate can leave a whole link below a thin mesh.
            // Start the support sweep on the authored side of that mesh, but
            // discard implausible gaps instead of teleporting corrupt saves skyward.
            float bottom = std::numeric_limits<float>::max();
            for (const auto* body : bodies)
                bottom = std::min(bottom, shapeBottom(*body->GetShape(), body->GetCenterOfMassTransform()));
            if (std::isfinite(bottom) && std::abs(*savedBottom - bottom) <= maxPlausibleSavedBottomGap)
            {
                const float toAnchor = *savedBottom - bottom;
                const float straddle = straddledFloorLift(mWorld, constraints);
                const float lift = std::clamp(
                    std::max(toAnchor, std::isfinite(straddle) ? straddle : 0.f),
                    -maxPlausibleSavedBottomGap, maxPlausibleSavedBottomGap);
                // A shortened limb may now be far above its former support.
                // Sweep to the saved level, stopping at any intervening floor.
                if (toAnchor < 0.f)
                    reach = std::min(reach - toAnchor, maxPlausibleSavedBottomGap + sStepSizeDown);
                if (lift > mWorld.GetPhysicsSettings().mSpeculativeContactDistance)
                    for (auto* body : bodies)
                        mWorld.GetBodyInterfaceNoLock().SetPosition(body->GetID(),
                            body->GetPosition() + JPH::Vec3(0, 0, lift), JPH::EActivation::DontActivate);
            }
        }
        if (placement == RagdollStart::Active || placement == RagdollStart::Placed)
            sanitizeRagdollSpawn(bodies, safeAnchor);
        if (placement == RagdollStart::Placed || placement == RagdollStart::RestoredWhole
            || placement == RagdollStart::RebuiltWhole)
        {
            // Recheck support under whole poses. The previous cell may
            // have unloaded while the body was still in motion.
            const IgnoreOwner owner(*this, bodies);
            const auto [offset, pinned] = fitRestingPose(mWorld, bodies, owner,
                placement == RagdollStart::Placed ? std::optional(safeAnchor) : std::nullopt,
                placement == RagdollStart::RebuiltWhole, reach);
            if (!offset.IsNearZero())
                for (auto* body : bodies)
                    mWorld.GetBodyInterfaceNoLock().SetPosition(body->GetID(), body->GetPosition() + offset,
                        JPH::EActivation::DontActivate);
            if (pinned)
                fitUnderOverhang(mWorld, bodies, owner);
        }
        auto ids = bodyIds(bodies);
        auto joints = jointConstraints(constraints);
        for (auto* body : bodies)
            mRagdollTransforms.try_emplace(body, body->GetCenterOfMassTransform());
        if (action)
            mRagdollActions.push_back(action);
        auto& interface = mWorld.GetBodyInterfaceNoLock();
        const auto count = static_cast<int>(ids.size());
        const auto state = interface.AddBodiesPrepare(ids.data(), count);
        interface.AddBodiesFinalize(ids.data(), count, state,
            startAsleep ? JPH::EActivation::DontActivate : JPH::EActivation::Activate);
        if (!joints.empty())
            mWorld.AddConstraints(joints.data(), static_cast<int>(joints.size()));
    }

    void PhysicsTaskScheduler::sleepRagdollBodies(const std::vector<JPH::Body*>& bodies)
    {
        if (bodies.empty())
            return;
        const auto ids = bodyIds(bodies, true);
        if (!ids.empty())
            mWorld.GetBodyInterfaceNoLock().DeactivateBodies(ids.data(), static_cast<int>(ids.size()));
        for (auto* body : bodies)
            if (const auto it = mRagdollTransforms.find(body); it != mRagdollTransforms.end())
                it->second.reset(body->GetCenterOfMassTransform());
    }

    void PhysicsTaskScheduler::removeRagdollBodies(const std::vector<JPH::Body*>& bodies,
        const std::vector<RagdollEnhancement::ConeTwist*>& constraints, RagdollStepAction* action)
    {
        std::erase(mRagdollActions, action);
        auto joints = jointConstraints(constraints);
        if (!joints.empty())
            mWorld.RemoveConstraints(joints.data(), static_cast<int>(joints.size()));
        auto ids = bodyIds(bodies, true);
        if (!ids.empty())
        {
            mWorld.GetBodyInterfaceNoLock().RemoveBodies(ids.data(), static_cast<int>(ids.size()));
            recordBroadPhaseRemovals(ids.size());
        }
        // Parts own the body IDs until their constraints have been released.
        for (auto* body : bodies)
            mRagdollTransforms.erase(body);
    }

    void PhysicsTaskScheduler::fitFragment(const std::vector<JPH::Body*>& parts, FragmentFit mode, float growth)
    {
        if (parts.empty())
            return;
        const bool fromAnchor = mode == FragmentFit::LegacyAnchor;
        const bool resized = mode == FragmentFit::Resized || fromAnchor;
        const IgnoreOwner owner(*this, parts, resized);
        float highestSupport = std::numeric_limits<float>::max();
        if (fromAnchor)
        {
            // BSP1 saved the pelvis and chest, but no arm or leg angles.
            // A reassembled hand can start entirely beyond a thin floor.
            // Sweep from the saved side of the floor without mistaking
            // another storey above the anchor for this piece's support.
            highestSupport = static_cast<float>(parts.front()->GetCenterOfMassPosition().GetZ());
            for (const auto* body : parts)
                growth = std::max(growth,
                    highestSupport - shapeBottom(*body->GetShape(), body->GetCenterOfMassTransform()));
        }
        const auto offset = fitRestingPose(mWorld, parts, owner, std::nullopt, false,
            resized ? growth : sStepSizeDown, resized, highestSupport).mTranslation;
        if (mode == FragmentFit::SleepOnSupport)
        {
            // A legacy limb can be resting independently of the torso.
            // Preserve a mid-flight save and let gravity finish the fall.
            const float contact = mWorld.GetPhysicsSettings().mSpeculativeContactDistance;
            if (offset.GetZ() < -contact)
                return;
            if (supportDistance(mWorld.GetNarrowPhaseQuery(), parts, offset, owner, true) <= contact)
                sleepRagdollBodies(parts);
        }
        if (offset.IsNearZero())
            return;
        for (auto* body : parts)
        {
            auto pose = body->GetCenterOfMassTransform();
            pose.SetTranslation(pose.GetTranslation() + offset);
            restoreRagdollPart(*body, pose, body->GetLinearVelocity(), body->GetAngularVelocity());
            // The first point reached by the sweep may be a tail or a
            // single hoof. Let the translated island settle under gravity.
            if (fromAnchor && !body->IsActive())
                bodies().ActivateBody(body->GetID());
        }
    }

    void PhysicsTaskScheduler::restoreRagdollPart(JPH::Body& body, const JPH::RMat44& transform,
        const JPH::Vec3& linear, const JPH::Vec3& angular)
    {
        const auto rotation = transform.GetQuaternion().Normalized();
        bodies().SetPositionRotationAndVelocity(body.GetID(),
            transform.GetTranslation() - rotation * body.GetShape()->GetCenterOfMass(), rotation, linear, angular);
        body.ResetForce();
        body.ResetTorque();
        bodies().InvalidateContactCache(body.GetID());
        if (const auto it = mRagdollTransforms.find(&body); it != mRagdollTransforms.end())
            it->second.reset(body.GetCenterOfMassTransform());
    }

    PhysicsTaskScheduler::RagdollDetachSnapshot PhysicsTaskScheduler::detachRagdollConstraint(
        RagdollEnhancement::ConeTwist* constraint, RagdollStepAction* oldAction, RagdollStepAction* newAction,
        JPH::Body* detachedBody, const std::vector<JPH::Body*>& bodies,
        const LimbSevering::Split& split,
        const JPH::Vec3& cutVelocity, const JPH::Vec3& headAngularImpulse, bool corpseCut)
    {
        RagdollDetachSnapshot result;
        if (!constraint || !oldAction || !newAction || !detachedBody)
            return result;
        newAction->inherit(*oldAction, constraint, &mWorld);
        result.before = detachedBody->GetCenterOfMassTransform();
        result.linearBefore = detachedBody->GetLinearVelocity();
        result.angularBefore = detachedBody->GetAngularVelocity();
        result.requestedVelocity = cutVelocity;
        result.requestedHeadImpulse = headAngularImpulse;
        result.launched = cutVelocity.LengthSq() > 0;
        std::vector<JPH::Vec3> expectedPartLinear(bodies.size());
        for (std::size_t i = 0; i < bodies.size(); ++i)
            expectedPartLinear[i] = bodies[i]->GetLinearVelocity();
        struct PartSnapshot
        {
            std::size_t index;
            JPH::Body* body;
            JPH::RMat44 transform;
            JPH::Vec3 linear, angular;
        };
        std::vector<PartSnapshot> retained;
        const auto momentum = [&](bool before) {
            RagdollDetachSnapshot::Momentum state;
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                JPH::Body* body = bodies[i];
                if (!split.affected(i) || split.detached(i) || inverseMass(*body) <= 0)
                    continue;
                const float mass = 1 / inverseMass(*body);
                state.mass += mass;
                state.center += centerOfMass(*body) * mass;
                state.linear += body->GetLinearVelocity() * mass;
                if (before)
                    retained.push_back({ i, body, body->GetCenterOfMassTransform(), body->GetLinearVelocity(),
                        body->GetAngularVelocity() });
            }
            if (state.mass > 0)
                state.center /= state.mass;
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                JPH::Body* body = bodies[i];
                if (!split.affected(i) || split.detached(i) || inverseMass(*body) <= 0)
                    continue;
                // Spin plus orbital angular momentum about the retained body's COM.
                JPH::Mat44 bodyInertia;
                const JPH::Vec3 spinMomentum = safeInverse3x3(body->GetInverseInertia(), bodyInertia, 1e-30f)
                    ? bodyInertia.Multiply3x3(body->GetAngularVelocity()) : JPH::Vec3::sZero();
                state.angular += spinMomentum
                    + (centerOfMass(*body) - state.center)
                        .Cross(body->GetLinearVelocity() / inverseMass(*body));
            }
            return state;
        };
        result.retainedBefore = momentum(true);
        mWorld.RemoveConstraint(constraint->constraint());
        std::replace(mRagdollActions.begin(), mRagdollActions.end(), oldAction, newAction);
        // Dark Messiah's Cut assigns the same directed linear velocity to the
        // retained body and fragment. Its separate fragment torque is additive.
        // Keep this in the constraint transaction: no intermediate pose/step.
        result.headAngularExpected = result.angularBefore;
        if (result.launched)
        {
            const bool isCreature = newAction->isCreature();
            if (corpseCut)
            {
                // On an already-lying corpse, leave the resting torso and previously
                // detached limbs alone; launch only the severed head cleanly off the neck.
                for (std::size_t i = 0; i < bodies.size(); ++i)
                {
                    JPH::Body* body = bodies[i];
                    if (!split.affected(i))
                        continue;
                    if (body == detachedBody)
                    {
                        expectedPartLinear[i] = body->GetLinearVelocity() + cutVelocity;
                        body->SetLinearVelocityClamped(expectedPartLinear[i]);
                    }
                    mWorld.GetBodyInterfaceNoLock().ActivateBody(body->GetID());
                }
            }
            else if (isCreature)
            {
                // On creatures with real flat-soled convex boots (e.g. Hircine, Giants, Draugr),
                // assigning identical horizontal velocity to every body with zero spin slides the
                // corpse upright on its feet like skis. Grade linear velocity by height (feet lag
                // behind ground friction) and add a natural tip-over tumble about the retained COM.
                JPH::Vec3 retCom(0, 0, 0);
                float retMass = 0;
                float zMin = std::numeric_limits<float>::max(), zMax = -std::numeric_limits<float>::max();
                for (std::size_t i = 0; i < bodies.size(); ++i)
                {
                    JPH::Body* b = bodies[i];
                    if (split.detached(i) || !split.affected(i) || inverseMass(*b) <= 0)
                        continue;
                    const float m = float(1) / inverseMass(*b);
                    const JPH::Vec3 p = centerOfMass(*b);
                    retCom += p * m;
                    retMass += m;
                    zMin = std::min(zMin, p.GetZ());
                    zMax = std::max(zMax, p.GetZ());
                }
                if (retMass > 0)
                    retCom /= retMass;
                JPH::Vec3 dir(cutVelocity.GetX(), cutVelocity.GetY(), 0);
                if (dir.LengthSq() > float(1))
                    dir = dir.Normalized();
                else
                    dir = JPH::Vec3(1, 0, 0);
                const JPH::Vec3 pitchAxis = JPH::Vec3(0, 0, 1).Cross(dir);
                const JPH::Vec3 tipSpin = pitchAxis * float(1.05) + dir * float(1.55);
                const float zSpan = std::max(zMax - zMin, float(20));
                for (std::size_t i = 0; i < bodies.size(); ++i)
                {
                    JPH::Body* body = bodies[i];
                    if (!split.affected(i))
                        continue;
                    if (split.detached(i))
                    {
                        expectedPartLinear[i] = cutVelocity;
                        body->SetLinearVelocityClamped(expectedPartLinear[i]);
                    }
                    else
                    {
                        const JPH::Vec3 p = centerOfMass(*body);
                        const float hFrac = std::clamp((p.GetZ() - zMin) / zSpan, float(0), float(1));
                        const float velShare = float(0.30) + float(0.70) * hFrac;
                        expectedPartLinear[i] = cutVelocity * velShare + tipSpin.Cross(p - retCom);
                        body->SetLinearVelocityClamped(expectedPartLinear[i]);
                        body->SetAngularVelocityClamped(tipSpin);
                    }
                    mWorld.GetBodyInterfaceNoLock().ActivateBody(body->GetID());
                }
            }
            else
            {
                for (std::size_t i = 0; i < bodies.size(); ++i)
                {
                    if (!split.affected(i))
                        continue;
                    expectedPartLinear[i] = cutVelocity;
                    bodies[i]->SetLinearVelocityClamped(expectedPartLinear[i]);
                    mWorld.GetBodyInterfaceNoLock().ActivateBody(bodies[i]->GetID());
                }
            }
            // User-requested separation: central impulse changes head velocity only,
            // without another torque, transform write, or intermediate physics step.
            const float headLift = corpseCut ? float(55) : float(Misc::BrutalHeadSeparationSpeed);
            const float detachedInvMass = inverseMass(*detachedBody);
            if (detachedInvMass > 0.f)
            {
                detachedBody->AddImpulse(JPH::Vec3(0, 0, headLift) / detachedInvMass);
                for (std::size_t i = 0; i < bodies.size(); ++i)
                    if (bodies[i] == detachedBody)
                        expectedPartLinear[i] += JPH::Vec3(0, 0, headLift);
            }
            if (isCreature)
            {
                // Some heads carry articulated jaws, horns or ears. Spinning
                // those around the skull's COM injects linear momentum into the
                // whole piece. Use the complete detached island's mass frame.
                const JPH::Vec3 origin = centerOfMass(*detachedBody);
                JPH::Vec3 offset = JPH::Vec3::sZero();
                float totalMass = 0.f;
                for (std::size_t i = 0; i < bodies.size(); ++i)
                    if (split.detached(i) && inverseMass(*bodies[i]) > 0)
                    {
                        const float mass = 1.f / inverseMass(*bodies[i]);
                        offset += (centerOfMass(*bodies[i]) - origin) * mass;
                        totalMass += mass;
                    }
                if (totalMass > 0.f)
                {
                    offset /= totalMass;
                    JPH::Mat44 inertia = JPH::Mat44::sZero();
                    float limit = detachedBody->GetMotionProperties()->GetMaxAngularVelocity();
                    for (std::size_t i = 0; i < bodies.size(); ++i)
                        if (split.detached(i) && inverseMass(*bodies[i]) > 0)
                        {
                            const auto& body = *bodies[i];
                            JPH::Mat44 bodyInertia;
                            if (!safeInverse3x3(body.GetInverseInertia(), bodyInertia, 1e-30f))
                                continue;
                            JPH::MassProperties part;
                            part.mMass = 1.f / inverseMass(body);
                            part.mInertia = bodyInertia;
                            part.Translate(centerOfMass(body) - origin - offset);
                            inertia += part.mInertia;
                            limit = std::min(limit, body.GetMotionProperties()->GetMaxAngularVelocity());
                        }
                    // Bound the *added* rotational energy by the translational
                    // work of the cut. In particular a human torque on a tiny
                    // animal must not propel its ears across the room.
                    const auto linear = detachedBody->GetLinearVelocity();
                    JPH::Mat44 invInertia;
                    JPH::Vec3 delta = safeInverse3x3(inertia, invInertia)
                        ? invInertia.Multiply3x3(headAngularImpulse) : JPH::Vec3::sZero();
                    result.unclampedHeadAngularSpeed = (result.angularBefore + delta).Length();
                    const float energy = delta.Dot(headAngularImpulse);
                    const float budget = totalMass * cutVelocity.LengthSq();
                    if (energy > budget)
                        delta *= std::sqrt(budget / energy);
                    const auto spin = RagdollEnhancement::clampMagnitude(result.angularBefore + delta, limit);
                    result.headAngularExpected = spin;
                    for (std::size_t i = 0; i < bodies.size(); ++i)
                        if (split.detached(i) && inverseMass(*bodies[i]) > 0)
                        {
                            auto* body = bodies[i];
                            expectedPartLinear[i] = linear + spin.Cross(centerOfMass(*body) - origin - offset);
                            body->SetLinearVelocityClamped(expectedPartLinear[i]);
                            body->SetAngularVelocityClamped(spin);
                            mWorld.GetBodyInterfaceNoLock().ActivateBody(body->GetID());
                        }
                }
            }
            else
            {
                result.headAngularExpected += detachedBody->GetInverseInertia().Multiply3x3(headAngularImpulse);
                result.unclampedHeadAngularSpeed = result.headAngularExpected.Length();
                result.headAngularExpected = RagdollEnhancement::clampMagnitude(
                    result.headAngularExpected, detachedBody->GetMotionProperties()->GetMaxAngularVelocity());
                detachedBody->AddAngularImpulse(headAngularImpulse);
            }
        }
        mWorld.GetBodyInterfaceNoLock().ActivateBody(detachedBody->GetID());
        result.after = detachedBody->GetCenterOfMassTransform();
        result.linearAfter = detachedBody->GetLinearVelocity();
        result.angularAfter = detachedBody->GetAngularVelocity();
        JPH::Mat44 detachedInertia;
        result.appliedHeadImpulse = safeInverse3x3(detachedBody->GetInverseInertia(), detachedInertia, 1e-30f)
            ? detachedInertia.Multiply3x3(result.angularAfter - result.angularBefore)
            : JPH::Vec3::sZero();
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            JPH::Body* body = bodies[i];
            result.partLinearAfter.push_back(body->GetLinearVelocity());
            if (result.launched && split.affected(i) && (!split.detached(i) || body == detachedBody))
                result.targetLinearVelocityError = std::max(result.targetLinearVelocityError,
                    (body->GetLinearVelocity() - expectedPartLinear[i]).Length());
        }
        result.retainedAfter = momentum(false);
        for (const PartSnapshot& part : retained)
        {
            result.retainedTransformError = std::max(result.retainedTransformError,
                transformError(part.body->GetCenterOfMassTransform(), part.transform));
            result.retainedLinearVelocityError = std::max(result.retainedLinearVelocityError,
                ((result.launched ? expectedPartLinear[part.index] : part.linear)
                    - part.body->GetLinearVelocity()).Length());
            result.retainedAngularVelocityError = std::max(result.retainedAngularVelocityError,
                (part.angular - part.body->GetAngularVelocity()).Length());
        }
        return result;
    }

    PhysicsTaskScheduler::RagdollTorsoDetachSnapshot PhysicsTaskScheduler::detachRagdollTorso(RagdollEnhancement::ConeTwist* constraint,
        RagdollStepAction* oldAction, RagdollStepAction* newAction,
        const std::vector<JPH::Body*>& bodies, std::size_t lowerAnchor, std::size_t upperAnchor,
        const LimbSevering::Split& split, const JPH::Vec3& cutVelocity,
        const JPH::Vec3& upperSeparation, const std::optional<std::array<JPH::RMat44, 2>>& desiredAnchors,
        bool corpseCut)
    {
        RagdollTorsoDetachSnapshot result;
        if (!constraint || !oldAction || !newAction)
            return result;
        const auto isUpper = [&](std::size_t i) { return split.detached(i); };
        using LimbSevering::finiteRigid;
        // Finish validation and allocation before changing the controller,
        // constraints, contacts, or any body. A rejected pose still restores an
        // ordinary boolean cut using the caller's zero restoration velocity.
        std::vector<JPH::RMat44> restoredTransforms;
        if (desiredAnchors && lowerAnchor < bodies.size() && upperAnchor < bodies.size()
            && split.after.size() == bodies.size() && finiteRigid((*desiredAnchors)[0])
            && finiteRigid((*desiredAnchors)[1]) && finiteRigid(bodies[lowerAnchor]->GetCenterOfMassTransform())
            && finiteRigid(bodies[upperAnchor]->GetCenterOfMassTransform()))
        {
            const std::array<JPH::RMat44, 2> delta{
                (*desiredAnchors)[0] * bodies[lowerAnchor]->GetInverseCenterOfMassTransform(),
                (*desiredAnchors)[1] * bodies[upperAnchor]->GetInverseCenterOfMassTransform() };
            restoredTransforms.reserve(bodies.size());
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                const auto target = split.affected(i)
                    ? delta[isUpper(i) ? 1 : 0] * bodies[i]->GetCenterOfMassTransform()
                    : bodies[i]->GetCenterOfMassTransform();
                if (!finiteRigid(target) || !mRagdollTransforms.contains(bodies[i]))
                { restoredTransforms.clear(); break; }
                restoredTransforms.push_back(target);
            }
        }
        result.poseRestored = restoredTransforms.size() == bodies.size() && !restoredTransforms.empty();
        newAction->inherit(*oldAction, constraint, &mWorld);
        mWorld.RemoveConstraint(constraint->constraint());
        std::replace(mRagdollActions.begin(), mRagdollActions.end(), oldAction, newAction);
        const bool launch = !result.poseRestored && cutVelocity.LengthSq() > 0;
        const bool isCreature = newAction->isCreature();
        JPH::Vec3 upperCom(0, 0, 0);
        JPH::Vec3 lowerCom(0, 0, 0);
        JPH::Vec3 upperSpin(0, 0, 0);
        JPH::Vec3 lowerSpin(0, 0, 0);
        JPH::Vec3 extraSeparation(0, 0, 0);
        if (launch && isCreature)
        {
            float upperMass = 0;
            float lowerMass = 0;
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                if (!split.affected(i) || inverseMass(*bodies[i]) <= 0) continue;
                const float m = float(1) / inverseMass(*bodies[i]);
                if (isUpper(i))
                {
                    upperCom += centerOfMass(*bodies[i]) * m;
                    upperMass += m;
                }
                else
                {
                    lowerCom += centerOfMass(*bodies[i]) * m;
                    lowerMass += m;
                }
            }
            if (upperMass > 0)
                upperCom /= upperMass;
            if (lowerMass > 0)
                lowerCom /= lowerMass;
            // Set consistent opposite roll+pitch tumbles on both severed creature halves so
            // the upper half neither lands upright nor flips 180 deg onto its head, and the
            // lower half collapses off its legs instead of sliding into a standing A-frame arch.
            JPH::Vec3 dir(cutVelocity.GetX(), cutVelocity.GetY(), 0);
            if (dir.LengthSq() > float(1))
                dir = dir.Normalized();
            else
                dir = JPH::Vec3(1, 0, 0);
            const JPH::Vec3 pitchAxis = JPH::Vec3(0, 0, 1).Cross(dir);
            const JPH::Vec3 targetOmega = -pitchAxis * float(1.9) + dir * float(1.7);
            const JPH::Vec3 currentOmega = upperAnchor < bodies.size()
                ? bodies[upperAnchor]->GetAngularVelocity() : JPH::Vec3(0, 0, 0);
            upperSpin = targetOmega - currentOmega;
            const JPH::Vec3 lowerTargetOmega = pitchAxis * float(0.85) + dir * float(1.85);
            const JPH::Vec3 lowerCurrentOmega = lowerAnchor < bodies.size()
                ? bodies[lowerAnchor]->GetAngularVelocity() : JPH::Vec3(0, 0, 0);
            lowerSpin = lowerTargetOmega - lowerCurrentOmega;
            // Large creatures (e.g. minotaurs) have wide torsos/limbs that otherwise pile directly
            // onto their own sliding lower half; add a modest lateral clearance perpendicular to the cut.
            if (lowerAnchor < bodies.size())
            {
                const float torsoHeight = upperCom.GetZ() - centerOfMass(*bodies[lowerAnchor]).GetZ();
                if (torsoHeight > float(28))
                    extraSeparation = pitchAxis * std::min(float(38), (torsoHeight - float(28)) * float(1.2));
            }
        }
        float lowerZMin = std::numeric_limits<float>::max(), lowerZMax = -std::numeric_limits<float>::max();
        float upperMaxDist = float(20);
        if (launch && isCreature)
        {
            const JPH::Vec3 upperOrigin = upperAnchor < bodies.size()
                ? centerOfMass(*bodies[upperAnchor]) : upperCom;
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                if (!split.affected(i)) continue;
                const JPH::Vec3 p = centerOfMass(*bodies[i]);
                if (isUpper(i))
                    upperMaxDist = std::max(upperMaxDist, (p - upperOrigin).Length());
                else
                {
                    lowerZMin = std::min(lowerZMin, p.GetZ());
                    lowerZMax = std::max(lowerZMax, p.GetZ());
                }
            }
        }
        const JPH::Vec3 upperOrigin = upperAnchor < bodies.size()
            ? centerOfMass(*bodies[upperAnchor]) : upperCom;
        const float lowerZSpan = std::max(lowerZMax - lowerZMin, float(15));
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            if (!split.affected(i)) continue;
            auto* body = bodies[i];
            const auto before = body->GetCenterOfMassTransform();
            const auto desiredTransform = result.poseRestored ? restoredTransforms[i] : before;
            // Let the sliced torso/pelvis core lead while distal arms/forearms/head and lower
            // boots lag behind by real inertia: arms immediately whip/flail in mid-air instead of
            // flying as a rigid statue, and lower halves sweep out from over flat boots.
            const float distFrac = isUpper(i)
                ? std::clamp((centerOfMass(*body) - upperOrigin).Length() / upperMaxDist, float(0), float(1))
                : std::clamp((centerOfMass(*body).GetZ() - lowerZMin) / lowerZSpan, float(0), float(1));
            const float upperCutShare = (i == upperAnchor) ? float(1.0) : (float(0.66) - float(0.32) * distFrac);
            const float upperSpinShare = (i == upperAnchor) ? float(1.0) : std::max(float(0), float(0.20) - float(0.20) * distFrac);
            const float upperSepShare = (i == upperAnchor) ? float(1.0) : (float(0.40) - float(0.25) * distFrac);
            const float lowerCutShare = (i == lowerAnchor) ? float(0.85) : (float(0.22) + float(0.55) * distFrac);
            const float lowerSpinShare = (i == lowerAnchor) ? float(1.0) : float(0.65);
            const auto desiredAngular = result.poseRestored ? JPH::Vec3(0, 0, 0)
                : (launch && isCreature && !corpseCut)
                    ? (body->GetAngularVelocity() + (isUpper(i) ? upperSpin * upperSpinShare : lowerSpin * lowerSpinShare))
                    : body->GetAngularVelocity();
            const auto desiredLinear = result.poseRestored ? JPH::Vec3(0, 0, 0)
                : launch ? (corpseCut
                        ? (body->GetLinearVelocity()
                            + (isUpper(i) ? (cutVelocity + upperSeparation + JPH::Vec3(0, 0, 25)) : JPH::Vec3(0, 0, 0)))
                        : isCreature
                        ? (isUpper(i)
                            ? cutVelocity * upperCutShare
                                + (upperSeparation + extraSeparation) * upperSepShare
                                + (upperSpin * upperSepShare).Cross(centerOfMass(*body) - upperCom)
                            : cutVelocity * lowerCutShare
                                + (lowerSpin * lowerSpinShare).Cross(centerOfMass(*body) - lowerCom))
                        : (cutVelocity + (isUpper(i) ? (upperSeparation + extraSeparation) : JPH::Vec3(0, 0, 0))))
                         : body->GetLinearVelocity();
            if (result.poseRestored)
            {
                // Each fragment undergoes one rigid change of frame. Its joints
                // and individual limb angles remain internally unchanged.
                restoreRagdollPart(*body, desiredTransform, desiredLinear, desiredAngular);
                result.poseRestoreDisplacement = std::max(result.poseRestoreDisplacement,
                    static_cast<float>((desiredTransform.GetTranslation() - before.GetTranslation()).Length()));
                const auto a = before.GetQuaternion(), b = desiredTransform.GetQuaternion();
                const float denom = std::sqrt(a.LengthSq() * b.LengthSq());
                const float cosine
                    = denom > 1e-12f ? std::clamp(std::abs(a.Dot(b)) / denom, float(0), float(1)) : float(1);
                result.poseRestoreRotation = std::max(result.poseRestoreRotation, 2 * std::acos(cosine));
            }
            else if (launch)
            {
                body->SetLinearVelocityClamped(desiredLinear);
                if (isCreature)
                    body->SetAngularVelocityClamped(desiredAngular);
            }
            mWorld.GetBodyInterfaceNoLock().ActivateBody(body->GetID());
            const auto& after = body->GetCenterOfMassTransform();
            result.errors[0] = std::max(result.errors[0], transformError(after, desiredTransform));
            result.errors[1] = std::max(result.errors[1], (body->GetLinearVelocity() - desiredLinear).Length());
            result.errors[2] = std::max(result.errors[2], (body->GetAngularVelocity() - desiredAngular).Length());
        }
        if (result.poseRestored)
        {
            const std::array<std::size_t, 2> anchorIndices{ lowerAnchor, upperAnchor };
            for (unsigned side = 0; side < 2; ++side)
                result.poseRestoreError = std::max(result.poseRestoreError,
                    transformError(bodies[anchorIndices[side]]->GetCenterOfMassTransform(), (*desiredAnchors)[side]));
            result.poseAnchorDistance = (bodies[upperAnchor]->GetCenterOfMassTransform().GetTranslation()
                - bodies[lowerAnchor]->GetCenterOfMassTransform().GetTranslation()).Length();

            // Measure the anchor round trip before correcting for the new
            // pose. Preserve the joint frames and each half's own floor.
            for (const auto anchor : anchorIndices)
            {
                std::vector<JPH::Body*> piece{ bodies[anchor] };
                for (std::size_t i = 0; i < bodies.size(); ++i)
                    if (i != anchor && split.after[i] == split.after[anchor])
                        piece.push_back(bodies[i]);
                fitFragment(piece, FragmentFit::LegacyAnchor);
            }
        }
        return result;
    }

    PhysicsTaskScheduler::RagdollLimbDetachSnapshot PhysicsTaskScheduler::detachRagdollLimbs(
        const std::vector<RagdollEnhancement::ConeTwist*>& constraints, RagdollStepAction* oldAction,
        RagdollStepAction* newAction, const std::vector<JPH::Body*>& bodies,
        const LimbSevering::Split& split,
        const JPH::Vec3& cutVelocity, const std::optional<std::vector<JPH::RMat44>>& desiredPose)
    {
        RagdollLimbDetachSnapshot result;
        if (split.after.size() != bodies.size())
            return result;
        result.poseRestored = desiredPose.has_value() && !bodies.empty() && desiredPose->size() == bodies.size();
        if (result.poseRestored)
            for (std::size_t i = 0; i < bodies.size(); ++i)
                if (!LimbSevering::finiteRigid((*desiredPose)[i]) || !mRagdollTransforms.contains(bodies[i]))
                { result.poseRestored = false; break; }
        // Controller links and collision fragment identities are prepared together.
        // Removed constraints must never remain in the soft/tone/friction drives.
        auto joints = jointConstraints(constraints);
        newAction->inherit(*oldAction, nullptr, &mWorld);
        if (!joints.empty())
            mWorld.RemoveConstraints(joints.data(), static_cast<int>(joints.size()));
        std::replace(mRagdollActions.begin(), mRagdollActions.end(), oldAction, newAction);
        const JPH::Vec3 separation = result.poseRestored ? JPH::Vec3(0, 0, 0)
            : LimbSevering::separationVelocity(cutVelocity);
        const bool isCreature = newAction->isCreature();
        const bool freshLimbCut = isCreature && !result.poseRestored && cutVelocity.LengthSq() > 0;
        std::array<JPH::Vec3, LimbSevering::FragmentCount> fragCom;
        fragCom.fill(JPH::Vec3::sZero());
        std::array<float, LimbSevering::FragmentCount> fragMass{};
        JPH::Vec3 bodySpin(0, 0, 0), limbSpin(0, 0, 0);
        if (freshLimbCut)
        {
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                const unsigned frag = split.after[i];
                if (!split.affected(i) || frag >= fragCom.size() || inverseMass(*bodies[i]) <= 0) continue;
                const float m = float(1) / inverseMass(*bodies[i]);
                fragCom[frag] += centerOfMass(*bodies[i]) * m;
                fragMass[frag] += m;
            }
            for (std::size_t f = 0; f < fragCom.size(); ++f)
                if (fragMass[f] > 0)
                    fragCom[f] /= fragMass[f];
            // Tip the remaining body off-vertical (especially important for double-leg cuts and
            // upright bipedal creatures) while giving each severed limb a natural tumble spin.
            JPH::Vec3 dir(cutVelocity.GetX(), cutVelocity.GetY(), 0);
            if (dir.LengthSq() > float(1e-4))
                dir = dir.Normalized();
            else
                dir = JPH::Vec3(1, 0, 0);
            const JPH::Vec3 toppleAxis = JPH::Vec3(0, 0, 1).Cross(dir);
            bodySpin = toppleAxis * float(2.6) + dir * float(0.6);
            limbSpin = -toppleAxis * float(3.8) + JPH::Vec3(0, 0, 2.2);
        }
        for (std::size_t i = 0; i < bodies.size(); ++i)
        {
            auto* body = bodies[i];
            const unsigned frag = split.after[i];
            // A later cut cannot kick, wake or move an already detached fragment.
            if (!result.poseRestored && !split.affected(i))
                continue;
            if (!body->IsDynamic())
                continue;
            const JPH::Vec3 spin = !freshLimbCut ? JPH::Vec3(0, 0, 0)
                : split.detached(i) ? limbSpin : bodySpin;
            const JPH::Vec3 lever = (freshLimbCut && frag < fragCom.size())
                ? (centerOfMass(*body) - fragCom[frag])
                : JPH::Vec3(0, 0, 0);
            const auto before = body->GetCenterOfMassTransform();
            const auto desiredTransform = result.poseRestored ? (*desiredPose)[i] : before;
            const auto desiredAngular = result.poseRestored ? JPH::Vec3(0, 0, 0)
                : (body->GetAngularVelocity() + spin);
            const auto desiredLinear = result.poseRestored ? JPH::Vec3(0, 0, 0)
                : body->GetLinearVelocity() + (split.detached(i) ? separation : JPH::Vec3(0, 0, 0))
                    + spin.Cross(lever);
            if (result.poseRestored)
            {
                restoreRagdollPart(*body, desiredTransform, desiredLinear, desiredAngular);
            }
            else if (freshLimbCut)
            {
                body->SetLinearVelocityClamped(desiredLinear);
                body->SetAngularVelocityClamped(desiredAngular);
            }
            else if (separation.LengthSq() > 0 && split.detached(i))
                body->SetLinearVelocityClamped(desiredLinear);
            if (body->IsInBroadPhase())
                mWorld.GetBodyInterfaceNoLock().ActivateBody(body->GetID());
            result.errors[0] = std::max(result.errors[0], transformError(body->GetCenterOfMassTransform(), desiredTransform));
            result.errors[1] = std::max(result.errors[1], (body->GetLinearVelocity() - desiredLinear).Length());
            result.errors[2] = std::max(result.errors[2], (body->GetAngularVelocity() - desiredAngular).Length());
            if (result.poseRestored)
                result.poseRestoreError = std::max(result.poseRestoreError,
                    transformError(body->GetCenterOfMassTransform(), (*desiredPose)[i]));
        }
        return result;
    }

    JPH::RMat44 PhysicsTaskScheduler::renderedRagdollTransform(
        const JPH::Body& body, std::optional<float> interpolation) const
    {
        const auto history = mRagdollTransforms.find(&body);
        return history == mRagdollTransforms.end() ? body.GetCenterOfMassTransform()
            : history->second.rendered(interpolation.value_or(mRagdollInterpolation));
    }

    void PhysicsTaskScheduler::readRigidBodyTransformsInto(
        const std::vector<JPH::Body*>& bodies, std::vector<JPH::RMat44>& transforms,
        std::vector<JPH::Vec3>* linear, std::vector<JPH::Vec3>* angular,
        std::vector<JPH::RMat44>* rendered, std::optional<float> interpolation) const
    {
        transforms.clear();
        transforms.reserve(bodies.size());
        const auto prepare = [&](auto* out) {
            if (out)
            {
                out->clear();
                out->reserve(bodies.size());
            }
        };
        prepare(linear);
        prepare(angular);
        prepare(rendered);
        for (auto* body : bodies)
        {
            transforms.push_back(body->GetCenterOfMassTransform());
            if (rendered)
                rendered->push_back(renderedRagdollTransform(*body, interpolation));
            if (linear)
                linear->push_back(body->GetLinearVelocity());
            if (angular)
                angular->push_back(body->GetAngularVelocity());
        }
    }

    std::vector<JPH::RMat44> PhysicsTaskScheduler::readRigidBodyTransforms(
        const std::vector<JPH::Body*>& bodies, std::vector<JPH::Vec3>* linear, std::vector<JPH::Vec3>* angular,
        std::vector<JPH::RMat44>* rendered, std::optional<float> interpolation) const
    {
        std::vector<JPH::RMat44> transforms;
        readRigidBodyTransformsInto(bodies, transforms, linear, angular, rendered, interpolation);
        return transforms;
    }
}
