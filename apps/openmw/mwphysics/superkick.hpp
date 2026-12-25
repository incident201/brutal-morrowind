#ifndef OPENMW_MWPHYSICS_SUPERKICK_H
#define OPENMW_MWPHYSICS_SUPERKICK_H

#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <vector>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include "joltfilters.hpp"

namespace MWPhysics::SuperKick
{
    constexpr float Lifetime = 10;
    constexpr float MinimumContactSpeed = 80;
    constexpr float MomentumShare = float(.22);
    constexpr float MaximumTransferSpeed = 460;
    constexpr int WorldMask = Layers::WORLD | Layers::DOOR | Layers::HEIGHTMAP;

    inline bool finite(const JPH::Vec3& v)
    {
        return std::isfinite(v.GetX()) && std::isfinite(v.GetY()) && std::isfinite(v.GetZ());
    }

    inline bool finite(JPH::RVec3Arg v)
    {
        return std::isfinite(v.GetX()) && std::isfinite(v.GetY()) && std::isfinite(v.GetZ());
    }

    struct Witness
    {
        const JPH::Body* actor = nullptr;
        JPH::RVec3 point{ 0, 0, 0 };
        JPH::Vec3 normal{ 0, 0, 0 };
        float fraction = 1;
        unsigned part = 0;
        bool overlap = false;
    };

    struct Trace
    {
        std::vector<Witness> hits;
        unsigned blocked = 0;
        bool supported = false;
    };

    // Gameplay needs the order in which the limb reached several actors and
    // whether a wall blocked each path, including a glancing end contact due to
    // rotation. Query the actual shape, including compound creature limbs.
    inline Trace trace(const JPH::PhysicsSystem& world, const JPH::Body& limb, const JPH::RMat44& from,
        const JPH::RMat44& to, const std::unordered_set<const JPH::Body*>& actors)
    {
        Trace result;
        const auto& query = world.GetNarrowPhaseQuery();
        const JPH::Vec3 displacement(to.GetTranslation() - from.GetTranslation());
        const auto scale = JPH::Vec3::sReplicate(1);
        const auto base = from.GetTranslation();
        const MaskedObjectLayerFilter targets(WorldMask | Layers::ACTOR);
        float worldFraction = 1.f;
        const auto collect = [&](const JPH::CollideShapeResult& hit, float fraction, bool overlap) {
            const auto* other = world.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID2);
            if (!other || other->IsSensor())
                return;
            const auto normal = -hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
            if (other->GetObjectLayer() != ObjectLayers::ACTOR)
            {
                if (overlap && normal.GetZ() > .5f)
                    result.supported = true;
                if (!overlap && displacement.Dot(normal) < -1.e-5f)
                    worldFraction = std::min(worldFraction, fraction);
                return;
            }
            if (!actors.contains(other) || normal.IsNearZero() || (overlap && hit.mPenetrationDepth < 0.f))
                return;
            const JPH::RVec3 point = base + hit.mContactPointOn2;
            if (!finite(point) || !finite(normal))
                return;
            const Witness witness{ other, point, normal, fraction, 0, overlap };
            const auto found = std::find_if(result.hits.begin(), result.hits.end(),
                [other](const Witness& candidate) { return candidate.actor == other; });
            if (found == result.hits.end())
                result.hits.push_back(witness);
            else if (fraction < found->fraction)
                *found = witness;
        };

        const MaskedBroadPhaseLayerFilter bpTargets(WorldMask | Layers::ACTOR);
        const MaskedBroadPhaseLayerFilter bpWorld(WorldMask);
        if (!actors.empty() && !displacement.IsNearZero())
        {
            JPH::AllHitCollisionCollector<JPH::CastShapeCollector> swept;
            JPH::ShapeCastSettings settings;
            settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
            query.CastShape(JPH::RShapeCast(limb.GetShape(), scale, from, displacement), settings,
                base, swept, bpTargets, targets);
            for (const auto& hit : swept.mHits)
                collect(hit, hit.mFraction, false);
        }
        JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> end;
        JPH::CollideShapeSettings settings;
        settings.mMaxSeparationDistance = .04f;
        query.CollideShape(limb.GetShape(), scale, to, settings, base, end, bpTargets, targets);
        for (const auto& hit : end.mHits)
            collect(hit, 1.f, true);

        result.blocked = static_cast<unsigned>(std::erase_if(result.hits, [&](const Witness& hit) {
            if (hit.fraction > worldFraction + 1.e-4f)
                return true;
            JPH::RayCastResult obstruction;
            return query.CastRay(JPH::RRayCast(base, JPH::Vec3(hit.point - base)), obstruction, bpWorld,
                MaskedObjectLayerFilter(WorldMask)) && obstruction.mFraction < .999f;
        }));
        return result;
    }

    inline JPH::Vec3 transfer(const JPH::Vec3& velocity)
    {
        if (!finite(velocity))
            return JPH::Vec3::sZero();
        JPH::Vec3 result = velocity * MomentumShare;
        if (!finite(result))
            return JPH::Vec3::sZero();
        const float speed = result.Length();
        if (!std::isfinite(speed))
            return JPH::Vec3::sZero();
        if (speed > MaximumTransferSpeed)
            result *= MaximumTransferSpeed / speed;
        return result;
    }
}

#endif
