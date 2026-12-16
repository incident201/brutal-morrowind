#include "sceneryplacement.hpp"

#include "cellstore.hpp"
#include "class.hpp"
#include "ptr.hpp"

#include "../mwphysics/object.hpp"
#include "../mwphysics/physicssystem.hpp"
#include "../mwrender/renderingmanager.hpp"

#include <components/esm3/loadacti.hpp>
#include <components/esm3/loadcont.hpp>
#include <components/esm3/loadligh.hpp>
#include <components/esm3/loadstat.hpp>

#include <array>
#include <cmath>

namespace MWWorld
{
    namespace
    {
        using Point = osg::Vec3f;

        // Some authored decorations are visible but have no collision object.
        // Never pull a shelf out from under a permanent light or activator.
        bool fixedCargo(const Ptr& object, const osg::BoundingBoxf& box, MWPhysics::PhysicsSystem& physics,
            MWRender::RenderingManager& rendering)
        {
            bool fixed = false;
            const auto check = [&](const Ptr& ptr) {
                if (ptr == object || !ptr.getRefData().isEnabled() || !ptr.getRefData().getBaseNode()
                    || ptr.getCellRef().getCount() <= 0)
                    return true;
                const auto p = ptr.getRefData().getPosition().asVec3();
                if (p.z() < box.zMin() - 3.f || p.z() > box.zMax() + 85.f || p.x() < box.xMin() - 40.f
                    || p.x() > box.xMax() + 40.f || p.y() < box.yMin() - 40.f || p.y() > box.yMax() + 40.f)
                    return true;
                if (const auto* body = physics.getObject(ptr); body && body->isSolid() && ptr.getType() != ESM::REC_LIGH
                    && ptr.getType() != ESM::REC_ACTI
                    && (body->getCollisionObject()->GetObjectLayer() & MWPhysics::Layers::WORLD))
                    return true; // Covered by the actual Jolt shape overlap test.
                if (physics.canHoldObject(ptr))
                    return true;
                const auto bounds = rendering.getCullSafeBoundingBox(ptr);
                if (ptr.getType() == ESM::REC_LIGH && p.x() > box.xMin() && p.x() < box.xMax() && p.y() > box.yMin()
                    && p.y() < box.yMax() && p.z() >= box.zMax() - 3.f && p.z() < box.zMax() + 42.f)
                {
                    // Flame particles and light volumes can dwarf the mesh.
                    // Check the light origin against its supporting surface.
                    const auto hit = physics.castRay(
                        p + Point(0, 0, 4), p - Point(0, 0, 45), { ptr }, {}, MWPhysics::Layers::SCENERY);
                    if (hit.mHit && hit.mHitObject == object)
                    {
                        fixed = true;
                        return false;
                    }
                }
                if (!bounds.valid() || bounds.zMin() < box.zMin() + 1.f || bounds.zMin() > box.zMax() + 4.f)
                    return true;
                const auto c = bounds.center();
                if (c.x() < box.xMin() || c.x() > box.xMax() || c.y() < box.yMin() || c.y() > box.yMax())
                    return true;
                const Point base(c.x(), c.y(), bounds.zMin());
                const auto hit = physics.castRay(
                    base + Point(0, 0, 3.5f), base - Point(0, 0, 5.f), { ptr }, {}, MWPhysics::Layers::SCENERY);
                fixed = hit.mHit && hit.mHitObject == object;
                return !fixed;
            };
            auto* cell = object.getCell();
            cell->forEachType<ESM::Light>(check);
            if (!fixed)
                cell->forEachType<ESM::Activator>(check);
            if (!fixed)
                cell->forEachType<ESM::Static>(check);
            if (!fixed)
                cell->forEachType<ESM::Container>(check);
            return fixed;
        }
    }

    bool safeSceneryPlacement(
        const Ptr& object, MWPhysics::PhysicsSystem& physics, MWRender::RenderingManager& rendering)
    {
        if (!object.getCellRef().hasContentFile())
            return true;
        const auto bounds = rendering.getCullSafeBoundingBox(object);
        if (!bounds.valid() || fixedCargo(object, bounds, physics, rendering))
            return false;
        const auto center = bounds.center();
        const auto half = (bounds._max - bounds._min) * .5f;
        const std::array<Ptr, 1> ignored{ object };
        const std::vector<ConstPtr> skip{ object };
        const auto probe = [&](const Point& origin, const Point& delta) {
            return physics.castRay(origin, origin + delta, skip, {}, MWPhysics::Layers::SCENERY);
        };
        // Require backing under the actual footprint. A ray exactly on a
        // triangle seam can miss both triangles, so confirm misses slightly
        // off the edge. A real hole must fail the adjacent probes too.
        if (!object.getCell()->isExterior())
        {
            const Point down(0.f, 0.f, -2048.f);
            for (int x = -1; x <= 1; ++x)
                for (int y = -1; y <= 1; ++y)
                {
                    Point start = center + Point(x * half.x() * .72f, y * half.y() * .72f, 0.f);
                    auto floor = probe(start, down);
                    if (!floor.mHit)
                    {
                        start += Point(.19f, -.23f, 0);
                        floor = probe(start, down);
                    }
                    if (!floor.mHit)
                        return false;
                    // Collision proxies sometimes bridge a gap in the art.
                    if (x == 0 && y == 0 && floor.mHitPos.z() > bounds.zMin() - 8.f)
                    {
                        const auto render
                            = rendering.castRay(start, floor.mHitPos - Point(0, 0, 12), true, true, false, ignored);
                        if (!render.mHit)
                            return false;
                    }
                }
        }
        // Look only for a wall that actually frames the object. A single
        // neighbouring pillar or an ordinary doorway is not a missing panel.
        if (half.z() < 9.f)
            return true;
        for (int axis : { 0, 1 })
            for (float sign : { -1.f, 1.f })
            {
                Point ray;
                ray[axis] = sign * (half[axis] + 14.f);
                unsigned backed = 0;
                for (float side : { -.84f, .84f })
                    for (float height : { -.7f, .7f })
                    {
                        Point offset;
                        offset[1 - axis] = side * half[1 - axis];
                        offset.z() = height * half.z();
                        const auto hit = probe(center + offset, ray);
                        if (hit.mHit && std::abs(hit.mHitNormal[axis]) > .6f)
                            ++backed;
                    }
                if (backed < 3)
                    continue;
                if (!rendering.castRay(center, center + ray * 1.25f, true, true, false, ignored).mHit)
                    return false;
            }
        return true;
    }
}
