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
#include <components/misc/strings/algorithm.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <string_view>

namespace MWWorld
{
    namespace
    {
        using Point = osg::Vec3f;

        bool isTetherModelPath(std::string_view path)
        {
            constexpr std::string_view excluded[] = { "chainmail", "armor", "armour", "cuirass", "greaves", "pauldron",
                "gauntlet", "helm", "helmet", "boots", "shield" };
            constexpr std::string_view tetherWords[]
                = { "hook", "hooks", "rope", "ropes", "chain", "chains", "pulley", "pulleys" };

            const auto hasToken = [](std::string_view text, auto&& list) {
                std::size_t i = 0;
                const std::size_t n = text.size();
                while (i < n)
                {
                    while (i < n && !std::isalpha(static_cast<unsigned char>(text[i])))
                        ++i;
                    const std::size_t start = i;
                    while (i < n && std::isalpha(static_cast<unsigned char>(text[i])))
                        ++i;
                    if (i > start)
                    {
                        const std::string_view token = text.substr(start, i - start);
                        for (const std::string_view word : list)
                            if (Misc::StringUtils::ciEqual(token, word))
                                return true;
                    }
                }
                return false;
            };

            if (hasToken(path, excluded))
                return false;
            const std::size_t slash = path.find_last_of("/\\");
            const std::string_view file = slash == std::string_view::npos ? path : path.substr(slash + 1);
            return hasToken(file, tetherWords);
        }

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
                    && (MWPhysics::Layers::group(body->getCollisionObject()->GetObjectLayer()) & MWPhysics::Layers::WORLD))
                    return true; // Covered by the actual Jolt shape overlap test.
                if (physics.canHoldObject(ptr))
                    return true;
                const auto bounds = rendering.getCullSafeBoundingBox(ptr);
                if (ptr.getType() == ESM::REC_LIGH)
                {
                    // Skip invisible ambient/point lights that carry no rendered mesh.
                    if (ptr.getClass().getModel(ptr).empty() || !bounds.valid())
                        return true;
                    if (p.x() > box.xMin() && p.x() < box.xMax() && p.y() > box.yMin()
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

    bool hasSceneryTether(const Ptr& object, const MWRender::RenderingManager& rendering)
    {
        if (!object.getCellRef().hasContentFile() || object.getRefData().getReleasedMotion())
            return false;
        const auto bounds = rendering.getCullSafeBoundingBox(object);
        if (!bounds.valid())
            return false;
        const auto center = bounds.center();
        bool found = false;
        const auto inspect = [&](const Ptr& ptr) {
            if (ptr == object || !ptr.getRefData().isEnabled() || !ptr.getRefData().getBaseNode()
                || ptr.getCellRef().getCount() <= 0)
                return true;
            const auto origin = ptr.getRefData().getPosition().asVec3();
            if (origin.z() < bounds.zMin() || std::abs(origin.x() - center.x()) > 256.f
                || std::abs(origin.y() - center.y()) > 256.f)
                return true;
            // Many Morrowind and TR baskets are ordinary floor models placed
            // on a separate decorative hook. The hook need not collide, and
            // the basket can almost touch a table or the floor underneath.
            const auto path = ptr.getClass().getModel(ptr).value();
            if (!isTetherModelPath(path))
                return true;
            const auto link = rendering.getCullSafeBoundingBox(ptr);
            if (!link.valid() || link.zMax() < bounds.zMax() + 2.f || link.zMin() > bounds.zMax() + 9.f
                || link.zMin() < center.z() - 3.f)
                return true;
            const auto size = link._max - link._min;
            // Reject horizontal coils, rails and ropes running past the prop.
            if (size.z() < std::max(size.x(), size.y()) * .7f)
                return true;
            const auto point = link.center();
            found = point.x() > bounds.xMin() && point.x() < bounds.xMax()
                && point.y() > bounds.yMin() && point.y() < bounds.yMax();
            return !found;
        };
        object.getCell()->forEachType<ESM::Static>(inspect);
        if (!found)
            object.getCell()->forEachType<ESM::Activator>(inspect);
        return found;
    }

    bool safeSceneryPlacement(
        const Ptr& object, MWPhysics::PhysicsSystem& physics, MWRender::RenderingManager& rendering)
    {
        if (!object.getCellRef().hasContentFile())
            return true;
        const auto bounds = rendering.getCullSafeBoundingBox(object);
        if (!bounds.valid() || hasSceneryTether(object, rendering) || fixedCargo(object, bounds, physics, rendering))
            return false;
        const auto center = bounds.center();
        const auto half = (bounds._max - bounds._min) * .5f;
        const std::array<Ptr, 1> ignored{ object };
        const std::vector<ConstPtr> skip{ object };
        const auto probe = [&](const Point& origin, const Point& delta) {
            return physics.castRay(origin, origin + delta, skip, {}, MWPhysics::Layers::SCENERY);
        };
        // A seam between independently placed objects is not a hole in the
        // level. They still provide support, but their faces must not be
        // counted as a surrounding floor or wall panel.
        const auto structural = [&](const Ptr& hit) {
            if (hit.isEmpty())
                return true;
            if (hit.getType() == ESM::REC_CONT || hit.getClass().isItem(hit))
                return false;
            const auto* body = physics.getObject(hit);
            return !body || !body->getScenery();
        };
        // Require backing under the actual footprint. A ray exactly on a
        // triangle seam can miss both triangles, so confirm misses slightly
        // off the edge. A real hole must fail the adjacent probes too.
        if (!object.getCell()->isExterior())
        {
            const Point down(0.f, 0.f, -2048.f);
            unsigned nearFootprint = 0;
            unsigned hitCount = 0;
            bool lowerStorey = false;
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
                    {
                        if (x == 0 && y == 0)
                            return false;
                        continue;
                    }
                    ++hitCount;
                    if (x != 0 || y != 0)
                        nearFootprint += std::abs(floor.mHitPos.z() - bounds.zMin()) < 6.f
                            && structural(floor.mHitObject);
                    else
                        lowerStorey = floor.mHitPos.z() < bounds.zMin() - 16.f;
                    // Collision proxies sometimes bridge a gap in the art.
                    if (x == 0 && y == 0 && floor.mHitPos.z() > bounds.zMin() - 8.f)
                    {
                        const auto render
                            = rendering.castRay(start, floor.mHitPos - Point(0, 0, 12), true, true, false, ignored);
                        if (!render.mHit)
                            return false;
                    }
                }
            if (hitCount < 5)
                return false;
            // If the rest of the footprint is framed by a level floor,
            // hitting another floor well below the centre is still a hole.
            if (nearFootprint >= 6 && lowerStorey)
                return false;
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
                float depth = 0.f;
                float maxDepth = 0.f;
                std::array<Ptr, 4> walls;
                for (float side : { -.84f, .84f })
                    for (float height : { -.7f, .7f })
                    {
                        Point offset;
                        offset[1 - axis] = side * half[1 - axis];
                        offset.z() = height * half.z();
                        const auto hit = probe(center + offset, ray);
                        if (hit.mHit && std::abs(hit.mHitNormal[axis]) > .6f && structural(hit.mHitObject))
                        {
                            const float d = std::abs(hit.mHitPos[axis] - center[axis]);
                            depth += d;
                            maxDepth = std::max(maxDepth, d);
                            walls[backed++] = hit.mHitObject;
                        }
                    }
                if (backed < 3)
                    continue;
                // A second wall behind an opening is not a backing panel, but many
                // Morrowind room walls recess the visual plaster 6-10 units behind
                // the flat collision box of their beams and wainscoting. Accept a
                // visual hit within the original 5-unit band or on the same wall mesh.
                const float avgDepth = depth / backed;
                ray[axis] = sign * (maxDepth + 12.f);
                const auto render = rendering.castRay(center, center + ray, true, true, false, ignored);
                if (!render.mHit)
                    return false;
                const float visualDepth = std::abs(render.mHitPointWorld[axis] - center[axis]);
                const bool sameWall = !render.mHitObject.isEmpty()
                    && std::any_of(walls.begin(), walls.begin() + backed,
                        [&](const Ptr& wall) { return wall == render.mHitObject; });
                if (visualDepth > avgDepth + 5.f && !sameWall)
                    return false;
            }
        return true;
    }
}
