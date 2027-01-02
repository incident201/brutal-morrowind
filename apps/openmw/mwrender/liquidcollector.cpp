#include "liquidcollector.hpp"

#include <algorithm>

#include <osg/FrontFace>
#include <osg/Geometry>
#include <osg/Switch>
#include <osg/TriangleIndexFunctor>

#include <components/esm/defs.hpp>
#include <components/esm/util.hpp>
#include <components/misc/constants.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/scene.hpp"
#include "../mwworld/worldmodel.hpp"
#include "vismask.hpp"

namespace MWRender
{
    namespace
    {
        using namespace Liquid;

        struct Facing
        {
            // RenderingManager enables face culling at the scene root.
            unsigned cull = osg::StateAttribute::ON;
            bool clockwise = false;

            void inherit(const osg::StateSet* state)
            {
                if (!state)
                    return;
                using S = osg::StateAttribute;
                const auto mode = state->getMode(GL_CULL_FACE);
                if (!(mode & S::INHERIT) && (!(cull & S::OVERRIDE) || (mode & S::PROTECTED)))
                    cull = mode;
                if (const auto* side = dynamic_cast<const osg::FrontFace*>(state->getAttribute(S::FRONTFACE)))
                    clockwise = side->getMode() == osg::FrontFace::CLOCKWISE;
            }
        };

        struct Triangles
        {
            Area* area;
            const osg::Vec3Array* positions;
            osg::Matrixd matrix;
            Facing facing;

            void operator()(unsigned a, unsigned b, unsigned c)
            {
                if (area->triangles.size() == Limits::areaTriangles || a >= positions->size() || b >= positions->size()
                    || c >= positions->size())
                    return;
                const auto transform = [&](unsigned i) { return Vec(osg::Vec3d((*positions)[i]) * matrix); };
                if (facing.clockwise)
                    std::swap(b, c);
                area->add({ transform(a), transform(b), transform(c) }, !(facing.cull & osg::StateAttribute::ON));
            }
        };

        // Static receiver's own transform is in world coordinates. Walk only
        // these instances, with limits set before accepting a primitive functor.
        struct LocalMesh
        {
            Area& area;
            unsigned nodes = Limits::areaNodes, indices = Limits::areaIndices;
            bool truncated = false;

            void visit(const osg::Node& node, osg::Matrixd matrix, Facing facing = {})
            {
                if (!nodes || !indices || area.triangles.size() >= Limits::areaTriangles)
                {
                    truncated = true;
                    return;
                }
                --nodes;
                // Once awake, a rigid prop may move into the renderer's
                // instance batch. Its original triangles remain pickable.
                if (!(node.getNodeMask() & (Mask_Object | Mask_ObjectPickOnly | Mask_Static)))
                    return;
                facing.inherit(node.getStateSet());
                if (auto* drawable = node.asDrawable())
                {
                    auto* geo = drawable->asGeometry();
                    if (!geo)
                        return;
                    const auto* positions = dynamic_cast<const osg::Vec3Array*>(geo->getVertexArray());
                    if (!positions || positions->empty())
                        return;
                    if (geo->getNumPrimitiveSets() > 32)
                    {
                        truncated = true;
                        return;
                    }
                    for (const auto& set : geo->getPrimitiveSetList())
                    {
                        if (set->getType() == osg::PrimitiveSet::DrawArrayLengthsPrimitiveType
                            || set->getNumIndices() > indices)
                        {
                            truncated = true;
                            return;
                        }
                        indices -= set->getNumIndices();
                    }
                    osg::TriangleIndexFunctor<Triangles> gather;
                    gather.area = &area;
                    gather.positions = positions;
                    gather.matrix = matrix;
                    gather.facing = facing;
                    geo->accept(gather);
                    return;
                }
                auto* group = node.asGroup();
                if (!group)
                    return;
                if (auto* t = node.asTransform())
                    t->computeLocalToWorldMatrix(matrix, nullptr);
                const auto* sw = node.asSwitch();
                for (unsigned i = 0; i < group->getNumChildren(); ++i)
                {
                    if (!nodes || !indices || area.triangles.size() == Limits::areaTriangles)
                    {
                        truncated = true;
                        return;
                    }
                    if (!sw || sw->getValue(i))
                        visit(*group->getChild(i), matrix, facing);
                }
            }
        };

        // A paged static has a shared sentinel in place of its scene node.
        // Use the same ObjectPaging transform for local rim probes and for
        // collecting the triangles that will receive the film.
        SupportPose pagedPose(const MWWorld::Ptr& ptr)
        {
            const auto& ref = ptr.getCellRef();
            const auto& pos = ref.getPosition();
            const auto& r = pos.rot;
            const float scale = ref.getScale();
            const osg::Quat attitude
                = osg::Quat(r[2], Vec(0, 0, -1)) * osg::Quat(r[1], Vec(0, -1, 0)) * osg::Quat(r[0], Vec(-1, 0, 0));
            return { pos.asVec3(), Vec(scale, scale, scale), attitude };
        }

        // Keep one traversal budget for the primary mesh and any neighbours.
        void gatherReceiver(LocalMesh& gather, const MWWorld::Ptr& ptr)
        {
            const auto& env = MWBase::Environment::get();
            if (env.getWorldScene()->isPagedRef(ptr))
            {
                const auto mesh = ptr.getClass().getCorrectedModel(ptr);
                const auto* scenes = env.getResourceSystem()->getSceneManager();
                if (const auto model = scenes->findTemplate(mesh))
                {
                    const auto pose = pagedPose(ptr);
                    osg::Matrixd matrix;
                    matrix.preMultTranslate(pose.position);
                    matrix.preMultRotate(pose.rotation);
                    matrix.preMultScale(pose.scale);
                    gather.visit(*model, matrix);
                }
            }
            else if (const auto* root = ptr.getRefData().getBaseNode())
                gather.visit(*root, osg::Matrixd::identity());
        }
    }

    Liquid::Hit liquidSceneryContact(const MWPhysics::RayCastingResult& raw, const MWBase::World& world)
    {
        if (!raw.mHit)
            return {};
        using namespace MWPhysics::Layers;
        Hit hit{ Surface::Invalid, raw.mHitPos, raw.mHitNormal };
        const auto& object = raw.mHitObject;
        switch (raw.mCollisionGroup)
        {
            case PROP:
                hit.surface = Surface::Prop;
                break;
            case DOOR:
                hit.surface = Surface::Door;
                break;
            case HEIGHTMAP:
                hit.surface = Surface::Terrain;
                break;
            case WORLD:
                // WORLD also contains items and scenery awaiting promotion.
                // Only fixed architecture can skip the transform check.
                const bool fixed = !object.isEmpty()
                    && (object.getType() == ESM::REC_STAT || object.getType() == ESM::REC_STAT4)
                    && world.getSceneryMass(object) <= 0;
                hit.surface = fixed ? Surface::Static : Surface::Prop;
                break;
        }
        if (!object.isEmpty())
        {
            const auto ref = object.getCellRef().getRefNum();
            hit.receiver = (Id(static_cast<std::uint32_t>(ref.mContentFile)) << 32) | ref.mIndex;
        }
        return hit;
    }

    std::optional<Liquid::SupportPose> liquidSupportPose(const Liquid::Hit& hit)
    {
        const auto& env = MWBase::Environment::get();
        const ESM::RefNum id{ std::uint32_t(hit.receiver), std::int32_t(hit.receiver >> 32) };
        const auto ptr = env.getWorldModel()->getPtr(id);
        if (ptr.isEmpty() || !ptr.isInCell() || ptr.getBase()->isDeleted() || !ptr.getRefData().isEnabled())
            return {};
        // Only furnishings can own a projected pool. Loose items, doors
        // and actors use the separate mesh-bound film instead.
        const auto type = ptr.getType();
        if (type != ESM::REC_STAT && type != ESM::REC_STAT4 && type != ESM::REC_CONT && type != ESM::REC_CONT4)
            return {};
        const auto* node = ptr.getRefData().getBaseNode();
        if (!node)
            return {};
        if (env.getWorldScene()->isPagedRef(ptr))
        {
            if (hit.surface == Surface::Static)
                return pagedPose(ptr);
            return {};
        }
        return SupportPose{ node->getPosition(), node->getScale(), node->getAttitude() };
    }

    void LiquidCollector::collect(Area& area)
    {
        const auto& hit = area.hit;
        const auto& env = MWBase::Environment::get();
        const auto world = env.getWorld();
        LocalMesh gather{ area };
        const MWWorld::CellStore* cell = nullptr;
        if ((hit.surface == Surface::Static || hit.surface == Surface::Prop) && hit.receiver)
        {
            const ESM::RefNum id{ std::uint32_t(hit.receiver), std::int32_t(hit.receiver >> 32) };
            const auto ptr = env.getWorldModel()->getPtr(id);
            if (ptr.isEmpty() || !ptr.isInCell() || !ptr.getRefData().isEnabled())
                return;
            cell = ptr.getCell();
            gatherReceiver(gather, ptr);
        }
        else if (hit.surface == Surface::Terrain)
        {
            const auto space = world->getPlayerPtr().getCell()->getCell()->getWorldSpace();
            const float spacing = float(ESM::getCellSize(space)) / (ESM::getLandSize(space) - 1);
            collectTerrain(area, spacing, [&](const Vec& p) -> std::optional<float> {
                if (!mScene.active(p))
                    return {};
                ++probes;
                return world->getTerrainHeightAt(p, space);
            });
        }

        // Oblique probes above a new root first encounter any partition.
        // On open ground their ends can nominate an adjoining panel. Jolt
        // never substitutes for the visible mesh or its welded topology.
        if (hit.surface != Surface::Prop && area.reach > .5f * Constants::UnitsPerMeter && area.covers(hit.point, 2.5f))
        {
            // The usual probes cover a small, slowly fed footprint. A
            // single deep landing can reach a partition several metres
            // away. Use the same eight queries across its actual extent.
            const bool wide = area.reach > .71f * Constants::UnitsPerMeter;
            const float length = wide ? area.reach : .48f * Constants::UnitsPerMeter;
            const Vec u = perpendicular(hit.normal) * length;
            const Vec v = hit.normal ^ u;
            const Vec from = hit.point + hit.normal * 1.25f;
            // The height field is already part of a terrain projection.
            // Intersecting its next facet would hide the wall behind it.
            int mask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP;
            if (wide)
            {
                mask |= MWPhysics::Layers::DOOR;
                if (hit.surface == Surface::Terrain)
                    mask &= ~MWPhysics::Layers::HEIGHTMAP;
            }
            unsigned count = 0;
            for (const Vec& offset : { u, -u, v, -v, u + v, u - v, v - u, -u - v })
            {
                const Vec to = hit.point + offset - hit.normal * (wide ? 0.f : .25f);
                if (!mScene.active(to))
                    continue;
                if (!mBudget.claim(0))
                    break;
                ++jointRays;
                const auto raw = world->getRayCasting()->castRay(from, to, mask);
                if (!raw.mHit || raw.mCollisionGroup == MWPhysics::Layers::PROP)
                    continue;
                const auto next = liquidSceneryContact(raw, *world);
                if (wide && next.surface == Surface::Door)
                {
                    area.barriers.add(hit, next);
                    continue;
                }
                if (next.surface != Surface::Static && next.surface != Surface::Terrain)
                    continue;
                if (next.normal * hit.normal < .999f)
                {
                    area.barriers.add(hit, next);
                    continue;
                }
                if (!cell || !next.receiver || next.receiver == hit.receiver || next.surface != Surface::Static
                    || !raw.mHitObject.isInCell() || raw.mHitObject.getCell() != cell || count == area.neighbours.size()
                    || gather.truncated
                    || std::ranges::any_of(area.neighbours, [&](const auto& n) { return n.receiver == next.receiver; }))
                    continue;
                const unsigned first = area.triangles.size();
                gatherReceiver(gather, raw.mHitObject);
                if (area.triangles.size() > first)
                    area.neighbours[count++] = { next.receiver, first };
            }
        }
        limits += gather.truncated;
    }
}
