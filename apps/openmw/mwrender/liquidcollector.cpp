#include "liquidcollector.hpp"

#include <algorithm>

#include <osg/Geometry>
#include <osg/TriangleIndexFunctor>

#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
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

        struct Triangles
        {
            Area* area;
            const osg::Vec3Array* positions;
            osg::Matrixd matrix;

            void operator()(unsigned a, unsigned b, unsigned c)
            {
                if (area->triangles.size() == Limits::areaTriangles || a >= positions->size() || b >= positions->size()
                    || c >= positions->size())
                    return;
                const auto transform = [&](unsigned i) { return Vec(osg::Vec3d((*positions)[i]) * matrix); };
                area->add({ transform(a), transform(b), transform(c) });
            }
        };

        // Static receiver's own transform is in world coordinates. Walk only
        // this instance, with limits set before accepting a primitive functor.
        struct LocalMesh
        {
            Area& area;
            unsigned nodes = Limits::areaNodes, indices = Limits::areaIndices;
            bool truncated = false;

            void visit(const osg::Node& node, osg::Matrixd matrix)
            {
                if (!nodes || !indices || area.triangles.size() >= Limits::areaTriangles)
                {
                    truncated = true;
                    return;
                }
                --nodes;
                if (!(node.getNodeMask() & (Mask_Object | Mask_Static)))
                    return;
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
                    geo->accept(gather);
                    return;
                }
                auto* group = node.asGroup();
                if (!group)
                    return;
                if (auto* t = node.asTransform())
                    t->computeLocalToWorldMatrix(matrix, nullptr);
                for (unsigned i = 0; i < group->getNumChildren(); ++i)
                {
                    if (!nodes || !indices || area.triangles.size() == Limits::areaTriangles)
                    {
                        truncated = true;
                        return;
                    }
                    visit(*group->getChild(i), matrix);
                }
            }
        };
    }

    void LiquidCollector::collect(Area& area)
    {
        const auto& hit = area.hit;
        const auto& env = MWBase::Environment::get();
        if (hit.surface == Surface::Static && hit.receiver)
        {
            const ESM::RefNum id{ std::uint32_t(hit.receiver), std::int32_t(hit.receiver >> 32) };
            const auto ptr = env.getWorldModel()->getPtr(id);
            if (!ptr.isEmpty() && ptr.isInCell())
            {
                LocalMesh gather{ area };
                if (env.getWorldScene()->isPagedRef(ptr))
                {
                    // Paged instances only have a sentinel as their base node.
                    // Match ObjectPaging's instance transform on the cached model.
                    const auto mesh = ptr.getClass().getCorrectedModel(ptr);
                    const auto* scenes = env.getResourceSystem()->getSceneManager();
                    if (const auto model = scenes->findTemplate(mesh))
                    {
                        const auto& ref = ptr.getCellRef();
                        const auto& pos = ref.getPosition();
                        const auto& r = pos.rot;
                        const float scale = ref.getScale();
                        const osg::Quat attitude = osg::Quat(r[2], Vec(0, 0, -1)) * osg::Quat(r[1], Vec(0, -1, 0))
                            * osg::Quat(r[0], Vec(-1, 0, 0));
                        osg::Matrixd matrix;
                        matrix.preMultTranslate(pos.asVec3());
                        matrix.preMultRotate(attitude);
                        matrix.preMultScale(Vec(scale, scale, scale));
                        gather.visit(*model, matrix);
                    }
                }
                else if (const auto* root = ptr.getRefData().getBaseNode())
                    gather.visit(*root, osg::Matrixd::identity());
                limits += gather.truncated;
                if (area.covers(hit.point, 2.5f))
                {
                    ++meshes;
                    return;
                }
            }
        }

        ++grids;
        if (hit.surface != Surface::Terrain)
        {
            const unsigned before = mSim.counters().rays;
            area.sampleSurface(mSim, mScene);
            probes += mSim.counters().rays - before;
            limits += mSim.counters().rays == Limits::rays;
            return;
        }
        constexpr int side = 5, mid = side / 2;
        area.type = Area::Type::Terrain;
        const auto world = env.getWorld();
        const auto space = world->getPlayerPtr().getCell()->getCell()->getWorldSpace();
        std::array<Vec, side * side> positions;
        std::array<bool, side * side> found{};
        for (int j = 0; j < side; ++j)
            for (int i = 0; i < side; ++i)
            {
                const int k = j * side + i;
                Vec p = hit.point + Vec(i - mid, j - mid, 0) * (area.reach / mid);
                if (!mScene.active(p))
                    continue;
                p.z() = world->getTerrainHeightAt(p, space);
                if (!std::isfinite(p.z()) || std::abs(p.z() - hit.point.z()) > area.reach * 2)
                    continue;
                found[k] = true;
                positions[k] = p;
            }
        const auto triangle = [&](int a, int b, int c) {
            if (found[a] && found[b] && found[c])
                area.add({ positions[a], positions[b], positions[c] });
        };
        // A flat height field has no gaps or edges inside this square.
        // Retain every sample on curved ground or at a loaded-cell boundary.
        if (std::ranges::all_of(found, [](bool value) { return value; }))
        {
            const Vec& origin = positions[0];
            Vec normal = (positions[side - 1] - origin) ^ (positions[side * (side - 1)] - origin);
            if (normal.normalize() > 0
                && std::ranges::all_of(positions, [&](const Vec& p) { return std::abs((p - origin) * normal) < .02f; }))
            {
                triangle(0, side - 1, side * side - 1);
                triangle(0, side * side - 1, side * (side - 1));
                return;
            }
        }
        for (int j = 0; j < side - 1; ++j)
            for (int i = 0; i < side - 1; ++i)
            {
                const int a = j * side + i;
                triangle(a, a + 1, a + side + 1);
                triangle(a, a + side + 1, a + side);
            }
    }
}
