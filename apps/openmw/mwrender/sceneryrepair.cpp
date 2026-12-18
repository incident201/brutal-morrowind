#include "sceneryrepair.hpp"

#include <osg/Geometry>
#include <osg/Group>
#include <osg/Texture>
#include <osg/Transform>
#include <osg/TriangleFunctor>

#include <algorithm>
#include <cmath>
#include <vector>

namespace MWRender
{
    namespace
    {
        struct OpenBase
        {
            std::string_view model, material;
            unsigned triangles;
            float bottom, width, depth;
            unsigned rimFaces = 0;
            float inset = 0.f;
            bool polygon = false;
            float rimTol = .02f;
        };

        // Fingerprint the original open meshes. Do not cover a replacement
        // model, an already restored floor or the feet of a different box.
        constexpr OpenBase sOpenBases[] = {
            { "o/contain_chest_small_01.nif", "Tri Contain_chest_small_01 1", 32, -6.3f, 43.2f, 23.66f },
            { "o/contain_chest_small_02.nif", "Tri Contain_chest_small_02 0", 32, -6.3f, 34.84f, 19.08f },
            { "o/contain_chest10.nif", "Tri contain_chest10 0", 176, -16.f, 59.56f, 35.39f, 8, 1.414f },
            { "o/contain_com_drawers_01.nif", "Tri Contain_Com_Drawers_01 0", 248, -48.89f, 136.12f, 48.89f },
            { "o/contain_dwrv_chest00.nif", "Tri contain_dwrv_chest00 0", 228, -24.76f, 92.18f, 54.77f },
            { "tr/o/tr_cont_dae_amulet.nif", {}, 42, .08f, 20.98f, 36.72f },
            { "n/ingred_bread_01.nif", {}, 168, -3.427f, 19.023f, 7.247f, 5, 0.f, true, .065f },
        };

        struct BaseProbe
        {
            osg::Matrixf transform;
            osg::BoundingBoxf* rim;
            std::vector<osg::Vec3f>* rimPoints;
            unsigned* count;
            unsigned* covered;
            float bottom;
            float rimTol;
            bool collectPoints;

            void operator()(osg::Vec3f a, osg::Vec3f b, osg::Vec3f c) const
            {
                a = a * transform;
                b = b * transform;
                c = c * transform;
                ++*count;
                for (const auto& v : { a, b, c })
                {
                    if (std::abs(v.z() - bottom) < rimTol)
                    {
                        rim->expandBy(v);
                        if (collectPoints && rimPoints)
                        {
                            const bool dup = std::any_of(rimPoints->begin(), rimPoints->end(),
                                [&](const osg::Vec3f& p) { return (p - v).length2() < .05f * .05f; });
                            if (!dup)
                                rimPoints->push_back(v);
                        }
                    }
                }
                if (std::max({ a.z(), b.z(), c.z() }) < bottom + .1f && ((b - a) ^ (c - a)).z() < -.1f)
                    ++*covered;
            }
        };

        // Inspect the instance (including mod overrides), never edit cached NIF data.
        struct FindBase final : osg::NodeVisitor
        {
            explicit FindBase(const OpenBase& spec)
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                , mSpec(spec)
            {
            }

            void apply(osg::Geometry& geometry) override
            {
                osg::TriangleFunctor<BaseProbe> probe;
                probe.transform = osg::computeLocalToWorld(getNodePath());
                probe.rim = &mRim;
                probe.rimPoints = &mRimPoints;
                probe.count = &mCount;
                probe.covered = &mCovered;
                probe.bottom = mSpec.bottom;
                probe.rimTol = mSpec.rimTol;
                probe.collectPoints = mSpec.polygon;
                geometry.accept(probe);
                // NIF states may be attached to a parent transform. Use the plain
                // wood or metal section, avoiding lettering and the lock plate.
                if (!mSpec.material.empty() && geometry.getName() != mSpec.material)
                    return;
                osg::ref_ptr<osg::StateSet> material = new osg::StateSet;
                for (auto* node : getNodePath())
                    if (const auto* state = node->getStateSet())
                        material->merge(*state);
                if (material->getTextureAttribute(0, osg::StateAttribute::TEXTURE))
                    mMaterial = material;
            }

            const OpenBase& mSpec;
            unsigned mCovered = 0;
            unsigned mCount = 0;
            osg::BoundingBoxf mRim;
            std::vector<osg::Vec3f> mRimPoints;
            osg::ref_ptr<osg::StateSet> mMaterial;
        };
    }

    void repairSceneryBase(osg::Group& instance, std::string_view model)
    {
        if (model.starts_with("meshes/"))
            model.remove_prefix(7);
        const auto* spec = std::find_if(std::begin(sOpenBases), std::end(sOpenBases),
            [model](const OpenBase& entry) { return entry.model == model; });
        if (spec == std::end(sOpenBases))
            return;

        FindBase probe(*spec);
        for (unsigned i = 0; i < instance.getNumChildren(); ++i)
            instance.getChild(i)->accept(probe);
        auto rim = probe.mRim;
        if (probe.mCovered != spec->rimFaces || !probe.mMaterial || probe.mCount != spec->triangles || !rim.valid()
            || std::abs(rim.xMax() - rim.xMin() - spec->width) > .15f
            || std::abs(rim.yMax() - rim.yMin() - spec->depth) > .15f)
            return;

        osg::ref_ptr<osg::Geometry> panel = new osg::Geometry;
        panel->setName(spec->polygon ? "Prop bottom" : "Chest bottom");
        panel->setStateSet(probe.mMaterial);
        auto vertices = new osg::Vec3Array;
        auto uv = new osg::Vec2Array;

        if (spec->polygon)
        {
            if (probe.mRimPoints.size() < 3)
                return;
            osg::Vec3f center(0.f, 0.f, 0.f);
            for (const auto& p : probe.mRimPoints)
                center += p;
            center /= static_cast<float>(probe.mRimPoints.size());

            // Sort clockwise in XY (descending polar angle) so the triangle fan's
            // front face points downward (-Z) to close the open underside.
            std::sort(probe.mRimPoints.begin(), probe.mRimPoints.end(), [&](const osg::Vec3f& a, const osg::Vec3f& b) {
                return std::atan2(a.y() - center.y(), a.x() - center.x())
                    > std::atan2(b.y() - center.y(), b.x() - center.x());
            });

            const float w = std::max(rim.xMax() - rim.xMin(), 1e-4f);
            const float d = std::max(rim.yMax() - rim.yMin(), 1e-4f);
            auto mapUv = [&](const osg::Vec3f& p) {
                return osg::Vec2f((rim.yMax() - p.y()) / d, (rim.xMax() - p.x()) / w);
            };
            vertices->push_back(center);
            uv->push_back(mapUv(center));
            for (const auto& p : probe.mRimPoints)
            {
                vertices->push_back(p);
                uv->push_back(mapUv(p));
            }
            vertices->push_back(probe.mRimPoints.front());
            uv->push_back(mapUv(probe.mRimPoints.front()));
            panel->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLE_FAN, 0, static_cast<GLsizei>(vertices->size())));
        }
        else
        {
            // The small wooden box is tapered. The medium one already has a
            // metal border on the underside. Fill only its inner rectangle.
            if (spec->inset > 0.f)
            {
                rim._min += osg::Vec3f(spec->inset - .02f, spec->inset - .02f, .015f);
                rim._max += osg::Vec3f(.02f - spec->inset, .02f - spec->inset, .015f);
            }
            for (unsigned i : { 0u, 2u, 3u, 1u })
            {
                const osg::Vec3f v = rim.corner(i);
                vertices->push_back(v);
                const float size = std::max(rim.xMax() - rim.xMin(), rim.yMax() - rim.yMin());
                uv->push_back({ (v.x() - rim.xMin()) / size, (v.y() - rim.yMin()) / size });
            }
            panel->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLE_FAN, 0, 4));
        }
        panel->setVertexArray(vertices);
        panel->setTexCoordArray(0, uv);
        auto normals = new osg::Vec3Array;
        normals->push_back({ 0, 0, -1 });
        panel->setNormalArray(normals, osg::Array::BIND_OVERALL);
        panel->setUseDisplayList(false);
        panel->setUseVertexBufferObjects(true);
        instance.addChild(panel);
    }
}
