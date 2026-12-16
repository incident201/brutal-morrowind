#include "sceneryrepair.hpp"

#include <osg/Geometry>
#include <osg/Group>
#include <osg/Texture>
#include <osg/Transform>
#include <osg/TriangleFunctor>

#include <algorithm>
#include <cmath>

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
        };

        struct BaseProbe
        {
            osg::Matrixf transform;
            osg::BoundingBoxf* rim;
            unsigned* count;
            unsigned* covered;
            float bottom;

            void operator()(osg::Vec3f a, osg::Vec3f b, osg::Vec3f c) const
            {
                a = a * transform;
                b = b * transform;
                c = c * transform;
                ++*count;
                for (const auto& v : { a, b, c })
                    if (std::abs(v.z() - bottom) < .02f)
                        rim->expandBy(v);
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
                probe.count = &mCount;
                probe.covered = &mCovered;
                probe.bottom = mSpec.bottom;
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
            || std::abs(rim.xMax() - rim.xMin() - spec->width) > .1f
            || std::abs(rim.yMax() - rim.yMin() - spec->depth) > .1f)
            return;
        // The small wooden box is tapered. The medium one already has a
        // metal border on the underside. Fill only its inner rectangle.
        if (spec->inset > 0.f)
        {
            rim._min += osg::Vec3f(spec->inset - .02f, spec->inset - .02f, .015f);
            rim._max += osg::Vec3f(.02f - spec->inset, .02f - spec->inset, .015f);
        }
        osg::ref_ptr<osg::Geometry> panel = new osg::Geometry;
        panel->setName("Chest bottom");
        panel->setStateSet(probe.mMaterial);
        auto vertices = new osg::Vec3Array;
        auto uv = new osg::Vec2Array;
        for (unsigned i : { 0u, 2u, 3u, 1u })
        {
            const osg::Vec3f v = rim.corner(i);
            vertices->push_back(v);
            const float size = std::max(rim.xMax() - rim.xMin(), rim.yMax() - rim.yMin());
            uv->push_back({ (v.x() - rim.xMin()) / size, (v.y() - rim.yMin()) / size });
        }
        panel->setVertexArray(vertices);
        panel->setTexCoordArray(0, uv);
        auto normals = new osg::Vec3Array;
        normals->push_back({ 0, 0, -1 });
        panel->setNormalArray(normals, osg::Array::BIND_OVERALL);
        panel->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLE_FAN, 0, 4));
        panel->setUseDisplayList(false);
        panel->setUseVertexBufferObjects(true);
        instance.addChild(panel);
    }
}
