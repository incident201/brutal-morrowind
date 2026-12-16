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
        struct BaseProbe
        {
            osg::Matrixf transform;
            osg::BoundingBoxf* rim;
            unsigned* count;
            bool* covered;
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
                    *covered = true;
            }
        };

        // Inspect the instance (including mod overrides), never edit cached NIF data.
        struct FindBase final : osg::NodeVisitor
        {
            explicit FindBase(bool wood)
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                , mWood(wood)
            {
            }

            void apply(osg::Geometry& geometry) override
            {
                osg::TriangleFunctor<BaseProbe> probe;
                probe.transform = osg::computeLocalToWorld(getNodePath());
                probe.rim = &mRim;
                probe.count = &mCount;
                probe.covered = &mCovered;
                probe.bottom = -6.3f;
                geometry.accept(probe);
                // NIF states may be attached to a parent transform. Use the plain
                // wood or metal section, avoiding lettering and the lock plate.
                if (geometry.getName() != (mWood ? "Tri Contain_chest_small_02 0" : "Tri Contain_chest_small_01 1"))
                    return;
                osg::ref_ptr<osg::StateSet> material = new osg::StateSet;
                for (auto* node : getNodePath())
                    if (const auto* state = node->getStateSet())
                        material->merge(*state);
                if (material->getTextureAttribute(0, osg::StateAttribute::TEXTURE))
                    mMaterial = material;
            }

            bool mWood;
            bool mCovered = false;
            unsigned mCount = 0;
            osg::BoundingBoxf mRim;
            osg::ref_ptr<osg::StateSet> mMaterial;
        };
    }

    void repairSceneryBase(osg::Group& instance, std::string_view model)
    {
        if (model.starts_with("meshes/"))
            model.remove_prefix(7);
        const bool wood = model == "o/contain_chest_small_02.nif";
        if (!wood && model != "o/contain_chest_small_01.nif")
            return;

        FindBase probe(wood);
        for (unsigned i = 0; i < instance.getNumChildren(); ++i)
            instance.getChild(i)->accept(probe);
        const auto& rim = probe.mRim;
        // The small wooden box has tapered walls. The lid's extent is too wide.
        if (probe.mCovered || !probe.mMaterial || probe.mCount != 32 || !rim.valid()
            || std::abs(rim.xMax() - rim.xMin() - (wood ? 34.84f : 43.2f)) > .1f
            || std::abs(rim.yMax() - rim.yMin() - (wood ? 19.08f : 23.66f)) > .1f)
            return;
        osg::ref_ptr<osg::Geometry> panel = new osg::Geometry;
        panel->setName("Chest bottom");
        panel->setStateSet(probe.mMaterial);
        auto vertices = new osg::Vec3Array;
        auto uv = new osg::Vec2Array;
        for (unsigned i : { 0u, 2u, 3u, 1u })
        {
            const osg::Vec3f v = rim.corner(i);
            vertices->push_back(v);
            uv->push_back(
                { (v.x() - rim.xMin()) / (rim.xMax() - rim.xMin()), (v.y() - rim.yMin()) / (rim.xMax() - rim.xMin()) });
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
