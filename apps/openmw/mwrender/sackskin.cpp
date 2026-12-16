#include "sackskin.hpp"

#include "../mwphysics/scenery.hpp"

#include <components/sceneutil/morphgeometry.hpp>

#include <osg/Group>
#include <osg/Transform>

#include <algorithm>
#include <cmath>

namespace MWRender
{
    namespace
    {
        struct Panel
        {
            osg::ref_ptr<SceneUtil::MorphGeometry> morph;
            osg::Matrixf toLocal;
            std::vector<osg::Vec3f> arms;
        };

        // MorphGeometry owns the two render buffers. The source NIF and all
        // other instances of this sack keep their original, immutable arrays.
        struct SackSkin final : osg::Object
        {
            SackSkin() { setName("SackSkin"); }
            SackSkin(const SackSkin& other, const osg::CopyOp& op)
                : osg::Object(other, op)
            {
            }
            META_Object(MWRender, SackSkin)

            std::vector<Panel> panels;
            osg::Quat last;
            float deflection = 0.f;
        };

        struct BindSack final : osg::NodeVisitor
        {
            explicit BindSack(const MWPhysics::SackSections& sections)
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                , shape(sections)
            {
            }

            const MWPhysics::SackSections& shape;
            struct Source
            {
                osg::Group* parent;
                osg::ref_ptr<osg::Geometry> geometry;
                osg::Matrixf toModel;
            };
            std::vector<Source> sources;

            void apply(osg::Geometry& geometry) override
            {
                // Node parents are cloned by SceneUtil's instance copy op.
                // A drawable itself can still have multiple parents.
                const auto& path = getNodePath();
                if (path.size() < 2 || !path[path.size() - 2]->asGroup()
                    || !dynamic_cast<osg::Vec3Array*>(geometry.getVertexArray()))
                    return;
                sources.push_back({ path[path.size() - 2]->asGroup(), &geometry, osg::computeLocalToWorld(path) });
            }

            void bind(SackSkin& skin) const
            {
                for (const auto& source : sources)
                {
                    auto* vertices = static_cast<osg::Vec3Array*>(source.geometry->getVertexArray());
                    Panel panel;
                    if (!panel.toLocal.invert(source.toModel))
                        continue;
                    panel.arms.reserve(vertices->size());
                    float reach = 0.f;
                    for (const auto& v : *vertices)
                    {
                        const auto arm = v * source.toModel - shape.pivot;
                        const float k = std::clamp(.5f + .5f * (arm * shape.axis) / shape.halfBand, 0.f, 1.f);
                        const float weight = k * k * (3.f - 2.f * k);
                        panel.arms.push_back(arm * weight);
                        reach = std::max(reach, weight * arm.length());
                    }
                    if (reach < .01f)
                        continue;
                    auto& morph = panel.morph;
                    morph = new SceneUtil::MorphGeometry;
                    morph->setName(source.geometry->getName());
                    morph->setNodeMask(source.geometry->getNodeMask());
                    // Isolate user data used by the double-buffered drawable,
                    // while retaining the template's vertex data and material.
                    osg::ref_ptr<osg::Geometry> base = new osg::Geometry(*source.geometry, osg::CopyOp::SHALLOW_COPY);
                    base->setUserDataContainer(nullptr);
                    morph->setSourceGeometry(base);
                    morph->addMorphTarget(vertices, 0.f);
                    morph->addMorphTarget(new osg::Vec3Array(vertices->size()), 1.f);
                    // The initial bend is not necessarily the greatest. A
                    // conservative local bound avoids culling the far half.
                    auto bounds = source.geometry->getBoundingBox();
                    const auto scale = panel.toLocal.getScale();
                    const auto margin = reach * .42f * std::max({ scale.x(), scale.y(), scale.z() });
                    const osg::Vec3f expand(margin, margin, margin);
                    bounds._min -= expand;
                    bounds._max += expand;
                    morph->setInitialBound(bounds);
                    if (source.parent->replaceChild(source.geometry, morph))
                        skin.panels.push_back(std::move(panel));
                }
            }
        };

        const SackSkin* findSkin(const osg::Group& instance)
        {
            const auto* data = instance.getUserDataContainer();
            if (data)
                for (unsigned i = 0; i < data->getNumUserObjects(); ++i)
                    if (const auto* skin = dynamic_cast<const SackSkin*>(data->getUserObject(i)))
                        return skin;
            return nullptr;
        }
    }

    void bendSack(osg::Group& instance, const MWPhysics::SackSections& sections, const osg::Quat& tilt)
    {
        auto* skin = const_cast<SackSkin*>(findSkin(instance));
        if (!skin)
        {
            if (tilt.zeroRotation())
                return;
            BindSack visitor(sections);
            for (unsigned i = 0; i < instance.getNumChildren(); ++i)
                instance.getChild(i)->accept(visitor);
            skin = new SackSkin;
            instance.getOrCreateUserDataContainer()->addUserObject(skin);
            visitor.bind(*skin);
        }
        if (skin->last == tilt)
            return;
        skin->last = tilt;
        float maxOffset = 0.f;
        for (auto& panel : skin->panels)
        {
            auto& offsets = *panel.morph->getMorphTarget(1).getOffsets();
            for (std::size_t i = 0; i < panel.arms.size(); ++i)
            {
                const auto delta = tilt * panel.arms[i] - panel.arms[i];
                maxOffset = std::max(maxOffset, delta.length2());
                offsets[i] = osg::Matrixf::transform3x3(delta, panel.toLocal);
            }
            panel.morph->dirty();
        }
        skin->deflection = std::sqrt(maxOffset);
    }

    float sackDeflection(const osg::Group& instance)
    {
        const auto* skin = findSkin(instance);
        return skin ? skin->deflection : 0.f;
    }
}
