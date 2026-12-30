#include "liquidrenderer.hpp"

#include <cmath>
#include <numbers>

#include <osg/BlendFunc>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/Program>
#include <osg/VertexAttribDivisor>

#include <components/liquid/simulation.hpp>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/lightmanager.hpp>
#include <components/shader/shadermanager.hpp>

#include "vismask.hpp"

namespace MWRender
{
    namespace
    {
        // The mesh lives at the origin. Cull against the combined world extent instead.
        struct Bounds final : osg::Drawable::ComputeBoundingBoxCallback
        {
            osg::BoundingBox box;
            osg::BoundingBox computeBound(const osg::Drawable&) const override { return box; }
        };

        osg::ref_ptr<osg::Vec4Array> instances(osg::Geometry& mesh, unsigned index)
        {
            osg::ref_ptr<osg::Vec4Array> values = new osg::Vec4Array;
            values->reserve(Liquid::Limits::drops);
            mesh.setVertexAttribArray(index, values, osg::Array::BIND_PER_VERTEX);
            mesh.getOrCreateStateSet()->setAttribute(new osg::VertexAttribDivisor(index, 1));
            return values;
        }
    }

    struct LiquidRenderer::Frame
    {
        osg::ref_ptr<osg::Geometry> mesh = new osg::Geometry;
        osg::ref_ptr<Bounds> bounds = new Bounds;
        osg::ref_ptr<osg::DrawElementsUShort> indices = new osg::DrawElementsUShort(GL_TRIANGLES);
        osg::ref_ptr<osg::Vec4Array> offsets = instances(*mesh, 6);
        osg::ref_ptr<osg::Vec4Array> colors = instances(*mesh, 7);
        osg::ref_ptr<osg::Uniform> light = new osg::Uniform("liquidLight", osg::Vec4f());
        osg::ref_ptr<osg::Uniform> diffuse = new osg::Uniform("liquidDiffuse", osg::Vec4f());
        osg::ref_ptr<osg::Uniform> ambient = new osg::Uniform("liquidAmbient", osg::Vec4f());

        explicit Frame(osg::Program* program)
        {
            mesh->setName("Liquid drops");
            mesh->setNodeMask(Mask_Effect);
            mesh->setDataVariance(osg::Object::DYNAMIC);
            mesh->setUseDisplayList(false);
            mesh->setUseVertexBufferObjects(true);
            mesh->setComputeBoundingBoxCallback(bounds);
            osg::ref_ptr<osg::Vec3Array> positions = new osg::Vec3Array;
            constexpr unsigned sides = 12, rings = 8;
            constexpr float pi = std::numbers::pi_v<float>;
            for (unsigned r = 0; r <= rings; ++r)
            {
                const float elev = (float(r) / rings - .5f) * pi;
                for (unsigned i = 0; i < sides; ++i)
                {
                    const float angle = 2 * pi * i / sides;
                    positions->push_back(
                        { std::cos(angle) * std::cos(elev), std::sin(angle) * std::cos(elev), std::sin(elev) });
                    if (r == rings)
                        continue;
                    unsigned a = r * sides + i, b = r * sides + (i + 1) % sides;
                    if (r > 0)
                    {
                        indices->push_back(a);
                        indices->push_back(b);
                        indices->push_back(a + sides);
                    }
                    if (r + 1 < rings)
                    {
                        indices->push_back(b);
                        indices->push_back(b + sides);
                        indices->push_back(a + sides);
                    }
                }
            }
            mesh->setVertexArray(positions);
            mesh->addPrimitiveSet(indices);
            auto* state = mesh->getOrCreateStateSet();
            state->setAttributeAndModes(program);
            state->addUniform(light);
            state->addUniform(diffuse);
            state->addUniform(ambient);
            state->setAttributeAndModes(new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));
            state->setMode(GL_CULL_FACE, osg::StateAttribute::ON);
            state->setAttributeAndModes(new SceneUtil::AutoDepth(osg::Depth::LEQUAL, 0, 1, false));
            state->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);
        }

        void fill(const Liquid::Simulation& sim, const SceneUtil::Light& sun)
        {
            light->set(sun.getPosition());
            diffuse->set(sun.getDiffuse());
            ambient->set(sun.getAmbient());
            offsets->clear();
            colors->clear();
            bounds->box.init();
            for (const auto& d : sim.drops())
            {
                const osg::Vec3f p(d.position);
                offsets->push_back(osg::Vec4f(p, d.size));
                colors->push_back(osg::Vec4f(d.material->color, d.material->opacity));
                bounds->box.expandBy(osg::BoundingSphere(p, d.size));
            }
            offsets->dirty();
            colors->dirty();
            indices->setNumInstances(static_cast<int>(offsets->size()));
            mesh->dirtyBound();
        }
    };

    LiquidRenderer::LiquidRenderer(osg::Group& parent, Shader::ShaderManager& shaders)
        : mParent(&parent)
    {
        auto program = shaders.getProgramTemplate() ? Shader::ShaderManager::cloneProgram(shaders.getProgramTemplate())
                                                    : osg::ref_ptr<osg::Program>(new osg::Program);
        program->addBindAttribLocation("liquidOffset", 6);
        program->addBindAttribLocation("liquidColor", 7);
        mProgram = shaders.getProgram("liquid", {}, program);
    }

    LiquidRenderer::~LiquidRenderer()
    {
        hide();
    }

    void LiquidRenderer::hide()
    {
        if (mVisible)
            mParent->removeChild(mFrames[mCurrent]->mesh);
        mVisible = false;
    }

    void LiquidRenderer::publish(const Liquid::Simulation& sim, const SceneUtil::Light& sun)
    {
        hide();
        if (sim.drops().empty())
            return;
        // Never change a drawable or its uniforms once published to the current draw traversal.
        mCurrent = (mCurrent + 1) % mFrames.size();
        auto& frame = mFrames[mCurrent];
        if (!frame)
            frame = std::make_unique<Frame>(mProgram);
        frame->fill(sim, sun);
        mParent->addChild(frame->mesh);
        mVisible = true;
    }
}
