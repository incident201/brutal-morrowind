#ifndef OPENMW_MWRENDER_BRUTALPARTICLEBATCH_H
#define OPENMW_MWRENDER_BRUTALPARTICLEBATCH_H

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <mutex>
#include <utility>
#include <vector>
#include <osg/Billboard>
#include <osg/Camera>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/observer_ptr>
#include <osgUtil/CullVisitor>

#include "vismask.hpp"

namespace MWRender
{
    // One draw per material/animation frame, with the original POINT_ROT_EYE
    // facing and quad proportions. Each camera owns two independent VBO sets.
    class BrutalParticleBatch final : public osg::Group
    {
    public:
        struct Particle
        {
            osg::Vec3f position;
            float size = 1.f;
            float alpha = 1.f;
            osg::Vec3f axis;
            float aspect = 1.f;
            float roll = 0.f;
            osg::Vec3f color{ 1.f, 1.f, 1.f };
        };

        BrutalParticleBatch(osg::Billboard* source, osg::StateSet* state, bool lit = false)
            : mSource(source), mState(state), mLit(lit)
        {
            setCullingActive(false);
        }

        void setParticles(const std::vector<Particle>& particles)
        {
            mParticles.assign(particles.begin(), particles.end());
            std::lock_guard<std::mutex> lock(mBuffersMutex);
            for (auto it = mBuffers.begin(); it != mBuffers.end();)
                it = it->second.camera.valid() ? std::next(it) : mBuffers.erase(it);
        }

        void traverse(osg::NodeVisitor& visitor) override
        {
            auto* cv = visitor.asCullVisitor();
            if (!cv || mParticles.empty() || !mSource || mSource->getNumDrawables() == 0)
                return;
            const auto* quad = dynamic_cast<const osg::Geometry*>(mSource->getDrawable(0));
            if (!quad)
                return;
            const auto* cornersArr = dynamic_cast<const osg::Vec3Array*>(quad->getVertexArray());
            const auto* uvArr = dynamic_cast<const osg::Vec2Array*>(quad->getTexCoordArray(0));
            if (!cornersArr || !uvArr || cornersArr->size() < 4 || uvArr->size() < 4)
                return;

            osg::Camera* cam = cv->getCurrentCamera();
            View* viewPtr = nullptr;
            {
                std::lock_guard<std::mutex> lock(mBuffersMutex);
                auto& entry = mBuffers[cam];
                if (entry.camera.get() != cam)
                {
                    entry = View{};
                    entry.camera = cam;
                }
                viewPtr = &entry;
            }
            auto& view = *viewPtr;
            auto& buffer = view.frames[cv->getTraversalNumber() % view.frames.size()];
            if (!buffer.geometry)
            {
                buffer.geometry = new osg::Geometry;
                // Triple-buffered per camera (frames[frame % 3]) guarantees DrawThread
                // never reads the slot Cull writes; STATIC avoids stalling MainThread
                // on TransparentBin's endDynamicDrawBlock for the entire draw pass.
                buffer.geometry->setDataVariance(osg::Object::STATIC);
                // Exclude batched particles from the transparent depth post-pass
                // (TransparentDepthBinCallback checks drawable node mask == Mask_ParticleSystem),
                // preventing rectangular quads from polluting post-processing depth.
                buffer.geometry->setNodeMask(Mask_ParticleSystem);
                buffer.geometry->setUseDisplayList(false);
                buffer.geometry->setUseVertexBufferObjects(true);
                osg::ref_ptr<osg::VertexBufferObject> vbo = new osg::VertexBufferObject;
                vbo->setUsage(GL_STREAM_DRAW_ARB);
                buffer.geometry->setStateSet(mState);
                buffer.positions = new osg::Vec3Array;
                buffer.uvs = new osg::Vec2Array;
                buffer.colors = new osg::Vec4Array;
                buffer.positions->setVertexBufferObject(vbo);
                buffer.uvs->setVertexBufferObject(vbo);
                buffer.colors->setVertexBufferObject(vbo);
                buffer.geometry->setVertexArray(buffer.positions);
                buffer.geometry->setTexCoordArray(0, buffer.uvs, osg::Array::BIND_PER_VERTEX);
                buffer.geometry->setColorArray(buffer.colors, osg::Array::BIND_PER_VERTEX);
                if (mLit)
                {
                    buffer.normals = new osg::Vec3Array(1);
                    buffer.normals->setVertexBufferObject(vbo);
                    buffer.geometry->setNormalArray(buffer.normals, osg::Array::BIND_OVERALL);
                }
                buffer.draw = new osg::DrawArrays(GL_TRIANGLES);
                buffer.geometry->addPrimitiveSet(buffer.draw);
            }
            buffer.positions->clear();
            buffer.uvs->clear();
            buffer.colors->clear();
            const auto& modelView = *cv->getModelViewMatrix();
            osg::Vec3f camRight(modelView(0, 0), modelView(1, 0), modelView(2, 0));
            osg::Vec3f camUp(modelView(0, 1), modelView(1, 1), modelView(2, 1));
            osg::Vec3f camBack(modelView(0, 2), modelView(1, 2), modelView(2, 2));
            if (camRight.normalize() < 1e-5f)
                camRight.set(1.f, 0.f, 0.f);
            if (camUp.normalize() < 1e-5f)
                camUp.set(0.f, 1.f, 0.f);
            if (camBack.normalize() < 1e-5f)
                camBack.set(0.f, 0.f, 1.f);
            if (buffer.normals)
            {
                (*buffer.normals)[0] = camBack;
                buffer.normals->dirty();
            }
            const float mv02 = static_cast<float>(modelView(0, 2));
            const float mv12 = static_cast<float>(modelView(1, 2));
            const float mv22 = static_cast<float>(modelView(2, 2));
            const float mv32 = static_cast<float>(modelView(3, 2));
            auto& ordered = view.orderedScratch;
            ordered.resize(mParticles.size());
            for (std::size_t idx = 0; idx < mParticles.size(); ++idx)
            {
                const auto& pos = mParticles[idx].position;
                ordered[idx] = { pos.x() * mv02 + pos.y() * mv12 + pos.z() * mv22 + mv32, idx };
            }
            std::stable_sort(ordered.begin(), ordered.end(),
                [](const auto& a, const auto& b) { return a.first < b.first; });
            const auto& corners = *cornersArr;
            const auto& uv = *uvArr;
            for (const auto& [_, idx] : ordered)
            {
                const auto& particle = mParticles[idx];
                osg::Vec3f dirX = camRight;
                osg::Vec3f dirY = camUp;
                float scaleX = particle.size * particle.aspect;
                const float scaleY = particle.size;
                const float axisLen2 = particle.axis.length2();
                if (axisLen2 > 1e-6f)
                {
                    const float ax = particle.axis * camRight;
                    const float ay = particle.axis * camUp;
                    const float projLen = std::hypot(ax, ay);
                    if (projLen > 1e-4f)
                    {
                        dirX = (camRight * ax + camUp * ay) / projLen;
                        dirY = (camRight * (-ay) + camUp * ax) / projLen;
                        const float foreshorten = std::clamp(projLen / std::sqrt(axisLen2), 0.45f, 1.f);
                        scaleX *= foreshorten;
                    }
                    else
                    {
                        scaleX = particle.size * 0.55f;
                    }
                }
                else if (std::abs(particle.roll) > 1e-4f)
                {
                    const float c = std::cos(particle.roll);
                    const float s = std::sin(particle.roll);
                    dirX = camRight * c + camUp * s;
                    dirY = camRight * (-s) + camUp * c;
                }
                for (const unsigned i : { 0u, 1u, 2u, 0u, 2u, 3u })
                {
                    const osg::Vec3f worldPos = particle.position + dirX * (corners[i].x() * scaleX)
                        + dirY * (corners[i].z() * scaleY);
                    buffer.positions->push_back(worldPos);
                    buffer.uvs->push_back(uv[i]);
                    buffer.colors->push_back(mLit
                        ? osg::Vec4(particle.color.x(), particle.color.y(), particle.color.z(), particle.alpha)
                        : osg::Vec4(0.f, 0.f, 0.f, particle.alpha));
                }
            }
            buffer.positions->dirty();
            buffer.uvs->dirty();
            buffer.colors->dirty();
            buffer.draw->setCount(buffer.positions->size());
            buffer.geometry->dirtyBound();
            buffer.geometry->accept(visitor);
        }

        void releaseGLObjects(osg::State* state = nullptr) const override
        {
            osg::Group::releaseGLObjects(state);
            std::lock_guard<std::mutex> lock(mBuffersMutex);
            for (const auto& [_, view] : mBuffers)
                for (const auto& buffer : view.frames)
                    if (buffer.geometry)
                        buffer.geometry->releaseGLObjects(state);
        }

    private:
        struct Buffer
        {
            osg::ref_ptr<osg::Geometry> geometry;
            osg::ref_ptr<osg::Vec3Array> positions;
            osg::ref_ptr<osg::Vec2Array> uvs;
            osg::ref_ptr<osg::Vec4Array> colors;
            osg::ref_ptr<osg::Vec3Array> normals;
            osg::ref_ptr<osg::DrawArrays> draw;
        };
        struct View
        {
            osg::observer_ptr<osg::Camera> camera;
            std::array<Buffer, 3> frames;
            std::vector<std::pair<float, std::size_t>> orderedScratch;
        };
        osg::ref_ptr<osg::Billboard> mSource;
        osg::ref_ptr<osg::StateSet> mState;
        bool mLit = false;
        std::vector<Particle> mParticles;
        mutable std::mutex mBuffersMutex;
        std::map<osg::Camera*, View> mBuffers;
    };
}
#endif
