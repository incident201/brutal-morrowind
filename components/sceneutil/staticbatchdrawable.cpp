#include "staticbatchdrawable.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <mutex>
#include <unordered_map>

#include <osg/AlphaFunc>
#include <osg/BlendEquation>
#include <osg/BlendFunc>
#include <osg/ColorMask>
#include <osg/ColorMaski>
#include <osg/CullFace>
#include <osg/Depth>
#include <osg/FrontFace>
#include <osg/Material>
#include <osg/PolygonOffset>
#include <osg/Program>
#include <osg/ShadeModel>
#include <osg/State>
#include <osg/TexEnv>
#include <osg/TexMat>
#include <osg/Texture2D>
#include <osg/VertexArrayState>

#include <components/sceneutil/material.hpp>
#include <components/sceneutil/texturetype.hpp>
#include <components/shader/removedalphafunc.hpp>

namespace SceneUtil
{
    namespace
    {
        template <class T>
        void appendBytes(std::string& out, const T& val)
        {
            out.append(reinterpret_cast<const char*>(&val), sizeof(T));
        }

        void appendVec4(std::string& out, const osg::Vec4f& v)
        {
            appendBytes(out, v.x());
            appendBytes(out, v.y());
            appendBytes(out, v.z());
            appendBytes(out, v.w());
        }

        void appendString(std::string& out, const std::string& s)
        {
            const std::uint32_t len = static_cast<std::uint32_t>(s.size());
            appendBytes(out, len);
            out.append(s);
        }

        std::string makeUniformKey(const osg::Uniform* uni)
        {
            std::string key;
            if (!uni || uni->getUpdateCallback() || uni->getEventCallback())
                return key;
            appendString(key, uni->getName());
            appendBytes(key, static_cast<int>(uni->getType()));
            appendBytes(key, uni->getNumElements());
            if (const auto* fa = uni->getFloatArray())
            {
                appendBytes(key, static_cast<std::uint8_t>(1));
                appendBytes(key, static_cast<std::uint32_t>(fa->size()));
                if (!fa->empty())
                    key.append(reinterpret_cast<const char*>(fa->getDataPointer()), fa->getTotalDataSize());
            }
            else if (const auto* ia = uni->getIntArray())
            {
                appendBytes(key, static_cast<std::uint8_t>(2));
                appendBytes(key, static_cast<std::uint32_t>(ia->size()));
                if (!ia->empty())
                    key.append(reinterpret_cast<const char*>(ia->getDataPointer()), ia->getTotalDataSize());
            }
            else if (const auto* ua = uni->getUIntArray())
            {
                appendBytes(key, static_cast<std::uint8_t>(3));
                appendBytes(key, static_cast<std::uint32_t>(ua->size()));
                if (!ua->empty())
                    key.append(reinterpret_cast<const char*>(ua->getDataPointer()), ua->getTotalDataSize());
            }
            else
            {
                return {};
            }
            return key;
        }

        // Known per-material / surface uniforms that have well-defined sceneRoot defaults and may
        // safely vary across sub-batches within a single StaticBatchDrawable partition.
        // Any other uniform (e.g. alphaRef or custom mod uniforms) stays part of the partition key
        // so incompatible mod shaders/uniforms are never mixed.
        const osg::ref_ptr<const osg::Uniform>& getKnownDefaultUniform(const std::string& name)
        {
            static const std::unordered_map<std::string, osg::ref_ptr<const osg::Uniform>> sDefaults = []() {
                std::unordered_map<std::string, osg::ref_ptr<const osg::Uniform>> m;
                auto reg = [&](osg::Uniform* u) {
                    osg::ref_ptr<osg::Uniform> holder(u);
                    m.emplace(u->getName(), internImmutableUniform(u));
                };
                const MaterialConfig def{};
                reg(new osg::Uniform("material.diffuse", def.mDiffuse));
                reg(new osg::Uniform("material.ambient", def.mAmbient));
                reg(new osg::Uniform("material.specular", def.mSpecular));
                reg(new osg::Uniform("material.emission", def.mEmission));
                reg(new osg::Uniform("material.shininess", def.mShininess));
                reg(new osg::Uniform("material.emissiveMult", def.mEmissiveMult));
                reg(new osg::Uniform("material.specStrength", def.mSpecularStrength));
                reg(new osg::Uniform("material.vertexColorMode", static_cast<int>(def.mVertexColorMode)));
                reg(new osg::Uniform("heldGripFade", 0.f));
                reg(new osg::Uniform("envMapColor", osg::Vec4f(1.f, 1.f, 1.f, 1.f)));
                reg(new osg::Uniform("useFalloff", false));
                reg(new osg::Uniform("distortionStrength", 0.f));
                reg(new osg::Uniform("useTreeAnim", false));
                reg(new osg::Uniform("useDiffuseMapForShadowAlpha", true));
                return m;
            }();
            static const osg::ref_ptr<const osg::Uniform> sNull;
            auto it = sDefaults.find(name);
            return it != sDefaults.end() ? it->second : sNull;
        }

        bool isKnownVaryingMaterialUniform(const std::string& name)
        {
            return getKnownDefaultUniform(name) != nullptr;
        }

        void appendStateAttribute(std::string& out, const osg::StateAttribute* attr)
        {
            if (!attr)
            {
                appendBytes(out, static_cast<std::uint8_t>(0));
                return;
            }
            if (attr->getUpdateCallback() || attr->getEventCallback())
            {
                appendBytes(out, static_cast<std::uint8_t>(254));
                appendBytes(out, attr);
                return;
            }
            if (const auto* mat = dynamic_cast<const SceneUtil::Material*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(13));
                appendVec4(out, mat->getDiffuse());
                appendVec4(out, mat->getAmbient());
                appendVec4(out, mat->getSpecular());
                appendVec4(out, mat->getEmission());
                appendBytes(out, mat->getShininess());
                appendBytes(out, mat->getEmissiveMultiplier());
                appendBytes(out, mat->getSpecularStrength());
                appendBytes(out, static_cast<std::int32_t>(mat->getVertexColorMode()));
                return;
            }
            if (const auto* tt = dynamic_cast<const SceneUtil::TextureType*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(14));
                appendString(out, tt->getName());
                return;
            }
            if (const auto* raf = dynamic_cast<const Shader::RemovedAlphaFunc*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(15));
                appendBytes(out, static_cast<int>(raf->getFunction()));
                appendBytes(out, raf->getReferenceValue());
                return;
            }
            if (const auto* bf = dynamic_cast<const osg::BlendFunc*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(2));
                appendBytes(out, bf->getSource());
                appendBytes(out, bf->getDestination());
                appendBytes(out, bf->getSourceAlpha());
                appendBytes(out, bf->getDestinationAlpha());
                return;
            }
            if (const auto* be = dynamic_cast<const osg::BlendEquation*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(3));
                appendBytes(out, static_cast<int>(be->getEquationRGB()));
                appendBytes(out, static_cast<int>(be->getEquationAlpha()));
                return;
            }
            if (const auto* af = dynamic_cast<const osg::AlphaFunc*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(4));
                appendBytes(out, static_cast<int>(af->getFunction()));
                appendBytes(out, af->getReferenceValue());
                return;
            }
            if (const auto* cf = dynamic_cast<const osg::CullFace*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(5));
                appendBytes(out, static_cast<int>(cf->getMode()));
                return;
            }
            if (const auto* d = dynamic_cast<const osg::Depth*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(6));
                appendBytes(out, static_cast<int>(d->getFunction()));
                appendBytes(out, d->getZNear());
                appendBytes(out, d->getZFar());
                appendBytes(out, static_cast<std::uint8_t>(d->getWriteMask() ? 1 : 0));
                return;
            }
            if (const auto* ff = dynamic_cast<const osg::FrontFace*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(7));
                appendBytes(out, static_cast<int>(ff->getMode()));
                return;
            }
            if (const auto* po = dynamic_cast<const osg::PolygonOffset*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(8));
                appendBytes(out, po->getFactor());
                appendBytes(out, po->getUnits());
                return;
            }
            if (const auto* sm = dynamic_cast<const osg::ShadeModel*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(9));
                appendBytes(out, static_cast<int>(sm->getMode()));
                return;
            }
            if (const auto* te = dynamic_cast<const osg::TexEnv*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(10));
                appendBytes(out, static_cast<int>(te->getMode()));
                appendVec4(out, te->getColor());
                return;
            }
            if (const auto* tm = dynamic_cast<const osg::TexMat*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(11));
                appendBytes(out, static_cast<std::uint8_t>(tm->getScaleByTextureRectangleSize() ? 1 : 0));
                const osg::Matrixd& m = tm->getMatrix();
                for (int r = 0; r < 4; ++r)
                    for (int c = 0; c < 4; ++c)
                        appendBytes(out, static_cast<float>(m(r, c)));
                return;
            }
            if (const auto* cm = dynamic_cast<const osg::ColorMask*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(16));
                appendBytes(out, static_cast<std::uint8_t>(cm->getRedMask() ? 1 : 0));
                appendBytes(out, static_cast<std::uint8_t>(cm->getGreenMask() ? 1 : 0));
                appendBytes(out, static_cast<std::uint8_t>(cm->getBlueMask() ? 1 : 0));
                appendBytes(out, static_cast<std::uint8_t>(cm->getAlphaMask() ? 1 : 0));
                return;
            }
            if (const auto* tex = dynamic_cast<const osg::Texture*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(12));
                const osg::Image* img = tex->getNumImages() > 0 ? tex->getImage(0) : nullptr;
                if (img && !img->getFileName().empty())
                {
                    appendBytes(out, static_cast<std::uint8_t>(1));
                    appendString(out, img->getFileName());
                }
                else
                {
                    appendBytes(out, static_cast<std::uint8_t>(0));
                    appendBytes(out, tex);
                }
                appendBytes(out, static_cast<int>(tex->getWrap(osg::Texture::WRAP_S)));
                appendBytes(out, static_cast<int>(tex->getWrap(osg::Texture::WRAP_T)));
                appendBytes(out, static_cast<int>(tex->getWrap(osg::Texture::WRAP_R)));
                appendBytes(out, static_cast<int>(tex->getFilter(osg::Texture::MIN_FILTER)));
                appendBytes(out, static_cast<int>(tex->getFilter(osg::Texture::MAG_FILTER)));
                appendBytes(out, tex->getMaxAnisotropy());
                appendBytes(out, static_cast<int>(tex->getInternalFormatMode()));
                appendBytes(out, static_cast<std::uint8_t>(tex->getResizeNonPowerOfTwoHint() ? 1 : 0));
                appendBytes(out, static_cast<std::uint8_t>(tex->getShadowComparison() ? 1 : 0));
                return;
            }
            // Conservative pointer identity for Program and any unknown/mod StateAttribute.
            appendBytes(out, static_cast<std::uint8_t>(255));
            appendBytes(out, attr);
        }

        bool isEligibleForStaticBatch(const osg::StateSet* ss)
        {
            if (!ss)
                return false;
            if (ss->getUpdateCallback() || ss->getEventCallback())
                return false;
            // Transparent / depth-sorted geometry must stay on the per-Geometry OSG path.
            if (ss->getRenderingHint() == osg::StateSet::TRANSPARENT_BIN)
                return false;
            if (ss->getBinName() == "DepthSortedBin")
                return false;
            const auto& modes = ss->getModeList();
            if (auto it = modes.find(GL_BLEND); it != modes.end() && (it->second & osg::StateAttribute::ON))
                return false;

            for (const auto& [tm, ap] : ss->getAttributeList())
            {
                if (ap.first && (ap.first->getUpdateCallback() || ap.first->getEventCallback()))
                    return false;
            }
            for (const auto& [name, up] : ss->getUniformList())
            {
                if (up.first && (up.first->getUpdateCallback() || up.first->getEventCallback()))
                    return false;
                if (isKnownVaryingMaterialUniform(name) && (up.second & (osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED)))
                    return false;
            }
            const auto& texAttrs = ss->getTextureAttributeList();
            if (texAttrs.size() > StaticBatchDrawable::kMaxTexUnits)
                return false;
            for (std::size_t u = 0; u < texAttrs.size(); ++u)
            {
                for (const auto& [tm, ap] : texAttrs[u])
                {
                    if (ap.first && (ap.first->getUpdateCallback() || ap.first->getEventCallback()))
                        return false;
                    if (tm.first == osg::StateAttribute::TEXTURE)
                    {
                        if (!dynamic_cast<const osg::Texture2D*>(ap.first.get()))
                            return false;
                        if (ap.second & (osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED))
                            return false;
                    }
                }
            }
            return true;
        }

        // Partition key captures the FULL rendering state EXCEPT per-subbatch Texture2D bindings
        // and known static SceneUtil::Material/surface uniforms.
        std::string buildPartitionKeyImpl(const osg::StateSet* ss, bool hasNormals, bool hasTangents, bool hasColors,
            std::uint8_t uvMask, std::uint32_t extraTag)
        {
            std::string key;
            key.reserve(256);

            // Vertex layout + optional caller tag (e.g. NodeMask for dynamic skinning partitions)
            appendBytes(key, static_cast<std::uint8_t>(hasNormals ? 1 : 0));
            appendBytes(key, static_cast<std::uint8_t>(hasTangents ? 1 : 0));
            appendBytes(key, static_cast<std::uint8_t>(hasColors ? 1 : 0));
            appendBytes(key, uvMask);
            appendBytes(key, extraTag);

            // Render bin / hint
            appendBytes(key, ss->getRenderingHint());
            appendBytes(key, static_cast<int>(ss->getRenderBinMode()));
            appendBytes(key, ss->getBinNumber());
            appendString(key, ss->getBinName());

            // Modes
            const auto& modes = ss->getModeList();
            appendBytes(key, static_cast<std::uint32_t>(modes.size()));
            for (const auto& [mode, val] : modes)
            {
                appendBytes(key, mode);
                appendBytes(key, val);
            }

            // Attributes (excluding SceneUtil::Material whose apply() is a no-op and whose
            // uniforms are handled per-subbatch; fixed-function osg::Material stays in key).
            const auto& attrs = ss->getAttributeList();
            std::uint32_t attrCount = 0;
            for (const auto& [tm, ap] : attrs)
                if (!(tm.first == osg::StateAttribute::MATERIAL && dynamic_cast<const SceneUtil::Material*>(ap.first.get())))
                    ++attrCount;
            appendBytes(key, attrCount);
            for (const auto& [tm, ap] : attrs)
            {
                if (tm.first == osg::StateAttribute::MATERIAL && dynamic_cast<const SceneUtil::Material*>(ap.first.get()))
                    continue;
                appendBytes(key, static_cast<int>(tm.first));
                appendBytes(key, tm.second);
                appendBytes(key, ap.second);
                appendStateAttribute(key, ap.first.get());
            }

            // Texture modes & non-TEXTURE texture attributes + bitmask of bound texture units
            const auto& texModes = ss->getTextureModeList();
            appendBytes(key, static_cast<std::uint32_t>(texModes.size()));
            for (std::size_t u = 0; u < texModes.size(); ++u)
            {
                appendBytes(key, static_cast<std::uint32_t>(texModes[u].size()));
                for (const auto& [mode, val] : texModes[u])
                {
                    appendBytes(key, mode);
                    appendBytes(key, val);
                }
            }

            const auto& texAttrs = ss->getTextureAttributeList();
            std::uint8_t texUnitMask = 0;
            appendBytes(key, static_cast<std::uint32_t>(texAttrs.size()));
            for (std::size_t u = 0; u < texAttrs.size(); ++u)
            {
                std::uint32_t nonTexCount = 0;
                for (const auto& [tm, ap] : texAttrs[u])
                {
                    if (tm.first == osg::StateAttribute::TEXTURE)
                        texUnitMask |= static_cast<std::uint8_t>(1u << u);
                    else
                        ++nonTexCount;
                }
                appendBytes(key, nonTexCount);
                for (const auto& [tm, ap] : texAttrs[u])
                {
                    if (tm.first == osg::StateAttribute::TEXTURE)
                        continue;
                    appendBytes(key, static_cast<int>(tm.first));
                    appendBytes(key, tm.second);
                    appendBytes(key, ap.second);
                    appendStateAttribute(key, ap.first.get());
                }
            }
            appendBytes(key, texUnitMask);

            // Non-material uniforms (e.g. alphaRef, custom mod uniforms) stay in partition key
            const auto& uniforms = ss->getUniformList();
            std::uint32_t fixedUniCount = 0;
            for (const auto& [name, up] : uniforms)
                if (!isKnownVaryingMaterialUniform(name))
                    ++fixedUniCount;
            appendBytes(key, fixedUniCount);
            for (const auto& [name, up] : uniforms)
            {
                if (isKnownVaryingMaterialUniform(name))
                    continue;
                appendString(key, name);
                appendBytes(key, up.second);
                const std::string uk = makeUniformKey(up.first.get());
                if (!uk.empty())
                    appendString(key, uk);
                else
                    appendBytes(key, up.first.get());
            }

            return key;
        }

        std::string buildPartitionKey(const StaticBatchInput& in)
        {
            return buildPartitionKeyImpl(in.stateSet.get(), !in.normals.empty(), !in.tangents.empty(),
                !in.colors.empty(), in.uvMask, 0u);
        }
        std::string buildSubBatchKey(const osg::StateSet* ss)
        {
            std::string key;
            key.reserve(192);
            const auto& texAttrs = ss->getTextureAttributeList();
            for (std::size_t u = 0; u < texAttrs.size(); ++u)
            {
                for (const auto& [tm, ap] : texAttrs[u])
                {
                    if (tm.first == osg::StateAttribute::TEXTURE)
                    {
                        appendBytes(key, static_cast<std::uint8_t>(u));
                        appendStateAttribute(key, ap.first.get());
                    }
                }
            }
            appendBytes(key, static_cast<std::uint8_t>(0xFF));
            for (const auto& [name, up] : ss->getUniformList())
            {
                if (!isKnownVaryingMaterialUniform(name))
                    continue;
                appendString(key, name);
                const std::string uk = makeUniformKey(up.first.get());
                if (!uk.empty())
                    appendString(key, uk);
                else
                    appendBytes(key, up.first.get());
            }
            return key;
        }

        // Gribb-Hartmann clip planes in local coordinates from MVP = ModelView * Projection.
        // Uses the 4 side planes (always valid in standard-Z, reversed-Z, infinite-far, and ortho)
        // plus w >= 0 (row3) for perspective matrices so objects behind the camera are culled safely.
        struct LocalFrustum
        {
            osg::Vec4f planes[5];
            int count = 4;
        };

        LocalFrustum extractLocalFrustum(const osg::Matrixd& mv, const osg::Matrixd& proj)
        {
            const osg::Matrixd m = mv * proj;
            LocalFrustum f;
            // Column j of m is (m(0,j), m(1,j), m(2,j), m(3,j)) for row-vector v * m in OSG.
            auto makePlane = [&](double a, double b, double c, double d) {
                return osg::Vec4f(static_cast<float>(a), static_cast<float>(b), static_cast<float>(c), static_cast<float>(d));
            };
            // Left:   x + w >= 0
            f.planes[0] = makePlane(m(0, 3) + m(0, 0), m(1, 3) + m(1, 0), m(2, 3) + m(2, 0), m(3, 3) + m(3, 0));
            // Right:  w - x >= 0
            f.planes[1] = makePlane(m(0, 3) - m(0, 0), m(1, 3) - m(1, 0), m(2, 3) - m(2, 0), m(3, 3) - m(3, 0));
            // Bottom: y + w >= 0
            f.planes[2] = makePlane(m(0, 3) + m(0, 1), m(1, 3) + m(1, 1), m(2, 3) + m(2, 1), m(3, 3) + m(3, 1));
            // Top:    w - y >= 0
            f.planes[3] = makePlane(m(0, 3) - m(0, 1), m(1, 3) - m(1, 1), m(2, 3) - m(2, 1), m(3, 3) - m(3, 1));
            // Perspective behind-camera plane (w >= 0): active when projection has perspective divide.
            if (std::abs(proj(2, 3)) > 1e-6)
            {
                f.planes[4] = makePlane(m(0, 3), m(1, 3), m(2, 3), m(3, 3));
                f.count = 5;
            }
            return f;
        }

        inline bool intersectsFrustum(const osg::BoundingBoxf& bb, const LocalFrustum& f)
        {
            if (!bb.valid())
                return false;
            for (int i = 0; i < f.count; ++i)
            {
                const osg::Vec4f& p = f.planes[i];
                const float px = p.x() >= 0.f ? bb.xMax() : bb.xMin();
                const float py = p.y() >= 0.f ? bb.yMax() : bb.yMin();
                const float pz = p.z() >= 0.f ? bb.zMax() : bb.zMin();
                if (p.x() * px + p.y() * py + p.z() * pz + p.w() < 0.f)
                    return false;
            }
            return true;
        }

        osg::ref_ptr<osg::Geometry> buildFallbackGeometry(
            const std::vector<const StaticBatchInput*>& pieces, const osg::StateSet* stateSet,
            osg::VertexBufferObject* sharedVbo, osg::ElementBufferObject* sharedEbo,
            StaticBatchBuildResult::FallbackEntry& outEntry)
        {
            std::size_t totalVerts = 0;
            std::size_t totalIndices = 0;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasColors = false;
            std::uint8_t uvMask = 0;
            for (const StaticBatchInput* p : pieces)
            {
                totalVerts += p->positions.size();
                totalIndices += p->indices.size();
                hasNormals = hasNormals || !p->normals.empty();
                hasTangents = hasTangents || !p->tangents.empty();
                hasColors = hasColors || !p->colors.empty();
                uvMask |= p->uvMask;
            }
            if (totalVerts == 0 || totalIndices == 0)
                return nullptr;

            osg::ref_ptr<osg::Geometry> geom = new osg::Geometry;
            geom->setUseDisplayList(false);
            geom->setUseVertexBufferObjects(true);
            geom->setDataVariance(osg::Object::STATIC);
            if (stateSet)
            {
                osg::ref_ptr<osg::StateSet> ss = new osg::StateSet(*stateSet, osg::CopyOp::SHALLOW_COPY);
                const auto uniforms = stateSet->getUniformList();
                for (const auto& [name, up] : uniforms)
                    if (up.first)
                        if (auto interned = internImmutableUniform(up.first.get()))
                            ss->addUniform(const_cast<osg::Uniform*>(interned.get()), up.second);
                geom->setStateSet(ss.get());
            }

            osg::ref_ptr<osg::Vec3Array> posArr = new osg::Vec3Array;
            posArr->reserve(totalVerts);
            if (sharedVbo)
                posArr->setVertexBufferObject(sharedVbo);

            osg::ref_ptr<osg::Vec3Array> normArr = hasNormals ? new osg::Vec3Array : nullptr;
            if (normArr)
            {
                normArr->reserve(totalVerts);
                if (sharedVbo)
                    normArr->setVertexBufferObject(sharedVbo);
            }
            osg::ref_ptr<osg::Vec4Array> tangArr = hasTangents ? new osg::Vec4Array : nullptr;
            if (tangArr)
            {
                tangArr->reserve(totalVerts);
                if (sharedVbo)
                    tangArr->setVertexBufferObject(sharedVbo);
            }
            osg::ref_ptr<osg::Vec4Array> colArr = hasColors ? new osg::Vec4Array : nullptr;
            if (colArr)
            {
                colArr->reserve(totalVerts);
                if (sharedVbo)
                    colArr->setVertexBufferObject(sharedVbo);
            }
            std::array<osg::ref_ptr<osg::Vec2Array>, 4> uvArrs;
            for (unsigned int u = 0; u < 4; ++u)
            {
                if (uvMask & (1u << u))
                {
                    uvArrs[u] = new osg::Vec2Array;
                    uvArrs[u]->reserve(totalVerts);
                    if (sharedVbo)
                        uvArrs[u]->setVertexBufferObject(sharedVbo);
                }
            }

            osg::ref_ptr<osg::DrawElementsUInt> idxArr = new osg::DrawElementsUInt(GL_TRIANGLES);
            idxArr->reserve(totalIndices);
            if (sharedEbo)
                idxArr->setElementBufferObject(sharedEbo);

            outEntry.fullIndices.reserve(totalIndices);
            outEntry.slices.reserve(pieces.size());
            outEntry.vertexSpans.reserve(pieces.size());

            std::uint32_t baseVertex = 0;
            for (const StaticBatchInput* piece : pieces)
            {
                const std::uint32_t idxStart = static_cast<std::uint32_t>(outEntry.fullIndices.size());
                posArr->insert(posArr->end(), piece->positions.begin(), piece->positions.end());
                if (normArr)
                {
                    if (piece->normals.size() == piece->positions.size())
                        normArr->insert(normArr->end(), piece->normals.begin(), piece->normals.end());
                    else
                        normArr->insert(normArr->end(), piece->positions.size(), osg::Vec3f(0.f, 0.f, 1.f));
                }
                if (tangArr)
                {
                    if (piece->tangents.size() == piece->positions.size())
                        tangArr->insert(tangArr->end(), piece->tangents.begin(), piece->tangents.end());
                    else
                        tangArr->insert(tangArr->end(), piece->positions.size(), osg::Vec4f(1.f, 0.f, 0.f, 1.f));
                }
                if (colArr)
                {
                    if (piece->colors.size() == piece->positions.size())
                        colArr->insert(colArr->end(), piece->colors.begin(), piece->colors.end());
                    else
                        colArr->insert(colArr->end(), piece->positions.size(), osg::Vec4f(1.f, 1.f, 1.f, 1.f));
                }
                for (unsigned int u = 0; u < 4; ++u)
                {
                    if (uvArrs[u])
                    {
                        if (piece->uvs[u].size() == piece->positions.size())
                            uvArrs[u]->insert(uvArrs[u]->end(), piece->uvs[u].begin(), piece->uvs[u].end());
                        else
                            uvArrs[u]->insert(uvArrs[u]->end(), piece->positions.size(), osg::Vec2f(0.f, 0.f));
                    }
                }
                for (std::uint32_t idx : piece->indices)
                {
                    const std::uint32_t shifted = baseVertex + idx;
                    idxArr->push_back(shifted);
                    outEntry.fullIndices.push_back(shifted);
                }
                const std::uint32_t idxCount = static_cast<std::uint32_t>(piece->indices.size());
                if (!outEntry.slices.empty() && outEntry.slices.back().ownerId == piece->ownerId)
                    outEntry.slices.back().indexCount += idxCount;
                else
                    outEntry.slices.push_back({ piece->ownerId, idxStart, idxCount });
                outEntry.vertexSpans.push_back({ piece->ownerId, static_cast<std::uint32_t>(piece->positions.size()) });
                baseVertex += static_cast<std::uint32_t>(piece->positions.size());
            }

            geom->setVertexArray(posArr);
            if (normArr)
                geom->setNormalArray(normArr, osg::Array::BIND_PER_VERTEX);
            if (tangArr)
                geom->setTexCoordArray(7, tangArr, osg::Array::BIND_PER_VERTEX);
            if (colArr)
                geom->setColorArray(colArr, osg::Array::BIND_PER_VERTEX);
            for (unsigned int u = 0; u < 4; ++u)
                if (uvArrs[u])
                    geom->setTexCoordArray(u, uvArrs[u], osg::Array::BIND_PER_VERTEX);
            geom->addPrimitiveSet(idxArr);
            outEntry.geometry = geom;
            return geom;
        }
    }

    osg::ref_ptr<const osg::Uniform> internImmutableUniform(const osg::Uniform* src)
    {
        if (!src)
            return nullptr;
        const std::string key = makeUniformKey(src);
        if (key.empty())
            return src;
        static std::mutex sMutex;
        static std::unordered_map<std::string, osg::ref_ptr<const osg::Uniform>> sCache;
        std::lock_guard<std::mutex> lock(sMutex);
        auto it = sCache.find(key);
        if (it != sCache.end())
            return it->second;
        osg::ref_ptr<osg::Uniform> clone = new osg::Uniform(*src, osg::CopyOp::DEEP_COPY_ALL);
        clone->setDataVariance(osg::Object::STATIC);
        osg::ref_ptr<const osg::Uniform> res(clone.get());
        sCache.emplace(key, res);
        return res;
    }

    StaticBatchDrawable::StaticBatchDrawable(std::shared_ptr<const Snapshot> snapshot, osg::StateSet* stateSet)
        : mSnapshot(std::move(snapshot))
    {
        setUseDisplayList(false);
        setUseVertexBufferObjects(true);
        setUseVertexArrayObject(false);
        setDataVariance(osg::Object::STATIC);
        if (stateSet)
            setStateSet(stateSet);
        if (mSnapshot && mSnapshot->totalBounds.valid())
            setInitialBound(mSnapshot->totalBounds);
    }

    StaticBatchDrawable::StaticBatchDrawable(const StaticBatchDrawable& other, const osg::CopyOp& copyop)
        : osg::Drawable(other, copyop)
        , mSnapshot(other.mSnapshot)
    {
    }

    osg::BoundingBox StaticBatchDrawable::computeBoundingBox() const
    {
        return mSnapshot ? mSnapshot->totalBounds : osg::BoundingBox();
    }

    void StaticBatchDrawable::accept(osg::PrimitiveFunctor& pf) const
    {
        const auto snap = mSnapshot;
        if (!snap || !snap->positions || !snap->indices || snap->subBatches.empty())
            return;
        pf.setVertexArray(static_cast<unsigned int>(snap->positions->size()), snap->positions->asVector().data());
        const auto* idxData = snap->indices->asVector().data();
        for (const SubBatch& sub : snap->subBatches)
        {
            if (sub.indexCount > 0)
                pf.drawElements(GL_TRIANGLES, static_cast<GLsizei>(sub.indexCount), idxData + sub.indexOffset);
        }
    }

    void StaticBatchDrawable::compileGLObjects(osg::RenderInfo& renderInfo) const
    {
        const auto snap = mSnapshot;
        if (!snap || !renderInfo.getState())
            return;
        osg::State& state = *renderInfo.getState();
        const unsigned int contextID = state.getContextID();
        if (snap->vbo)
        {
            if (osg::GLBufferObject* vbo = snap->vbo->getOrCreateGLBufferObject(contextID))
                if (vbo->isDirty())
                    vbo->compileBuffer();
        }
        if (snap->ebo)
        {
            if (osg::GLBufferObject* ebo = snap->ebo->getOrCreateGLBufferObject(contextID))
                if (ebo->isDirty())
                    ebo->compileBuffer();
        }
        std::unordered_set<const osg::Texture*> compiled;
        for (const SubBatch& sub : snap->subBatches)
        {
            for (std::size_t u = 0; u < kMaxTexUnits; ++u)
            {
                if ((sub.texUnitMask & (1u << u)) && sub.textures[u] && compiled.insert(sub.textures[u].get()).second)
                    sub.textures[u]->compileGLObjects(state);
            }
        }
    }

    void StaticBatchDrawable::releaseGLObjects(osg::State* state) const
    {
        osg::Drawable::releaseGLObjects(state);
        const auto snap = mSnapshot;
        if (!snap)
            return;
        if (snap->vbo)
            snap->vbo->releaseGLObjects(state);
        if (snap->ebo)
            snap->ebo->releaseGLObjects(state);
    }

    void StaticBatchDrawable::drawImplementation(osg::RenderInfo& renderInfo) const
    {
        const auto snap = mSnapshot;
        if (!snap || !snap->positions || !snap->indices || snap->subBatches.empty())
            return;

        osg::State& state = *renderInfo.getState();
        const unsigned int contextID = state.getContextID();
        const LocalFrustum frustum = extractLocalFrustum(state.getModelViewMatrix(), state.getProjectionMatrix());

        // Fast visibility pre-check: avoid VBO/EBO/state touches if every sub-batch is culled.
        std::size_t firstVisible = snap->subBatches.size();
        for (std::size_t i = 0; i < snap->subBatches.size(); ++i)
        {
            const SubBatch& sub = snap->subBatches[i];
            if (sub.indexCount > 0 && intersectsFrustum(sub.bounds, frustum))
            {
                firstVisible = i;
                break;
            }
        }
        if (firstVisible == snap->subBatches.size())
            return;

        const osg::Program::PerContextProgram* pcp = state.getLastAppliedProgramObject();

        // Detect non-alpha-tested opaque shadow passes (ShadowsBin overrides the Program with
        // a shadow caster declaring "alphaTestShadows" while disabling diffuse alpha testing):
        // opaque shadow casters need neither texture binds nor material uniforms and can coalesce
        // contiguous visible sub-batches into a single glDrawElements per visible span.
        static const unsigned int sAlphaTestShadowsNameID = osg::Uniform::getNameID("alphaTestShadows");
        const bool isOpaqueShadowPass
            = !snap->hasAlphaTest && pcp && pcp->getUniformLocation(sAlphaTestShadowsNameID) >= 0;

        // Respect the active render pass shader (e.g. skip unused texture units).
        std::uint8_t activeTexUnitMask = isOpaqueShadowPass ? 0u : snap->usedTexUnitMask;
        if (pcp && activeTexUnitMask != 0)
        {
            for (unsigned int u = 0; u < kMaxTexUnits; ++u)
            {
                if ((activeTexUnitMask & (1u << u)) && snap->samplerNameIDs[u] != 0)
                {
                    if (pcp->getUniformLocation(snap->samplerNameIDs[u]) < 0)
                        activeTexUnitMask &= static_cast<std::uint8_t>(~(1u << u));
                }
            }
        }

        // Bind shared VBO + vertex attributes + shared EBO ONCE for all visible sub-batches
        // using OSG's own VertexArrayState so internal VBO/VAO tracking stays consistent.
        osg::VertexArrayState* vas = state.getCurrentVertexArrayState();
        if (!vas)
            return;

        if (snap->tangents || snap->uvs[1] || snap->uvs[2] || snap->uvs[3])
            vas->assignTexCoordArrayDispatcher(8);

        vas->lazyDisablingOfVertexAttributes();

        osg::GLBufferObject* vbo = snap->vbo ? snap->vbo->getOrCreateGLBufferObject(contextID) : nullptr;
        if (vbo)
            vas->bindVertexBufferObject(vbo);

        vas->setVertexArray(state, snap->positions.get());
        if (snap->normals)
            vas->setNormalArray(state, snap->normals.get());
        if (snap->colors)
            vas->setColorArray(state, snap->colors.get());
        if (snap->tangents)
            vas->setTexCoordArray(state, 7, snap->tangents.get());
        for (unsigned int u = 0; u < 4; ++u)
            if (snap->uvs[u])
                vas->setTexCoordArray(state, u, snap->uvs[u].get());

        vas->applyDisablingOfVertexAttributes(state);

        osg::GLBufferObject* ebo = snap->ebo ? snap->ebo->getOrCreateGLBufferObject(contextID) : nullptr;
        std::uintptr_t eboBaseOffset = 0;
        const std::uint32_t* clientIndices = nullptr;
        if (ebo)
        {
            vas->bindElementBufferObject(ebo);
            eboBaseOffset = static_cast<std::uintptr_t>(ebo->getOffset(snap->indices->getBufferIndex()));
        }
        else
        {
            clientIndices = snap->indices->asVector().data();
        }

        std::array<const osg::Texture*, kMaxTexUnits> boundTex{};
        std::uint8_t touchedTexUnits = 0;
        std::uint32_t currentMaterial = UINT32_MAX;
        bool touchedUniforms = false;
        const bool hasMaterials = !isOpaqueShadowPass && pcp && !snap->materials.empty();

        if (isOpaqueShadowPass)
        {
            // Coalesce contiguous visible sub-batches into minimal glDrawElements calls
            // (zero texture binds, zero material uniform updates).
            std::size_t i = firstVisible;
            while (i < snap->subBatches.size())
            {
                const SubBatch& firstSub = snap->subBatches[i];
                if (firstSub.indexCount == 0 || (i != firstVisible && !intersectsFrustum(firstSub.bounds, frustum)))
                {
                    ++i;
                    continue;
                }
                const std::uint32_t runOffset = firstSub.indexOffset;
                std::uint32_t runCount = firstSub.indexCount;
                ++i;
                while (i < snap->subBatches.size())
                {
                    const SubBatch& nextSub = snap->subBatches[i];
                    if (nextSub.indexCount == 0 || !intersectsFrustum(nextSub.bounds, frustum))
                        break;
                    if (nextSub.indexOffset != runOffset + runCount)
                        break;
                    runCount += nextSub.indexCount;
                    ++i;
                }
                if (ebo)
                {
                    const GLvoid* offsetPtr = reinterpret_cast<const GLvoid*>(
                        eboBaseOffset + static_cast<std::uintptr_t>(runOffset) * sizeof(GLuint));
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(runCount), GL_UNSIGNED_INT, offsetPtr);
                }
                else
                {
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(runCount), GL_UNSIGNED_INT,
                        clientIndices + runOffset);
                }
            }
        }
        else
        {
            for (std::size_t i = firstVisible; i < snap->subBatches.size(); ++i)
            {
                const SubBatch& sub = snap->subBatches[i];
                if (sub.indexCount == 0)
                    continue;
                if (i != firstVisible && !intersectsFrustum(sub.bounds, frustum))
                    continue;

                if (hasMaterials && sub.materialIndex != currentMaterial)
                {
                    for (const auto& u : snap->materials[sub.materialIndex].uniforms)
                        pcp->apply(*u);
                    currentMaterial = sub.materialIndex;
                    touchedUniforms = true;
                }

                const std::uint8_t bindMask = static_cast<std::uint8_t>(sub.texUnitMask & activeTexUnitMask);
                if (bindMask != 0)
                {
                    for (unsigned int u = 0; u < kMaxTexUnits; ++u)
                    {
                        if (!(bindMask & (1u << u)))
                            continue;
                        const osg::Texture* tex = sub.textures[u].get();
                        if (tex && tex != boundTex[u])
                        {
                            if (state.setActiveTextureUnit(u))
                            {
                                tex->apply(state);
                                boundTex[u] = tex;
                                touchedTexUnits |= static_cast<std::uint8_t>(1u << u);
                            }
                        }
                    }
                }

                if (ebo)
                {
                    const GLvoid* offsetPtr = reinterpret_cast<const GLvoid*>(
                        eboBaseOffset + static_cast<std::uintptr_t>(sub.indexOffset) * sizeof(GLuint));
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(sub.indexCount), GL_UNSIGNED_INT, offsetPtr);
                }
                else
                {
                    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(sub.indexCount), GL_UNSIGNED_INT,
                        clientIndices + sub.indexOffset);
                }
            }
        }

        // Synchronize / invalidate all touched OSG GL state caches before returning.
        if (ebo)
            vas->unbindElementBufferObject();
        if (vbo)
            vas->unbindVertexBufferObject();
        vas->dirty();
        state.dirtyAllVertexArrays();

        if (touchedTexUnits != 0)
        {
            for (unsigned int u = 0; u < kMaxTexUnits; ++u)
            {
                if (touchedTexUnits & (1u << u))
                    state.haveAppliedTextureAttribute(u, osg::StateAttribute::TEXTURE);
            }
            if (touchedTexUnits > 1u)
                state.setActiveTextureUnit(0);
        }

        if (touchedUniforms && pcp)
        {
            for (const auto& u : snap->baseUniforms)
                pcp->apply(*u);
            pcp->resetAppliedUniforms();
        }
    }

    osg::ref_ptr<StaticBatchDrawable> StaticBatchDrawable::cloneWithExcludedOwners(
        const std::unordered_set<std::uint64_t>& excludedOwners, std::size_t& outLiveIndices) const
    {
        outLiveIndices = 0;
        const auto oldSnap = mSnapshot;
        if (!oldSnap)
            return nullptr;

        auto newSnap = std::make_shared<Snapshot>();
        // Reuse the exact immutable vertex buffer & vertex arrays (zero vertex re-upload).
        newSnap->vbo = oldSnap->vbo;
        newSnap->positions = oldSnap->positions;
        newSnap->normals = oldSnap->normals;
        newSnap->tangents = oldSnap->tangents;
        newSnap->colors = oldSnap->colors;
        newSnap->uvs = oldSnap->uvs;
        newSnap->materials = oldSnap->materials;
        newSnap->baseUniforms = oldSnap->baseUniforms;
        newSnap->usedTexUnitMask = oldSnap->usedTexUnitMask;
        newSnap->hasAlphaTest = oldSnap->hasAlphaTest;
        newSnap->samplerNameIDs = oldSnap->samplerNameIDs;

        std::size_t estimatedIndices = 0;
        for (const SubBatch& sub : oldSnap->subBatches)
            for (const Slice& sl : sub.slices)
                if (!excludedOwners.contains(sl.ownerId))
                    estimatedIndices += sl.indexCount;
        if (estimatedIndices == 0)
            return nullptr;

        newSnap->ebo = new osg::ElementBufferObject;
        newSnap->ebo->setUsage(GL_STATIC_DRAW_ARB);
        newSnap->indices = new osg::DrawElementsUInt(GL_TRIANGLES);
        newSnap->indices->reserve(estimatedIndices);
        newSnap->indices->setElementBufferObject(newSnap->ebo);
        newSnap->subBatches.reserve(oldSnap->subBatches.size());

        const auto& oldIdx = oldSnap->indices->asVector();
        for (const SubBatch& oldSub : oldSnap->subBatches)
        {
            SubBatch newSub;
            newSub.materialIndex = oldSub.materialIndex;
            newSub.texUnitMask = oldSub.texUnitMask;
            newSub.textures = oldSub.textures;
            newSub.indexOffset = static_cast<std::uint32_t>(newSnap->indices->size());
            newSub.slices.reserve(oldSub.slices.size());

            for (const Slice& sl : oldSub.slices)
            {
                if (excludedOwners.contains(sl.ownerId) || sl.indexCount == 0)
                    continue;
                const std::uint32_t srcStart = oldSub.indexOffset + sl.indexOffset;
                const std::uint32_t dstLocalOffset
                    = static_cast<std::uint32_t>(newSnap->indices->size()) - newSub.indexOffset;
                newSnap->indices->insert(
                    newSnap->indices->end(), oldIdx.begin() + srcStart, oldIdx.begin() + srcStart + sl.indexCount);
                newSub.slices.push_back({ sl.ownerId, dstLocalOffset, sl.indexCount, sl.bounds });
                newSub.bounds.expandBy(sl.bounds);
            }

            newSub.indexCount = static_cast<std::uint32_t>(newSnap->indices->size()) - newSub.indexOffset;
            if (newSub.indexCount > 0)
            {
                newSnap->totalBounds.expandBy(newSub.bounds);
                newSnap->subBatches.push_back(std::move(newSub));
            }
        }

        newSnap->totalIndices = newSnap->indices->size();
        outLiveIndices = newSnap->totalIndices;
        if (newSnap->totalIndices == 0)
            return nullptr;

        return new StaticBatchDrawable(std::move(newSnap), const_cast<osg::StateSet*>(getStateSet()));
    }

    StaticBatchBuildResult StaticBatchBuilder::build(const std::vector<const StaticBatchInput*>& inputs) const
    {
        StaticBatchBuildResult result;
        if (inputs.empty())
            return result;

        struct SubGroupAccum
        {
            osg::ref_ptr<const osg::StateSet> sampleStateSet;
            std::vector<const StaticBatchInput*> pieces;
            std::size_t totalVerts = 0;
            std::size_t totalIndices = 0;
        };

        struct PartitionAccum
        {
            osg::ref_ptr<const osg::StateSet> sampleStateSet;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasColors = false;
            std::uint8_t uvMask = 0;
            std::unordered_map<std::string, SubGroupAccum> subGroups;
        };

        std::unordered_map<std::string, PartitionAccum> partitions;
        std::unordered_map<std::string, SubGroupAccum> fallbackGroups;

        for (const StaticBatchInput* in : inputs)
        {
            if (!in || in->positions.empty() || in->indices.empty())
                continue;
            if (!isEligibleForStaticBatch(in->stateSet.get()))
            {
                std::string fkey;
                appendBytes(fkey, in->stateSet.get());
                appendBytes(fkey, static_cast<std::uint8_t>(!in->normals.empty() ? 1 : 0));
                appendBytes(fkey, static_cast<std::uint8_t>(!in->tangents.empty() ? 1 : 0));
                appendBytes(fkey, static_cast<std::uint8_t>(!in->colors.empty() ? 1 : 0));
                appendBytes(fkey, in->uvMask);
                auto& fg = fallbackGroups[fkey];
                if (!fg.sampleStateSet)
                    fg.sampleStateSet = in->stateSet;
                fg.pieces.push_back(in);
                fg.totalVerts += in->positions.size();
                fg.totalIndices += in->indices.size();
                continue;
            }

            const std::string pkey = buildPartitionKey(*in);
            auto& part = partitions[pkey];
            if (!part.sampleStateSet)
            {
                part.sampleStateSet = in->stateSet;
                part.hasNormals = !in->normals.empty();
                part.hasTangents = !in->tangents.empty();
                part.hasColors = !in->colors.empty();
                part.uvMask = in->uvMask;
            }
            const std::string skey = buildSubBatchKey(in->stateSet.get());
            auto& sg = part.subGroups[skey];
            if (!sg.sampleStateSet)
                sg.sampleStateSet = in->stateSet;
            sg.pieces.push_back(in);
            sg.totalVerts += in->positions.size();
            sg.totalIndices += in->indices.size();
        }

        // Shared VBO/EBO for fallback geometries (transparent / single-subbatch / custom state).
        osg::ref_ptr<osg::VertexBufferObject> fallbackVbo = new osg::VertexBufferObject;
        fallbackVbo->setUsage(GL_STATIC_DRAW_ARB);
        osg::ref_ptr<osg::ElementBufferObject> fallbackEbo = new osg::ElementBufferObject;
        fallbackEbo->setUsage(GL_STATIC_DRAW_ARB);

        for (auto& [pkey, part] : partitions)
        {
            if (part.subGroups.size() < minSubBatchesForBatchDrawable)
            {
                for (auto& [skey, sg] : part.subGroups)
                {
                    StaticBatchBuildResult::FallbackEntry entry;
                    if (buildFallbackGeometry(sg.pieces, sg.sampleStateSet.get(), fallbackVbo.get(), fallbackEbo.get(), entry))
                        result.fallbacks.push_back(std::move(entry));
                }
                continue;
            }

            // Determine which known material uniforms actually vary across sub-groups in this partition
            // vs which are constant and can live once on the partition's StateSet.
            std::map<std::string, std::unordered_set<const osg::Uniform*>> uniformVariants;
            std::size_t totalVerts = 0;
            std::size_t totalIndices = 0;

            for (const auto& [skey, sg] : part.subGroups)
            {
                totalVerts += sg.totalVerts;
                totalIndices += sg.totalIndices;
                for (const auto& [name, up] : sg.sampleStateSet->getUniformList())
                {
                    if (!isKnownVaryingMaterialUniform(name) || !up.first)
                        continue;
                    uniformVariants[name].insert(internImmutableUniform(up.first.get()).get());
                }
            }
            // Any sub-group missing a uniform name inherits its engine default, so include that default
            // when checking whether the uniform truly varies across the partition.
            std::vector<std::string> varyingUniformNames;
            std::vector<osg::ref_ptr<const osg::Uniform>> constantMaterialUniforms;
            for (auto& [name, seen] : uniformVariants)
            {
                bool allHaveIt = true;
                for (const auto& [skey, sg] : part.subGroups)
                {
                    if (sg.sampleStateSet->getUniformList().find(name) == sg.sampleStateSet->getUniformList().end())
                    {
                        allHaveIt = false;
                        break;
                    }
                }
                if (!allHaveIt)
                    seen.insert(getKnownDefaultUniform(name).get());

                if (seen.size() > 1)
                    varyingUniformNames.push_back(name);
                else if (seen.size() == 1 && allHaveIt)
                    constantMaterialUniforms.emplace_back(*seen.begin());
            }

            // Build the partition's single shared StateSet (1 StateGraph for the whole partition!).
            const osg::StateSet* refSS = part.sampleStateSet.get();
            osg::ref_ptr<osg::StateSet> partSS = new osg::StateSet;
            partSS->setDataVariance(osg::Object::STATIC);
            partSS->setRenderingHint(refSS->getRenderingHint());
            partSS->setRenderBinDetails(refSS->getBinNumber(), refSS->getBinName(), refSS->getRenderBinMode());

            for (const auto& [mode, val] : refSS->getModeList())
                partSS->setMode(mode, val);
            for (const auto& [tm, ap] : refSS->getAttributeList())
            {
                if (tm.first == osg::StateAttribute::MATERIAL && dynamic_cast<const SceneUtil::Material*>(ap.first.get()))
                    continue;
                if (ap.first)
                    partSS->setAttribute(ap.first.get(), ap.second);
            }
            const auto& refTML = refSS->getTextureModeList();
            for (unsigned int u = 0; u < refTML.size(); ++u)
                for (const auto& [mode, val] : refTML[u])
                    partSS->setTextureMode(u, mode, val);

            std::uint8_t usedTexUnitMask = 0;
            std::array<unsigned int, StaticBatchDrawable::kMaxTexUnits> samplerNameIDs{};
            const auto& refTAL = refSS->getTextureAttributeList();
            for (unsigned int u = 0; u < refTAL.size() && u < StaticBatchDrawable::kMaxTexUnits; ++u)
            {
                for (const auto& [tm, ap] : refTAL[u])
                {
                    if (tm.first == osg::StateAttribute::TEXTURE)
                    {
                        usedTexUnitMask |= static_cast<std::uint8_t>(1u << u);
                    }
                    else if (ap.first)
                    {
                        partSS->setTextureAttribute(u, ap.first.get(), ap.second);
                        if (const auto* tt = dynamic_cast<const SceneUtil::TextureType*>(ap.first.get()))
                            samplerNameIDs[u] = osg::Uniform::getNameID(tt->getName());
                    }
                }
            }
            // Fixed non-material uniforms (e.g. alphaRef, custom mod uniforms) on partition StateSet.
            for (const auto& [name, up] : refSS->getUniformList())
            {
                if (isKnownVaryingMaterialUniform(name) || !up.first)
                    continue;
                if (auto interned = internImmutableUniform(up.first.get()))
                    partSS->addUniform(const_cast<osg::Uniform*>(interned.get()), up.second);
            }
            // Constant material uniforms also live once on the partition StateSet (0 per-subbatch work).
            for (const auto& u : constantMaterialUniforms)
                partSS->addUniform(const_cast<osg::Uniform*>(u.get()), osg::StateAttribute::ON);

            // Build deduplicated material uniform sets & sort sub-groups by (materialIndex, tex0, tex1...).
            struct PreparedSub
            {
                const SubGroupAccum* acc = nullptr;
                std::uint32_t materialIndex = 0;
                std::uint8_t texUnitMask = 0;
                std::array<osg::ref_ptr<const osg::Texture>, StaticBatchDrawable::kMaxTexUnits> textures;
            };

            auto snap = std::make_shared<StaticBatchDrawable::Snapshot>();
            snap->usedTexUnitMask = usedTexUnitMask;
            if (const auto* af = dynamic_cast<const osg::AlphaFunc*>(partSS->getAttribute(osg::StateAttribute::ALPHAFUNC)))
                snap->hasAlphaTest = (af->getFunction() != osg::AlphaFunc::ALWAYS);
            if (!snap->hasAlphaTest)
            {
                for (const auto& [tm, ap] : partSS->getAttributeList())
                {
                    if (const auto* raf = dynamic_cast<const Shader::RemovedAlphaFunc*>(ap.first.get()))
                    {
                        snap->hasAlphaTest = (raf->getFunction() != osg::AlphaFunc::ALWAYS);
                        break;
                    }
                }
                if (!snap->hasAlphaTest && partSS->getUniform("alphaRef") != nullptr)
                    snap->hasAlphaTest = true;
            }
            snap->samplerNameIDs = samplerNameIDs;
            for (const std::string& name : varyingUniformNames)
                snap->baseUniforms.push_back(getKnownDefaultUniform(name));

            std::unordered_map<std::string, std::uint32_t> materialMap;
            std::vector<PreparedSub> prepared;
            prepared.reserve(part.subGroups.size());

            for (const auto& [skey, sg] : part.subGroups)
            {
                PreparedSub ps;
                ps.acc = &sg;

                if (!varyingUniformNames.empty())
                {
                    std::string mkey;
                    StaticBatchDrawable::MaterialUniformSet mset;
                    mset.uniforms.reserve(varyingUniformNames.size());
                    const auto& ulist = sg.sampleStateSet->getUniformList();
                    for (const std::string& name : varyingUniformNames)
                    {
                        osg::ref_ptr<const osg::Uniform> u;
                        if (auto it = ulist.find(name); it != ulist.end() && it->second.first)
                            u = internImmutableUniform(it->second.first.get());
                        else
                            u = getKnownDefaultUniform(name);
                        appendBytes(mkey, u.get());
                        mset.uniforms.push_back(std::move(u));
                    }
                    auto [mit, inserted] = materialMap.emplace(std::move(mkey), static_cast<std::uint32_t>(snap->materials.size()));
                    if (inserted)
                        snap->materials.push_back(std::move(mset));
                    ps.materialIndex = mit->second;
                }

                const auto& tal = sg.sampleStateSet->getTextureAttributeList();
                for (unsigned int u = 0; u < tal.size() && u < StaticBatchDrawable::kMaxTexUnits; ++u)
                {
                    for (const auto& [tm, ap] : tal[u])
                    {
                        if (tm.first == osg::StateAttribute::TEXTURE)
                        {
                            if (const auto* tex = dynamic_cast<const osg::Texture*>(ap.first.get()))
                            {
                                ps.textures[u] = tex;
                                ps.texUnitMask |= static_cast<std::uint8_t>(1u << u);
                            }
                        }
                    }
                }
                prepared.push_back(std::move(ps));
            }

            // Sort sub-batches to minimize material uniform switches first, then texture switches.
            std::sort(prepared.begin(), prepared.end(), [](const PreparedSub& a, const PreparedSub& b) {
                if (a.materialIndex != b.materialIndex)
                    return a.materialIndex < b.materialIndex;
                for (std::size_t u = 0; u < StaticBatchDrawable::kMaxTexUnits; ++u)
                {
                    if (a.textures[u].get() != b.textures[u].get())
                        return a.textures[u].get() < b.textures[u].get();
                }
                return false;
            });

            // Pack all vertices & indices of this partition into ONE shared static VBO + ONE EBO.
            snap->vbo = new osg::VertexBufferObject;
            snap->vbo->setUsage(GL_STATIC_DRAW_ARB);
            snap->ebo = new osg::ElementBufferObject;
            snap->ebo->setUsage(GL_STATIC_DRAW_ARB);

            snap->positions = new osg::Vec3Array;
            snap->positions->reserve(totalVerts);
            snap->positions->setVertexBufferObject(snap->vbo);
            if (part.hasNormals)
            {
                snap->normals = new osg::Vec3Array;
                snap->normals->reserve(totalVerts);
                snap->normals->setVertexBufferObject(snap->vbo);
            }
            if (part.hasTangents)
            {
                snap->tangents = new osg::Vec4Array;
                snap->tangents->reserve(totalVerts);
                snap->tangents->setVertexBufferObject(snap->vbo);
            }
            if (part.hasColors)
            {
                snap->colors = new osg::Vec4Array;
                snap->colors->reserve(totalVerts);
                snap->colors->setVertexBufferObject(snap->vbo);
            }
            for (unsigned int u = 0; u < 4; ++u)
            {
                if (part.uvMask & (1u << u))
                {
                    snap->uvs[u] = new osg::Vec2Array;
                    snap->uvs[u]->reserve(totalVerts);
                    snap->uvs[u]->setVertexBufferObject(snap->vbo);
                }
            }
            snap->indices = new osg::DrawElementsUInt(GL_TRIANGLES);
            snap->indices->reserve(totalIndices);
            snap->indices->setElementBufferObject(snap->ebo);
            snap->subBatches.reserve(prepared.size());

            StaticBatchBuildResult::BatchEntry batchEntry;
            std::uint32_t baseVertex = 0;

            for (const PreparedSub& ps : prepared)
            {
                StaticBatchDrawable::SubBatch sub;
                sub.materialIndex = ps.materialIndex;
                sub.texUnitMask = ps.texUnitMask;
                sub.textures = ps.textures;
                sub.indexOffset = static_cast<std::uint32_t>(snap->indices->size());
                sub.slices.reserve(ps.acc->pieces.size());

                for (const StaticBatchInput* piece : ps.acc->pieces)
                {
                    const std::uint32_t localIdxOffset
                        = static_cast<std::uint32_t>(snap->indices->size()) - sub.indexOffset;
                    osg::BoundingBoxf pieceBounds;
                    for (const osg::Vec3f& p : piece->positions)
                    {
                        snap->positions->push_back(p);
                        pieceBounds.expandBy(p);
                    }
                    if (snap->normals)
                        snap->normals->insert(snap->normals->end(), piece->normals.begin(), piece->normals.end());
                    if (snap->tangents)
                        snap->tangents->insert(snap->tangents->end(), piece->tangents.begin(), piece->tangents.end());
                    if (snap->colors)
                        snap->colors->insert(snap->colors->end(), piece->colors.begin(), piece->colors.end());
                    for (unsigned int u = 0; u < 4; ++u)
                        if (snap->uvs[u])
                            snap->uvs[u]->insert(snap->uvs[u]->end(), piece->uvs[u].begin(), piece->uvs[u].end());

                    for (std::uint32_t idx : piece->indices)
                        snap->indices->push_back(baseVertex + idx);

                    const std::uint32_t idxCount = static_cast<std::uint32_t>(piece->indices.size());
                    if (!sub.slices.empty() && sub.slices.back().ownerId == piece->ownerId)
                    {
                        sub.slices.back().indexCount += idxCount;
                        sub.slices.back().bounds.expandBy(pieceBounds);
                    }
                    else
                    {
                        sub.slices.push_back({ piece->ownerId, localIdxOffset, idxCount, pieceBounds });
                    }
                    sub.bounds.expandBy(pieceBounds);
                    batchEntry.vertexSpans.push_back({ piece->ownerId, static_cast<std::uint32_t>(piece->positions.size()) });
                    batchEntry.owners.insert(piece->ownerId);
                    baseVertex += static_cast<std::uint32_t>(piece->positions.size());
                }

                sub.indexCount = static_cast<std::uint32_t>(snap->indices->size()) - sub.indexOffset;
                if (sub.indexCount > 0)
                {
                    snap->totalBounds.expandBy(sub.bounds);
                    snap->subBatches.push_back(std::move(sub));
                }
            }

            snap->totalIndices = snap->indices->size();
            if (snap->totalIndices > 0)
            {
                batchEntry.drawable = new StaticBatchDrawable(std::move(snap), partSS.get());
                result.batches.push_back(std::move(batchEntry));
            }
        }

        for (auto& [fkey, fg] : fallbackGroups)
        {
            StaticBatchBuildResult::FallbackEntry entry;
            if (buildFallbackGeometry(fg.pieces, fg.sampleStateSet.get(), fallbackVbo.get(), fallbackEbo.get(), entry))
                result.fallbacks.push_back(std::move(entry));
        }

        return result;
    }

    namespace BatchStateUtil
    {
        bool isEligibleForMultiDrawBatch(const osg::StateSet* ss)
        {
            return isEligibleForStaticBatch(ss);
        }

        std::string buildPartitionKey(const osg::StateSet* ss, bool hasNormals, bool hasTangents, bool hasColors,
            std::uint8_t uvMask, std::uint32_t extraTag)
        {
            return buildPartitionKeyImpl(ss, hasNormals, hasTangents, hasColors, uvMask, extraTag);
        }

        std::string buildSubBatchKey(const osg::StateSet* ss)
        {
            return ::SceneUtil::buildSubBatchKey(ss);
        }

        const osg::ref_ptr<const osg::Uniform>& getKnownDefaultUniform(const std::string& name)
        {
            return ::SceneUtil::getKnownDefaultUniform(name);
        }

        bool isKnownVaryingMaterialUniform(const std::string& name)
        {
            return ::SceneUtil::isKnownVaryingMaterialUniform(name);
        }

        PartitionStateResult buildPartitionStateSet(
            const osg::StateSet* refSS, const std::vector<const osg::StateSet*>& subGroupStateSets)
        {
            PartitionStateResult out;
            if (!refSS)
                return out;

            std::unordered_set<std::string> candidateUniformNames;
            for (const osg::StateSet* ss : subGroupStateSets)
            {
                if (!ss)
                    continue;
                for (const auto& [name, up] : ss->getUniformList())
                    if (::SceneUtil::isKnownVaryingMaterialUniform(name))
                        candidateUniformNames.insert(name);
            }

            std::vector<osg::ref_ptr<const osg::Uniform>> constantMaterialUniforms;
            for (const std::string& name : candidateUniformNames)
            {
                std::unordered_set<const osg::Uniform*> seen;
                bool allHaveIt = true;
                for (const osg::StateSet* ss : subGroupStateSets)
                {
                    if (!ss)
                    {
                        allHaveIt = false;
                        continue;
                    }
                    const auto& ulist = ss->getUniformList();
                    auto it = ulist.find(name);
                    if (it != ulist.end() && it->second.first)
                    {
                        auto interned = internImmutableUniform(it->second.first.get());
                        seen.insert(interned.get());
                    }
                    else
                    {
                        allHaveIt = false;
                    }
                }
                if (!allHaveIt)
                    seen.insert(::SceneUtil::getKnownDefaultUniform(name).get());

                if (seen.size() > 1)
                    out.varyingUniformNames.push_back(name);
                else if (seen.size() == 1 && allHaveIt)
                    constantMaterialUniforms.emplace_back(*seen.begin());
            }

            osg::ref_ptr<osg::StateSet> partSS = new osg::StateSet;
            partSS->setDataVariance(osg::Object::STATIC);
            partSS->setRenderingHint(refSS->getRenderingHint());
            partSS->setRenderBinDetails(refSS->getBinNumber(), refSS->getBinName(), refSS->getRenderBinMode());

            for (const auto& [mode, val] : refSS->getModeList())
                partSS->setMode(mode, val);
            for (const auto& [tm, ap] : refSS->getAttributeList())
            {
                if (tm.first == osg::StateAttribute::MATERIAL && dynamic_cast<const SceneUtil::Material*>(ap.first.get()))
                    continue;
                if (ap.first)
                    partSS->setAttribute(ap.first.get(), ap.second);
            }
            const auto& refTML = refSS->getTextureModeList();
            for (unsigned int u = 0; u < refTML.size(); ++u)
                for (const auto& [mode, val] : refTML[u])
                    partSS->setTextureMode(u, mode, val);

            const auto& refTAL = refSS->getTextureAttributeList();
            for (unsigned int u = 0; u < refTAL.size() && u < StaticBatchDrawable::kMaxTexUnits; ++u)
            {
                for (const auto& [tm, ap] : refTAL[u])
                {
                    if (tm.first == osg::StateAttribute::TEXTURE)
                    {
                        out.usedTexUnitMask |= static_cast<std::uint8_t>(1u << u);
                    }
                    else if (ap.first)
                    {
                        partSS->setTextureAttribute(u, ap.first.get(), ap.second);
                        if (const auto* tt = dynamic_cast<const SceneUtil::TextureType*>(ap.first.get()))
                            out.samplerNameIDs[u] = osg::Uniform::getNameID(tt->getName());
                    }
                }
            }
            for (const auto& [name, up] : refSS->getUniformList())
            {
                if (::SceneUtil::isKnownVaryingMaterialUniform(name) || !up.first)
                    continue;
                if (auto interned = internImmutableUniform(up.first.get()))
                    partSS->addUniform(const_cast<osg::Uniform*>(interned.get()), up.second);
            }
            for (const auto& u : constantMaterialUniforms)
                partSS->addUniform(const_cast<osg::Uniform*>(u.get()), osg::StateAttribute::ON);

            if (const auto* af = dynamic_cast<const osg::AlphaFunc*>(partSS->getAttribute(osg::StateAttribute::ALPHAFUNC)))
                out.hasAlphaTest = (af->getFunction() != osg::AlphaFunc::ALWAYS);
            if (!out.hasAlphaTest)
            {
                for (const auto& [tm, ap] : partSS->getAttributeList())
                {
                    if (const auto* raf = dynamic_cast<const Shader::RemovedAlphaFunc*>(ap.first.get()))
                    {
                        out.hasAlphaTest = (raf->getFunction() != osg::AlphaFunc::ALWAYS);
                        break;
                    }
                }
                if (!out.hasAlphaTest && partSS->getUniform("alphaRef") != nullptr)
                    out.hasAlphaTest = true;
            }
            for (const std::string& name : out.varyingUniformNames)
                out.baseUniforms.push_back(::SceneUtil::getKnownDefaultUniform(name));
            out.partitionStateSet = std::move(partSS);
            return out;
        }

        LocalFrustum extractLocalFrustum(const osg::Matrixd& mv, const osg::Matrixd& proj)
        {
            const auto f = ::SceneUtil::extractLocalFrustum(mv, proj);
            LocalFrustum out;
            out.count = f.count;
            for (int i = 0; i < 5; ++i)
                out.planes[i] = f.planes[i];
            return out;
        }

        bool intersectsFrustum(const osg::BoundingBoxf& bb, const LocalFrustum& frustum)
        {
            if (!bb.valid())
                return false;
            for (int i = 0; i < frustum.count; ++i)
            {
                const osg::Vec4f& p = frustum.planes[i];
                const float px = p.x() >= 0.f ? bb.xMax() : bb.xMin();
                const float py = p.y() >= 0.f ? bb.yMax() : bb.yMin();
                const float pz = p.z() >= 0.f ? bb.zMax() : bb.zMin();
                if (p.x() * px + p.y() * py + p.z() * pz + p.w() < 0.f)
                    return false;
            }
            return true;
        }

        osg::BoundingBoxf transformBoundingBox(const osg::BoundingBoxf& localBox, const osg::Matrixd& mat)
        {
            if (!localBox.valid())
                return osg::BoundingBoxf();
            // Fast Arvo AABB transform (exact for arbitrary rotation + non-uniform scale).
            const double cx = 0.5 * (localBox.xMin() + localBox.xMax());
            const double cy = 0.5 * (localBox.yMin() + localBox.yMax());
            const double cz = 0.5 * (localBox.zMin() + localBox.zMax());
            const double hx = 0.5 * (localBox.xMax() - localBox.xMin());
            const double hy = 0.5 * (localBox.yMax() - localBox.yMin());
            const double hz = 0.5 * (localBox.zMax() - localBox.zMin());

            const double tx = cx * mat(0, 0) + cy * mat(1, 0) + cz * mat(2, 0) + mat(3, 0);
            const double ty = cx * mat(0, 1) + cy * mat(1, 1) + cz * mat(2, 1) + mat(3, 1);
            const double tz = cx * mat(0, 2) + cy * mat(1, 2) + cz * mat(2, 2) + mat(3, 2);

            const double ex = std::abs(mat(0, 0)) * hx + std::abs(mat(1, 0)) * hy + std::abs(mat(2, 0)) * hz;
            const double ey = std::abs(mat(0, 1)) * hx + std::abs(mat(1, 1)) * hy + std::abs(mat(2, 1)) * hz;
            const double ez = std::abs(mat(0, 2)) * hx + std::abs(mat(1, 2)) * hy + std::abs(mat(2, 2)) * hz;

            return osg::BoundingBoxf(static_cast<float>(tx - ex), static_cast<float>(ty - ey),
                static_cast<float>(tz - ez), static_cast<float>(tx + ex), static_cast<float>(ty + ey),
                static_cast<float>(tz + ez));
        }
    }
}
