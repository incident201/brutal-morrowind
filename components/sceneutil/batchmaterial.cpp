#include "batchmaterial.hpp"
#include "batchsettings.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <set>
#include <unordered_map>
#include <unordered_set>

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
            // Use Array's virtual interface. Direct MixinVector calls can collide
            // with instantiations exported by the OSG DLL on MSVC.
            const auto appendArray = [&](std::uint8_t tag, const osg::Array& data) {
                appendBytes(key, tag);
                const auto count = static_cast<std::uint32_t>(data.getNumElements());
                appendBytes(key, count);
                if (count != 0)
                    key.append(reinterpret_cast<const char*>(data.getDataPointer()), data.getTotalDataSize());
            };
            if (const auto* fa = uni->getFloatArray())
                appendArray(1, *fa);
            else if (const auto* ia = uni->getIntArray())
                appendArray(2, *ia);
            else if (const auto* ua = uni->getUIntArray())
                appendArray(3, *ua);
            else if (const auto* da = uni->getDoubleArray())
                appendArray(4, *da);
            else if (const auto* i64 = uni->getInt64Array())
                appendArray(5, *i64);
            else if (const auto* u64 = uni->getUInt64Array())
                appendArray(6, *u64);
            else
                return {};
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

        bool isActiveSubBatchTexture(
            const osg::StateAttribute::TypeMemberPair& tm, const osg::StateSet::RefAttributePair& ap) noexcept
        {
            // In OSG, setTextureAttribute() defaults OverrideValue to OFF (0), which still binds
            // the attribute identically to ON (1); only INHERIT defers to parent state (and
            // OVERRIDE/PROTECTED are rejected by isEligibleForStaticBatch).
            return tm.first == osg::StateAttribute::TEXTURE && tm.second == 0
                && (ap.second & osg::StateAttribute::INHERIT) == 0 && ap.first != nullptr;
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
                    appendBytes(out, img->getModifiedCount());
                }
                else
                {
                    appendBytes(out, static_cast<std::uint8_t>(0));
                    appendBytes(out, tex);
                    appendBytes(out, img);
                    if (img)
                        appendBytes(out, img->getModifiedCount());
                }
                appendBytes(out, static_cast<int>(tex->getWrap(osg::Texture::WRAP_S)));
                appendBytes(out, static_cast<int>(tex->getWrap(osg::Texture::WRAP_T)));
                appendBytes(out, static_cast<int>(tex->getWrap(osg::Texture::WRAP_R)));
                appendBytes(out, static_cast<int>(tex->getFilter(osg::Texture::MIN_FILTER)));
                appendBytes(out, static_cast<int>(tex->getFilter(osg::Texture::MAG_FILTER)));
                appendBytes(out, tex->getMaxAnisotropy());
                const osg::Vec4d& borderColor = tex->getBorderColor();
                appendBytes(out, borderColor.x());
                appendBytes(out, borderColor.y());
                appendBytes(out, borderColor.z());
                appendBytes(out, borderColor.w());
                appendBytes(out, tex->getBorderWidth());
                appendBytes(out, static_cast<int>(tex->getSourceFormat()));
                appendBytes(out, static_cast<int>(tex->getInternalFormat()));
                appendBytes(out, static_cast<int>(tex->getInternalFormatMode()));
                appendBytes(out, static_cast<std::uint8_t>(tex->getUseHardwareMipMapGeneration() ? 1 : 0));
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
            if (!ss || BatchStateUtil::hasDynamicCallbacks(ss))
                return false;
            // Transparent / depth-sorted geometry must stay on the per-Geometry OSG path.
            if (ss->getRenderingHint() == osg::StateSet::TRANSPARENT_BIN)
                return false;
            if (ss->getBinName() == "DepthSortedBin")
                return false;
            const auto& modes = ss->getModeList();
            if (auto it = modes.find(GL_BLEND); it != modes.end() && (it->second & osg::StateAttribute::ON))
                return false;

            for (const auto& [name, up] : ss->getUniformList())
            {
                if (isKnownVaryingMaterialUniform(name)
                    && (up.second & (osg::StateAttribute::OVERRIDE | osg::StateAttribute::PROTECTED)))
                    return false;
            }
            const auto& texAttrs = ss->getTextureAttributeList();
            if (texAttrs.size() > BatchTextureUnits)
                return false;
            for (std::size_t u = 0; u < texAttrs.size(); ++u)
            {
                for (const auto& [tm, ap] : texAttrs[u])
                {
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
                if (!(tm.first == osg::StateAttribute::MATERIAL
                        && dynamic_cast<const SceneUtil::Material*>(ap.first.get())))
                    ++attrCount;
            appendBytes(key, attrCount);
            for (const auto& [tm, ap] : attrs)
            {
                if (tm.first == osg::StateAttribute::MATERIAL
                    && dynamic_cast<const SceneUtil::Material*>(ap.first.get()))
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
                    if (isActiveSubBatchTexture(tm, ap))
                        texUnitMask |= static_cast<std::uint8_t>(1u << u);
                    else
                        ++nonTexCount;
                }
                appendBytes(key, nonTexCount);
                for (const auto& [tm, ap] : texAttrs[u])
                {
                    if (isActiveSubBatchTexture(tm, ap))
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

            // Shader defines (e.g. FORCE_OPAQUE, custom mod defines) stay in partition key
            const auto& defines = ss->getDefineList();
            appendBytes(key, static_cast<std::uint32_t>(defines.size()));
            for (const auto& [name, dp] : defines)
            {
                appendString(key, name);
                appendString(key, dp.first);
                appendBytes(key, dp.second);
            }

            return key;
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
                    if (isActiveSubBatchTexture(tm, ap))
                    {
                        appendBytes(key, static_cast<std::uint8_t>(u));
                        appendBytes(key, tm.second);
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
        // Keep canonical pointer identity for live materials. Reclaim entries owned only
        // by the cache, amortizing scans over at least one cache's worth of new values.
        static std::size_t nextPrune = 2048;
        if (sCache.size() >= nextPrune)
        {
            std::erase_if(sCache, [](const auto& item) { return item.second->referenceCount() == 1; });
            nextPrune = std::max<std::size_t>(2048, sCache.size() * 2);
        }
        sCache.emplace(key, res);
        return res;
    }

    namespace BatchStateUtil
    {
        double matrixDet3x3(const osg::Matrixd& m)
        {
            return m(0, 0) * (m(1, 1) * m(2, 2) - m(1, 2) * m(2, 1))
                - m(0, 1) * (m(1, 0) * m(2, 2) - m(1, 2) * m(2, 0))
                + m(0, 2) * (m(1, 0) * m(2, 1) - m(1, 1) * m(2, 0));
        }

        bool canBakeFrontFace(const osg::StateSet* ss, const std::vector<const osg::StateSet*>& stack,
            bool& outClockwise)
        {
            if (!ss || !ss->getTextureAttributeList().empty() || !ss->getUniformList().empty()
                || !ss->getModeList().empty() || !ss->getTextureModeList().empty())
                return false;
            const auto& attrs = ss->getAttributeList();
            if (attrs.size() != 1)
                return false;
            const auto* ff = dynamic_cast<const osg::FrontFace*>(attrs.begin()->second.first.get());
            if (!ff || ss->getRenderBinMode() != osg::StateSet::INHERIT_RENDERBIN_DETAILS
                || ss->getRenderingHint() != osg::StateSet::DEFAULT_BIN || !ss->getDefineList().empty())
                return false;
            // Keep nested declarations together so StateSet::merge resolves OVERRIDE/PROTECTED.
            for (const auto* other : stack)
                if (other && other != ss && other->getAttribute(osg::StateAttribute::FRONTFACE))
                    return false;
            outClockwise = (ff->getMode() == osg::FrontFace::CLOCKWISE);
            return true;
        }

        bool hasDynamicCallbacks(const osg::StateSet* ss)
        {
            if (!ss)
                return false;
            if (ss->getUpdateCallback() || ss->getEventCallback())
                return true;
            for (const auto& [tm, ap] : ss->getAttributeList())
                if (ap.first && (ap.first->getUpdateCallback() || ap.first->getEventCallback()))
                    return true;
            for (const auto& [name, up] : ss->getUniformList())
                if (up.first && (up.first->getUpdateCallback() || up.first->getEventCallback()))
                    return true;
            for (const auto& unit : ss->getTextureAttributeList())
                for (const auto& [tm, ap] : unit)
                    if (ap.first && (ap.first->getUpdateCallback() || ap.first->getEventCallback()))
                        return true;
            return false;
        }

        bool isEligibleForMultiDrawBatch(const osg::StateSet* ss)
        {
            if (isEligibleForStaticBatch(ss))
                return true;
            reportBatchFallback(BatchFallback::Material);
            return false;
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

        PartitionStateResult buildPartitionStateSet(
            const osg::StateSet* refSS, const std::vector<const osg::StateSet*>& subGroupStateSets)
        {
            PartitionStateResult out;
            if (!refSS)
                return out;

            std::set<std::string> candidateUniformNames;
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
                std::set<osg::ref_ptr<const osg::Uniform>> seen;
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
                        seen.insert(std::move(interned));
                    }
                    else
                    {
                        allHaveIt = false;
                    }
                }
                if (!allHaveIt)
                    seen.insert(::SceneUtil::getKnownDefaultUniform(name));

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
            for (const auto& [name, dp] : refSS->getDefineList())
                partSS->setDefine(name, dp.first, dp.second);
            for (const auto& [tm, ap] : refSS->getAttributeList())
            {
                if (tm.first == osg::StateAttribute::MATERIAL
                    && dynamic_cast<const SceneUtil::Material*>(ap.first.get()))
                    continue;
                if (ap.first)
                    partSS->setAttribute(ap.first.get(), ap.second);
            }
            const auto& refTML = refSS->getTextureModeList();
            for (unsigned int u = 0; u < refTML.size(); ++u)
                for (const auto& [mode, val] : refTML[u])
                    partSS->setTextureMode(u, mode, val);

            const auto& refTAL = refSS->getTextureAttributeList();
            for (unsigned int u = 0; u < refTAL.size() && u < BatchTextureUnits; ++u)
            {
                for (const auto& [tm, ap] : refTAL[u])
                {
                    if (isActiveSubBatchTexture(tm, ap))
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

            if (const auto* af
                = dynamic_cast<const osg::AlphaFunc*>(partSS->getAttribute(osg::StateAttribute::ALPHAFUNC)))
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

        std::uint32_t MaterialTable::prepare(const osg::StateSet& state, BatchTextures& textures, std::uint8_t& mask)
        {
            const auto& attrs = state.getTextureAttributeList();
            for (std::size_t u = 0; u < attrs.size() && u < textures.size(); ++u)
            {
                for (const auto& [tm, ap] : attrs[u])
                {
                    if (!isActiveSubBatchTexture(tm, ap))
                        continue;
                    if (const auto* texture = dynamic_cast<const osg::Texture*>(ap.first.get()))
                    {
                        textures[u] = texture;
                        mask |= static_cast<std::uint8_t>(1u << u);
                        break;
                    }
                }
            }

            if (mPartition.varyingUniformNames.empty())
                return 0;
            MaterialUniformSet material;
            material.uniforms.reserve(mPartition.varyingUniformNames.size());
            std::string key;
            for (const auto& name : mPartition.varyingUniformNames)
            {
                const auto* source = state.getUniform(name);
                // Null means "inherit from active ancestor / default uniform" in BatchDrawState.
                auto value = source ? internImmutableUniform(source) : osg::ref_ptr<const osg::Uniform>{};
                appendBytes(key, value.get());
                material.uniforms.push_back(std::move(value));
            }
            auto [it, inserted] = mIndices.try_emplace(std::move(key), static_cast<std::uint32_t>(mMaterials.size()));
            if (inserted)
                mMaterials.push_back(std::move(material));
            return it->second;
        }

        LocalFrustum extractLocalFrustum(const osg::Matrixd& mv, const osg::Matrixd& proj)
        {
            const osg::Matrixd m = mv * proj;
            LocalFrustum f;
            // Column j of m is (m(0,j), m(1,j), m(2,j), m(3,j)) for row-vector v * m in OSG.
            auto makePlane = [&](double a, double b, double c, double d) {
                return osg::Vec4f(
                    static_cast<float>(a), static_cast<float>(b), static_cast<float>(c), static_cast<float>(d));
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
