#include "corpsebatcher.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <tuple>

#include <osg/AlphaFunc>
#include <osg/BlendEquation>
#include <osg/BlendFunc>
#include <osg/CullFace>
#include <osg/Depth>
#include <osg/FrontFace>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/Image>
#include <osg/LOD>
#include <osg/LightSource>
#include <osg/Material>
#include <osg/MatrixTransform>
#include <osg/PolygonOffset>
#include <osg/PrimitiveSet>
#include <osg/Sequence>
#include <osg/ShadeModel>
#include <osg/Switch>
#include <osg/TexEnv>
#include <osg/TexMat>
#include <osg/Texture>
#include <osg/Transform>
#include <osg/Uniform>
#include <osgParticle/ParticleSystem>

#include <components/debug/debuglog.hpp>
#include <components/sceneutil/lightmanager.hpp>
#include <components/sceneutil/material.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/renderprofiler.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/sceneutil/surfacedecals.hpp>
#include <components/sceneutil/texturetype.hpp>
#include <components/sceneutil/unrefqueue.hpp>
#include <components/sceneutil/userdata.hpp>
#include <components/shader/removedalphafunc.hpp>

#include "actoranimation.hpp"
#include "animation.hpp"
#include "objectpaging.hpp"
#include "vismask.hpp"

namespace MWRender
{
    namespace
    {
        // Shift spatial grid by half a tile so cell origin (0,0) lies in the
        // center of tile (0,0) rather than splitting interior piles across 4 tiles.
        constexpr float sTileSize = 1024.f;
        constexpr std::size_t sMaxCorpsesPerBucket = 32;
        constexpr std::size_t sMaxPropsPerBucket = 96;
        constexpr int sMaxNewBucketsPerFrame = 4;

        template <class T>
        void appendBytes(std::string& out, const T& val)
        {
            const char* p = reinterpret_cast<const char*>(&val);
            out.append(p, sizeof(T));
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
            if (const auto* mat = dynamic_cast<const osg::Material*>(attr))
            {
                appendBytes(out, static_cast<std::uint8_t>(1));
                appendBytes(out, static_cast<int>(mat->getColorMode()));
                appendVec4(out, mat->getAmbient(osg::Material::FRONT));
                appendVec4(out, mat->getDiffuse(osg::Material::FRONT));
                appendVec4(out, mat->getSpecular(osg::Material::FRONT));
                appendVec4(out, mat->getEmission(osg::Material::FRONT));
                appendBytes(out, mat->getShininess(osg::Material::FRONT));
                appendVec4(out, mat->getAmbient(osg::Material::BACK));
                appendVec4(out, mat->getDiffuse(osg::Material::BACK));
                appendVec4(out, mat->getSpecular(osg::Material::BACK));
                appendVec4(out, mat->getEmission(osg::Material::BACK));
                appendBytes(out, mat->getShininess(osg::Material::BACK));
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
            // Conservative fallback for any unknown attribute (Program, custom StateAttribute, etc.)
            appendBytes(out, static_cast<std::uint8_t>(255));
            appendBytes(out, attr);
        }

        std::string buildCanonicalStateKey(const osg::StateSet* ss)
        {
            if (!ss)
                return {};
            std::string key;
            key.reserve(256);
            if (ss->getUpdateCallback() || ss->getEventCallback())
            {
                appendBytes(key, static_cast<std::uint8_t>(254));
                appendBytes(key, ss);
                return key;
            }
            appendBytes(key, static_cast<std::uint8_t>(1));
            appendBytes(key, ss->getRenderingHint());
            appendBytes(key, static_cast<int>(ss->getRenderBinMode()));
            appendBytes(key, ss->getBinNumber());
            appendString(key, ss->getBinName());

            const auto& modes = ss->getModeList();
            appendBytes(key, static_cast<std::uint32_t>(modes.size()));
            for (const auto& [mode, val] : modes)
            {
                appendBytes(key, mode);
                appendBytes(key, val);
            }

            const auto& attrs = ss->getAttributeList();
            appendBytes(key, static_cast<std::uint32_t>(attrs.size()));
            for (const auto& [typePair, attrPair] : attrs)
            {
                appendBytes(key, static_cast<int>(typePair.first));
                appendBytes(key, typePair.second);
                appendBytes(key, attrPair.second);
                appendStateAttribute(key, attrPair.first.get());
            }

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
            appendBytes(key, static_cast<std::uint32_t>(texAttrs.size()));
            for (std::size_t u = 0; u < texAttrs.size(); ++u)
            {
                appendBytes(key, static_cast<std::uint32_t>(texAttrs[u].size()));
                for (const auto& [typePair, attrPair] : texAttrs[u])
                {
                    appendBytes(key, static_cast<int>(typePair.first));
                    appendBytes(key, typePair.second);
                    appendBytes(key, attrPair.second);
                    appendStateAttribute(key, attrPair.first.get());
                }
            }

            const auto& uniforms = ss->getUniformList();
            appendBytes(key, static_cast<std::uint32_t>(uniforms.size()));
            for (const auto& [name, uniPair] : uniforms)
            {
                appendString(key, name);
                appendBytes(key, uniPair.second);
                const osg::Uniform* uni = uniPair.first.get();
                if (!uni || uni->getUpdateCallback() || uni->getEventCallback())
                {
                    appendBytes(key, static_cast<std::uint8_t>(255));
                    appendBytes(key, uni);
                    continue;
                }
                appendBytes(key, static_cast<std::uint8_t>(1));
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
                    appendBytes(key, static_cast<std::uint8_t>(255));
                    appendBytes(key, uni);
                }
            }

            return key;
        }

        bool isFrontFaceOnlyStateSet(const osg::StateSet* ss, bool& outClockwise)
        {
            if (!ss || !ss->getTextureAttributeList().empty() || !ss->getUniformList().empty()
                || !ss->getModeList().empty() || !ss->getTextureModeList().empty())
                return false;
            const auto& attrs = ss->getAttributeList();
            if (attrs.size() != 1)
                return false;
            const auto* ff = dynamic_cast<const osg::FrontFace*>(attrs.begin()->second.first.get());
            if (!ff)
                return false;
            outClockwise = ff->getMode() == osg::FrontFace::CLOCKWISE;
            return true;
        }

        bool extractTriangles(
            const osg::Geometry& geom, bool flipWinding, std::vector<unsigned int>& outIndices)
        {
            const auto* verts = dynamic_cast<const osg::Vec3Array*>(geom.getVertexArray());
            if (!verts || verts->empty())
                return false;
            const unsigned int numVerts = static_cast<unsigned int>(verts->size());
            const auto emitTri = [&](unsigned int a, unsigned int b, unsigned int c) {
                if (a >= numVerts || b >= numVerts || c >= numVerts)
                    return;
                if (flipWinding)
                    std::swap(b, c);
                outIndices.push_back(a);
                outIndices.push_back(b);
                outIndices.push_back(c);
            };
            for (unsigned int p = 0; p < geom.getNumPrimitiveSets(); ++p)
            {
                const osg::PrimitiveSet* ps = geom.getPrimitiveSet(p);
                if (!ps)
                    continue;
                const GLenum mode = ps->getMode();
                if (mode != GL_TRIANGLES && mode != GL_TRIANGLE_STRIP && mode != GL_TRIANGLE_FAN)
                    return false;
                const unsigned int n = ps->getNumIndices();
                if (n < 3)
                    continue;
                if (mode == GL_TRIANGLES)
                {
                    for (unsigned int i = 0; i + 2 < n; i += 3)
                        emitTri(ps->index(i), ps->index(i + 1), ps->index(i + 2));
                }
                else if (mode == GL_TRIANGLE_STRIP)
                {
                    for (unsigned int i = 0; i + 2 < n; ++i)
                    {
                        if (i & 1)
                            emitTri(ps->index(i + 1), ps->index(i), ps->index(i + 2));
                        else
                            emitTri(ps->index(i), ps->index(i + 1), ps->index(i + 2));
                    }
                }
                else if (mode == GL_TRIANGLE_FAN)
                {
                    const unsigned int root = ps->index(0);
                    for (unsigned int i = 1; i + 1 < n; ++i)
                        emitTri(root, ps->index(i), ps->index(i + 1));
                }
            }
            return !outIndices.empty();
        }

        template <class Cache>
        osg::ref_ptr<const osg::StateSet> resolveEffectiveStateSet(const std::vector<const osg::StateSet*>& rawStack,
            bool& outClockwise, std::string& outCanonicalKey, Cache* cache)
        {
            outClockwise = false;
            outCanonicalKey.clear();
            std::vector<const osg::StateSet*> effective;
            effective.reserve(rawStack.size());
            for (const osg::StateSet* ss : rawStack)
            {
                if (!ss)
                    continue;
                if (ss->getAttributeList().empty() && ss->getTextureAttributeList().empty()
                    && ss->getUniformList().empty() && ss->getModeList().empty()
                    && ss->getTextureModeList().empty()
                    && ss->getRenderBinMode() == osg::StateSet::INHERIT_RENDERBIN_DETAILS)
                    continue;
                bool cw = false;
                if (isFrontFaceOnlyStateSet(ss, cw))
                {
                    outClockwise = cw;
                    continue;
                }
                if (const auto* attr = ss->getAttribute(osg::StateAttribute::FRONTFACE))
                {
                    if (const auto* ff = dynamic_cast<const osg::FrontFace*>(attr))
                        outClockwise = ff->getMode() == osg::FrontFace::CLOCKWISE;
                }
                effective.push_back(ss);
            }
            if (effective.empty())
                return nullptr;
            if (cache)
            {
                typename Cache::key_type key{ effective };
                if (auto it = cache->find(key); it != cache->end())
                {
                    bool valid = it->second.inputs.size() == effective.size();
                    for (std::size_t i = 0; valid && i < effective.size(); ++i)
                    {
                        osg::ref_ptr<const osg::StateSet> locked;
                        valid = it->second.inputs[i].lock(locked) && locked.get() == effective[i];
                    }
                    if (valid && it->second.merged)
                    {
                        outCanonicalKey = it->second.canonicalKey;
                        return it->second.merged;
                    }
                    cache->erase(it);
                }
                osg::ref_ptr<const osg::StateSet> result;
                if (effective.size() == 1)
                {
                    result = effective.front();
                }
                else
                {
                    osg::ref_ptr<osg::StateSet> merged = new osg::StateSet(*effective.front(), osg::CopyOp::SHALLOW_COPY);
                    for (std::size_t i = 1; i < effective.size(); ++i)
                        merged->merge(*effective[i]);
                    result = merged;
                }
                typename Cache::mapped_type cached;
                cached.inputs.reserve(effective.size());
                for (const osg::StateSet* ss : effective)
                    cached.inputs.emplace_back(ss);
                cached.merged = result;
                cached.canonicalKey = buildCanonicalStateKey(result.get());
                outCanonicalKey = cached.canonicalKey;
                cache->emplace(std::move(key), std::move(cached));
                return result;
            }
            if (effective.size() == 1)
            {
                outCanonicalKey = buildCanonicalStateKey(effective.front());
                return effective.front();
            }
            osg::ref_ptr<osg::StateSet> merged = new osg::StateSet(*effective.front(), osg::CopyOp::SHALLOW_COPY);
            for (std::size_t i = 1; i < effective.size(); ++i)
                merged->merge(*effective[i]);
            outCanonicalKey = buildCanonicalStateKey(merged.get());
            return merged;
        }

        bool appendGeometryPiece(const osg::Geometry& geom, const osg::Matrixd& localToWorld,
            const osg::ref_ptr<const osg::StateSet>& stateSet, std::string canonicalKey, bool flipWinding,
            std::vector<CorpseBatcher::BakedPiece>& out, const osg::Vec3Array* overrideVerts = nullptr,
            const osg::Vec3Array* overrideNorms = nullptr,
            osg::Array::Binding overrideNormBinding = osg::Array::BIND_UNDEFINED,
            const osg::Vec4Array* overrideTangs = nullptr)
        {
            const auto* verts = overrideVerts ? overrideVerts : dynamic_cast<const osg::Vec3Array*>(geom.getVertexArray());
            if (!verts || verts->empty())
                return true;

            CorpseBatcher::BakedPiece piece;
            piece.stateSet = stateSet;
            piece.canonicalStateKey = std::move(canonicalKey);
            if (!extractTriangles(geom, flipWinding, piece.indices))
                return true;

            const std::size_t n = verts->size();
            piece.positions.resize(n);
            for (std::size_t i = 0; i < n; ++i)
                piece.positions[i] = osg::Vec3d((*verts)[i]) * localToWorld;

            osg::Matrixd invMat;
            const bool hasInv = invMat.invert(localToWorld);
            auto transformNormal = [&](const osg::Vec3f& v) -> osg::Vec3f {
                if (!hasInv)
                    return v;
                // Transpose of inverse 3x3:
                osg::Vec3f r(
                    static_cast<float>(invMat(0, 0) * v.x() + invMat(0, 1) * v.y() + invMat(0, 2) * v.z()),
                    static_cast<float>(invMat(1, 0) * v.x() + invMat(1, 1) * v.y() + invMat(1, 2) * v.z()),
                    static_cast<float>(invMat(2, 0) * v.x() + invMat(2, 1) * v.y() + invMat(2, 2) * v.z()));
                const float len = r.length();
                return len > 1e-6f ? r / len : osg::Vec3f(0.f, 0.f, 1.f);
            };

            const auto* norms = overrideNorms ? overrideNorms : dynamic_cast<const osg::Vec3Array*>(geom.getNormalArray());
            if (norms)
            {
                const osg::Array::Binding normBinding = overrideNorms ? overrideNormBinding : norms->getBinding();
                if (normBinding == osg::Array::BIND_PER_VERTEX && norms->size() == n)
                {
                    piece.normals.resize(n);
                    for (std::size_t i = 0; i < n; ++i)
                        piece.normals[i] = transformNormal((*norms)[i]);
                }
                else if (normBinding == osg::Array::BIND_OVERALL && !norms->empty())
                {
                    piece.normals.assign(n, transformNormal((*norms)[0]));
                }
            }

            if (const auto* cols = dynamic_cast<const osg::Vec4Array*>(geom.getColorArray()))
            {
                if (cols->getBinding() == osg::Array::BIND_PER_VERTEX && cols->size() == n)
                {
                    piece.colors.assign(cols->begin(), cols->end());
                }
                else if (cols->getBinding() == osg::Array::BIND_OVERALL && !cols->empty())
                {
                    piece.colors.assign(n, (*cols)[0]);
                }
            }

            if (overrideTangs && overrideTangs->size() == n)
            {
                piece.tangents.resize(n);
                const float handedSign = flipWinding ? -1.f : 1.f;
                for (std::size_t i = 0; i < n; ++i)
                {
                    const osg::Vec4f& t = (*overrideTangs)[i];
                    const osg::Vec3f tv = transformNormal(osg::Vec3f(t.x(), t.y(), t.z()));
                    piece.tangents[i] = osg::Vec4f(tv.x(), tv.y(), tv.z(), t.w() * handedSign);
                }
            }

            const unsigned int numTex = geom.getNumTexCoordArrays();
            for (unsigned int u = 0; u < numTex; ++u)
            {
                const osg::Array* arr = geom.getTexCoordArray(u);
                if (!arr)
                    continue;
                if (u == 7)
                {
                    if (!overrideTangs)
                    {
                        if (const auto* tangs = dynamic_cast<const osg::Vec4Array*>(arr);
                            tangs && tangs->size() == n)
                        {
                            piece.tangents.resize(n);
                            const float handedSign = flipWinding ? -1.f : 1.f;
                            for (std::size_t i = 0; i < n; ++i)
                            {
                                const osg::Vec4f& t = (*tangs)[i];
                                const osg::Vec3f tv = transformNormal(osg::Vec3f(t.x(), t.y(), t.z()));
                                piece.tangents[i] = osg::Vec4f(tv.x(), tv.y(), tv.z(), t.w() * handedSign);
                            }
                        }
                    }
                    continue;
                }
                if (u < 4)
                {
                    if (const auto* uvs = dynamic_cast<const osg::Vec2Array*>(arr); uvs && uvs->size() == n)
                        piece.uvs.emplace_back(u, std::vector<osg::Vec2f>(uvs->begin(), uvs->end()));
                }
            }

            out.push_back(std::move(piece));
            return true;
        }

        void appendDecalPiece(const osg::Vec3Array& dPos, const osg::Vec3Array& dNorm,
            const SceneUtil::SurfaceDecals::PatchData& patch, const osg::Matrixd& localToWorld,
            const osg::ref_ptr<const osg::StateSet>& stateSet, std::string canonicalKey, bool flipWinding,
            std::vector<CorpseBatcher::BakedPiece>& out)
        {
            const std::size_t n = dPos.size();
            if (n < 3 || dNorm.size() != n || patch.vertices.size() != n)
                return;
            CorpseBatcher::BakedPiece piece;
            piece.stateSet = stateSet;
            piece.canonicalStateKey = std::move(canonicalKey);
            piece.positions.resize(n);
            piece.normals.resize(n);
            std::vector<osg::Vec2f> uvs(n);
            osg::Matrixd invMat;
            const bool hasInv = invMat.invert(localToWorld);
            for (std::size_t i = 0; i < n; ++i)
            {
                piece.positions[i] = osg::Vec3d(dPos[i]) * localToWorld;
                osg::Vec3f rn = dNorm[i];
                if (hasInv)
                {
                    rn.set(
                        static_cast<float>(invMat(0, 0) * rn.x() + invMat(0, 1) * rn.y() + invMat(0, 2) * rn.z()),
                        static_cast<float>(invMat(1, 0) * rn.x() + invMat(1, 1) * rn.y() + invMat(1, 2) * rn.z()),
                        static_cast<float>(invMat(2, 0) * rn.x() + invMat(2, 1) * rn.y() + invMat(2, 2) * rn.z()));
                    const float len = rn.length();
                    rn = len > 1e-6f ? rn / len : osg::Vec3f(0.f, 0.f, 1.f);
                }
                piece.normals[i] = rn;
                uvs[i] = patch.vertices[i].uv;
            }
            piece.uvs.emplace_back(0u, std::move(uvs));
            piece.indices.reserve(n);
            for (unsigned int i = 0; i + 2 < static_cast<unsigned int>(n); i += 3)
            {
                piece.indices.push_back(i);
                piece.indices.push_back(flipWinding ? i + 2 : i + 1);
                piece.indices.push_back(flipWinding ? i + 1 : i + 2);
            }
            if (!piece.indices.empty())
                out.push_back(std::move(piece));
        }

        template <class Cache>
        class CorpseSnapshotVisitor : public osg::NodeVisitor
        {
        public:
            explicit CorpseSnapshotVisitor(std::vector<CorpseBatcher::BakedPiece>* outPieces, Cache* stateCache = nullptr)
                : osg::NodeVisitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN)
                , mOutPieces(outPieces)
                , mStateCache(stateCache)
            {
                mMatrixStack.push_back(osg::Matrixd::identity());
            }

            bool ok() const { return mValid; }

            bool shouldTraverse(const osg::Node& node)
            {
                const unsigned int mask = node.getNodeMask();
                if (mask == 0)
                    return false;
                if (dynamic_cast<const osg::LightSource*>(&node) || dynamic_cast<const SceneUtil::LightSource*>(&node))
                {
                    mValid = false;
                    return false;
                }
                if ((mask & Mask_Actor) == 0)
                {
                    if (node.getName() == "Brutal Invisible Pipeline Prewarm")
                        return false;
                    if (mask & (Mask_ParticleSystem | Mask_Effect))
                        mValid = false;
                    return false;
                }
                return true;
            }

            void apply(osg::Node& node) override
            {
                if (!mValid || !shouldTraverse(node))
                    return;
                if (mOutPieces)
                    if (auto* skel = dynamic_cast<SceneUtil::Skeleton*>(&node))
                        skel->forceUpdateBoneMatrices();
                const bool pushedState = node.getStateSet() != nullptr;
                if (pushedState)
                    mStateStack.push_back(node.getStateSet());
                traverse(node);
                if (pushedState)
                    mStateStack.pop_back();
            }

            void apply(osg::Transform& transform) override
            {
                if (!mValid || !shouldTraverse(transform))
                    return;
                osg::Matrixd next = mMatrixStack.back();
                transform.computeLocalToWorldMatrix(next, this);
                mMatrixStack.push_back(next);
                const bool pushedState = transform.getStateSet() != nullptr;
                if (pushedState)
                    mStateStack.push_back(transform.getStateSet());
                traverse(transform);
                if (pushedState)
                    mStateStack.pop_back();
                mMatrixStack.pop_back();
            }

            void apply(osg::Drawable& drawable) override
            {
                if (!mValid || !shouldTraverse(drawable))
                    return;
                if (dynamic_cast<osgParticle::ParticleSystem*>(&drawable))
                {
                    mValid = false;
                    return;
                }

                if (auto* morph = dynamic_cast<SceneUtil::MorphGeometry*>(&drawable))
                {
                    const osg::Geometry* morphed = morph->getLastMorphedGeometry();
                    if (!morphed)
                    {
                        mValid = false;
                        return;
                    }
                    if (!mOutPieces)
                        return;
                    const bool pushedMorph = morph->getStateSet() != nullptr;
                    if (pushedMorph)
                        mStateStack.push_back(morph->getStateSet());
                    const bool pushedGeom = morphed->getStateSet() != nullptr;
                    if (pushedGeom)
                        mStateStack.push_back(morphed->getStateSet());
                    bool cw = false;
                    std::string canon;
                    auto ss = resolveEffectiveStateSet(mStateStack, cw, canon, mStateCache);
                    appendGeometryPiece(*morphed, mMatrixStack.back(), ss, std::move(canon), cw, *mOutPieces);
                    if (pushedGeom)
                        mStateStack.pop_back();

                    if (const auto* decals = morph->getSurfaceDecals(); decals && decals->patchCount() > 0)
                    {
                        for (std::size_t pi = 0; pi < decals->patchCount(); ++pi)
                        {
                            const auto& patch = decals->getPatch(pi);
                            if (patch.vertices.size() < 3)
                                continue;
                            osg::ref_ptr<osg::Vec3Array> dPos = new osg::Vec3Array(patch.vertices.size());
                            osg::ref_ptr<osg::Vec3Array> dNorm = new osg::Vec3Array(patch.vertices.size());
                            if (!SceneUtil::SurfaceDecals::evaluate(*morphed, patch, *dPos, *dNorm))
                                continue;
                            const bool pushedDecal = patch.stateSet != nullptr;
                            if (pushedDecal)
                                mStateStack.push_back(patch.stateSet.get());
                            bool dcw = false;
                            std::string dcanon;
                            auto dss = resolveEffectiveStateSet(mStateStack, dcw, dcanon, mStateCache);
                            appendDecalPiece(
                                *dPos, *dNorm, patch, mMatrixStack.back(), dss, std::move(dcanon), dcw, *mOutPieces);
                            if (pushedDecal)
                                mStateStack.pop_back();
                        }
                    }

                    if (pushedMorph)
                        mStateStack.pop_back();
                    return;
                }

                if (auto* rig = dynamic_cast<SceneUtil::RigGeometry*>(&drawable))
                {
                    osg::ref_ptr<osg::Geometry> sourceGeom = rig->getSourceGeometry();
                    if (!sourceGeom)
                    {
                        mValid = false;
                        return;
                    }
                    if (!mOutPieces)
                        return;
                    auto skin = rig->evaluateCurrentSkin(this);
                    if (!skin || !skin->positions)
                    {
                        mValid = false;
                        return;
                    }
                    const bool pushedRig = rig->getStateSet() != nullptr;
                    if (pushedRig)
                        mStateStack.push_back(rig->getStateSet());
                    const bool pushedGeom = sourceGeom->getStateSet() != nullptr;
                    if (pushedGeom)
                        mStateStack.push_back(sourceGeom->getStateSet());
                    bool cw = false;
                    std::string canon;
                    auto ss = resolveEffectiveStateSet(mStateStack, cw, canon, mStateCache);
                    appendGeometryPiece(*sourceGeom, mMatrixStack.back(), ss, std::move(canon), cw, *mOutPieces,
                        skin->positions.get(), skin->normals.get(), skin->normalBinding, skin->tangents.get());
                    if (pushedGeom)
                        mStateStack.pop_back();

                    if (const auto* decals = rig->getSurfaceDecals(); decals && decals->patchCount() > 0)
                    {
                        for (std::size_t pi = 0; pi < decals->patchCount(); ++pi)
                        {
                            const auto& patch = decals->getPatch(pi);
                            if (patch.vertices.size() < 3)
                                continue;
                            osg::ref_ptr<osg::Vec3Array> dPos = new osg::Vec3Array(patch.vertices.size());
                            osg::ref_ptr<osg::Vec3Array> dNorm = new osg::Vec3Array(patch.vertices.size());
                            if (!SceneUtil::SurfaceDecals::evaluate(
                                    *skin->positions, skin->normals.get(), skin->normalBinding, patch, *dPos, *dNorm))
                                continue;
                            const bool pushedDecal = patch.stateSet != nullptr;
                            if (pushedDecal)
                                mStateStack.push_back(patch.stateSet.get());
                            bool dcw = false;
                            std::string dcanon;
                            auto dss = resolveEffectiveStateSet(mStateStack, dcw, dcanon, mStateCache);
                            appendDecalPiece(
                                *dPos, *dNorm, patch, mMatrixStack.back(), dss, std::move(dcanon), dcw, *mOutPieces);
                            if (pushedDecal)
                                mStateStack.pop_back();
                        }
                    }

                    if (pushedRig)
                        mStateStack.pop_back();
                    return;
                }

                if (const osg::Geometry* geom = drawable.asGeometry())
                {
                    if (!mOutPieces)
                        return;
                    const bool pushedGeom = geom->getStateSet() != nullptr;
                    if (pushedGeom)
                        mStateStack.push_back(geom->getStateSet());
                    bool cw = false;
                    std::string canon;
                    auto ss = resolveEffectiveStateSet(mStateStack, cw, canon, mStateCache);
                    appendGeometryPiece(*geom, mMatrixStack.back(), ss, std::move(canon), cw, *mOutPieces);
                    if (pushedGeom)
                        mStateStack.pop_back();
                }
            }

        private:
            std::vector<CorpseBatcher::BakedPiece>* mOutPieces;
            Cache* mStateCache;
            std::vector<osg::Matrixd> mMatrixStack;
            std::vector<const osg::StateSet*> mStateStack;
            bool mValid = true;
        };

        template <class Cache>
        class PropSnapshotVisitor : public osg::NodeVisitor
        {
        public:
            explicit PropSnapshotVisitor(std::vector<CorpseBatcher::BakedPiece>* outPieces, Cache* stateCache = nullptr)
                : osg::NodeVisitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN)
                , mOutPieces(outPieces)
                , mStateCache(stateCache)
            {
                mMatrixStack.push_back(osg::Matrixd::identity());
            }

            bool ok() const { return mValid; }

            bool shouldTraverse(const osg::Node& node)
            {
                const unsigned int mask = node.getNodeMask();
                if (mask == 0)
                    return false;
                if (node.getUpdateCallback() != nullptr || node.getNumChildrenRequiringUpdateTraversal() > 0)
                {
                    mValid = false;
                    return false;
                }
                if (dynamic_cast<const osg::LightSource*>(&node) || dynamic_cast<const SceneUtil::LightSource*>(&node)
                    || dynamic_cast<const osg::Switch*>(&node) || dynamic_cast<const osg::Sequence*>(&node)
                    || dynamic_cast<const osg::LOD*>(&node))
                {
                    mValid = false;
                    return false;
                }
                if ((mask & Mask_Object) == 0)
                {
                    if (node.getName() == "Brutal Invisible Pipeline Prewarm")
                        return false;
                    if (mask & (Mask_ParticleSystem | Mask_Effect))
                        mValid = false;
                    return false;
                }
                return true;
            }

            void apply(osg::Node& node) override
            {
                if (!mValid || !shouldTraverse(node))
                    return;
                const bool pushedState = node.getStateSet() != nullptr;
                if (pushedState)
                    mStateStack.push_back(node.getStateSet());
                traverse(node);
                if (pushedState)
                    mStateStack.pop_back();
            }

            void apply(osg::Transform& transform) override
            {
                if (!mValid || !shouldTraverse(transform))
                    return;
                osg::Matrixd next = mMatrixStack.back();
                transform.computeLocalToWorldMatrix(next, this);
                mMatrixStack.push_back(next);
                const bool pushedState = transform.getStateSet() != nullptr;
                if (pushedState)
                    mStateStack.push_back(transform.getStateSet());
                traverse(transform);
                if (pushedState)
                    mStateStack.pop_back();
                mMatrixStack.pop_back();
            }

            void apply(osg::Drawable& drawable) override
            {
                if (!mValid || !shouldTraverse(drawable))
                    return;
                if (dynamic_cast<osgParticle::ParticleSystem*>(&drawable)
                    || dynamic_cast<SceneUtil::MorphGeometry*>(&drawable)
                    || dynamic_cast<SceneUtil::RigGeometry*>(&drawable))
                {
                    mValid = false;
                    return;
                }
                if (const osg::Geometry* geom = drawable.asGeometry())
                {
                    if (!mOutPieces)
                        return;
                    const bool pushedGeom = geom->getStateSet() != nullptr;
                    if (pushedGeom)
                        mStateStack.push_back(geom->getStateSet());
                    bool cw = false;
                    std::string canon;
                    auto ss = resolveEffectiveStateSet(mStateStack, cw, canon, mStateCache);
                    appendGeometryPiece(*geom, mMatrixStack.back(), ss, std::move(canon), cw, *mOutPieces);
                    if (pushedGeom)
                        mStateStack.pop_back();
                }
            }

        private:
            std::vector<CorpseBatcher::BakedPiece>* mOutPieces;
            Cache* mStateCache;
            std::vector<osg::Matrixd> mMatrixStack;
            std::vector<const osg::StateSet*> mStateStack;
            bool mValid = true;
        };

        struct MergeKey
        {
            std::string stateKey;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasColors = false;
            unsigned int uvMask = 0;

            bool operator==(const MergeKey&) const = default;
        };

        struct MergeKeyHash
        {
            std::size_t operator()(const MergeKey& k) const noexcept
            {
                std::size_t h = std::hash<std::string>{}(k.stateKey);
                const std::size_t flags = (k.hasNormals ? 1u : 0u) | (k.hasTangents ? 2u : 0u)
                    | (k.hasColors ? 4u : 0u) | (k.uvMask << 3u);
                return h ^ (flags * 2654435761u);
            }
        };
    }

    CorpseBatcher::CorpseBatcher(const osg::ref_ptr<osg::Group>& rootNode, SceneUtil::UnrefQueue& unrefQueue)
        : mRootNode(rootNode)
        , mBatchRoot(new osg::Group)
        , mPropBatchRoot(new osg::Group)
        , mUnrefQueue(unrefQueue)
    {
        mBatchRoot->setName("SleepingCorpseBatchRoot");
        mBatchRoot->setNodeMask(Mask_Actor);
        mPropBatchRoot->setName("SleepingPropBatchRoot");
        mPropBatchRoot->setNodeMask(Mask_Object);
        if (mRootNode)
        {
            mRootNode->addChild(mBatchRoot);
            mRootNode->addChild(mPropBatchRoot);
        }
    }

    CorpseBatcher::~CorpseBatcher()
    {
        for (auto& [_, entry] : mEntries)
        {
            if (entry.hidden)
            {
                if (auto node = entry.baseNode.get())
                    node->setNodeMask(entry.savedNodeMask);
                if (auto anim = entry.animation.get())
                    anim->setBakedInCorpseBatch(false);
            }
        }
        mEntries.clear();
        mBuckets.clear();
        mBucketIndex.clear();
        for (auto& slot : mDeferredDrops)
            slot.clear();
        if (mRootNode)
        {
            if (mBatchRoot)
                mRootNode->removeChild(mBatchRoot);
            if (mPropBatchRoot)
                mRootNode->removeChild(mPropBatchRoot);
        }
    }

    bool CorpseBatcher::canSnapshot(const MWWorld::Ptr& ptr, const Animation& anim) const
    {
        if (ptr.isEmpty() || !ptr.isInCell() || !ptr.getRefData().isEnabled())
            return false;
        auto* baseNode = ptr.getRefData().getBaseNode();
        if (!baseNode || baseNode->getNodeMask() == 0)
            return false;
        if (!anim.isRagdollPose())
            return false;
        if (const auto* actor = dynamic_cast<const ActorAnimation*>(&anim))
        {
            if (actor->hasDetachedVisibility() || actor->isHeadSevered() || actor->isTorsoSevered()
                || actor->getSeveredLimbsMask() != 0)
                return false;
        }
        CorpseSnapshotVisitor<MergedStateCache> check(nullptr, nullptr);
        baseNode->accept(check);
        return check.ok();
    }

    bool CorpseBatcher::snapshotCorpse(osg::Node& baseNode, std::vector<BakedPiece>& outPieces)
    {
        outPieces.clear();
        CorpseSnapshotVisitor<MergedStateCache> visitor(&outPieces, &mMergedStateCache);
        baseNode.accept(visitor);
        return visitor.ok() && !outPieces.empty();
    }

    bool CorpseBatcher::snapshotProp(osg::Node& baseNode, std::vector<BakedPiece>& outPieces)
    {
        outPieces.clear();
        PropSnapshotVisitor<MergedStateCache> visitor(&outPieces, &mMergedStateCache);
        baseNode.accept(visitor);
        return visitor.ok() && !outPieces.empty();
    }

    std::uint64_t CorpseBatcher::assignBucket(const MWWorld::CellStore* cell, Kind kind, const osg::Vec3f& pos)
    {
        const int tileX = static_cast<int>(std::floor((pos.x() + sTileSize * 0.5f) / sTileSize));
        const int tileY = static_cast<int>(std::floor((pos.y() + sTileSize * 0.5f) / sTileSize));
        const std::size_t maxPerBucket = kind == Kind::Corpse ? sMaxCorpsesPerBucket : sMaxPropsPerBucket;

        for (int sub = 0;; ++sub)
        {
            BucketKey key{ cell, kind, tileX, tileY, sub };
            auto it = mBucketIndex.find(key);
            if (it == mBucketIndex.end())
            {
                const std::uint64_t chosenId = mNextBucketId++;
                Bucket bucket;
                bucket.id = chosenId;
                bucket.key = key;
                bucket.dirty = true;
                mBuckets.emplace(chosenId, std::move(bucket));
                mBucketIndex.emplace(key, chosenId);
                return chosenId;
            }
            auto& existing = mBuckets.at(it->second);
            if (existing.members.size() < maxPerBucket)
            {
                existing.dirty = true;
                return existing.id;
            }
        }
    }

    bool CorpseBatcher::registerSleeping(const MWWorld::Ptr& ptr, Animation* anim)
    {
        if (!anim || ptr.isEmpty() || !ptr.isInCell() || !ptr.getRefData().isEnabled())
            return false;
        if (mEntries.contains(ptr.mRef))
            return true;
        auto* baseNode = ptr.getRefData().getBaseNode();
        if (!baseNode || baseNode->getNodeMask() == 0 || !anim->isRagdollPose())
            return false;
        if (const auto* actor = dynamic_cast<const ActorAnimation*>(anim))
        {
            if (actor->hasDetachedVisibility() || actor->isHeadSevered() || actor->isTorsoSevered()
                || actor->getSeveredLimbsMask() != 0)
                return false;
        }

        // Single-pass validation + snapshot (avoids traversing the entire skeleton twice).
        std::vector<BakedPiece> pieces;
        if (!snapshotCorpse(*baseNode, pieces))
            return false;

        const auto pos = ptr.getRefData().getPosition().asVec3();
        const MWWorld::CellStore* cell = ptr.getCell();
        const std::uint64_t chosenId = assignBucket(cell, Kind::Corpse, pos);

        Entry entry;
        entry.ref = ptr.mRef;
        entry.cell = cell;
        entry.refNum = ptr.getCellRef().getRefNum();
        entry.kind = Kind::Corpse;
        entry.baseNode = baseNode;
        entry.animation = anim;
        entry.savedNodeMask = baseNode->getNodeMask();
        entry.hidden = false;
        entry.anchor = osg::Vec3d(pos);
        entry.bucketId = chosenId;
        entry.pieces = std::move(pieces);
        mEntries.emplace(ptr.mRef, std::move(entry));
        mBuckets.at(chosenId).members.push_back(ptr.mRef);
        return true;
    }

    bool CorpseBatcher::registerSleepingProp(const MWWorld::Ptr& ptr)
    {
        if (ptr.isEmpty() || !ptr.isInCell() || !ptr.getRefData().isEnabled())
            return false;
        if (mEntries.contains(ptr.mRef))
            return true;
        auto* baseNode = ptr.getRefData().getBaseNode();
        if (!baseNode || (baseNode->getNodeMask() & Mask_Object) == 0)
            return false;
        if (!ptr.getRefData().getAnimationState().mShieldProjectiles.empty())
            return false;

        std::vector<BakedPiece> pieces;
        if (!snapshotProp(*baseNode, pieces))
            return false;

        const auto pos = ptr.getRefData().getPosition().asVec3();
        const MWWorld::CellStore* cell = ptr.getCell();
        const std::uint64_t chosenId = assignBucket(cell, Kind::Prop, pos);

        Entry entry;
        entry.ref = ptr.mRef;
        entry.cell = cell;
        entry.refNum = ptr.getCellRef().getRefNum();
        entry.kind = Kind::Prop;
        entry.baseNode = baseNode;
        entry.savedNodeMask = baseNode->getNodeMask();
        entry.hidden = false;
        entry.anchor = osg::Vec3d(pos);
        entry.bucketId = chosenId;
        entry.pieces = std::move(pieces);
        mEntries.emplace(ptr.mRef, std::move(entry));
        mBuckets.at(chosenId).members.push_back(ptr.mRef);
        return true;
    }

    void CorpseBatcher::unbake(const MWWorld::LiveCellRefBase* ref)
    {
        const auto it = mEntries.find(ref);
        if (it == mEntries.end())
            return;
        if (SceneUtil::RenderProfiler::enabled())
            ++SceneUtil::RenderProfiler::current().corpseBatchUnbakes;

        Entry& entry = it->second;
        if (entry.hidden)
        {
            if (auto node = entry.baseNode.get())
                node->setNodeMask(entry.savedNodeMask);
            if (auto anim = entry.animation.get())
                anim->setBakedInCorpseBatch(false);
            entry.hidden = false;
        }

        if (auto bit = mBuckets.find(entry.bucketId); bit != mBuckets.end())
        {
            auto& bucket = bit->second;
            std::erase(bucket.members, ref);
            if (bucket.members.empty())
            {
                bucket.dirty = true;
                bucket.urgent = true;
                bucket.urgentIndexPatch = false;
            }
            else if (bucket.node && !bucket.groups.empty() && !bucket.dirty)
            {
                // Fast zero-vertex-copy index patch: hide only this member's triangles
                // synchronously while keeping all shared vertex/normal/UV VBOs intact.
                bool patchedAny = false;
                std::size_t totalDead = 0;
                std::size_t totalFull = 0;
                for (auto& bg : bucket.groups)
                {
                    for (auto& sl : bg.slices)
                    {
                        if (sl.alive && sl.ref == ref)
                        {
                            sl.alive = false;
                            bg.deadIndices += sl.indexCount;
                            bg.needsIndexPatch = true;
                            patchedAny = true;
                        }
                    }
                    totalDead += bg.deadIndices;
                    totalFull += bg.fullIndices.size();
                }
                if (patchedAny)
                    bucket.urgentIndexPatch = true;
                if (totalFull > 0 && totalDead * 2 > totalFull)
                    bucket.dirty = true; // Amortized vertex compaction only when >50% of bucket is dead.
            }
            else
            {
                bucket.dirty = true;
                if (bucket.node)
                    bucket.urgent = true;
            }
        }
        mEntries.erase(it);
    }

    void CorpseBatcher::pruneMergedStateCache()
    {
        if (mEntries.empty())
        {
            mMergedStateCache.clear();
            return;
        }
        std::erase_if(mMergedStateCache, [](const auto& kv) {
            return std::any_of(kv.second.inputs.begin(), kv.second.inputs.end(),
                [](const osg::observer_ptr<const osg::StateSet>& input) { return !input.valid(); });
        });
    }

    void CorpseBatcher::removeCell(const MWWorld::CellStore* cell)
    {
        std::vector<const MWWorld::LiveCellRefBase*> toRemove;
        for (const auto& [ref, entry] : mEntries)
            if (entry.cell == cell)
                toRemove.push_back(ref);
        for (const auto* ref : toRemove)
            unbake(ref);
        // Drop and erase emptied buckets immediately without rotating mDeferredDrops:
        // cell transitions/loadGame invoke removeCell() once per unloaded cell in the same frame,
        // so rotating mDropSlot here would defeat the 2-frame draw-thread grace window.
        for (auto it = mBuckets.begin(); it != mBuckets.end();)
        {
            if (it->second.members.empty())
            {
                dropBucketNode(it->second);
                mBucketIndex.erase(it->second.key);
                it = mBuckets.erase(it);
            }
            else
            {
                ++it;
            }
        }
        pruneMergedStateCache();
    }

    void CorpseBatcher::dropBucketNode(Bucket& bucket)
    {
        if (bucket.node)
        {
            osg::Group* parent = bucket.key.kind == Kind::Prop ? mPropBatchRoot.get() : mBatchRoot.get();
            if (parent)
                parent->removeChild(bucket.node);
            // Retain dropped buckets (and any replaced geometries sharing their VBO/EBO)
            // for three frames before offloading to UnrefQueue so DrawThreadPerContext
            // cannot still be compiling or drawing them when unreffed.
            mDeferredDrops[mDropSlot].push_back(std::move(bucket.node));
        }
        for (auto& obj : bucket.retainedObjects)
            mDeferredDrops[mDropSlot].push_back(std::move(obj));
        bucket.retainedObjects.clear();
        bucket.groups.clear();
    }

    void CorpseBatcher::patchBucketIndices(Bucket& bucket)
    {
        bucket.urgentIndexPatch = false;
        if (!bucket.node)
            return;
        for (auto& bg : bucket.groups)
        {
            if (!bg.needsIndexPatch || !bg.geom)
                continue;
            bg.needsIndexPatch = false;

            std::size_t liveCount = 0;
            for (const auto& sl : bg.slices)
                if (sl.alive)
                    liveCount += sl.indexCount;

            osg::ref_ptr<osg::Geometry> oldGeom = bg.geom;
            if (liveCount == 0)
            {
                bucket.node->removeChild(oldGeom);
                bg.geom = nullptr;
                bucket.retainedObjects.push_back(std::move(oldGeom));
                continue;
            }

            // Build a lightweight replacement Geometry referencing the exact same immutable
            // vertex/normal/tangent/color/UV arrays (and shared bucket VBO) without mutating
            // the bucket's shared EBO; only the fresh DrawElementsUInt gets a standalone EBO.
            osg::ref_ptr<osg::Geometry> newGeom = new osg::Geometry;
            newGeom->setUseDisplayList(false);
            newGeom->setUseVertexBufferObjects(true);
            newGeom->setDataVariance(osg::Object::STATIC);
            if (oldGeom->getStateSet())
                newGeom->setStateSet(oldGeom->getStateSet());
            if (oldGeom->getUserDataContainer())
                newGeom->setUserDataContainer(oldGeom->getUserDataContainer());
            if (auto* arr = oldGeom->getVertexArray())
                newGeom->setVertexArray(arr);
            if (auto* arr = oldGeom->getNormalArray())
                newGeom->setNormalArray(arr, arr->getBinding());
            if (auto* arr = oldGeom->getColorArray())
                newGeom->setColorArray(arr, arr->getBinding());
            for (unsigned int u = 0; u < oldGeom->getNumTexCoordArrays(); ++u)
                if (auto* arr = oldGeom->getTexCoordArray(u))
                    newGeom->setTexCoordArray(u, arr, arr->getBinding());

            osg::ref_ptr<osg::ElementBufferObject> patchEbo = new osg::ElementBufferObject;
            patchEbo->setUsage(GL_STATIC_DRAW_ARB);
            osg::ref_ptr<osg::DrawElementsUInt> newIdx = new osg::DrawElementsUInt(GL_TRIANGLES);
            newIdx->reserve(liveCount);
            newIdx->setElementBufferObject(patchEbo);
            for (const auto& sl : bg.slices)
            {
                if (!sl.alive)
                    continue;
                const auto begin = bg.fullIndices.begin() + sl.indexOffset;
                newIdx->insert(newIdx->end(), begin, begin + sl.indexCount);
            }
            newGeom->addPrimitiveSet(newIdx);
            bucket.node->replaceChild(oldGeom, newGeom);
            bg.geom = std::move(newGeom);
            bucket.retainedObjects.push_back(std::move(oldGeom));
        }
    }

    void CorpseBatcher::rebuildBucket(Bucket& bucket)
    {
        if (SceneUtil::RenderProfiler::enabled())
            ++SceneUtil::RenderProfiler::current().corpseBatchRebuilds;
        bucket.dirty = false;
        bucket.urgent = false;
        bucket.urgentIndexPatch = false;
        dropBucketNode(bucket);
        if (bucket.members.empty())
            return;

        osg::Vec3d origin(0.0, 0.0, 0.0);
        std::size_t validMembers = 0;
        for (const auto* ref : bucket.members)
        {
            if (const auto it = mEntries.find(ref); it != mEntries.end())
            {
                origin += it->second.anchor;
                ++validMembers;
            }
        }
        if (validMembers == 0)
            return;
        origin /= static_cast<double>(validMembers);

        struct PieceRef
        {
            const MWWorld::LiveCellRefBase* ref = nullptr;
            ESM::RefNum refNum;
            const BakedPiece* piece = nullptr;
        };

        struct GroupAccum
        {
            osg::ref_ptr<const osg::StateSet> stateSet;
            std::vector<PieceRef> pieces;
            std::size_t totalVerts = 0;
            std::size_t totalIndices = 0;
        };
        std::unordered_map<MergeKey, GroupAccum, MergeKeyHash> groups;

        for (const auto* ref : bucket.members)
        {
            const auto it = mEntries.find(ref);
            if (it == mEntries.end())
                continue;
            const ESM::RefNum refNum = it->second.refNum;
            for (const auto& piece : it->second.pieces)
            {
                MergeKey key;
                key.stateKey = piece.canonicalStateKey;
                key.hasNormals = !piece.normals.empty();
                key.hasTangents = !piece.tangents.empty();
                key.hasColors = !piece.colors.empty();
                for (const auto& [u, _] : piece.uvs)
                    key.uvMask |= 1u << u;
                auto& acc = groups[key];
                if (!acc.stateSet)
                    acc.stateSet = piece.stateSet;
                acc.pieces.push_back({ ref, refNum, &piece });
                acc.totalVerts += piece.positions.size();
                acc.totalIndices += piece.indices.size();
            }
        }

        const bool isProp = bucket.key.kind == Kind::Prop;
        osg::ref_ptr<SceneUtil::PositionAttitudeTransform> group = new SceneUtil::PositionAttitudeTransform;
        group->setPosition(osg::Vec3f(origin));
        group->setNodeMask(isProp ? Mask_Object : Mask_Actor);
        group->addCullCallback(new SceneUtil::LightListCallback);

        bucket.groups.reserve(groups.size());

        // Share a single static VertexBufferObject and ElementBufferObject across all
        // geometries in this bucket to minimize OpenGL buffer binds on the draw thread.
        osg::ref_ptr<osg::VertexBufferObject> bucketVbo = new osg::VertexBufferObject;
        bucketVbo->setUsage(GL_STATIC_DRAW_ARB);
        osg::ref_ptr<osg::ElementBufferObject> bucketEbo = new osg::ElementBufferObject;
        bucketEbo->setUsage(GL_STATIC_DRAW_ARB);

        std::size_t totalPiecesIn = 0;
        for (const auto& [key, acc] : groups)
        {
            if (acc.totalVerts == 0 || acc.totalIndices == 0)
                continue;
            totalPiecesIn += acc.pieces.size();
            osg::ref_ptr<osg::Geometry> geom = new osg::Geometry;
            geom->setUseDisplayList(false);
            geom->setUseVertexBufferObjects(true);
            geom->setDataVariance(osg::Object::STATIC);
            if (acc.stateSet)
                geom->setStateSet(const_cast<osg::StateSet*>(acc.stateSet.get()));

            osg::ref_ptr<osg::Vec3Array> posArr = new osg::Vec3Array;
            posArr->reserve(acc.totalVerts);
            posArr->setVertexBufferObject(bucketVbo);
            osg::ref_ptr<osg::Vec3Array> normArr = key.hasNormals ? new osg::Vec3Array : nullptr;
            if (normArr)
            {
                normArr->reserve(acc.totalVerts);
                normArr->setVertexBufferObject(bucketVbo);
            }
            osg::ref_ptr<osg::Vec4Array> tangArr = key.hasTangents ? new osg::Vec4Array : nullptr;
            if (tangArr)
            {
                tangArr->reserve(acc.totalVerts);
                tangArr->setVertexBufferObject(bucketVbo);
            }
            osg::ref_ptr<osg::Vec4Array> colArr = key.hasColors ? new osg::Vec4Array : nullptr;
            if (colArr)
            {
                colArr->reserve(acc.totalVerts);
                colArr->setVertexBufferObject(bucketVbo);
            }
            std::array<osg::ref_ptr<osg::Vec2Array>, 4> uvArrs;
            for (unsigned int u = 0; u < 4; ++u)
            {
                if (key.uvMask & (1u << u))
                {
                    uvArrs[u] = new osg::Vec2Array;
                    uvArrs[u]->reserve(acc.totalVerts);
                    uvArrs[u]->setVertexBufferObject(bucketVbo);
                }
            }

            osg::ref_ptr<osg::DrawElementsUInt> idxArr = new osg::DrawElementsUInt(GL_TRIANGLES);
            idxArr->reserve(acc.totalIndices);
            idxArr->setElementBufferObject(bucketEbo);

            BucketGroup bg;
            bg.fullIndices.reserve(acc.totalIndices);
            bg.slices.reserve(acc.pieces.size());

            unsigned int baseVertex = 0;
            for (const PieceRef& pr : acc.pieces)
            {
                const BakedPiece* piece = pr.piece;
                const std::uint32_t idxStart = static_cast<std::uint32_t>(bg.fullIndices.size());
                for (const osg::Vec3d& p : piece->positions)
                    posArr->push_back(osg::Vec3f(p - origin));
                if (normArr)
                    normArr->insert(normArr->end(), piece->normals.begin(), piece->normals.end());
                if (tangArr)
                    tangArr->insert(tangArr->end(), piece->tangents.begin(), piece->tangents.end());
                if (colArr)
                    colArr->insert(colArr->end(), piece->colors.begin(), piece->colors.end());
                for (const auto& [u, vec] : piece->uvs)
                    if (u < 4 && uvArrs[u])
                        uvArrs[u]->insert(uvArrs[u]->end(), vec.begin(), vec.end());
                for (unsigned int idx : piece->indices)
                {
                    const unsigned int shifted = baseVertex + idx;
                    idxArr->push_back(shifted);
                    bg.fullIndices.push_back(shifted);
                }
                const std::uint32_t idxCount = static_cast<std::uint32_t>(piece->indices.size());
                if (!bg.slices.empty() && bg.slices.back().ref == pr.ref)
                    bg.slices.back().indexCount += idxCount;
                else
                    bg.slices.push_back({ pr.ref, idxStart, idxCount, true });

                if (isProp && pr.refNum.isSet())
                    SceneUtil::addUserData(*geom, RefnumMarker{ pr.refNum, static_cast<unsigned int>(piece->positions.size()) });

                baseVertex += static_cast<unsigned int>(piece->positions.size());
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
            group->addChild(geom);

            bg.geom = std::move(geom);
            bucket.groups.push_back(std::move(bg));
        }

        if (SceneUtil::RenderProfiler::enabled())
        {
            Log(Debug::Verbose) << "CorpseBatcher rebuild kind=" << (isProp ? "prop" : "corpse")
                                << " members=" << bucket.members.size() << " pieces=" << totalPiecesIn
                                << " drawables=" << bucket.groups.size();
        }
        bucket.node = group;
        osg::Group* parent = isProp ? mPropBatchRoot.get() : mBatchRoot.get();
        if (parent)
            parent->addChild(bucket.node);

        for (const auto* ref : bucket.members)
        {
            if (auto it = mEntries.find(ref); it != mEntries.end() && !it->second.hidden)
            {
                if (auto node = it->second.baseNode.get())
                {
                    it->second.savedNodeMask = node->getNodeMask();
                    node->setNodeMask(0);
                    it->second.hidden = true;
                    if (auto anim = it->second.animation.get())
                        anim->setBakedInCorpseBatch(true);
                }
            }
        }
    }

    void CorpseBatcher::update()
    {
        const bool prof = SceneUtil::RenderProfiler::enabled();
        const auto start = prof ? SceneUtil::RenderProfiler::Clock::now() : SceneUtil::RenderProfiler::Clock::time_point{};
        mDropSlot = (mDropSlot + 1) % mDeferredDrops.size();
        for (auto& obj : mDeferredDrops[mDropSlot])
            mUnrefQueue.push(std::make_shared<osg::ref_ptr<osg::Object>>(std::move(obj)));
        mDeferredDrops[mDropSlot].clear();

        std::vector<std::uint64_t> urgentIds;
        std::vector<std::uint64_t> patchIds;
        std::vector<std::uint64_t> deferredIds;
        for (const auto& [id, bucket] : mBuckets)
        {
            if (bucket.urgent || (bucket.dirty && bucket.members.empty()))
                urgentIds.push_back(id);
            else if (bucket.urgentIndexPatch)
                patchIds.push_back(id);
            else if (bucket.dirty)
                deferredIds.push_back(id);
        }

        for (std::uint64_t id : urgentIds)
        {
            auto it = mBuckets.find(id);
            if (it == mBuckets.end())
                continue;
            rebuildBucket(it->second);
            if (it->second.members.empty())
            {
                mBucketIndex.erase(it->second.key);
                mBuckets.erase(it);
            }
        }

        for (std::uint64_t id : patchIds)
        {
            auto it = mBuckets.find(id);
            if (it == mBuckets.end())
                continue;
            patchBucketIndices(it->second);
        }

        int built = 0;
        for (std::uint64_t id : deferredIds)
        {
            if (built >= sMaxNewBucketsPerFrame)
                break;
            auto it = mBuckets.find(id);
            if (it == mBuckets.end())
                continue;
            rebuildBucket(it->second);
            ++built;
        }
        if (prof)
            SceneUtil::RenderProfiler::current().corpseBatchUpdateMs += SceneUtil::RenderProfiler::elapsedMs(start);
    }

    std::size_t CorpseBatcher::batchDrawableCount() const
    {
        std::size_t count = 0;
        for (const auto& [_, bucket] : mBuckets)
            if (bucket.node)
                count += bucket.node->getNumChildren();
        return count;
    }
}
