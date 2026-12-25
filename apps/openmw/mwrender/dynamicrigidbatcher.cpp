#include "dynamicrigidbatcher.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <functional>

#include <components/debug/debuglog.hpp>
#include <components/sceneutil/batchexecutor.hpp>
#include <components/sceneutil/batchgeometry.hpp>
#include <components/sceneutil/batchmaterial.hpp>
#include <components/sceneutil/batchsettings.hpp>

#include <osg/Billboard>
#include <osg/ClipNode>
#include <osg/FrontFace>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/LOD>
#include <osg/LightSource>
#include <osg/MatrixTransform>
#include <osg/OccluderNode>
#include <osg/PrimitiveSet>
#include <osg/Sequence>
#include <osg/Switch>
#include <osg/Transform>
#include <osgParticle/ParticleSystem>

#include <components/esm/fourcc.hpp>
#include <components/sceneutil/lightmanager.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/sceneutil/staticbatchdrawable.hpp>
#include <components/sceneutil/surfacedecals.hpp>
#include <components/sceneutil/unrefqueue.hpp>

#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwworld/class.hpp"

#include "actoranimation.hpp"
#include "animation.hpp"
#include "npcblood.hpp"
#include "vismask.hpp"

namespace MWRender
{
    namespace
    {
        // 3D room/floor-sized spatial tiles (768u XY x 1024u Z, shifted by half a tile so cell
        // origin (0,0,0) stays centered in tile (0,0,0)) keep per-object point-light selection
        // accurate across rooms and multi-story interiors without splitting local piles.
        constexpr float kTileSizeXY = 768.f;
        constexpr float kTileSizeZ = 1024.f;
        constexpr std::size_t kMaxVertsPerPrototype = 65535;
        constexpr std::size_t kMaxVertsPerPartition = 500000;
        constexpr std::size_t kMaxVertsPerMergedProto = 4096;
        constexpr std::size_t kMaxMergedVertsPerFrame = 262144;
        constexpr std::size_t kMinInstancesToMerge = 4;
        constexpr std::uint32_t kEmptyFramesBeforeCleanup = 120;

        constexpr std::size_t align16(std::size_t v) noexcept
        {
            return (v + 15u) & ~std::size_t(15u);
        }

        void transformRigidInstance(const osg::Matrixd& m, const osg::Vec3f* posSrc, const osg::Vec3f* normSrc,
            const osg::Vec4f* tangSrc, std::size_t count, osg::Vec3f* posDst, osg::Vec3f* normDst,
            osg::Vec4f* tangDst) noexcept
        {
            const float m00 = static_cast<float>(m(0, 0)), m01 = static_cast<float>(m(0, 1)), m02 = static_cast<float>(m(0, 2));
            const float m10 = static_cast<float>(m(1, 0)), m11 = static_cast<float>(m(1, 1)), m12 = static_cast<float>(m(1, 2));
            const float m20 = static_cast<float>(m(2, 0)), m21 = static_cast<float>(m(2, 1)), m22 = static_cast<float>(m(2, 2));
            const float m30 = static_cast<float>(m(3, 0)), m31 = static_cast<float>(m(3, 1)), m32 = static_cast<float>(m(3, 2));

            for (std::size_t i = 0; i < count; ++i)
            {
                const float x = posSrc[i].x(), y = posSrc[i].y(), z = posSrc[i].z();
                posDst[i].set(
                    x * m00 + y * m10 + z * m20 + m30,
                    x * m01 + y * m11 + z * m21 + m31,
                    x * m02 + y * m12 + z * m22 + m32);
            }

            if (normSrc && normDst)
            {
                // Fast path for rigid / uniformly-scaled transforms (99.9% of ragdoll bones & props):
                // pre-scale the 3x3 basis once per instance so inner loop needs no per-vertex sqrt().
                const float r0Len2 = m00 * m00 + m01 * m01 + m02 * m02;
                const float r1Len2 = m10 * m10 + m11 * m11 + m12 * m12;
                const float r2Len2 = m20 * m20 + m21 * m21 + m22 * m22;
                const float d01 = m00 * m10 + m01 * m11 + m02 * m12;
                const float d02 = m00 * m20 + m01 * m21 + m02 * m22;
                const float d12 = m10 * m20 + m11 * m21 + m12 * m22;
                const float tol = 1e-3f * std::max(1.f, r0Len2);
                const bool uniformOrtho = r0Len2 > 1e-12f
                    && std::abs(r0Len2 - r1Len2) <= tol && std::abs(r0Len2 - r2Len2) <= tol
                    && std::abs(d01) <= tol && std::abs(d02) <= tol && std::abs(d12) <= tol;

                if (uniformOrtho)
                {
                    const float invScale = 1.f / std::sqrt(r0Len2);
                    const float n00 = m00 * invScale, n01 = m01 * invScale, n02 = m02 * invScale;
                    const float n10 = m10 * invScale, n11 = m11 * invScale, n12 = m12 * invScale;
                    const float n20 = m20 * invScale, n21 = m21 * invScale, n22 = m22 * invScale;
                    for (std::size_t i = 0; i < count; ++i)
                    {
                        const float nx = normSrc[i].x(), ny = normSrc[i].y(), nz = normSrc[i].z();
                        normDst[i].set(
                            nx * n00 + ny * n10 + nz * n20,
                            nx * n01 + ny * n11 + nz * n21,
                            nx * n02 + ny * n12 + nz * n22);
                    }
                    if (tangSrc && tangDst)
                    {
                        for (std::size_t i = 0; i < count; ++i)
                        {
                            const float tx = tangSrc[i].x(), ty = tangSrc[i].y(), tz = tangSrc[i].z();
                            tangDst[i].set(
                                tx * n00 + ty * n10 + tz * n20,
                                tx * n01 + ty * n11 + tz * n21,
                                tx * n02 + ty * n12 + tz * n22,
                                tangSrc[i].w());
                        }
                    }
                    return;
                }

                // Cofactor matrix of upper-left 3x3 handles non-uniform scale accurately;
                // since det > 0 is enforced upstream, normalizing gives the exact unit normal.
                const float n00 = m11 * m22 - m12 * m21;
                const float n01 = m12 * m20 - m10 * m22;
                const float n02 = m10 * m21 - m11 * m20;
                const float n10 = m21 * m02 - m22 * m01;
                const float n11 = m22 * m00 - m20 * m02;
                const float n12 = m20 * m01 - m21 * m00;
                const float n20 = m01 * m12 - m02 * m11;
                const float n21 = m02 * m10 - m00 * m12;
                const float n22 = m00 * m11 - m01 * m10;

                for (std::size_t i = 0; i < count; ++i)
                {
                    const float nx = normSrc[i].x(), ny = normSrc[i].y(), nz = normSrc[i].z();
                    const float rx = nx * n00 + ny * n10 + nz * n20;
                    const float ry = nx * n01 + ny * n11 + nz * n21;
                    const float rz = nx * n02 + ny * n12 + nz * n22;
                    const float len2 = rx * rx + ry * ry + rz * rz;
                    if (len2 > 1e-12f)
                    {
                        const float invLen = 1.f / std::sqrt(len2);
                        normDst[i].set(rx * invLen, ry * invLen, rz * invLen);
                    }
                    else
                    {
                        normDst[i].set(0.f, 0.f, 1.f);
                    }
                }
            }

            if (tangSrc && tangDst)
            {
                for (std::size_t i = 0; i < count; ++i)
                {
                    const float tx = tangSrc[i].x(), ty = tangSrc[i].y(), tz = tangSrc[i].z();
                    const float rx = tx * m00 + ty * m10 + tz * m20;
                    const float ry = tx * m01 + ty * m11 + tz * m21;
                    const float rz = tx * m02 + ty * m12 + tz * m22;
                    const float len2 = rx * rx + ry * ry + rz * rz;
                    if (len2 > 1e-12f)
                    {
                        const float invLen = 1.f / std::sqrt(len2);
                        tangDst[i].set(rx * invLen, ry * invLen, rz * invLen, tangSrc[i].w());
                    }
                    else
                    {
                        tangDst[i].set(1.f, 0.f, 0.f, tangSrc[i].w());
                    }
                }
            }
        }

        template <class T>
        void appendBytes(std::string& out, const T& val)
        {
            out.append(reinterpret_cast<const char*>(&val), sizeof(T));
        }

        osg::ref_ptr<const osg::StateSet> mergeStateSetStack(
            const std::vector<const osg::StateSet*>& rawStack, bool& outStrippedClockwise)
        {
            outStrippedClockwise = false;
            std::vector<const osg::StateSet*> effective;
            effective.reserve(rawStack.size());
            for (const osg::StateSet* ss : rawStack)
            {
                if (!ss)
                    continue;
                if (SceneUtil::BatchStateUtil::hasDynamicCallbacks(ss))
                    return nullptr;
                if (ss->getAttributeList().empty() && ss->getTextureAttributeList().empty()
                    && ss->getUniformList().empty() && ss->getModeList().empty()
                    && ss->getTextureModeList().empty() && ss->getDefineList().empty()
                    && ss->getRenderingHint() == osg::StateSet::DEFAULT_BIN
                    && ss->getRenderBinMode() == osg::StateSet::INHERIT_RENDERBIN_DETAILS)
                    continue;
                bool cw = false;
                if (SceneUtil::BatchStateUtil::canBakeFrontFace(ss, rawStack, cw))
                {
                    outStrippedClockwise = cw;
                    continue;
                }
                effective.push_back(ss);
            }
            if (effective.empty())
                return nullptr;
            if (effective.size() == 1)
                return effective.front();
            osg::ref_ptr<osg::StateSet> merged = new osg::StateSet(*effective.front(), osg::CopyOp::SHALLOW_COPY);
            for (std::size_t i = 1; i < effective.size(); ++i)
                merged->merge(*effective[i]);
            return merged;
        }

        bool isForbiddenBranchNode(const osg::Node& node)
        {
            return dynamic_cast<const osg::Switch*>(&node) || dynamic_cast<const osg::LOD*>(&node)
                || dynamic_cast<const osg::Sequence*>(&node) || dynamic_cast<const osg::Billboard*>(&node)
                || dynamic_cast<const osg::LightSource*>(&node) || dynamic_cast<const osg::ClipNode*>(&node)
                || dynamic_cast<const osg::OccluderNode*>(&node)
                || (node.asDrawable() && isRigidBloodSurface(node.asDrawable()->asGeometry()));
        }

        bool isHarmlessRootCullCallback(const osg::Callback* cb)
        {
            while (cb)
            {
                if (!dynamic_cast<const SceneUtil::LightListCallback*>(cb))
                    return false;
                cb = cb->getNestedCallback();
            }
            return true;
        }

        // O(1) steady-state check: pointer change triggers full BatchStateUtil::hasDynamicCallbacks
        // via re-collection, while OSG's requiresUpdateTraversal/requiresEventTraversal flags
        // catch in-place callbacks attached to StateSet, StateAttribute, Uniform, or Texture.
        bool stateSetChangedOrDynamic(
            const osg::StateSet* ss, const osg::observer_ptr<const osg::StateSet>& cached) noexcept
        {
            if (ss != cached.get())
                return true;
            if (!ss)
                return false;
            return ss->requiresUpdateTraversal() || ss->requiresEventTraversal();
        }

        bool hasDynamicDrawableCallbacks(const osg::Drawable& drawable, bool allowUpdateCallback = false) noexcept
        {
            return (!allowUpdateCallback && drawable.getUpdateCallback() != nullptr)
                || drawable.getEventCallback() != nullptr || drawable.getCullCallback() != nullptr
                || drawable.getDrawCallback() != nullptr;
        }

        void collectProtoSourceObjects(const osg::Geometry& geom, std::vector<const osg::Object*>& out)
        {
            out.clear();
            auto push = [&](const osg::Object* obj) {
                if (obj)
                    out.push_back(obj);
            };
            push(geom.getVertexArray());
            push(geom.getNormalArray());
            push(geom.getColorArray());
            const unsigned int numTex = geom.getNumTexCoordArrays();
            for (unsigned int u = 0; u < 4; ++u)
                if (numTex > u)
                    push(geom.getTexCoordArray(u));
            if (numTex > 7)
                push(geom.getTexCoordArray(7));
            const unsigned int numPrims = geom.getNumPrimitiveSets();
            for (unsigned int pi = 0; pi < numPrims; ++pi)
                push(geom.getPrimitiveSet(pi));
        }

        // Collects eligible static opaque osg::Geometry leaves under a prop's baseNode.
        struct PropCollector : public osg::NodeVisitor
        {
            struct RawPiece
            {
                osg::Geometry* geom = nullptr;
                osg::Group* directParent = nullptr;
                osg::Matrixd localToBase;
                osg::ref_ptr<const osg::StateSet> effectiveSS;
                bool flipWinding = false;
            };

            const osg::Node* rootBaseNode = nullptr;
            const osg::Node* objectRoot = nullptr;
            std::vector<RawPiece> pieces;
            std::vector<std::pair<osg::Group*, unsigned int>> visitedGroups;
            bool hadIneligible = false;

            std::vector<const osg::StateSet*> ssStack;
            std::vector<osg::Group*> groupStack;
            osg::Matrixd curMat;

            PropCollector(const osg::Node* base, const osg::Node* objRoot)
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                , rootBaseNode(base)
                , objectRoot(objRoot)
            {
                curMat.makeIdentity();
            }

            void apply(osg::Node& node) override
            {
                if (&node != rootBaseNode)
                {
                    if (node.getNodeMask() == 0)
                        return;
                    if (isForbiddenBranchNode(node))
                    {
                        hadIneligible = true;
                        return;
                    }
                    if (node.getUpdateCallback() || node.getEventCallback())
                    {
                        hadIneligible = true;
                        return;
                    }
                    if (node.getCullCallback() && !(&node == objectRoot && isHarmlessRootCullCallback(node.getCullCallback())))
                    {
                        hadIneligible = true;
                        return;
                    }
                }

                const bool pushedSS = (node.getStateSet() != nullptr);
                if (pushedSS)
                {
                    if (SceneUtil::BatchStateUtil::hasDynamicCallbacks(node.getStateSet()))
                    {
                        hadIneligible = true;
                        return;
                    }
                    ssStack.push_back(node.getStateSet());
                }

                osg::Group* grp = node.asGroup();
                if (grp)
                {
                    visitedGroups.emplace_back(grp, grp->getNumChildren());
                    groupStack.push_back(grp);
                }
                traverse(node);
                if (grp)
                    groupStack.pop_back();

                if (pushedSS)
                    ssStack.pop_back();
            }

            void apply(osg::Transform& xform) override
            {
                if (&xform == rootBaseNode)
                {
                    // BaseNode's world transform is applied per-frame; collect geometry in baseNode-local space.
                    const bool pushedSS = (xform.getStateSet() != nullptr);
                    if (pushedSS)
                    {
                        if (SceneUtil::BatchStateUtil::hasDynamicCallbacks(xform.getStateSet()))
                        {
                            hadIneligible = true;
                            return;
                        }
                        ssStack.push_back(xform.getStateSet());
                    }
                    visitedGroups.emplace_back(&xform, xform.getNumChildren());
                    groupStack.push_back(&xform);
                    traverse(xform);
                    groupStack.pop_back();
                    if (pushedSS)
                        ssStack.pop_back();
                    return;
                }

                if (xform.getNodeMask() == 0)
                    return;
                if (isForbiddenBranchNode(xform) || xform.getUpdateCallback() || xform.getEventCallback()
                    || (xform.getCullCallback() && !(&xform == objectRoot && isHarmlessRootCullCallback(xform.getCullCallback())))
                    || xform.getReferenceFrame() != osg::Transform::RELATIVE_RF)
                {
                    hadIneligible = true;
                    return;
                }

                const bool pushedSS = (xform.getStateSet() != nullptr);
                if (pushedSS)
                {
                    if (SceneUtil::BatchStateUtil::hasDynamicCallbacks(xform.getStateSet()))
                    {
                        hadIneligible = true;
                        return;
                    }
                    ssStack.push_back(xform.getStateSet());
                }

                const osg::Matrixd prevMat = curMat;
                xform.computeLocalToWorldMatrix(curMat, this);
                visitedGroups.emplace_back(&xform, xform.getNumChildren());
                groupStack.push_back(&xform);
                traverse(xform);
                groupStack.pop_back();
                curMat = prevMat;

                if (pushedSS)
                    ssStack.pop_back();
            }

            void apply(osg::Drawable& drawable) override
            {
                if (drawable.getNodeMask() == 0)
                    return;
                if (dynamic_cast<osgParticle::ParticleSystem*>(&drawable)
                    || dynamic_cast<SceneUtil::RigGeometry*>(&drawable)
                    || dynamic_cast<SceneUtil::MorphGeometry*>(&drawable)
                    || dynamic_cast<SceneUtil::StaticBatchDrawable*>(&drawable)
                    || dynamic_cast<SceneUtil::DynamicRigidBatchDrawable*>(&drawable))
                {
                    hadIneligible = true;
                    return;
                }
                auto* geom = drawable.asGeometry();
                if (!geom || typeid(*geom) != typeid(osg::Geometry) || geom->getUpdateCallback()
                    || geom->getEventCallback() || geom->getCullCallback() || geom->getDrawCallback())
                {
                    hadIneligible = true;
                    return;
                }

                const bool pushedSS = (geom->getStateSet() != nullptr);
                if (pushedSS)
                    ssStack.push_back(geom->getStateSet());

                bool strippedCW = false;
                osg::ref_ptr<const osg::StateSet> effSS = mergeStateSetStack(ssStack, strippedCW);
                if (pushedSS)
                    ssStack.pop_back();

                if (!effSS || !SceneUtil::BatchStateUtil::isEligibleForMultiDrawBatch(effSS.get()))
                {
                    hadIneligible = true;
                    return;
                }

                RawPiece rp;
                rp.geom = geom;
                rp.directParent = groupStack.empty() ? nullptr : groupStack.back();
                rp.localToBase = curMat;
                rp.effectiveSS = std::move(effSS);
                rp.flipWinding = strippedCW;
                pieces.push_back(std::move(rp));
            }
        };

        // Collects eligible non-skinned opaque rigid osg::Geometry leaves attached to Skeleton bones.
        struct ActorRigidCollector : public osg::NodeVisitor
        {
            struct RawPiece
            {
                osg::Geometry* geom = nullptr;
                osg::Node* hideNode = nullptr;
                SceneUtil::MorphGeometry* morphNode = nullptr;
                osg::Group* directParent = nullptr;
                SceneUtil::Bone* bone = nullptr;
                osg::Matrixd localToBone;
                osg::ref_ptr<const osg::StateSet> effectiveSS;
                bool flipWinding = false;
            };

            SceneUtil::Skeleton* skeleton = nullptr;
            bool allowDeadStaticMorph = false;
            std::vector<RawPiece> pieces;
            bool debugLog = false;
            int debugBudget = 0;

            std::vector<const osg::StateSet*> ssStack;
            std::vector<osg::Group*> groupStack;
            SceneUtil::Bone* currentBone = nullptr;
            osg::Matrixd localToBone;

            explicit ActorRigidCollector(SceneUtil::Skeleton* skel, bool allowStaticMorph = false)
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                , skeleton(skel)
                , allowDeadStaticMorph(allowStaticMorph)
            {
                localToBone.makeIdentity();
            }

            void apply(osg::Group& group) override
            {
                if (&group != skeleton)
                {
                    const unsigned int mask = group.getNodeMask();
                    if (mask == 0 || (mask & Mask_Actor) == 0)
                        return;
                    if (isForbiddenBranchNode(group) || group.getCullCallback() || group.getEventCallback()
                        || group.getUpdateCallback())
                        return;
                }
                bool pushedSS = false;
                if (const osg::StateSet* ss = group.getStateSet())
                {
                    if (SceneUtil::BatchStateUtil::hasDynamicCallbacks(ss))
                    {
                        if (&group != skeleton)
                        {
                            if (debugLog && debugBudget-- > 0)
                                Log(Debug::Info) << "  ActorRigid skip GroupSS name='" << group.getName() << "'";
                            return;
                        }
                        // Root Skeleton StateSet may carry a neutral AlphaFader (alpha==1 is already verified).
                    }
                    else
                    {
                        ssStack.push_back(ss);
                        pushedSS = true;
                    }
                }
                groupStack.push_back(&group);
                if (&group == skeleton)
                    skeleton->osg::Group::traverse(*this);
                else
                    traverse(group);
                groupStack.pop_back();
                if (pushedSS)
                    ssStack.pop_back();
            }

            void apply(osg::Transform& xform) override
            {
                const unsigned int mask = xform.getNodeMask();
                if (mask == 0 || (mask & Mask_Actor) == 0)
                    return;
                if (isForbiddenBranchNode(xform) || xform.getCullCallback() || xform.getEventCallback()
                    || xform.getReferenceFrame() != osg::Transform::RELATIVE_RF
                    || xform.getName() == "BrutalNockedArrow")
                    return;

                SceneUtil::Bone* prevBone = currentBone;
                const osg::Matrixd prevMat = localToBone;

                SceneUtil::Bone* matchedBone = nullptr;
                if (auto* mt = xform.asMatrixTransform(); mt && !mt->getName().empty())
                {
                    if (SceneUtil::Bone* b = skeleton->getBone(mt->getName()); b && b->mNode.get() == mt)
                        matchedBone = b;
                }

                if (matchedBone)
                {
                    // Tracked Skeleton bone: Skeleton::updateBoneMatrices() updates its world transform
                    // every frame, so animation UpdateCallbacks on bone MatrixTransforms are expected.
                    currentBone = matchedBone;
                    localToBone.makeIdentity();
                }
                else
                {
                    // Non-bone intermediate Transform: reject if animated/dynamic, or if a non-MatrixTransform
                    // appears above any Skeleton bone (InitBoneCacheVisitor tracks only MatrixTransform paths).
                    if (xform.getUpdateCallback() || (!currentBone && !xform.asMatrixTransform()))
                        return;
                    xform.computeLocalToWorldMatrix(localToBone, this);
                }

                const bool pushedSS = (xform.getStateSet() != nullptr);
                if (pushedSS)
                {
                    if (SceneUtil::BatchStateUtil::hasDynamicCallbacks(xform.getStateSet()))
                    {
                        currentBone = prevBone;
                        localToBone = prevMat;
                        return;
                    }
                    ssStack.push_back(xform.getStateSet());
                }
                groupStack.push_back(&xform);
                traverse(xform);
                groupStack.pop_back();
                if (pushedSS)
                    ssStack.pop_back();

                currentBone = prevBone;
                localToBone = prevMat;
            }

            void apply(osg::Drawable& drawable) override
            {
                const unsigned int mask = drawable.getNodeMask();
                if (mask == 0 || (mask & Mask_Actor) == 0)
                    return;
                // Skip skinned meshes (DynamicSkinBatch), particles, and batch drawables.
                if (dynamic_cast<SceneUtil::RigGeometry*>(&drawable)
                    || dynamic_cast<osgParticle::ParticleSystem*>(&drawable)
                    || dynamic_cast<SceneUtil::StaticBatchDrawable*>(&drawable)
                    || dynamic_cast<SceneUtil::DynamicRigidBatchDrawable*>(&drawable))
                    return;

                // Dead ragdoll heads no longer blink or lip-sync; batch their neutral
                // MorphGeometry source mesh like any other rigid head part (unless they
                // carry surface blood decals).
                if (auto* morph = dynamic_cast<SceneUtil::MorphGeometry*>(&drawable))
                {
                    if (!allowDeadStaticMorph)
                        return;
                    if (const auto* decals = morph->getSurfaceDecals(); decals && decals->patchCount() > 0)
                        return;
                    if (morph->getEventCallback() || morph->getCullCallback() || morph->getDrawCallback())
                        return;
                    osg::Geometry* src = morph->getSourceGeometry().get();
                    if (!src)
                        return;
                    const bool pushedMorphSS = (morph->getStateSet() != nullptr);
                    if (pushedMorphSS)
                        ssStack.push_back(morph->getStateSet());
                    const bool pushedSrcSS = (src->getStateSet() != nullptr);
                    if (pushedSrcSS)
                        ssStack.push_back(src->getStateSet());

                    bool strippedCW = false;
                    osg::ref_ptr<const osg::StateSet> effSS = mergeStateSetStack(ssStack, strippedCW);
                    if (pushedSrcSS)
                        ssStack.pop_back();
                    if (pushedMorphSS)
                        ssStack.pop_back();
                    if (!effSS || !SceneUtil::BatchStateUtil::isEligibleForMultiDrawBatch(effSS.get()))
                        return;

                    RawPiece rp;
                    rp.geom = src;
                    rp.hideNode = morph;
                    rp.morphNode = morph;
                    rp.directParent = groupStack.empty() ? nullptr : groupStack.back();
                    rp.bone = currentBone;
                    rp.localToBone = localToBone;
                    rp.effectiveSS = std::move(effSS);
                    rp.flipWinding = strippedCW;
                    pieces.push_back(std::move(rp));
                    return;
                }

                auto* geom = drawable.asGeometry();
                if (!geom || typeid(*geom) != typeid(osg::Geometry) || geom->getUpdateCallback()
                    || geom->getEventCallback() || geom->getCullCallback() || geom->getDrawCallback())
                    return;

                // Require a valid Bone or skeleton-space static attachment without non-bone animated ancestors.
                const bool pushedSS = (geom->getStateSet() != nullptr);
                if (pushedSS)
                    ssStack.push_back(geom->getStateSet());

                bool strippedCW = false;
                osg::ref_ptr<const osg::StateSet> effSS = mergeStateSetStack(ssStack, strippedCW);
                if (pushedSS)
                    ssStack.pop_back();

                if (!effSS || !SceneUtil::BatchStateUtil::isEligibleForMultiDrawBatch(effSS.get()))
                {
                    if (debugLog && debugBudget-- > 0)
                        Log(Debug::Info) << "  ActorRigid skip DrawableSS geom='" << geom->getName()
                                         << "' effSS=" << (effSS != nullptr);
                    return;
                }

                RawPiece rp;
                rp.geom = geom;
                rp.directParent = groupStack.empty() ? nullptr : groupStack.back();
                rp.bone = currentBone;
                rp.localToBone = localToBone;
                rp.effectiveSS = std::move(effSS);
                rp.flipWinding = strippedCW;
                pieces.push_back(std::move(rp));
            }
        };

        osg::Matrixd computeNodeToWorld(const osg::Node* leaf, const osg::Group* stopRoot)
        {
            // Collect ancestor Transforms (typically 1-2 nodes: PositionAttitudeTransform baseNode)
            // without heap allocation, falling back to heap storage for chains deeper than 16.
            const osg::Transform* stack[16];
            int count = 0;
            const osg::Node* cur = leaf;
            while (cur && cur != stopRoot && count < 16)
            {
                if (const auto* xf = cur->asTransform())
                    stack[count++] = xf;
                cur = cur->getNumParents() > 0 ? cur->getParent(0) : nullptr;
            }
            osg::Matrixd mat;
            mat.makeIdentity();
            if (cur && cur != stopRoot)
            {
                std::vector<const osg::Transform*> overflow(stack, stack + count);
                while (cur && cur != stopRoot)
                {
                    if (const auto* xf = cur->asTransform())
                        overflow.push_back(xf);
                    cur = cur->getNumParents() > 0 ? cur->getParent(0) : nullptr;
                }
                for (auto it = overflow.rbegin(); it != overflow.rend(); ++it)
                    (*it)->computeLocalToWorldMatrix(mat, nullptr);
                return mat;
            }
            for (int i = count - 1; i >= 0; --i)
                stack[i]->computeLocalToWorldMatrix(mat, nullptr);
            return mat;
        }
    }

    DynamicRigidBatcher::DynamicRigidBatcher(
        const osg::ref_ptr<osg::Group>& rootNode, SceneUtil::UnrefQueue& unrefQueue)
        : mSceneRoot(rootNode)
        , mUnrefQueue(unrefQueue)
    {
        mRoot = new osg::Group;
        mRoot->setName("DynamicRigidBatchRoot");
        mRoot->setDataVariance(osg::Object::STATIC);

        mPropRoot = new osg::Group;
        mPropRoot->setName("DynamicRigidBatchProps");
        mPropRoot->setNodeMask(Mask_Object);
        mPropRoot->setDataVariance(osg::Object::STATIC);

        mActorRigidRoot = new osg::Group;
        mActorRigidRoot->setName("DynamicRigidBatchActors");
        mActorRigidRoot->setNodeMask(Mask_Actor);
        mActorRigidRoot->setDataVariance(osg::Object::STATIC);

        mRoot->addChild(mPropRoot);
        mRoot->addChild(mActorRigidRoot);
        if (mSceneRoot)
            mSceneRoot->addChild(mRoot);
    }

    DynamicRigidBatcher::~DynamicRigidBatcher()
    {
        for (auto& [ref, entry] : mPropEntries)
            applyHiddenState(entry, false);
        for (auto& [ref, entry] : mActorEntries)
            applyHiddenState(entry, false);
        mPropEntries.clear();
        mActorEntries.clear();
        mTiles.clear();
        if (mSceneRoot && mRoot)
            mSceneRoot->removeChild(mRoot);
    }

    void DynamicRigidBatcher::applyHiddenState(PropEntry& entry, bool hide)
    {
        if (entry.hiddenActive == hide)
            return;
        if (hide)
        {
            for (HiddenNodeRecord& rec : entry.hiddenNodes)
            {
                if (auto node = rec.node.get())
                {
                    const osg::Node::NodeMask cur = node->getNodeMask();
                    if (cur == 0)
                    {
                        rec.appliedMask = 0;
                        continue; // Never clobber an externally hidden node (NodeMask == 0).
                    }
                    rec.savedMask = cur;
                    rec.appliedMask = applyPickOnlyMask(cur, Mask_ObjectPickOnly);
                    node->setNodeMask(rec.appliedMask);
                }
            }
            entry.hiddenActive = true;
        }
        else
        {
            for (HiddenNodeRecord& rec : entry.hiddenNodes)
            {
                if (auto node = rec.node.get())
                {
                    // Only restore when the node still holds the exact hidden mask we applied,
                    // preserving external disables (0) and external resets (~0u).
                    if (rec.appliedMask != 0 && node->getNodeMask() == rec.appliedMask)
                        node->setNodeMask(rec.savedMask);
                }
                rec.appliedMask = 0;
            }
            entry.hiddenActive = false;
        }
    }

    void DynamicRigidBatcher::applyHiddenState(ActorEntry& entry, bool hide)
    {
        if (entry.hiddenActive == hide)
            return;
        if (hide)
        {
            for (HiddenNodeRecord& rec : entry.hiddenNodes)
            {
                if (auto node = rec.node.get())
                {
                    const osg::Node::NodeMask cur = node->getNodeMask();
                    if (cur == 0)
                    {
                        rec.appliedMask = 0;
                        continue; // Never clobber an externally hidden node (NodeMask == 0).
                    }
                    rec.savedMask = cur;
                    rec.appliedMask = applyPickOnlyMask(cur, Mask_ActorPickOnly);
                    node->setNodeMask(rec.appliedMask);
                }
            }
            entry.hiddenActive = true;
        }
        else
        {
            for (HiddenNodeRecord& rec : entry.hiddenNodes)
            {
                if (auto node = rec.node.get())
                {
                    if (rec.appliedMask != 0 && node->getNodeMask() == rec.appliedMask)
                        node->setNodeMask(rec.savedMask);
                }
                rec.appliedMask = 0;
            }
            entry.hiddenActive = false;
        }
        if (auto skel = entry.skeleton.get())
            skel->bumpCullCacheVersion();
    }

    std::shared_ptr<const DynamicRigidBatcher::ProtoGeometry> DynamicRigidBatcher::getOrBuildProto(
        const osg::Geometry& geom, const osg::Matrixd& localMatrix,
        const osg::ref_ptr<const osg::StateSet>& effectiveSS, bool flipWinding)
    {
        const auto layout = SceneUtil::BatchGeometry::inspect(geom);
        if (!layout || layout->positions->size() > kMaxVertsPerPrototype)
            return nullptr;

        const auto [verts, norms, colArr, tangArr, uvMask] = *layout;
        const std::size_t n = verts->size();
        const bool hasColors = colArr != nullptr;
        const bool hasTangents = tangArr != nullptr;

        const std::string subKey = SceneUtil::BatchStateUtil::buildSubBatchKey(effectiveSS.get());
        const std::string partKey = SceneUtil::BatchStateUtil::buildPartitionKey(
            effectiveSS.get(), norms != nullptr, hasTangents, hasColors, uvMask, 0u);

        // Deduplicate identical prototypes across cloned NIF instances (which share vertex/index arrays).
        std::string protoKey;
        protoKey.reserve(224 + subKey.size());
        appendBytes(protoKey, geom.getVertexArray());
        appendBytes(protoKey, geom.getNormalArray());
        appendBytes(protoKey, geom.getColorArray());
        for (unsigned int u = 0; u < 4; ++u)
            appendBytes(protoKey, geom.getNumTexCoordArrays() > u ? geom.getTexCoordArray(u) : static_cast<const osg::Array*>(nullptr));
        appendBytes(protoKey, geom.getNumTexCoordArrays() > 7 ? geom.getTexCoordArray(7) : static_cast<const osg::Array*>(nullptr));
        const unsigned int numPrims = geom.getNumPrimitiveSets();
        appendBytes(protoKey, numPrims);
        for (unsigned int pi = 0; pi < numPrims; ++pi)
            appendBytes(protoKey, geom.getPrimitiveSet(pi));
        appendBytes(protoKey, static_cast<std::uint8_t>(flipWinding ? 1 : 0));
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                appendBytes(protoKey, static_cast<float>(localMatrix(r, c)));
        appendBytes(protoKey, static_cast<std::uint32_t>(partKey.size()));
        protoKey.append(partKey);
        appendBytes(protoKey, static_cast<std::uint32_t>(subKey.size()));
        protoKey.append(subKey);

        std::vector<const osg::Object*> sourcePtrs;
        sourcePtrs.reserve(8 + numPrims);
        collectProtoSourceObjects(geom, sourcePtrs);

        if (auto it = mProtoCache.find(protoKey); it != mProtoCache.end())
        {
            if (auto cached = it->second.lock())
            {
                bool valid = cached->sourceObjects.size() == sourcePtrs.size();
                for (std::size_t i = 0; valid && i < sourcePtrs.size(); ++i)
                {
                    osg::ref_ptr<const osg::Object> locked;
                    valid = cached->sourceObjects[i].lock(locked) && locked.get() == sourcePtrs[i];
                }
                if (valid)
                    return cached;
            }
            mProtoCache.erase(it);
        }

        auto proto = std::make_shared<ProtoGeometry>();
        if (!layout->extractTriangles(geom, flipWinding, proto->indices))
            return nullptr;

        proto->protoKey = protoKey;
        proto->partitionKey = partKey;
        proto->subBatchKey = subKey;
        proto->stateSet = effectiveSS;
        proto->sourceObjects.reserve(sourcePtrs.size());
        for (const osg::Object* obj : sourcePtrs)
            proto->sourceObjects.emplace_back(obj);
        proto->uvMask = uvMask;

        proto->positions.resize(n);
        proto->localBounds.init();
        for (std::size_t i = 0; i < n; ++i)
        {
            const osg::Vec3d tp = osg::Vec3d((*verts)[i]) * localMatrix;
            const osg::Vec3f pf(static_cast<float>(tp.x()), static_cast<float>(tp.y()), static_cast<float>(tp.z()));
            proto->positions[i] = pf;
            proto->localBounds.expandBy(pf);
        }

        osg::Matrixd invMat;
        const bool hasInv = invMat.invert(localMatrix);
        const auto transformNormal = [&](const osg::Vec3f& v) -> osg::Vec3f {
            if (!hasInv)
                return v;
            osg::Vec3f r(
                static_cast<float>(invMat(0, 0) * v.x() + invMat(0, 1) * v.y() + invMat(0, 2) * v.z()),
                static_cast<float>(invMat(1, 0) * v.x() + invMat(1, 1) * v.y() + invMat(1, 2) * v.z()),
                static_cast<float>(invMat(2, 0) * v.x() + invMat(2, 1) * v.y() + invMat(2, 2) * v.z()));
            const float len = r.length();
            return len > 1e-6f ? r / len : osg::Vec3f(0.f, 0.f, 1.f);
        };

        if (norms)
        {
            if (norms->getBinding() == osg::Array::BIND_PER_VERTEX)
            {
                proto->normals.resize(n);
                for (std::size_t i = 0; i < n; ++i)
                    proto->normals[i] = transformNormal((*norms)[i]);
            }
            else
            {
                proto->normals.assign(n, transformNormal((*norms)[0]));
            }
        }

        if (hasTangents && tangArr)
        {
            const auto transformTangent = [&](const osg::Vec3f& v) -> osg::Vec3f {
                osg::Vec3f r(
                    static_cast<float>(v.x() * localMatrix(0, 0) + v.y() * localMatrix(1, 0) + v.z() * localMatrix(2, 0)),
                    static_cast<float>(v.x() * localMatrix(0, 1) + v.y() * localMatrix(1, 1) + v.z() * localMatrix(2, 1)),
                    static_cast<float>(v.x() * localMatrix(0, 2) + v.y() * localMatrix(1, 2) + v.z() * localMatrix(2, 2)));
                const float len = r.length();
                return len > 1e-6f ? r / len : osg::Vec3f(1.f, 0.f, 0.f);
            };
            const float handedSign = SceneUtil::BatchStateUtil::matrixDet3x3(localMatrix) < 0.0 ? -1.f : 1.f;
            proto->tangents.resize(n);
            for (std::size_t i = 0; i < n; ++i)
            {
                const osg::Vec4f& t = (*tangArr)[i];
                const osg::Vec3f tv = transformTangent(osg::Vec3f(t.x(), t.y(), t.z()));
                proto->tangents[i] = osg::Vec4f(tv.x(), tv.y(), tv.z(), t.w() * handedSign);
            }
        }

        if (hasColors && colArr)
        {
            if (const auto* c4 = dynamic_cast<const osg::Vec4Array*>(colArr))
            {
                if (c4->getBinding() == osg::Array::BIND_PER_VERTEX)
                    proto->colors.assign(c4->begin(), c4->end());
                else
                    proto->colors.assign(n, (*c4)[0]);
            }
            else if (const auto* c3 = dynamic_cast<const osg::Vec3Array*>(colArr))
            {
                if (c3->getBinding() == osg::Array::BIND_PER_VERTEX)
                {
                    proto->colors.resize(n);
                    for (std::size_t i = 0; i < n; ++i)
                        proto->colors[i] = osg::Vec4f((*c3)[i], 1.f);
                }
                else
                {
                    proto->colors.assign(n, osg::Vec4f((*c3)[0], 1.f));
                }
            }
        }

        for (unsigned int u = 0; u < 4; ++u)
        {
            if ((uvMask & (1u << u)) == 0)
                continue;
            const auto* uv2 = static_cast<const osg::Vec2Array*>(geom.getTexCoordArray(u));
            proto->uvs[u].assign(uv2->begin(), uv2->end());
        }

        mProtoCache[protoKey] = proto;
        return proto;
    }

    bool DynamicRigidBatcher::collectPropEntry(PropEntry& entry)
    {
        auto base = entry.baseNode.get();
        auto anim = entry.animation.get();
        if (!base || !anim)
            return false;

        osg::Group* objRoot = anim->getObjectRoot();
        if (!objRoot)
            return false;

        PropCollector collector(base, objRoot);
        base->accept(collector);

        entry.pieces.clear();
        entry.hiddenNodes.clear();
        entry.watchedGroups.clear();
        entry.baseStateSet = base->getStateSet();
        entry.fullNodeHidden = false;

        if (collector.pieces.empty())
            return false;

        entry.watchedGroups.reserve(collector.visitedGroups.size());
        for (const auto& [grp, count] : collector.visitedGroups)
            entry.watchedGroups.push_back(WatchedGroup{ grp, count, grp->getStateSet() });

        bool allPiecesBuilt = !collector.hadIneligible;
        std::vector<osg::Geometry*> batchedGeoms;
        batchedGeoms.reserve(collector.pieces.size());

        for (const auto& rp : collector.pieces)
        {
            auto proto = getOrBuildProto(*rp.geom, rp.localToBase, rp.effectiveSS, rp.flipWinding);
            if (!proto)
            {
                allPiecesBuilt = false;
                continue;
            }
            entry.pieces.push_back(PropPiece{ std::move(proto), rp.geom, rp.directParent, rp.geom->getStateSet() });
            batchedGeoms.push_back(rp.geom);
        }

        if (entry.pieces.empty())
            return false;

        if (allPiecesBuilt)
        {
            entry.fullNodeHidden = true;
            entry.hiddenNodes.push_back(HiddenNodeRecord{ base, base->getNodeMask() });
        }
        else
        {
            entry.fullNodeHidden = false;
            entry.hiddenNodes.reserve(batchedGeoms.size());
            std::vector<PropPiece> safePieces;
            safePieces.reserve(entry.pieces.size());
            for (std::size_t i = 0; i < entry.pieces.size(); ++i)
            {
                osg::Geometry* g = batchedGeoms[i];
                osg::Node* hideTarget = nullptr;
                if (g->getNumParents() == 1)
                    hideTarget = g;
                else if (g->getNumParents() > 1)
                {
                    // Never mutate NodeMask on a shared Geometry; find a unique single-child parent under baseNode.
                    for (unsigned int pi = 0; pi < g->getNumParents(); ++pi)
                    {
                        osg::Group* p = g->getParent(pi);
                        if (p && p != base && p->getNumParents() == 1 && p->getNumChildren() == 1)
                        {
                            // Verify p belongs to this prop's baseNode subtree.
                            const osg::Node* cur = p;
                            while (cur && cur != base && cur->getNumParents() == 1)
                                cur = cur->getParent(0);
                            if (cur == base)
                            {
                                hideTarget = p;
                                break;
                            }
                        }
                    }
                }
                if (hideTarget)
                {
                    safePieces.push_back(std::move(entry.pieces[i]));
                    entry.hiddenNodes.push_back(HiddenNodeRecord{ hideTarget, hideTarget->getNodeMask() });
                }
            }
            entry.pieces = std::move(safePieces);
            if (entry.pieces.empty())
                return false;
        }

        return true;
    }

    bool DynamicRigidBatcher::collectActorEntry(ActorEntry& entry)
    {
        auto base = entry.baseNode.get();
        auto actor = entry.animation.get();
        auto skel = entry.skeleton.get();
        if (!base || !actor || !skel)
            return false;

        entry.pieces.clear();
        entry.hiddenNodes.clear();
        entry.watchedAncestors.clear();
        entry.structureVersion = skel->getStructureVersion();

        if (actor->hasDetachedVisibility() || actor->isHeadSevered() || actor->isTorsoSevered()
            || actor->getSeveredLimbsMask() != 0)
            return false;
        if (actor->getAlpha() < 0.999f || actor->hasGlowUpdater())
            return false;

        const MWWorld::Ptr actorPtr = actor->getPtr();
        const bool isDeadActor = !actorPtr.isEmpty() && actorPtr.getClass().isActor()
            && actorPtr.getClass().getCreatureStats(actorPtr).isDead();
        entry.collectedAsDead = isDeadActor;

        ActorRigidCollector collector(skel, isDeadActor);
        skel->accept(collector);

        if (collector.pieces.empty())
            return false;

        struct BuiltPiece
        {
            const ActorRigidCollector::RawPiece* raw = nullptr;
            std::shared_ptr<const ProtoGeometry> proto;
        };
        std::vector<BuiltPiece> builtPieces;
        builtPieces.reserve(collector.pieces.size());
        std::unordered_map<osg::Group*, std::size_t> batchedCountByParent;
        for (const auto& rp : collector.pieces)
        {
            auto proto = getOrBuildProto(*rp.geom, rp.localToBone, rp.effectiveSS, rp.flipWinding);
            if (!proto)
                continue;
            if (rp.directParent)
                ++batchedCountByParent[rp.directParent];
            builtPieces.push_back(BuiltPiece{ &rp, std::move(proto) });
        }

        if (builtPieces.empty())
            return false;

        entry.pieces.reserve(builtPieces.size());
        entry.hiddenNodes.reserve(builtPieces.size());

        std::unordered_map<osg::Node*, bool> hiddenAdded;
        std::unordered_set<osg::Node*> ancestorSeen;
        for (auto& bp : builtPieces)
        {
            const auto& rp = *bp.raw;
            osg::Node* leafNode = rp.hideNode ? rp.hideNode : static_cast<osg::Node*>(rp.geom);
            osg::Node* hideTarget = nullptr;
            if (leafNode->getNumParents() == 1)
            {
                hideTarget = leafNode;
            }
            else if (rp.directParent && rp.directParent != skel
                && rp.directParent->getNumParents() == 1
                && batchedCountByParent[rp.directParent] == rp.directParent->getNumChildren())
            {
                hideTarget = rp.directParent;
            }
            if (!hideTarget)
                continue;

            entry.pieces.push_back(ActorPiece{ std::move(bp.proto), rp.bone, rp.geom, rp.directParent, rp.morphNode,
                rp.geom ? rp.geom->getStateSet() : nullptr, rp.morphNode ? rp.morphNode->getStateSet() : nullptr });
            if (hiddenAdded.emplace(hideTarget, true).second)
                entry.hiddenNodes.push_back(HiddenNodeRecord{ hideTarget, hideTarget->getNodeMask() });

            // Record each unique ancestor between directParent and skel once per actor
            // so gatherActors() catches runtime mask/StateSet/callback mutations without per-piece walks.
            osg::Node* cur = rp.directParent;
            for (int depth = 0; cur && cur != skel && depth < 32; ++depth)
            {
                if (!ancestorSeen.insert(cur).second)
                    break;
                bool isBone = false;
                if (auto* xf = cur->asTransform())
                {
                    if (auto* mt = xf->asMatrixTransform(); mt && !mt->getName().empty())
                    {
                        if (SceneUtil::Bone* b = skel->getBone(mt->getName()); b && b->mNode.get() == mt)
                            isBone = true;
                    }
                }
                entry.watchedAncestors.push_back(WatchedAncestor{ cur, cur->getStateSet(), isBone });
                cur = cur->getNumParents() == 1 ? cur->getParent(0) : nullptr;
            }
        }

        return !entry.pieces.empty();
    }

    bool DynamicRigidBatcher::registerProp(const MWWorld::Ptr& ptr, ObjectAnimation* anim)
    {
        if (ptr.isEmpty() || !ptr.isInCell() || !ptr.getRefData().isEnabled() || !anim)
            return false;
        if (mPropEntries.contains(ptr.mRef))
            return true;

        const unsigned int type = ptr.getType();
        if (type == ESM::REC_LIGH || type == ESM::REC_LIGH4 || type == ESM::REC_DOOR || type == ESM::REC_ACTI
            || type == ESM::REC_STAT || type == ESM::REC_NPC_ || type == ESM::REC_NPC_4 || type == ESM::REC_CREA)
            return false;

        if (anim->hasAnimSources() || anim->hasGlowUpdater() || anim->canBeHarvested())
            return false;
        if (!ptr.getClass().getEnchantment(ptr).empty())
            return false;
        if (!ptr.getRefData().getAnimationState().mShieldProjectiles.empty())
            return false;

        auto* baseNode = ptr.getRefData().getBaseNode();
        if (!baseNode || (baseNode->getNodeMask() & Mask_Object) == 0)
            return false;
        const osg::Vec3f sc = baseNode->getScale();
        if (sc.x() * sc.y() * sc.z() <= 0.f)
            return false;

        PropEntry entry;
        entry.ref = ptr.mRef;
        entry.cell = ptr.getCell();
        entry.baseNode = baseNode;
        entry.animation = anim;
        entry.corpseBatched = anim->isBakedInCorpseBatch();

        if (!collectPropEntry(entry))
            return false;

        auto [it, inserted] = mPropEntries.emplace(ptr.mRef, std::move(entry));
        if (inserted && !it->second.corpseBatched)
            applyHiddenState(it->second, true);
        return inserted;
    }

    bool DynamicRigidBatcher::registerActor(const MWWorld::Ptr& ptr, ActorAnimation* anim)
    {
        if (ptr.isEmpty() || !ptr.isInCell() || !anim)
            return false;
        if (ptr == MWMechanics::getPlayer())
            return false;
        if (ptr.getType() == ESM::REC_NPC_4)
            return false;
        if (mActorEntries.contains(ptr.mRef))
            return true;

        auto* baseNode = ptr.getRefData().getBaseNode();
        if (!baseNode || (baseNode->getNodeMask() & (Mask_Player | Mask_FirstPerson | Mask_PlayerShadow)) != 0)
            return false;

        SceneUtil::Skeleton* skel = anim->getSkeleton();
        if (!skel)
            return false;

        ActorEntry entry;
        entry.ref = ptr.mRef;
        entry.cell = ptr.getCell();
        entry.baseNode = baseNode;
        entry.animation = anim;
        entry.skeleton = skel;
        entry.corpseBatched = anim->isBakedInCorpseBatch();

        collectActorEntry(entry);

        auto [it, inserted] = mActorEntries.emplace(ptr.mRef, std::move(entry));
        if (inserted && !it->second.corpseBatched && !it->second.pieces.empty())
            applyHiddenState(it->second, true);
        return inserted;
    }

    void DynamicRigidBatcher::unregister(const MWWorld::LiveCellRefBase* ref)
    {
        if (auto it = mPropEntries.find(ref); it != mPropEntries.end())
        {
            applyHiddenState(it->second, false);
            mPropEntries.erase(it);
        }
        if (auto it = mActorEntries.find(ref); it != mActorEntries.end())
        {
            applyHiddenState(it->second, false);
            mActorEntries.erase(it);
        }
    }

    void DynamicRigidBatcher::removeCell(const MWWorld::CellStore* cell)
    {
        for (auto it = mPropEntries.begin(); it != mPropEntries.end();)
        {
            if (it->second.cell == cell)
            {
                applyHiddenState(it->second, false);
                it = mPropEntries.erase(it);
            }
            else
                ++it;
        }
        for (auto it = mActorEntries.begin(); it != mActorEntries.end();)
        {
            if (it->second.cell == cell)
            {
                applyHiddenState(it->second, false);
                it = mActorEntries.erase(it);
            }
            else
                ++it;
        }
        // After a full unload the drawables still hold the previous frame's world
        // bounds. The interior map traverses the scene before update() publishes
        // the new frame and restores the root mask. Keep shared tiles visible
        // during partial exterior grid changes.
        if (mPropEntries.empty() && mActorEntries.empty())
            mRoot->setNodeMask(0);
        std::erase_if(mProtoCache, [](const auto& kv) { return kv.second.expired(); });
    }

    void DynamicRigidBatcher::updatePtr(const MWWorld::LiveCellRefBase* oldRef, const MWWorld::Ptr& cur)
    {
        if (auto it = mPropEntries.find(oldRef); it != mPropEntries.end())
        {
            PropEntry entry = std::move(it->second);
            mPropEntries.erase(it);
            entry.ref = cur.mRef;
            entry.cell = cur.getCell();
            mPropEntries.emplace(cur.mRef, std::move(entry));
        }
        if (auto it = mActorEntries.find(oldRef); it != mActorEntries.end())
        {
            ActorEntry entry = std::move(it->second);
            mActorEntries.erase(it);
            entry.ref = cur.mRef;
            entry.cell = cur.getCell();
            mActorEntries.emplace(cur.mRef, std::move(entry));
        }
    }

    void DynamicRigidBatcher::setCorpseBatched(const MWWorld::LiveCellRefBase* ref, bool batched)
    {
        if (auto it = mPropEntries.find(ref); it != mPropEntries.end())
        {
            it->second.corpseBatched = batched;
            if (batched)
                applyHiddenState(it->second, false);
        }
        if (auto it = mActorEntries.find(ref); it != mActorEntries.end())
        {
            it->second.corpseBatched = batched;
            if (batched)
                applyHiddenState(it->second, false);
        }
    }

    DynamicRigidBatcher::SpatialTile& DynamicRigidBatcher::getOrCreateTile(const TileKey& key)
    {
        if (auto it = mTiles.find(key); it != mTiles.end())
            return it->second;

        SpatialTile tile;
        tile.group = new osg::Group;
        tile.group->setName(key.kind == Kind::Prop ? "DynamicRigidPropTile" : "DynamicRigidActorTile");
        tile.group->setNodeMask(key.kind == Kind::Prop ? Mask_Object : Mask_Actor);
        tile.group->addCullCallback(new SceneUtil::LightListCallback);
        tile.group->setDataVariance(osg::Object::STATIC);

        if (key.kind == Kind::Prop)
            mPropRoot->addChild(tile.group);
        else
            mActorRigidRoot->addChild(tile.group);

        return mTiles.emplace(key, std::move(tile)).first->second;
    }

    std::uint32_t DynamicRigidBatcher::ensurePrototypeInPartition(SpatialTile& tile, Kind kind,
        const std::shared_ptr<const ProtoGeometry>& proto, PartitionBucket*& outPart)
    {
        auto [pit, inserted] = tile.partitions.try_emplace(proto->partitionKey);
        PartitionBucket& part = pit->second;
        if (inserted)
        {
            part.drawable = new SceneUtil::DynamicRigidBatchDrawable(
                nullptr, kind == Kind::Prop ? Mask_Object : Mask_Actor);
            tile.group->addChild(part.drawable);
            part.snapshotDirty = true;
        }
        outPart = &part;

        if (auto it = part.protoIndexByKey.find(proto->protoKey); it != part.protoIndexByKey.end())
        {
            const std::uint32_t existingIdx = it->second;
            const auto& existing = part.protos[existingIdx];
            if (existing.get() == proto.get())
                return existingIdx;
            // Guard against pointer-ABA reuse: validate that the existing prototype's source
            // arrays/primitive sets are still alive and identical; otherwise replace the slot.
            bool alive = existing && existing->sourceObjects.size() == proto->sourceObjects.size();
            for (std::size_t i = 0; alive && i < existing->sourceObjects.size(); ++i)
            {
                osg::ref_ptr<const osg::Object> a, b;
                alive = existing->sourceObjects[i].lock(a) && proto->sourceObjects[i].lock(b) && a.get() == b.get();
            }
            if (alive)
                return existingIdx;
            const std::size_t oldVerts = existing ? existing->positions.size() : 0;
            if (part.totalVertices - oldVerts + proto->positions.size() > kMaxVertsPerPartition)
                return UINT32_MAX;
            part.totalVertices = part.totalVertices - oldVerts + proto->positions.size();
            part.protos[existingIdx] = proto;
            part.snapshotDirty = true;
            return existingIdx;
        }

        if (part.totalVertices + proto->positions.size() > kMaxVertsPerPartition)
            return UINT32_MAX;

        const std::uint32_t idx = static_cast<std::uint32_t>(part.protos.size());
        part.protos.push_back(proto);
        part.protoIndexByKey.emplace(proto->protoKey, idx);
        part.totalVertices += proto->positions.size();
        part.snapshotDirty = true;
        return idx;
    }

    void DynamicRigidBatcher::rebuildPartitionSnapshot(PartitionBucket& part)
    {
        part.snapshotDirty = false;
        if (part.protos.empty())
        {
            part.snapshot.reset();
            return;
        }

        // Group unique sub-batches (textures + material uniforms) across all prototypes in this partition.
        struct SubGroup
        {
            osg::ref_ptr<const osg::StateSet> sampleSS;
            std::uint32_t subBatchIndex = 0;
        };
        std::unordered_map<std::string, SubGroup> subMap;
        std::vector<const osg::StateSet*> subStateSets;
        std::vector<std::uint32_t> protoSubBatch(part.protos.size(), 0);

        for (std::size_t i = 0; i < part.protos.size(); ++i)
        {
            const ProtoGeometry& p = *part.protos[i];
            auto [it, ins] = subMap.try_emplace(p.subBatchKey);
            if (ins)
            {
                it->second.sampleSS = p.stateSet;
                it->second.subBatchIndex = static_cast<std::uint32_t>(subStateSets.size());
                subStateSets.push_back(p.stateSet.get());
            }
            protoSubBatch[i] = it->second.subBatchIndex;
        }

        const ProtoGeometry& sample = *part.protos.front();
        const bool hasNormals = !sample.normals.empty();
        const bool hasTangents = !sample.tangents.empty();
        const bool hasColors = !sample.colors.empty();
        const std::uint8_t uvMask = sample.uvMask;

        auto partState = SceneUtil::BatchStateUtil::buildPartitionStateSet(sample.stateSet.get(), subStateSets);
        if (osg::ref_ptr<const osg::StateSet> prevSS = part.drawable->getStateSet())
            mDeferredDrops[mDeferredDropSlot].push_back(std::move(prevSS));
        part.drawable->setStateSet(partState.partitionStateSet.get());

        auto snap = std::make_shared<SceneUtil::DynamicRigidBatchDrawable::Snapshot>();
        snap->usedTexUnitMask = partState.usedTexUnitMask;
        snap->hasAlphaTest = partState.hasAlphaTest;
        snap->samplerNameIDs = partState.samplerNameIDs;
        snap->baseUniforms = std::move(partState.baseUniforms);

        // Deduplicate material uniform sets across sub-batches.
        SceneUtil::BatchStateUtil::MaterialTable materials(partState, snap->materials);
        snap->subBatches.resize(subStateSets.size());
        for (std::size_t si = 0; si < subStateSets.size(); ++si)
        {
            const osg::StateSet* ss = subStateSets[si];
            SceneUtil::DynamicRigidBatchDrawable::SubBatchInfo& info = snap->subBatches[si];

            info.materialIndex = materials.prepare(*ss, info.textures, info.texUnitMask);
        }

        std::size_t totalVerts = 0;
        std::size_t totalIndices = 0;
        for (const auto& p : part.protos)
        {
            totalVerts += p->positions.size();
            totalIndices += p->indices.size();
        }

        snap->vbo = new osg::VertexBufferObject;
        snap->vbo->setUsage(GL_STATIC_DRAW_ARB);
        snap->ebo = new osg::ElementBufferObject;
        snap->ebo->setUsage(GL_STATIC_DRAW_ARB);

        snap->positions = new osg::Vec3Array;
        snap->positions->reserve(totalVerts);
        snap->positions->setBufferObject(snap->vbo.get());

        if (hasNormals)
        {
            snap->normals = new osg::Vec3Array;
            snap->normals->reserve(totalVerts);
            snap->normals->setBinding(osg::Array::BIND_PER_VERTEX);
            snap->normals->setBufferObject(snap->vbo.get());
        }
        if (hasTangents)
        {
            snap->tangents = new osg::Vec4Array;
            snap->tangents->reserve(totalVerts);
            snap->tangents->setBufferObject(snap->vbo.get());
        }
        if (hasColors)
        {
            snap->colors = new osg::Vec4Array;
            snap->colors->reserve(totalVerts);
            snap->colors->setBinding(osg::Array::BIND_PER_VERTEX);
            snap->colors->setBufferObject(snap->vbo.get());
        }
        for (unsigned int u = 0; u < 4; ++u)
        {
            if (uvMask & (1u << u))
            {
                snap->uvs[u] = new osg::Vec2Array;
                snap->uvs[u]->reserve(totalVerts);
                snap->uvs[u]->setBufferObject(snap->vbo.get());
            }
        }

        snap->indices = new osg::DrawElementsUInt(GL_TRIANGLES);
        snap->indices->reserve(totalIndices);
        snap->indices->setBufferObject(snap->ebo.get());

        snap->prototypes.resize(part.protos.size());

        std::uint32_t baseVert = 0;
        for (std::size_t i = 0; i < part.protos.size(); ++i)
        {
            const ProtoGeometry& p = *part.protos[i];
            const std::uint32_t idxStart = static_cast<std::uint32_t>(snap->indices->size());

            snap->positions->insert(snap->positions->end(), p.positions.begin(), p.positions.end());
            if (snap->normals)
                snap->normals->insert(snap->normals->end(), p.normals.begin(), p.normals.end());
            if (snap->tangents)
                snap->tangents->insert(snap->tangents->end(), p.tangents.begin(), p.tangents.end());
            if (snap->colors)
                snap->colors->insert(snap->colors->end(), p.colors.begin(), p.colors.end());
            for (unsigned int u = 0; u < 4; ++u)
                if (snap->uvs[u])
                    snap->uvs[u]->insert(snap->uvs[u]->end(), p.uvs[u].begin(), p.uvs[u].end());

            for (std::uint32_t idx : p.indices)
                snap->indices->push_back(baseVert + idx);

            SceneUtil::DynamicRigidBatchDrawable::PrototypeSlice& slice = snap->prototypes[i];
            slice.indexOffset = idxStart;
            slice.indexCount = static_cast<std::uint32_t>(p.indices.size());
            slice.subBatchIndex = protoSubBatch[i];
            slice.localBounds = p.localBounds;

            baseVert += static_cast<std::uint32_t>(p.positions.size());
        }

        part.snapshot = std::move(snap);
    }

    osg::BoundingBoxf DynamicRigidBatcher::prepareInstances(
        const PartitionBucket& part, SceneUtil::DynamicRigidBatchDrawable::FrameSlot& slot)
    {
        const auto& snap = *part.snapshot;
        const auto numSubs = snap.subBatches.size();
        slot.merged = SceneUtil::DynamicRigidBatchDrawable::MergedStreamBinding{};

        // Counting-sort instances by subBatchIndex in O(N + S) using reusable scratch buffers.
        mScratchCounts.assign(numSubs, 0);
        for (const PendingInstance& pi : part.pending)
        {
            const std::uint32_t sb = snap.prototypes[pi.protoIndex].subBatchIndex;
            ++mScratchCounts[sb];
        }

        auto& ranges = slot.subRanges;
        ranges.clear();
        if (ranges.capacity() < numSubs)
            ranges.reserve(numSubs);
        mScratchCursor.assign(numSubs, 0);
        mScratchRangeSlot.assign(numSubs, UINT32_MAX);
        std::uint32_t running = 0;
        for (std::size_t si = 0; si < numSubs; ++si)
        {
            if (mScratchCounts[si] == 0)
                continue;
            SceneUtil::DynamicRigidBatchDrawable::SubBatchRange r;
            r.subBatchIndex = static_cast<std::uint32_t>(si);
            r.firstItem = running;
            r.itemCount = mScratchCounts[si];
            r.bounds.init();
            mScratchRangeSlot[si] = static_cast<std::uint32_t>(ranges.size());
            ranges.push_back(r);
            mScratchCursor[si] = running;
            running += mScratchCounts[si];
        }

        auto& items = slot.items;
        items.resize(running);
        osg::BoundingBoxf totalBounds;
        totalBounds.init();

        for (const PendingInstance& pi : part.pending)
        {
            const auto& slice = snap.prototypes[pi.protoIndex];
            const std::uint32_t sb = slice.subBatchIndex;
            const std::uint32_t dst = mScratchCursor[sb]++;
            SceneUtil::DynamicRigidBatchDrawable::DrawItem& di = items[dst];
            di.indexOffset = slice.indexOffset;
            di.indexCount = slice.indexCount;
            di.worldMatrix = pi.worldMatrix;
            di.worldBounds = pi.worldBounds;

            ranges[mScratchRangeSlot[sb]].bounds.expandBy(pi.worldBounds);
            totalBounds.expandBy(pi.worldBounds);
        }

        return totalBounds;
    }

    void DynamicRigidBatcher::gatherProps()
    {
        for (auto it = mPropEntries.begin(); it != mPropEntries.end();)
        {
            PropEntry& entry = it->second;
            auto base = entry.baseNode.get();
            auto anim = entry.animation.get();
            if (!base || !anim)
            {
                it = mPropEntries.erase(it);
                continue;
            }
            ++it;

            if (entry.corpseBatched || anim->isBakedInCorpseBatch())
            {
                if (entry.hiddenActive)
                    applyHiddenState(entry, false);
                continue;
            }

            // If externally hidden (NodeMask == 0) or glowing/fading, skip emitting.
            const osg::Node::NodeMask curMask = base->getNodeMask();
            if (curMask == 0)
            {
                if (entry.hiddenActive)
                    applyHiddenState(entry, false);
                continue;
            }
            if (anim->hasGlowUpdater() || anim->getAlpha() < 0.999f)
            {
                applyHiddenState(entry, false);
                entry.needsRecollect = true;
                continue;
            }

            // Re-validate prop subtree mutations (child mask changes, detached/replaced
            // children, dynamic StateSet/attribute/uniform/texture callbacks, or rigid blood decals).
            if (!entry.pieces.empty() || entry.needsRecollect)
            {
                osg::Group* objRoot = anim->getObjectRoot();
                bool dirty = entry.needsRecollect || stateSetChangedOrDynamic(base->getStateSet(), entry.baseStateSet);
                if (!dirty)
                {
                    for (const HiddenNodeRecord& rec : entry.hiddenNodes)
                    {
                        auto* n = rec.node.get();
                        if (!n || n->getNumParents() == 0 || n->getNodeMask() == 0
                            || (entry.hiddenActive && rec.appliedMask != 0 && n->getNodeMask() != rec.appliedMask))
                        {
                            dirty = true;
                            break;
                        }
                    }
                }
                if (!dirty)
                {
                    for (const WatchedGroup& wg : entry.watchedGroups)
                    {
                        auto* grp = wg.group.get();
                        if (!grp || grp->getNumChildren() != wg.numChildren
                            || stateSetChangedOrDynamic(grp->getStateSet(), wg.stateSet))
                        {
                            dirty = true;
                            break;
                        }
                        if (grp != base
                            && (grp->getNodeMask() == 0 || grp->getUpdateCallback() || grp->getEventCallback()
                                || (grp->getCullCallback()
                                    && !(grp == objRoot && isHarmlessRootCullCallback(grp->getCullCallback())))))
                        {
                            dirty = true;
                            break;
                        }
                    }
                }
                if (!dirty)
                {
                    for (const PropPiece& piece : entry.pieces)
                    {
                        auto* geom = piece.sourceGeom.get();
                        auto* parent = piece.directParent.get();
                        if (!geom || geom->getNumParents() == 0 || geom->getNodeMask() == 0
                            || isRigidBloodSurface(geom)
                            || stateSetChangedOrDynamic(geom->getStateSet(), piece.stateSet)
                            || hasDynamicDrawableCallbacks(*geom)
                            || (parent
                                && (geom->getNumParents() == 1 ? (geom->getParent(0) != parent)
                                                               : !parent->containsNode(geom))))
                        {
                            dirty = true;
                            break;
                        }
                    }
                }
                if (dirty)
                {
                    applyHiddenState(entry, false);
                    entry.needsRecollect = false;
                    collectPropEntry(entry);
                }
            }
            if (entry.pieces.empty())
                continue;
            osg::Matrixd worldMat;
            worldMat.makeIdentity();
            if (const auto* xf = base->asTransform())
                xf->computeLocalToWorldMatrix(worldMat, nullptr);

            // Safety check against runtime negative scale.
            if (SceneUtil::BatchStateUtil::matrixDet3x3(worldMat) <= 0.0)
            {
                applyHiddenState(entry, false);
                continue;
            }

            const osg::Vec3d worldPos = worldMat.getTrans();
            const TileKey tk{
                Kind::Prop,
                static_cast<std::int32_t>(std::floor((worldPos.x() + 0.5 * kTileSizeXY) / kTileSizeXY)),
                static_cast<std::int32_t>(std::floor((worldPos.y() + 0.5 * kTileSizeXY) / kTileSizeXY)),
                static_cast<std::int32_t>(std::floor((worldPos.z() + 0.5 * kTileSizeZ) / kTileSizeZ)),
            };
            SpatialTile* tilePtr = nullptr;

            bool propOverflow = false;
            mScratchRollbackParts.clear();
            for (PropPiece& piece : entry.pieces)
            {
                PartitionBucket* part = nullptr;
                std::uint32_t pidx = UINT32_MAX;
                if (piece.cachedTileGen == mTileGeneration && piece.cachedPart && piece.cachedTile == tk)
                {
                    part = piece.cachedPart;
                    pidx = piece.cachedProtoIdx;
                }
                else
                {
                    if (!tilePtr)
                        tilePtr = &getOrCreateTile(tk);
                    pidx = ensurePrototypeInPartition(*tilePtr, Kind::Prop, piece.proto, part);
                    if (pidx != UINT32_MAX && part)
                    {
                        piece.cachedTile = tk;
                        piece.cachedTileGen = mTileGeneration;
                        piece.cachedPart = part;
                        piece.cachedProtoIdx = pidx;
                    }
                }
                if (pidx == UINT32_MAX || !part)
                {
                    propOverflow = true;
                    break;
                }
                PendingInstance inst;
                inst.protoIndex = pidx;
                inst.worldMatrix = worldMat;
                inst.worldBounds = SceneUtil::BatchStateUtil::transformBoundingBox(piece.proto->localBounds, worldMat);
                part->pending.push_back(inst);
                mScratchRollbackParts.push_back(part);
            }
            if (propOverflow)
            {
                for (auto rit = mScratchRollbackParts.rbegin(); rit != mScratchRollbackParts.rend(); ++rit)
                    if (!(*rit)->pending.empty())
                        (*rit)->pending.pop_back();
            }
            applyHiddenState(entry, !propOverflow && !entry.pieces.empty());
        }
    }

    std::uint32_t DynamicRigidBatcher::gatherActors(unsigned int frameNumber)
    {
        std::uint32_t debugCollects = 0;
        for (auto it = mActorEntries.begin(); it != mActorEntries.end();)
        {
            ActorEntry& entry = it->second;
            auto base = entry.baseNode.get();
            auto actor = entry.animation.get();
            auto skel = entry.skeleton.get();
            if (!base || !actor || !skel)
            {
                applyHiddenState(entry, false);
                it = mActorEntries.erase(it);
                continue;
            }
            ++it;

            if (entry.corpseBatched || actor->isBakedInCorpseBatch())
            {
                if (entry.hiddenActive)
                    applyHiddenState(entry, false);
                continue;
            }

            // Respect actor visibility, fade/Chameleon/Invisibility, glow, and dismemberment.
            if (base->getNodeMask() == 0)
            {
                if (entry.hiddenActive)
                    applyHiddenState(entry, false);
                continue;
            }
            if (actor->hasDetachedVisibility() || actor->isHeadSevered() || actor->isTorsoSevered()
                || actor->getSeveredLimbsMask() != 0
                || actor->getAlpha() < 0.999f || actor->hasGlowUpdater())
            {
                if (entry.hiddenActive)
                    applyHiddenState(entry, false);
                entry.needsRecollect = true;
                continue;
            }

            // Detect skeleton/equipment mutations, death/resurrection transitions, or new
            // surface blood decals on a batched dead morph head.
            const MWWorld::Ptr actorPtr = actor->getPtr();
            const bool isDeadNow = !actorPtr.isEmpty() && actorPtr.getClass().isActor()
                && actorPtr.getClass().getCreatureStats(actorPtr).isDead();
            bool dirty = entry.needsRecollect || (skel->getStructureVersion() != entry.structureVersion)
                || (isDeadNow != entry.collectedAsDead);
            if (!dirty)
            {
                for (const HiddenNodeRecord& rec : entry.hiddenNodes)
                {
                    auto n = rec.node.get();
                    if (!n || n->getNumParents() == 0 || n->getNodeMask() == 0
                        || (entry.hiddenActive && rec.appliedMask != 0 && n->getNodeMask() != rec.appliedMask))
                    {
                        dirty = true;
                        break;
                    }
                }
            }
            if (!dirty)
            {
                for (const WatchedAncestor& anc : entry.watchedAncestors)
                {
                    auto* n = anc.node.get();
                    if (!n || n->getNodeMask() == 0
                        || stateSetChangedOrDynamic(n->getStateSet(), anc.stateSet)
                        || n->getCullCallback() || n->getEventCallback()
                        || (!anc.isBone && n->getUpdateCallback()))
                    {
                        dirty = true;
                        break;
                    }
                }
            }
            if (!dirty)
            {
                for (const ActorPiece& piece : entry.pieces)
                {
                    if (auto morph = piece.morphNode.get())
                    {
                        auto* geom = piece.sourceGeom.get();
                        if (morph->getNumParents() == 0 || morph->getNodeMask() == 0
                            || hasDynamicDrawableCallbacks(*morph, /*allowUpdateCallback=*/true)
                            || stateSetChangedOrDynamic(morph->getStateSet(), piece.morphStateSet)
                            || !geom || morph->getSourceGeometry().get() != geom
                            || stateSetChangedOrDynamic(geom->getStateSet(), piece.stateSet))
                        {
                            dirty = true;
                            break;
                        }
                        if (const auto* decals = morph->getSurfaceDecals(); decals && decals->patchCount() > 0)
                        {
                            dirty = true;
                            break;
                        }
                    }
                    else
                    {
                        auto geom = piece.sourceGeom.get();
                        auto parent = piece.directParent.get();
                        if (!geom || geom->getNumParents() == 0 || geom->getNodeMask() == 0
                            || isRigidBloodSurface(geom)
                            || stateSetChangedOrDynamic(geom->getStateSet(), piece.stateSet)
                            || hasDynamicDrawableCallbacks(*geom)
                            || (parent
                                && (geom->getNumParents() == 1 ? (geom->getParent(0) != parent)
                                                               : !parent->containsNode(geom))))
                        {
                            dirty = true;
                            break;
                        }
                    }
                }
            }
            if (dirty)
            {
                applyHiddenState(entry, false);
                entry.needsRecollect = false;
                collectActorEntry(entry);
                ++debugCollects;
            }

            if (entry.pieces.empty())
                continue;

            // Ensure bone matrices are current (instant no-op if RigGeometry::flushParallelSkinning already updated).
            skel->updateBoneMatrices(frameNumber);

            const osg::Matrixd skelToWorld = computeNodeToWorld(skel, mSceneRoot.get());
            if (SceneUtil::BatchStateUtil::matrixDet3x3(skelToWorld) <= 0.0)
            {
                applyHiddenState(entry, false);
                continue;
            }

            const osg::Vec3d actorPos = skelToWorld.getTrans();
            const TileKey tk{
                Kind::ActorRigid,
                static_cast<std::int32_t>(std::floor((actorPos.x() + 0.5 * kTileSizeXY) / kTileSizeXY)),
                static_cast<std::int32_t>(std::floor((actorPos.y() + 0.5 * kTileSizeXY) / kTileSizeXY)),
                static_cast<std::int32_t>(std::floor((actorPos.z() + 0.5 * kTileSizeZ) / kTileSizeZ)),
            };
            SpatialTile* tilePtr = nullptr;

            bool hadNegDetBone = false;
            mScratchRollbackParts.clear();
            for (ActorPiece& piece : entry.pieces)
            {
                osg::Matrixd worldMat = piece.bone
                    ? (osg::Matrixd(piece.bone->mMatrixInSkeletonSpace) * skelToWorld)
                    : skelToWorld;

                if (SceneUtil::BatchStateUtil::matrixDet3x3(worldMat) <= 0.0)
                {
                    hadNegDetBone = true;
                    break;
                }

                PartitionBucket* part = nullptr;
                std::uint32_t pidx = UINT32_MAX;
                if (piece.cachedTileGen == mTileGeneration && piece.cachedPart && piece.cachedTile == tk)
                {
                    part = piece.cachedPart;
                    pidx = piece.cachedProtoIdx;
                }
                else
                {
                    if (!tilePtr)
                        tilePtr = &getOrCreateTile(tk);
                    pidx = ensurePrototypeInPartition(*tilePtr, Kind::ActorRigid, piece.proto, part);
                    if (pidx != UINT32_MAX && part)
                    {
                        piece.cachedTile = tk;
                        piece.cachedTileGen = mTileGeneration;
                        piece.cachedPart = part;
                        piece.cachedProtoIdx = pidx;
                    }
                }
                if (pidx == UINT32_MAX || !part)
                {
                    hadNegDetBone = true;
                    break;
                }
                PendingInstance inst;
                inst.protoIndex = pidx;
                inst.worldMatrix = worldMat;
                inst.worldBounds = SceneUtil::BatchStateUtil::transformBoundingBox(piece.proto->localBounds, worldMat);
                part->pending.push_back(inst);
                mScratchRollbackParts.push_back(part);
            }

            if (hadNegDetBone)
            {
                for (auto rit = mScratchRollbackParts.rbegin(); rit != mScratchRollbackParts.rend(); ++rit)
                    if (!(*rit)->pending.empty())
                        (*rit)->pending.pop_back();
            }
            applyHiddenState(entry, !hadNegDetBone);
        }
        return debugCollects;
    }

    void DynamicRigidBatcher::publishMerged(std::uint64_t frameTag, const std::vector<MergedPlan>& mergedPlans,
        std::size_t totalStreamVertBytes, std::size_t totalStreamIndices, std::size_t totalMergedVerts)
    {
        const auto streamRes = SceneUtil::BatchStream::rigid().beginFrame(
            frameTag, totalStreamVertBytes, totalStreamIndices);

        auto& planBounds = mScratchPlanBounds;
        planBounds.resize(mergedPlans.size());

        if (!streamRes.valid)
        {
            for (std::size_t piIdx = 0; piIdx < mergedPlans.size(); ++piIdx)
            {
                const MergedPlan& plan = mergedPlans[piIdx];
                planBounds[piIdx] = prepareInstances(*plan.part, *plan.slot);
            }
        }
        else
        {
            auto& planPtrs = mScratchPlanPtrs;
            planPtrs.resize(mergedPlans.size());
            std::size_t totalJobs = 0;
            for (const MergedPlan& p : mergedPlans)
                totalJobs += p.part->pending.size();
            auto& jobs = mScratchMergedJobs;
            jobs.clear();
            if (jobs.capacity() < totalJobs)
                jobs.reserve(totalJobs);
            auto& subVertCounts = mScratchSubVertCounts;
            auto& subIdxCounts = mScratchSubIdxCounts;
            auto& subVertCursor = mScratchSubVertCursor;
            auto& subIdxCursor = mScratchSubIdxCursor;

            for (std::size_t piIdx = 0; piIdx < mergedPlans.size(); ++piIdx)
            {
                const MergedPlan& plan = mergedPlans[piIdx];
                PartitionBucket& part = *plan.part;
                const auto& snap = *part.snapshot;
                const std::size_t numSubs = snap.subBatches.size();
                auto* writeSlot = plan.slot;

                subVertCounts.assign(numSubs, 0);
                subIdxCounts.assign(numSubs, 0);
                subVertCursor.assign(numSubs, 0);
                subIdxCursor.assign(numSubs, 0);
                mScratchRangeSlot.assign(numSubs, UINT32_MAX);

                for (const PendingInstance& pi : part.pending)
                {
                    const std::uint32_t sb = snap.prototypes[pi.protoIndex].subBatchIndex;
                    const ProtoGeometry& proto = *part.protos[pi.protoIndex];
                    subVertCounts[sb] += static_cast<std::uint32_t>(proto.positions.size());
                    subIdxCounts[sb] += static_cast<std::uint32_t>(proto.indices.size());
                }

                auto& ranges = writeSlot->subRanges;
                ranges.clear();
                if (ranges.capacity() < numSubs)
                    ranges.reserve(numSubs);

                std::uint32_t runV = 0;
                std::uint32_t runI = 0;
                for (std::size_t si = 0; si < numSubs; ++si)
                {
                    if (subIdxCounts[si] == 0)
                        continue;
                    SceneUtil::DynamicRigidBatchDrawable::SubBatchRange r;
                    r.subBatchIndex = static_cast<std::uint32_t>(si);
                    r.mergedIndexOffset = runI;
                    r.mergedIndexCount = subIdxCounts[si];
                    r.bounds.init();
                    mScratchRangeSlot[si] = static_cast<std::uint32_t>(ranges.size());
                    ranges.push_back(r);
                    subVertCursor[si] = runV;
                    subIdxCursor[si] = runI;
                    runV += subVertCounts[si];
                    runI += subIdxCounts[si];
                }

                MergedTargetPtrs& pt = planPtrs[piIdx];
                pt.posBase = reinterpret_cast<osg::Vec3f*>(streamRes.vertexBase + plan.posOffset);
                pt.normBase = plan.hasNormals ? reinterpret_cast<osg::Vec3f*>(streamRes.vertexBase + plan.normOffset) : nullptr;
                pt.tangBase = plan.hasTangents ? reinterpret_cast<osg::Vec4f*>(streamRes.vertexBase + plan.tangOffset) : nullptr;
                pt.colorBase = plan.hasColors ? reinterpret_cast<osg::Vec4f*>(streamRes.vertexBase + plan.colorOffset) : nullptr;
                pt.uvBase.fill(nullptr);
                for (unsigned int u = 0; u < 4; ++u)
                    if (plan.uvMask & (1u << u))
                        pt.uvBase[u] = reinterpret_cast<osg::Vec2f*>(streamRes.vertexBase + plan.uvOffsets[u]);
                pt.idxBase = streamRes.indexBase + plan.indexBaseOffset;

                osg::BoundingBoxf totalBounds;
                totalBounds.init();

                for (std::size_t j = 0; j < part.pending.size(); ++j)
                {
                    const PendingInstance& pi = part.pending[j];
                    const std::uint32_t sb = snap.prototypes[pi.protoIndex].subBatchIndex;
                    const ProtoGeometry& proto = *part.protos[pi.protoIndex];
                    const std::uint32_t vCount = static_cast<std::uint32_t>(proto.positions.size());
                    const std::uint32_t iCount = static_cast<std::uint32_t>(proto.indices.size());
                    const std::uint32_t vDst = subVertCursor[sb];
                    const std::uint32_t iDst = subIdxCursor[sb];
                    subVertCursor[sb] += vCount;
                    subIdxCursor[sb] += iCount;

                    jobs.push_back(MergedInstanceJob{
                        static_cast<std::uint32_t>(piIdx),
                        static_cast<std::uint32_t>(j),
                        vDst,
                        iDst,
                    });
                    ranges[mScratchRangeSlot[sb]].bounds.expandBy(pi.worldBounds);
                    totalBounds.expandBy(pi.worldBounds);
                }

                SceneUtil::DynamicRigidBatchDrawable::MergedStreamBinding mb;
                mb.enabled = true;
                mb.poolSlot = streamRes.slotIndex;
                mb.poolTag = streamRes.tag;
                mb.posOffset = plan.posOffset;
                mb.normOffset = plan.normOffset;
                mb.tangOffset = plan.tangOffset;
                mb.colorOffset = plan.colorOffset;
                mb.uvOffsets = plan.uvOffsets;
                mb.uvMask = plan.uvMask;
                mb.hasNormals = plan.hasNormals;
                mb.hasTangents = plan.hasTangents;
                mb.hasColors = plan.hasColors;
                mb.indexBaseOffset = plan.indexBaseOffset;
                mb.totalIndices = plan.totalIndices;
                writeSlot->merged = mb;
                writeSlot->items.clear();
                planBounds[piIdx] = totalBounds;
            }

            // Parallelize across fixed instance chunks so even a single giant tile
            // (e.g. 100 ragdolls in one Seyda Neen tile) utilizes all worker cores.
            constexpr std::size_t kChunkSize = 32;
            const std::size_t numChunks = (jobs.size() + kChunkSize - 1) / kChunkSize;
            auto runChunk = [&](std::size_t chunkIdx) {
                const std::size_t begin = chunkIdx * kChunkSize;
                const std::size_t end = std::min(begin + kChunkSize, jobs.size());
                for (std::size_t ji = begin; ji < end; ++ji)
                {
                    const MergedInstanceJob& job = jobs[ji];
                    const PartitionBucket& part = *mergedPlans[job.planIdx].part;
                    const PendingInstance& pi = part.pending[job.pendingIdx];
                    const ProtoGeometry& proto = *part.protos[pi.protoIndex];
                    const MergedTargetPtrs& pt = planPtrs[job.planIdx];
                    const std::uint32_t vCount = static_cast<std::uint32_t>(proto.positions.size());
                    const std::uint32_t iCount = static_cast<std::uint32_t>(proto.indices.size());

                    transformRigidInstance(pi.worldMatrix,
                        proto.positions.data(),
                        (pt.normBase && !proto.normals.empty()) ? proto.normals.data() : nullptr,
                        (pt.tangBase && !proto.tangents.empty()) ? proto.tangents.data() : nullptr,
                        vCount,
                        pt.posBase + job.vDst,
                        pt.normBase ? (pt.normBase + job.vDst) : nullptr,
                        pt.tangBase ? (pt.tangBase + job.vDst) : nullptr);

                    if (pt.colorBase && proto.colors.size() == vCount)
                        std::memcpy(pt.colorBase + job.vDst, proto.colors.data(), vCount * sizeof(osg::Vec4f));
                    for (unsigned int u = 0; u < 4; ++u)
                        if (pt.uvBase[u] && proto.uvs[u].size() == vCount)
                            std::memcpy(pt.uvBase[u] + job.vDst, proto.uvs[u].data(), vCount * sizeof(osg::Vec2f));

                    const std::uint32_t* srcIdx = proto.indices.data();
                    std::uint32_t* dstIdx = pt.idxBase + job.iDst;
                    const std::uint32_t vBase = job.vDst;
                    for (std::uint32_t k = 0; k < iCount; ++k)
                        dstIdx[k] = vBase + srcIdx[k];
                }
            };

            static SceneUtil::BatchExecutor executor;
            if (totalMergedVerts >= 4096 && numChunks >= 2)
                executor.run(numChunks, 2, [&](std::size_t chunk, std::size_t) { runChunk(chunk); });
            else
                for (std::size_t c = 0; c < numChunks; ++c)
                    runChunk(c);

            SceneUtil::BatchStream::rigid().commitFrame(streamRes);
        }

        for (std::size_t piIdx = 0; piIdx < mergedPlans.size(); ++piIdx)
        {
            const MergedPlan& plan = mergedPlans[piIdx];
            plan.part->drawable->commitWriteSlot(plan.slot, frameTag, plan.part->snapshot, planBounds[piIdx]);
        }
    }

    void DynamicRigidBatcher::update(unsigned int frameNumber)
    {
        static const bool sDebug = std::getenv("OPENMW_DYNAMIC_BATCH_DEBUG") != nullptr;
        const auto tStart = sDebug ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
        std::uint32_t debugRebuilds = 0;

        // Zero marks unpublished slots. Keep synthetic tags outside the OSG frame number range.
        const std::uint64_t frameTag = frameNumber ? frameNumber : (std::uint64_t{ 1 } << 32) + ++mFrameCounter;
        mDeferredDropSlot = (mDeferredDropSlot + 1) % mDeferredDrops.size();
        for (auto& obj : mDeferredDrops[mDeferredDropSlot])
            mUnrefQueue.push(std::make_shared<osg::ref_ptr<const osg::Object>>(std::move(obj)));
        mDeferredDrops[mDeferredDropSlot].clear();
        if (mProtoCache.size() >= mNextCachePrune)
        {
            std::erase_if(mProtoCache, [](const auto& kv) { return kv.second.expired(); });
            mNextCachePrune = mProtoCache.size() + std::max<std::size_t>(256, mProtoCache.size() / 2);
        }

        // A single owner can span multiple partitions. On command-slot exhaustion fall
        // back as a unit so partially submitted actors never appear twice.
        if (mRoot->getNodeMask() == 0)
            mRoot->setNodeMask(~0u);
        // Clear per-frame pending instance buffers without deallocating.
        for (auto& [tk, tile] : mTiles)
            for (auto& [pk, part] : tile.partitions)
                part.pending.clear();

        gatherProps();
        const auto debugCollects = gatherActors(frameNumber);

        // 3. Rebuild any dirty partition snapshots, plan single-upload merged streaming slices,
        //    and publish frame slots to DrawThread.
        auto& mergedPlans = mScratchMergedPlans;
        mergedPlans.clear();
        std::size_t totalStreamVertBytes = 0;
        std::size_t totalStreamIndices = 0;
        std::size_t totalMergedVerts = 0;

        for (auto tit = mTiles.begin(); tit != mTiles.end();)
        {
            SpatialTile& tile = tit->second;
            bool tileHasAny = false;

            for (auto pit = tile.partitions.begin(); pit != tile.partitions.end();)
            {
                PartitionBucket& part = pit->second;
                if (part.pending.empty())
                {
                    if (part.emptyFrames == 0)
                        part.drawable->publishEmpty(frameTag);
                    if (++part.emptyFrames >= kEmptyFramesBeforeCleanup)
                    {
                        tile.group->removeChild(part.drawable);
                        mUnrefQueue.push(std::make_shared<osg::ref_ptr<osg::Drawable>>(std::move(part.drawable)));
                        pit = tile.partitions.erase(pit);
                        ++mTileGeneration;
                        continue;
                    }
                    ++pit;
                    continue;
                }

                part.emptyFrames = 0;
                tileHasAny = true;

                if (part.snapshotDirty || !part.snapshot)
                {
                    rebuildPartitionSnapshot(part);
                    ++debugRebuilds;
                }

                auto* writeSlot = part.snapshot ? part.drawable->acquireWriteSlot(frameTag) : nullptr;
                if (!writeSlot)
                {
                    SceneUtil::reportBatchFallback(SceneUtil::BatchFallback::RigidSlot);
                    mRoot->setNodeMask(0);
                    for (auto& [ref, entry] : mPropEntries)
                        applyHiddenState(entry, false);
                    for (auto& [ref, entry] : mActorEntries)
                        applyHiddenState(entry, false);
                    return;
                }
                const auto& snap = *part.snapshot;

                // Decide whether this partition qualifies for merged world-space streaming
                // (collapsing N per-instance applyModelViewMatrix + glDrawElements calls into
                // 1 glDrawElements per sub-batch).
                bool canMerge = part.pending.size() >= kMinInstancesToMerge;
                std::size_t partVerts = 0;
                std::size_t partIndices = 0;
                if (canMerge)
                {
                    for (const PendingInstance& pi : part.pending)
                    {
                        const ProtoGeometry& proto = *part.protos[pi.protoIndex];
                        if (proto.positions.size() > kMaxVertsPerMergedProto)
                        {
                            canMerge = false;
                            break;
                        }
                        partVerts += proto.positions.size();
                        partIndices += proto.indices.size();
                    }
                    if (partVerts == 0 || partIndices == 0 || totalMergedVerts + partVerts > kMaxMergedVertsPerFrame)
                        canMerge = false;
                }

                if (canMerge)
                {
                    MergedPlan plan;
                    plan.part = &part;
                    plan.slot = writeSlot;
                    plan.totalVerts = static_cast<std::uint32_t>(partVerts);
                    plan.totalIndices = static_cast<std::uint32_t>(partIndices);
                    plan.hasNormals = (snap.normals != nullptr);
                    plan.hasTangents = (snap.tangents != nullptr);
                    plan.hasColors = (snap.colors != nullptr);
                    for (unsigned int u = 0; u < 4; ++u)
                        if (snap.uvs[u])
                            plan.uvMask |= static_cast<std::uint8_t>(1u << u);

                    plan.posOffset = align16(totalStreamVertBytes);
                    totalStreamVertBytes = plan.posOffset + partVerts * sizeof(osg::Vec3f);
                    if (plan.hasNormals)
                    {
                        plan.normOffset = align16(totalStreamVertBytes);
                        totalStreamVertBytes = plan.normOffset + partVerts * sizeof(osg::Vec3f);
                    }
                    if (plan.hasTangents)
                    {
                        plan.tangOffset = align16(totalStreamVertBytes);
                        totalStreamVertBytes = plan.tangOffset + partVerts * sizeof(osg::Vec4f);
                    }
                    if (plan.hasColors)
                    {
                        plan.colorOffset = align16(totalStreamVertBytes);
                        totalStreamVertBytes = plan.colorOffset + partVerts * sizeof(osg::Vec4f);
                    }
                    for (unsigned int u = 0; u < 4; ++u)
                    {
                        if (plan.uvMask & (1u << u))
                        {
                            plan.uvOffsets[u] = align16(totalStreamVertBytes);
                            totalStreamVertBytes = plan.uvOffsets[u] + partVerts * sizeof(osg::Vec2f);
                        }
                    }
                    plan.indexBaseOffset = static_cast<std::uint32_t>(totalStreamIndices);
                    totalStreamIndices += partIndices;
                    totalMergedVerts += partVerts;
                    mergedPlans.push_back(plan);
                    ++pit;
                    continue;
                }

                // Fallback path (1-3 instances or high-poly modded meshes): static prototype VBO.
                const auto totalBounds = prepareInstances(part, *writeSlot);
                part.drawable->commitWriteSlot(writeSlot, frameTag, part.snapshot, totalBounds);
                ++pit;
            }

            if (!tileHasAny && tile.partitions.empty())
            {
                if (++tile.emptyFrames >= kEmptyFramesBeforeCleanup)
                {
                    if (tit->first.kind == Kind::Prop)
                        mPropRoot->removeChild(tile.group);
                    else
                        mActorRigidRoot->removeChild(tile.group);
                    mUnrefQueue.push(std::make_shared<osg::ref_ptr<osg::Group>>(std::move(tile.group)));
                    tit = mTiles.erase(tit);
                    ++mTileGeneration;
                    continue;
                }
            }
            else
            {
                tile.emptyFrames = 0;
            }
            ++tit;
        }

        if (!mergedPlans.empty())
            publishMerged(frameTag, mergedPlans, totalStreamVertBytes, totalStreamIndices, totalMergedVerts);

        if (sDebug && (frameTag % 60 == 0 || debugCollects > 0 || debugRebuilds > 0))
        {
            const double updMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tStart).count();
            std::size_t totalPropPieces = 0, hiddenProps = 0, totalActorPieces = 0, hiddenActors = 0;
            for (const auto& [r, e] : mPropEntries)
            {
                totalPropPieces += e.pieces.size();
                if (e.hiddenActive) ++hiddenProps;
            }
            for (const auto& [r, e] : mActorEntries)
            {
                totalActorPieces += e.pieces.size();
                if (e.hiddenActive) ++hiddenActors;
            }
            std::size_t totalParts = 0, totalPending = 0, totalDrawables = 0;
            for (const auto& [tk, tile] : mTiles)
            {
                totalParts += tile.partitions.size();
                for (const auto& [pk, part] : tile.partitions)
                {
                    if (!part.pending.empty()) ++totalDrawables;
                    totalPending += part.pending.size();
                }
            }
            Log(Debug::Info) << "DynamicRigidBatcher f=" << frameTag
                             << " updMs=" << updMs << " collects=" << debugCollects << " rebuilds=" << debugRebuilds
                             << " props=" << mPropEntries.size() << "(hidden=" << hiddenProps << ",pieces=" << totalPropPieces << ")"
                             << " actors=" << mActorEntries.size() << "(hidden=" << hiddenActors << ",pieces=" << totalActorPieces << ")"
                             << " tiles=" << mTiles.size() << " parts=" << totalParts
                             << " activeDrawables=" << totalDrawables << " instances=" << totalPending
                             << " mergedPlans=" << mergedPlans.size() << " mergedVerts=" << totalMergedVerts;
        }
    }
}
