#include "corpsebatcher.hpp"

#include <algorithm>
#include <cmath>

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

#include <components/debug/debuglog.hpp>
#include <components/sceneutil/batchgeometry.hpp>
#include <components/sceneutil/batchmaterial.hpp>
#include <components/sceneutil/batchsettings.hpp>
#include <components/sceneutil/lightmanager.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/renderprofiler.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/sceneutil/staticbatchdrawable.hpp>
#include <components/sceneutil/surfacedecals.hpp>
#include <components/sceneutil/unrefqueue.hpp>
#include <components/sceneutil/userdata.hpp>

#include "actoranimation.hpp"
#include "animation.hpp"
#include "dynamicrigidbatcher.hpp"
#include "npcanimation.hpp"
#include "npcblood.hpp"
#include "objectpaging.hpp"
#include "vismask.hpp"

namespace MWRender
{
    namespace
    {
        // Shift spatial grid by half a tile so cell origin (0,0) lies in the
        // center of tile (0,0) rather than splitting interior piles across 4 tiles.
        constexpr float sTileSizeXY = 768.f;
        constexpr float sTileSizeZ = 448.f;
        constexpr std::size_t sMaxCorpsesPerBucket = 16;
        constexpr std::size_t sMaxPropsPerBucket = 96;
        constexpr int sMaxNewBucketsPerFrame = 1;
        constexpr std::size_t sMaxCorpseRegistrationsPerFrame = 16;
        constexpr std::uint64_t sPropSnapshotRetryFrames = 60;

        template <class Cache>
        osg::ref_ptr<const osg::StateSet> resolveEffectiveStateSet(const std::vector<const osg::StateSet*>& rawStack,
            bool& outClockwise, Cache* cache)
        {
            outClockwise = false;
            std::vector<const osg::StateSet*> effective;
            effective.reserve(rawStack.size());
            for (const osg::StateSet* ss : rawStack)
            {
                if (!ss)
                    continue;
                if (ss->getAttributeList().empty() && ss->getTextureAttributeList().empty()
                    && ss->getUniformList().empty() && ss->getModeList().empty()
                    && ss->getTextureModeList().empty() && ss->getDefineList().empty()
                    && ss->getRenderingHint() == osg::StateSet::DEFAULT_BIN
                    && ss->getRenderBinMode() == osg::StateSet::INHERIT_RENDERBIN_DETAILS)
                    continue;
                bool cw = false;
                if (SceneUtil::BatchStateUtil::canBakeFrontFace(ss, rawStack, cw))
                {
                    outClockwise = cw;
                    continue;
                }
                effective.push_back(ss);
            }
            if (effective.empty())
                return nullptr;
            // The one-state result is the input itself. Caching a strong
            // reference to it would prevent its observer from expiring.
            if (effective.size() == 1)
                return effective.front();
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
                        return it->second.merged;
                    cache->erase(it);
                }
                osg::ref_ptr<osg::StateSet> result = new osg::StateSet(*effective.front(), osg::CopyOp::SHALLOW_COPY);
                for (std::size_t i = 1; i < effective.size(); ++i)
                    result->merge(*effective[i]);
                typename Cache::mapped_type cached;
                cached.inputs.reserve(effective.size());
                for (const osg::StateSet* ss : effective)
                    cached.inputs.emplace_back(ss);
                cached.merged = result;
                cache->emplace(std::move(key), std::move(cached));
                return result;
            }
            osg::ref_ptr<osg::StateSet> merged = new osg::StateSet(*effective.front(), osg::CopyOp::SHALLOW_COPY);
            for (std::size_t i = 1; i < effective.size(); ++i)
                merged->merge(*effective[i]);
            return merged;
        }

        bool appendGeometryPiece(const osg::Geometry& geom, const osg::Matrixd& localToWorld,
            const osg::ref_ptr<const osg::StateSet>& stateSet, bool flipWinding,
            std::vector<CorpseBatcher::BakedPiece>& out, const osg::Vec3Array* overrideVerts = nullptr,
            const osg::Vec3Array* overrideNorms = nullptr,
            osg::Array::Binding overrideNormBinding = osg::Array::BIND_UNDEFINED,
            const osg::Vec4Array* overrideTangs = nullptr)
        {
            const auto layout = SceneUtil::BatchGeometry::inspect(geom);
            if (!layout || (stateSet && !SceneUtil::BatchStateUtil::isEligibleForMultiDrawBatch(stateSet.get())))
                return false;
            const auto* verts = overrideVerts ? overrideVerts : layout->positions;
            const std::size_t n = verts->size();
            CorpseBatcher::BakedPiece piece;
            piece.stateSet = stateSet;
            if (n != layout->positions->size() || !layout->extractTriangles(geom, flipWinding, piece.indices))
                return false;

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

            if (const auto* norms = overrideNorms ? overrideNorms : layout->normals)
            {
                const auto binding = overrideNorms ? overrideNormBinding : norms->getBinding();
                if (binding == osg::Array::BIND_PER_VERTEX && norms->size() == n)
                {
                    piece.normals.reserve(n);
                    for (const auto& normal : *norms)
                        piece.normals.push_back(transformNormal(normal));
                }
                else if (binding == osg::Array::BIND_OVERALL && !norms->empty())
                    piece.normals.assign(n, transformNormal((*norms)[0]));
                else
                    return false;
            }

            if (const auto* colors = layout->colors)
            {
                const auto* rgba = dynamic_cast<const osg::Vec4Array*>(colors);
                const auto* rgb = dynamic_cast<const osg::Vec3Array*>(colors);
                piece.colors.reserve(n);
                for (std::size_t i = 0; i < n; ++i)
                {
                    const auto j = colors->getBinding() == osg::Array::BIND_OVERALL ? 0 : i;
                    piece.colors.push_back(rgba ? (*rgba)[j] : osg::Vec4f((*rgb)[j], 1.f));
                }
            }

            const auto transformTangent = [&](const osg::Vec3f& v) -> osg::Vec3f {
                osg::Vec3f r(
                    static_cast<float>(v.x() * localToWorld(0, 0) + v.y() * localToWorld(1, 0) + v.z() * localToWorld(2, 0)),
                    static_cast<float>(v.x() * localToWorld(0, 1) + v.y() * localToWorld(1, 1) + v.z() * localToWorld(2, 1)),
                    static_cast<float>(v.x() * localToWorld(0, 2) + v.y() * localToWorld(1, 2) + v.z() * localToWorld(2, 2)));
                const float len = r.length();
                return len > 1e-6f ? r / len : osg::Vec3f(1.f, 0.f, 0.f);
            };

            if (const auto* tangents = overrideTangs ? overrideTangs : layout->tangents)
            {
                if (tangents->size() != n)
                    return false;
                const float handedSign = SceneUtil::BatchStateUtil::matrixDet3x3(localToWorld) < 0.0 ? -1.f : 1.f;
                piece.tangents.reserve(n);
                for (const auto& t : *tangents)
                    piece.tangents.emplace_back(transformTangent(osg::Vec3f(t.x(), t.y(), t.z())), t.w() * handedSign);
            }
            for (unsigned int u = 0; u < 4; ++u)
            {
                if (layout->uvMask & (1u << u))
                {
                    const auto* uv = static_cast<const osg::Vec2Array*>(geom.getTexCoordArray(u));
                    piece.uvs.emplace_back(u, std::vector<osg::Vec2f>(uv->begin(), uv->end()));
                }
            }

            out.push_back(std::move(piece));
            return true;
        }

        bool appendDecalPiece(const osg::Vec3Array& dPos, const osg::Vec3Array& dNorm,
            const SceneUtil::SurfaceDecals::PatchData& patch, const osg::Matrixd& localToWorld,
            const osg::ref_ptr<const osg::StateSet>& stateSet, bool flipWinding,
            std::vector<CorpseBatcher::BakedPiece>& out)
        {
            const std::size_t n = dPos.size();
            if (n < 3 || n % 3 != 0 || dNorm.size() != n || patch.vertices.size() != n)
                return false;
            CorpseBatcher::BakedPiece piece;
            piece.stateSet = stateSet;
            piece.positions.resize(n);
            piece.normals.resize(n);
            if (patch.color)
                piece.colors.assign(n, *patch.color);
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
            out.push_back(std::move(piece));
            return true;
        }

        template <class Cache>
        class SnapshotVisitor : public osg::NodeVisitor
        {
        public:
            SnapshotVisitor(CorpseBatcher::Kind kind, std::vector<CorpseBatcher::BakedPiece>& pieces, Cache& cache)
                : osg::NodeVisitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN)
                , mProp(kind == CorpseBatcher::Kind::Prop)
                , mOutPieces(pieces)
                , mStateCache(cache)
            {
                mMatrixStack.push_back(osg::Matrixd::identity());
            }

            bool ok() const { return mValid; }

            bool shouldTraverse(const osg::Node& node)
            {
                const unsigned int mask = node.getNodeMask();
                if (mask == 0 || node.getName() == "Brutal Invisible Pipeline Prewarm")
                    return false;
                // NIFs may keep empty transforms for hidden shadow shapes. These
                // have no renderable descendants. Keep checking nonempty hidden
                // branches because a visibility controller may reveal them later.
                if (mask == Mask_UpdateVisitor && node.asTransform() && !node.asTransform()->getNumChildren())
                    return false;
                if (SceneUtil::BatchStateUtil::hasDynamicCallbacks(node.getStateSet()))
                {
                    mValid = false;
                    return false;
                }
                if (dynamic_cast<const osg::LightSource*>(&node) || dynamic_cast<const SceneUtil::LightSource*>(&node)
                    || dynamic_cast<const osg::Switch*>(&node) || dynamic_cast<const osg::Sequence*>(&node)
                    || dynamic_cast<const osg::LOD*>(&node) || dynamic_cast<const osg::Billboard*>(&node)
                    || dynamic_cast<const osg::ClipNode*>(&node) || dynamic_cast<const osg::OccluderNode*>(&node))
                {
                    mValid = false;
                    return false;
                }
                for (auto* cb = node.getCullCallback(); cb; cb = cb->getNestedCallback())
                    if (!dynamic_cast<const SceneUtil::LightListCallback*>(cb))
                    {
                        mValid = false;
                        return false;
                    }
                // Sleeping NPCs retain the bow fitter and facial morph controller.
                // Only skip them when they cannot change the captured pose.
                for (auto* cb = node.getUpdateCallback(); cb; cb = cb->getNestedCallback())
                    if (mProp || !NpcAnimation::isDormantCorpseController(*cb))
                    {
                        mValid = false;
                        return false;
                    }
                const bool visible = mProp
                    ? ((mask & Mask_Object) != 0 || isObjectPickOnlyHidden(mask))
                    : ((mask & Mask_Actor) != 0);
                if (!visible || node.getEventCallback()
                    || (mProp && node.getNumChildrenRequiringUpdateTraversal()))
                {
                    mValid = false;
                    return false;
                }
                return true;
            }

            void apply(osg::Node& node) override
            {
                if (!mValid || !shouldTraverse(node))
                    return;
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
                if (drawable.getDrawCallback() || drawable.getCullCallback()
                    || dynamic_cast<osgParticle::ParticleSystem*>(&drawable)
                    || (mProp && (dynamic_cast<SceneUtil::MorphGeometry*>(&drawable)
                        || dynamic_cast<SceneUtil::RigGeometry*>(&drawable))))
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
                    const bool pushedMorph = morph->getStateSet() != nullptr;
                    if (pushedMorph)
                        mStateStack.push_back(morph->getStateSet());
                    const bool pushedGeom = morphed->getStateSet() != nullptr;
                    if (pushedGeom)
                        mStateStack.push_back(morphed->getStateSet());
                    bool cw = false;
                    auto ss = resolveEffectiveStateSet(mStateStack, cw, &mStateCache);
                    mValid = appendGeometryPiece(*morphed, mMatrixStack.back(), ss, cw, mOutPieces);

                    if (const auto* decals = morph->getSurfaceDecals(); mValid && decals && decals->patchCount() > 0)
                    {
                        for (std::size_t pi = 0; mValid && pi < decals->patchCount(); ++pi)
                        {
                            const auto& patch = decals->getPatch(pi);
                            osg::ref_ptr<osg::Vec3Array> dPos = new osg::Vec3Array(patch.vertices.size());
                            osg::ref_ptr<osg::Vec3Array> dNorm = new osg::Vec3Array(patch.vertices.size());
                            if (!SceneUtil::SurfaceDecals::evaluate(*morphed, patch, *dPos, *dNorm))
                            {
                                mValid = false;
                                break;
                            }
                            const bool pushedDecal = patch.stateSet != nullptr;
                            if (pushedDecal)
                                mStateStack.push_back(patch.stateSet.get());
                            bool dcw = false;
                            auto dss = resolveEffectiveStateSet(mStateStack, dcw, &mStateCache);
                            mValid = appendDecalPiece(*dPos, *dNorm, patch, mMatrixStack.back(), dss, dcw, mOutPieces);
                            if (pushedDecal)
                                mStateStack.pop_back();
                        }
                    }

                    if (pushedGeom)
                        mStateStack.pop_back();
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
                    auto ss = resolveEffectiveStateSet(mStateStack, cw, &mStateCache);
                    mValid = appendGeometryPiece(*sourceGeom, mMatrixStack.back(), ss, cw, mOutPieces,
                        skin->positions.get(), skin->normals.get(), skin->normalBinding, skin->tangents.get());

                    if (const auto* decals = rig->getSurfaceDecals(); mValid && decals && decals->patchCount() > 0)
                    {
                        for (std::size_t pi = 0; mValid && pi < decals->patchCount(); ++pi)
                        {
                            const auto& patch = decals->getPatch(pi);
                            osg::ref_ptr<osg::Vec3Array> dPos = new osg::Vec3Array(patch.vertices.size());
                            osg::ref_ptr<osg::Vec3Array> dNorm = new osg::Vec3Array(patch.vertices.size());
                            if (!SceneUtil::SurfaceDecals::evaluate(
                                    *skin->positions, skin->normals.get(), skin->normalBinding, patch, *dPos, *dNorm))
                            {
                                mValid = false;
                                break;
                            }
                            const bool pushedDecal = patch.stateSet != nullptr;
                            if (pushedDecal)
                                mStateStack.push_back(patch.stateSet.get());
                            bool dcw = false;
                            auto dss = resolveEffectiveStateSet(mStateStack, dcw, &mStateCache);
                            mValid = appendDecalPiece(*dPos, *dNorm, patch, mMatrixStack.back(), dss, dcw, mOutPieces);
                            if (pushedDecal)
                                mStateStack.pop_back();
                        }
                    }

                    if (pushedGeom)
                        mStateStack.pop_back();
                    if (pushedRig)
                        mStateStack.pop_back();
                    return;
                }

                if (const osg::Geometry* geom = drawable.asGeometry())
                {
                    const bool pushedGeom = geom->getStateSet() != nullptr;
                    if (pushedGeom)
                        mStateStack.push_back(geom->getStateSet());
                    bool cw = false;
                    auto ss = resolveEffectiveStateSet(mStateStack, cw, &mStateCache);
                    mValid = appendGeometryPiece(*geom, mMatrixStack.back(), ss, cw, mOutPieces);
                    if (const auto* decals = getRigidBloodSurfaceDecals(geom); mValid && decals && decals->patchCount() > 0)
                    {
                        for (std::size_t pi = 0; mValid && pi < decals->patchCount(); ++pi)
                        {
                            const auto& patch = decals->getPatch(pi);
                            osg::ref_ptr<osg::Vec3Array> dPos = new osg::Vec3Array(patch.vertices.size());
                            osg::ref_ptr<osg::Vec3Array> dNorm = new osg::Vec3Array(patch.vertices.size());
                            if (!SceneUtil::SurfaceDecals::evaluate(*geom, patch, *dPos, *dNorm))
                            {
                                mValid = false;
                                break;
                            }
                            const bool pushedDecal = patch.stateSet != nullptr;
                            if (pushedDecal)
                                mStateStack.push_back(patch.stateSet.get());
                            bool dcw = false;
                            auto dss = resolveEffectiveStateSet(mStateStack, dcw, &mStateCache);
                            mValid = appendDecalPiece(*dPos, *dNorm, patch, mMatrixStack.back(), dss, dcw, mOutPieces);
                            if (pushedDecal)
                                mStateStack.pop_back();
                        }
                    }
                    if (pushedGeom)
                        mStateStack.pop_back();
                }
                else
                    mValid = false;
            }

        private:
            const bool mProp;
            std::vector<CorpseBatcher::BakedPiece>& mOutPieces;
            Cache& mStateCache;
            std::vector<osg::Matrixd> mMatrixStack;
            std::vector<const osg::StateSet*> mStateStack;
            bool mValid = true;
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

    osg::Node::NodeMask CorpseBatcher::Entry::hiddenMask() const
    {
        return applyPickOnlyMask(savedNodeMask, kind == Kind::Prop ? Mask_ObjectPickOnly : Mask_ActorPickOnly);
    }

    CorpseBatcher::~CorpseBatcher()
    {
        for (auto& [_, entry] : mEntries)
        {
            if (entry.hidden)
            {
                if (auto* node = entry.baseNode.get(); node && node->getNodeMask() == entry.hiddenMask())
                    node->setNodeMask(entry.savedNodeMask);
            }
            if (auto anim = entry.animation.get())
                anim->mCorpseBatchState = Animation::CorpseBatchState::Unregistered;
        }
        mEntries.clear();
        mPropSnapshotRetry.clear();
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

    bool CorpseBatcher::snapshot(Kind kind, osg::Node& baseNode, std::vector<BakedPiece>& outPieces)
    {
        outPieces.clear();
        SnapshotVisitor visitor(kind, outPieces, mMergedStateCache);
        baseNode.accept(visitor);
        if (visitor.ok() && !outPieces.empty())
            return true;
        SceneUtil::reportBatchFallback(SceneUtil::BatchFallback::Snapshot);
        outPieces.clear();
        return false;
    }

    std::uint64_t CorpseBatcher::assignBucket(const MWWorld::CellStore* cell, Kind kind, const osg::Vec3f& pos)
    {
        const int tileX = static_cast<int>(std::floor((pos.x() + sTileSizeXY * 0.5f) / sTileSizeXY));
        const int tileY = static_cast<int>(std::floor((pos.y() + sTileSizeXY * 0.5f) / sTileSizeXY));
        const int tileZ = static_cast<int>(std::floor((pos.z() + sTileSizeZ * 0.5f) / sTileSizeZ));
        const std::size_t maxPerBucket = kind == Kind::Corpse ? sMaxCorpsesPerBucket : sMaxPropsPerBucket;

        for (int sub = 0;; ++sub)
        {
            BucketKey key{ cell, kind, tileX, tileY, tileZ, sub };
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
        if (mCorpseRegistrationsThisFrame >= sMaxCorpseRegistrationsPerFrame)
            return false;
        auto* baseNode = ptr.getRefData().getBaseNode();
        if (!baseNode || baseNode->getNodeMask() == 0 || !anim->isRagdollPose() || !anim->isRagdollAsleep()
            || anim->getAlpha() < 0.999f || anim->hasGlowUpdater())
            return false;
        if (const auto* actor = dynamic_cast<const ActorAnimation*>(anim))
        {
            if (actor->hasDetachedVisibility() || actor->isHeadSevered() || actor->isTorsoSevered()
                || actor->getSeveredLimbsMask() != 0)
                return false;
        }

        if (mDynamicRigidBatcher)
            mDynamicRigidBatcher->setCorpseBatched(ptr.mRef, true);

        // Single-pass validation + snapshot (avoids traversing the entire skeleton twice).
        std::vector<BakedPiece> pieces;
        if (!snapshot(Kind::Corpse, *baseNode, pieces))
        {
            // Unsupported assets may remain asleep indefinitely. Avoid traversing
            // and skinning every piece every other frame until the owner wakes.
            anim->mSnapshotRetryDelay = 60;
            if (mDynamicRigidBatcher)
                mDynamicRigidBatcher->setCorpseBatched(ptr.mRef, false);
            return false;
        }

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
        if (auto* skeleton = anim->getSkeleton())
        {
            entry.skeleton = skeleton;
            entry.structureVersion = skeleton->getStructureVersion();
            entry.poseVersion = skeleton->getPoseVersion();
        }
        anim->mCorpseBatchState = Animation::CorpseBatchState::Pending;
        entry.savedNodeMask = baseNode->getNodeMask();
        entry.hidden = false;
        entry.anchor = osg::Vec3d(pos);
        entry.bucketId = chosenId;
        entry.pieces = std::move(pieces);
        mEntries.emplace(ptr.mRef, std::move(entry));
        mBuckets.at(chosenId).members.push_back(ptr.mRef);
        ++mCorpseRegistrationsThisFrame;
        return true;
    }

    bool CorpseBatcher::registerSleepingProp(const MWWorld::Ptr& ptr)
    {
        if (ptr.isEmpty() || !ptr.isInCell() || !ptr.getRefData().isEnabled())
            return false;
        if (mEntries.contains(ptr.mRef))
            return true;
        if (mCorpseRegistrationsThisFrame >= sMaxCorpseRegistrationsPerFrame)
            return false;
        auto* baseNode = ptr.getRefData().getBaseNode();
        if (!baseNode)
            return false;
        const unsigned int baseMask = baseNode->getNodeMask();
        if ((baseMask & Mask_Object) == 0 && !isObjectPickOnlyHidden(baseMask))
            return false;
        if (!ptr.getRefData().getAnimationState().mShieldProjectiles.empty())
            return false;

        if (auto rit = mPropSnapshotRetry.find(ptr.mRef); rit != mPropSnapshotRetry.end())
        {
            if (rit->second.baseNode.get() == baseNode && mUpdateFrame < rit->second.retryAfterFrame)
                return false;
            mPropSnapshotRetry.erase(rit);
        }

        if (isObjectPickOnlyHidden(baseMask)
            && !(mDynamicRigidBatcher && mDynamicRigidBatcher->hasProp(ptr.mRef)))
            return false;

        std::vector<BakedPiece> pieces;
        if (!snapshot(Kind::Prop, *baseNode, pieces))
        {
            mPropSnapshotRetry[ptr.mRef] = PropRetryEntry{ mUpdateFrame + sPropSnapshotRetryFrames, ptr.getCell(),
                baseNode };
            return false;
        }

        if (mDynamicRigidBatcher)
            mDynamicRigidBatcher->setCorpseBatched(ptr.mRef, true);
        if ((baseNode->getNodeMask() & Mask_Object) == 0)
        {
            if (mDynamicRigidBatcher)
                mDynamicRigidBatcher->setCorpseBatched(ptr.mRef, false);
            mPropSnapshotRetry[ptr.mRef] = PropRetryEntry{ mUpdateFrame + sPropSnapshotRetryFrames, ptr.getCell(),
                baseNode };
            return false;
        }
        mPropSnapshotRetry.erase(ptr.mRef);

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
        ++mCorpseRegistrationsThisFrame;
        return true;
    }

    void CorpseBatcher::unbake(const MWWorld::LiveCellRefBase* ref)
    {
        mPropSnapshotRetry.erase(ref);
        const auto it = mEntries.find(ref);
        if (it == mEntries.end())
            return;
        if (SceneUtil::RenderProfiler::enabled())
            ++SceneUtil::RenderProfiler::current().corpseBatchUnbakes;

        Entry& entry = it->second;
        if (entry.hidden)
        {
            if (auto* node = entry.baseNode.get(); node && node->getNodeMask() == entry.hiddenMask())
                node->setNodeMask(entry.savedNodeMask);
            entry.hidden = false;
        }
        if (auto anim = entry.animation.get())
            anim->mCorpseBatchState = Animation::CorpseBatchState::Unregistered;

        if (auto bit = mBuckets.find(entry.bucketId); bit != mBuckets.end())
        {
            auto& bucket = bit->second;
            std::erase(bucket.members, ref);
            if (bucket.members.empty())
            {
                bucket.dirty = true;
                bucket.needsCompact = false;
                bucket.urgent = true;
                bucket.urgentIndexPatch = false;
            }
            else if (bucket.node && (!bucket.staticBatches.empty() || !bucket.groups.empty()) && !bucket.dirty)
            {
                // Fast zero-vertex-copy index patch: hide only this member's triangles
                // synchronously while keeping all shared vertex/normal/UV VBOs intact.
                const std::uint64_t ownerId = static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(ref));
                bool patchedAny = false;
                std::size_t totalDead = 0;
                std::size_t totalFull = 0;
                for (auto& sb : bucket.staticBatches)
                {
                    if (sb.owners.contains(ownerId) && sb.excludedOwners.insert(ownerId).second)
                    {
                        sb.needsIndexPatch = true;
                        patchedAny = true;
                    }
                    totalFull += sb.initialIndices;
                    if (sb.initialIndices > sb.liveIndices)
                        totalDead += (sb.initialIndices - sb.liveIndices);
                }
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
                    bucket.needsCompact = true; // Amortized vertex compaction only when >50% of bucket is dead.
            }
            else
            {
                bucket.dirty = true;
                if (bucket.node)
                    bucket.urgent = true;
            }
        }
        mEntries.erase(it);
        if (mDynamicRigidBatcher)
            mDynamicRigidBatcher->setCorpseBatched(ref, false);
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
        std::erase_if(mPropSnapshotRetry, [cell](const auto& kv) {
            return kv.second.cell == cell || !kv.second.baseNode.valid();
        });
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
        bucket.staticBatches.clear();
        bucket.groups.clear();
    }

    void CorpseBatcher::patchBucketIndices(Bucket& bucket)
    {
        bucket.urgentIndexPatch = false;
        if (!bucket.node)
            return;
        std::size_t totalInitial = 0;
        std::size_t totalLive = 0;
        for (auto& sb : bucket.staticBatches)
        {
            totalInitial += sb.initialIndices;
            if (!sb.needsIndexPatch || !sb.drawable)
            {
                totalLive += sb.liveIndices;
                continue;
            }
            sb.needsIndexPatch = false;
            osg::ref_ptr<SceneUtil::StaticBatchDrawable> oldDrawable = sb.drawable;
            std::size_t liveIndices = 0;
            osg::ref_ptr<SceneUtil::StaticBatchDrawable> newDrawable
                = oldDrawable->cloneWithExcludedOwners(sb.excludedOwners, liveIndices);
            sb.liveIndices = liveIndices;
            totalLive += liveIndices;
            if (!newDrawable)
            {
                bucket.node->removeChild(oldDrawable);
                sb.drawable = nullptr;
            }
            else
            {
                if (oldDrawable->getUserDataContainer())
                    newDrawable->setUserDataContainer(oldDrawable->getUserDataContainer());
                bucket.node->replaceChild(oldDrawable, newDrawable);
                sb.drawable = std::move(newDrawable);
            }
            bucket.retainedObjects.push_back(std::move(oldDrawable));
        }
        for (auto& bg : bucket.groups)
        {
            totalInitial += bg.fullIndices.size();
            totalLive += bg.fullIndices.size() - bg.deadIndices;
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
            newGeom->setNodeMask(oldGeom->getNodeMask());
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
        if (totalInitial > 0 && totalLive * 2 < totalInitial)
            bucket.needsCompact = true;
    }

    void CorpseBatcher::rebuildBucket(Bucket& bucket)
    {
        if (SceneUtil::RenderProfiler::enabled())
            ++SceneUtil::RenderProfiler::current().corpseBatchRebuilds;
        // A sleeping pose can be queued for several frames. Cancel stale owners before
        // emitting indices, including wakes which did not move the actor's root.
        for (std::size_t i = bucket.members.size(); i > 0; --i)
        {
            const auto* ref = bucket.members[i - 1];
            const Entry& entry = mEntries.at(ref);
            const auto* node = entry.baseNode.get();
            bool valid = node && node->getNodeMask() == (entry.hidden ? entry.hiddenMask() : entry.savedNodeMask);
            if (valid && entry.kind == Kind::Corpse)
            {
                auto* anim = entry.animation.get();
                const auto* skeleton = anim ? anim->getSkeleton() : nullptr;
                valid = anim && anim->getAlpha() >= 0.999f && !anim->hasGlowUpdater()
                    && anim->isRagdollAsleep() && anim->isRagdollPose() && anim->getPtr().mRef == ref
                    && anim->getPtr().getRefData().getBaseNode() == node && skeleton == entry.skeleton.get()
                    && (!skeleton || (skeleton->getStructureVersion() == entry.structureVersion
                        && skeleton->getPoseVersion() == entry.poseVersion));
            }
            if (!valid)
                unbake(ref);
        }
        bucket.dirty = false;
        bucket.needsCompact = false;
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

        const bool isProp = bucket.key.kind == Kind::Prop;
        std::vector<SceneUtil::StaticBatchInput> inputs;
        std::unordered_map<std::uint64_t, ESM::RefNum> refNumByOwner;
        std::size_t totalPiecesIn = 0;

        for (const auto* ref : bucket.members)
        {
            const auto it = mEntries.find(ref);
            if (it == mEntries.end())
                continue;
            const std::uint64_t ownerId = static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(ref));
            if (isProp && it->second.refNum.isSet())
                refNumByOwner.emplace(ownerId, it->second.refNum);

            for (const auto& piece : it->second.pieces)
            {
                if (piece.positions.empty() || piece.indices.empty())
                    continue;
                ++totalPiecesIn;
                SceneUtil::StaticBatchInput in;
                in.ownerId = ownerId;
                in.stateSet = piece.stateSet;
                in.positions.reserve(piece.positions.size());
                for (const osg::Vec3d& p : piece.positions)
                    in.positions.emplace_back(osg::Vec3f(p - origin));
                in.normals = piece.normals;
                in.tangents = piece.tangents;
                in.colors = piece.colors;
                for (const auto& [u, vec] : piece.uvs)
                {
                    if (u < 4)
                    {
                        in.uvs[u] = vec;
                        in.uvMask |= static_cast<std::uint8_t>(1u << u);
                    }
                }
                in.indices.assign(piece.indices.begin(), piece.indices.end());
                inputs.push_back(std::move(in));
            }
        }

        if (inputs.empty())
            return;

        std::vector<const SceneUtil::StaticBatchInput*> inputPtrs;
        inputPtrs.reserve(inputs.size());
        for (const auto& in : inputs)
            inputPtrs.push_back(&in);

        SceneUtil::StaticBatchBuilder builder;
        SceneUtil::StaticBatchBuildResult built = builder.build(inputPtrs);

        osg::ref_ptr<SceneUtil::PositionAttitudeTransform> group = new SceneUtil::PositionAttitudeTransform;
        group->setPosition(osg::Vec3f(origin));
        group->setNodeMask(isProp ? Mask_Object : Mask_Actor);
        group->addCullCallback(new SceneUtil::LightListCallback);

        auto attachRefnumMarkers = [&](osg::Object& obj, const std::vector<SceneUtil::StaticBatchVertexSpan>& spans) {
            if (!isProp)
                return;
            for (const auto& span : spans)
            {
                if (span.numVertices == 0)
                    continue;
                ESM::RefNum refNum;
                if (auto rit = refNumByOwner.find(span.ownerId); rit != refNumByOwner.end())
                    refNum = rit->second;
                SceneUtil::addUserData(obj, RefnumMarker{ refNum, span.numVertices });
            }
        };

        bucket.staticBatches.reserve(built.batches.size());
        std::size_t totalSubBatches = 0;
        for (auto& be : built.batches)
        {
            if (!be.drawable)
                continue;
            attachRefnumMarkers(*be.drawable, be.vertexSpans);
            group->addChild(be.drawable);
            totalSubBatches += be.drawable->getSubBatchCount();

            StaticBatchGroup sbg;
            sbg.initialIndices = be.drawable->getTotalIndexCount();
            sbg.liveIndices = sbg.initialIndices;
            sbg.drawable = std::move(be.drawable);
            sbg.owners = std::move(be.owners);
            bucket.staticBatches.push_back(std::move(sbg));
        }

        bucket.groups.reserve(built.fallbacks.size());
        for (auto& fe : built.fallbacks)
        {
            if (!fe.geometry)
                continue;
            if (const auto* ss = fe.geometry->getStateSet(); ss && ss->getBinName() == "BloodDecal")
                fe.geometry->setNodeMask(Mask_Effect);
            attachRefnumMarkers(*fe.geometry, fe.vertexSpans);
            group->addChild(fe.geometry);

            BucketGroup bg;
            bg.geom = std::move(fe.geometry);
            bg.fullIndices.assign(fe.fullIndices.begin(), fe.fullIndices.end());
            bg.slices.reserve(fe.slices.size());
            for (const auto& sl : fe.slices)
            {
                bg.slices.push_back({ reinterpret_cast<const MWWorld::LiveCellRefBase*>(
                                          static_cast<std::uintptr_t>(sl.ownerId)),
                    sl.indexOffset, sl.indexCount, true });
            }
            bucket.groups.push_back(std::move(bg));
        }

        if (SceneUtil::RenderProfiler::enabled())
        {
            Log(Debug::Verbose) << "CorpseBatcher rebuild kind=" << (isProp ? "prop" : "corpse")
                                << " members=" << bucket.members.size() << " pieces=" << totalPiecesIn
                                << " staticBatches=" << bucket.staticBatches.size()
                                << " subBatches=" << totalSubBatches
                                << " fallbacks=" << bucket.groups.size();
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
                    node->setNodeMask(it->second.hiddenMask());
                    it->second.hidden = true;
                    if (auto anim = it->second.animation.get())
                        anim->mCorpseBatchState = Animation::CorpseBatchState::Published;
                }
            }
        }
    }

    void CorpseBatcher::update()
    {
        ++mUpdateFrame;
        mCorpseRegistrationsThisFrame = 0;
        if (!mPropSnapshotRetry.empty() && (mUpdateFrame % sPropSnapshotRetryFrames == 0))
        {
            const std::uint64_t now = mUpdateFrame;
            std::erase_if(mPropSnapshotRetry, [now](const auto& kv) {
                return now >= kv.second.retryAfterFrame || !kv.second.baseNode.valid();
            });
        }
        if (mMergedStateCache.size() >= mNextCachePrune)
        {
            pruneMergedStateCache();
            mNextCachePrune = mMergedStateCache.size() + std::max<std::size_t>(256, mMergedStateCache.size() / 2);
        }
        const bool prof = SceneUtil::RenderProfiler::enabled();
        const auto start = prof ? SceneUtil::RenderProfiler::Clock::now() : SceneUtil::RenderProfiler::Clock::time_point{};
        mDropSlot = (mDropSlot + 1) % mDeferredDrops.size();
        for (auto& obj : mDeferredDrops[mDropSlot])
            mUnrefQueue.push(std::make_shared<osg::ref_ptr<osg::Object>>(std::move(obj)));
        mDeferredDrops[mDropSlot].clear();

        if (mBuckets.empty())
        {
            if (prof)
                SceneUtil::RenderProfiler::current().corpseBatchUpdateMs += SceneUtil::RenderProfiler::elapsedMs(start);
            return;
        }

        mScratchUrgentIds.clear();
        mScratchPatchIds.clear();
        mScratchDeferredIds.clear();
        for (const auto& [id, bucket] : mBuckets)
        {
            if (bucket.urgent || ((bucket.dirty || bucket.needsCompact) && bucket.members.empty()))
                mScratchUrgentIds.push_back(id);
            else if (bucket.urgentIndexPatch)
                mScratchPatchIds.push_back(id);
            else if (bucket.dirty || bucket.needsCompact)
                mScratchDeferredIds.push_back(id);
        }

        for (std::uint64_t id : mScratchUrgentIds)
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

        for (std::uint64_t id : mScratchPatchIds)
        {
            auto it = mBuckets.find(id);
            if (it == mBuckets.end())
                continue;
            patchBucketIndices(it->second);
        }

        int built = 0;
        for (std::uint64_t id : mScratchDeferredIds)
        {
            if (built >= sMaxNewBucketsPerFrame)
                break;
            auto it = mBuckets.find(id);
            if (it == mBuckets.end())
                continue;
            rebuildBucket(it->second);
            if (it->second.members.empty())
            {
                mBucketIndex.erase(it->second.key);
                mBuckets.erase(it);
            }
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
