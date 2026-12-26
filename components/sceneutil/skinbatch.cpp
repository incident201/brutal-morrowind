#include "riggeometry.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <unordered_map>
#include <unordered_set>

#include <osg/Billboard>
#include <osg/ClipNode>
#include <osg/LOD>
#include <osg/LightSource>
#include <osg/MatrixTransform>
#include <osg/OccluderNode>
#include <osg/Sequence>
#include <osg/Switch>
#include <osgParticle/ParticleSystem>
#include <osgUtil/CullVisitor>

#include <components/debug/debuglog.hpp>

#include "batchexecutor.hpp"
#include "batchgeometry.hpp"
#include "batchsettings.hpp"
#include "lightmanager.hpp"
#include "positionattitudetransform.hpp"
#include "renderprofiler.hpp"
#include "skeleton.hpp"
#include "skinbatchdrawables.hpp"
#include "util.hpp"

namespace SceneUtil
{
    namespace
    {
        inline std::size_t align16(std::size_t n) noexcept
        {
            return (n + 15u) & ~std::size_t(15u);
        }

        // Access OSG's protected CullStack::createOrReuseMatrix without UB or per-leaf heap allocs.
        struct CullStackAccess : osg::CullStack
        {
            static osg::RefMatrix* reuseMatrix(osg::CullStack& cs, const osg::Matrix& value)
            {
                return (cs.*(&CullStackAccess::createOrReuseMatrix))(value);
            }
        };

        struct WorldSubIndexCopy
        {
            std::uint32_t srcIndexOffset = 0;
            std::uint32_t dstIndexOffset = 0;
            std::uint32_t indexCount = 0;
        };

        struct SkinTask
        {
            enum class Mode : std::uint8_t
            {
                Solo = 0,
                BatchedSkin,
                WorldCopy,
            };

            Mode mode = Mode::Solo;
            bool useCofactorNormals = false;
            RigGeometry* rig = nullptr;
            osg::Matrixf skinMatrix;
            osg::Matrixf localToOut;
            osg::Vec3f* posDst = nullptr;
            osg::Vec3f* normDst = nullptr;
            osg::Vec4f* tangDst = nullptr;
            std::size_t expectedVerts = 0;

            // WorldCopy payload (copies static colors/UVs + offsets indices into world ring buffer).
            const osg::Vec4f* srcColors = nullptr;
            std::array<const osg::Vec2f*, 4> srcUvs{};
            const std::uint32_t* srcIndices = nullptr;
            osg::Vec4f* colorDst = nullptr;
            std::array<osg::Vec2f*, 4> uvDst{};
            std::uint32_t* idxBase = nullptr;
            std::uint32_t vertBase = 0;
            std::uint32_t copyVerts = 0;
            std::uint32_t subCopyOffset = 0;
            std::uint32_t subCopyCount = 0;
        };

        struct SkinWork
        {
            std::vector<osg::observer_ptr<RigGeometry>> pending;
            std::vector<SkinTask> tasks;
            std::vector<WorldSubIndexCopy> worldSubCopies;
            BatchExecutor executor;

            struct alignas(64) WorkerAccum
            {
                double skinMs = 0.0;
                std::uint32_t verts = 0;
                std::uint32_t executed = 0;
                std::uint32_t skippedPose = 0;
            };
            std::array<WorkerAccum, BatchExecutor::MaxWorkers + 1> accums{};
        };

        SkinWork& skinPool()
        {
            static SkinWork sPool;
            return sPool;
        }

        osg::ref_ptr<const osg::StateSet> mergeRigStateSetStack(
            const std::vector<osg::observer_ptr<const osg::StateSet>>& ancestors, const osg::StateSet* rigSS,
            const osg::StateSet* geomSS)
        {
            std::vector<osg::ref_ptr<const osg::StateSet>> keepAlive;
            keepAlive.reserve(ancestors.size());
            std::vector<const osg::StateSet*> stack;
            stack.reserve(ancestors.size() + 2);
            auto pushIfNonEmpty = [&](const osg::StateSet* ss) -> bool {
                if (!ss)
                    return true;
                // Check callbacks on every input StateSet before skipping empty ones or merging,
                // because osg::StateSet::merge() does not copy UpdateCallback / EventCallback.
                if (BatchStateUtil::hasDynamicCallbacks(ss))
                    return false;
                if (ss->getAttributeList().empty() && ss->getTextureAttributeList().empty()
                    && ss->getUniformList().empty() && ss->getModeList().empty() && ss->getTextureModeList().empty()
                    && ss->getDefineList().empty() && ss->getRenderingHint() == osg::StateSet::DEFAULT_BIN
                    && ss->getRenderBinMode() == osg::StateSet::INHERIT_RENDERBIN_DETAILS)
                    return true;
                stack.push_back(ss);
                return true;
            };
            for (const auto& weakSS : ancestors)
            {
                osg::ref_ptr<const osg::StateSet> ss;
                if (weakSS.lock(ss))
                {
                    if (!pushIfNonEmpty(ss.get()))
                        return nullptr;
                    keepAlive.push_back(std::move(ss));
                }
            }
            if (!pushIfNonEmpty(rigSS) || !pushIfNonEmpty(geomSS))
                return nullptr;
            if (stack.empty())
                return nullptr;
            if (stack.size() == 1)
                return stack[0];
            osg::ref_ptr<osg::StateSet> merged = new osg::StateSet(*stack[0], osg::CopyOp::SHALLOW_COPY);
            for (std::size_t i = 1; i < stack.size(); ++i)
                merged->merge(*stack[i]);
            return merged;
        }

        struct WorldSkinTileKey
        {
            int x = 0;
            int y = 0;
            int z = 0;
            bool operator==(const WorldSkinTileKey& o) const noexcept { return x == o.x && y == o.y && z == o.z; }
        };

        struct WorldSkinTileKeyHash
        {
            std::size_t operator()(const WorldSkinTileKey& k) const noexcept
            {
                std::size_t h = static_cast<std::size_t>(k.x) * 73856093u;
                h ^= static_cast<std::size_t>(k.y) * 19349663u;
                h ^= static_cast<std::size_t>(k.z) * 83492791u;
                return h;
            }
        };

        struct WorldSkinManager
        {
            static constexpr float kTileSizeXY = 768.f;
            static constexpr float kTileSizeZ = 1024.f;
            static constexpr std::size_t kMinSkeletonsToMerge = 4;
            static constexpr std::uint32_t kEmptyFramesBeforeCleanup = 120;

            struct Bucket
            {
                osg::ref_ptr<WorldSkinDrawable> drawable;
                unsigned int lastActiveFrame = 0;
                unsigned int idleFrames = 0;
            };

            struct Tile
            {
                osg::ref_ptr<osg::Group> group;
                std::unordered_map<std::string, Bucket> buckets;
            };

            osg::observer_ptr<osg::Group> sceneRoot;
            osg::ref_ptr<osg::Group> root;
            osg::Node::NodeMask actorMask = 0;
            std::unordered_map<WorldSkinTileKey, Tile, WorldSkinTileKeyHash> tiles;

            static WorldSkinManager& instance()
            {
                static WorldSkinManager sMgr;
                return sMgr;
            }

            static WorldSkinTileKey tileForPos(const osg::Vec3f& p) noexcept
            {
                return WorldSkinTileKey{
                    static_cast<int>(std::floor((p.x() + 0.5f * kTileSizeXY) / kTileSizeXY)),
                    static_cast<int>(std::floor((p.y() + 0.5f * kTileSizeXY) / kTileSizeXY)),
                    static_cast<int>(std::floor((p.z() + 0.5f * kTileSizeZ) / kTileSizeZ)),
                };
            }

            void setSceneRoot(osg::Group* newSceneRoot, osg::Node::NodeMask newActorMask)
            {
                if (osg::ref_ptr<osg::Group> oldScene; sceneRoot.lock(oldScene) && root)
                    oldScene->removeChild(root);
                tiles.clear();
                root = nullptr;
                sceneRoot = nullptr;
                actorMask = 0;

                if (!newSceneRoot || newActorMask == 0 || !BatchSettings::get().worldSkin)
                    return;

                sceneRoot = newSceneRoot;
                actorMask = newActorMask;
                root = new osg::Group;
                root->setName("DynamicSkinWorldRoot");
                root->setNodeMask(newActorMask);
                root->setDataVariance(osg::Object::STATIC);
                newSceneRoot->addChild(root);
            }

            WorldSkinDrawable* getOrCreateBucket(const WorldSkinTileKey& tileKey, const std::string& partKey,
                osg::StateSet* stateSet, osg::Node::NodeMask partMask, unsigned int frameNumber)
            {
                if (!root)
                    return nullptr;
                auto [tit, tileIns] = tiles.try_emplace(tileKey);
                Tile& tile = tit->second;
                if (tileIns)
                {
                    tile.group = new osg::Group;
                    tile.group->setName("DynamicSkinWorldTile");
                    tile.group->setNodeMask(actorMask);
                    tile.group->addCullCallback(new SceneUtil::LightListCallback);
                    tile.group->setDataVariance(osg::Object::STATIC);
                    root->addChild(tile.group);
                }
                auto [bit, bIns] = tile.buckets.try_emplace(partKey);
                Bucket& b = bit->second;
                if (bIns)
                {
                    b.drawable = new WorldSkinDrawable(stateSet, partMask);
                    tile.group->addChild(b.drawable);
                }
                b.lastActiveFrame = frameNumber;
                b.idleFrames = 0;
                return b.drawable.get();
            }

            void publishEmptyStale(unsigned int frameNumber)
            {
                for (auto tit = tiles.begin(); tit != tiles.end();)
                {
                    Tile& tile = tit->second;
                    // A busy street may keep one tile alive for the entire session.
                    // Expire each unused material independently of its neighbours.
                    for (auto bit = tile.buckets.begin(); bit != tile.buckets.end();)
                    {
                        Bucket& bucket = bit->second;
                        if (bucket.lastActiveFrame != frameNumber)
                        {
                            if (!bucket.idleFrames)
                                bucket.drawable->publishEmpty(frameNumber);
                            if (++bucket.idleFrames >= kEmptyFramesBeforeCleanup)
                            {
                                tile.group->removeChild(bucket.drawable);
                                bit = tile.buckets.erase(bit);
                                continue;
                            }
                        }
                        ++bit;
                    }
                    if (tile.buckets.empty())
                    {
                        root->removeChild(tile.group);
                        tit = tiles.erase(tit);
                    }
                    else
                        ++tit;
                }
            }
        };

        bool isEmptyStateSet(const osg::StateSet* ss) noexcept
        {
            if (!ss)
                return true;
            if (ss->getUpdateCallback() || ss->getEventCallback())
                return false;
            return ss->getAttributeList().empty() && ss->getTextureAttributeList().empty()
                && ss->getUniformList().empty() && ss->getModeList().empty() && ss->getTextureModeList().empty()
                && ss->getDefineList().empty() && ss->getRenderingHint() == osg::StateSet::DEFAULT_BIN
                && ss->getRenderBinMode() == osg::StateSet::INHERIT_RENDERBIN_DETAILS;
        }

        bool tryExtractWorldTransform(Skeleton* skel, const osg::Group* sceneRoot, osg::Node::NodeMask actorMask,
            osg::Matrixf& outSkelToWorld, osg::Vec3f& outWorldPos, bool& outNonUniformScale,
            const char** outRejectReason = nullptr)
        {
            auto reject = [&](const char* r) {
                if (outRejectReason)
                    *outRejectReason = r;
                return false;
            };
            if (!skel || !sceneRoot || actorMask == 0)
                return reject("null");
            auto isAllowedCullCallbacks = [](osg::Node* n) -> bool {
                for (osg::Callback* cb = n->getCullCallback(); cb != nullptr; cb = cb->getNestedCallback())
                {
                    auto* llc = dynamic_cast<SceneUtil::LightListCallback*>(cb);
                    if (!llc || !llc->getIgnoredLightSources().empty())
                        return false;
                }
                return true;
            };
            if (!isEmptyStateSet(skel->getStateSet()))
                return reject("skel_stateset");
            if (!isAllowedCullCallbacks(skel))
                return reject("skel_cullcb");
            if (skel->getNumParents() != 1)
                return reject("skel_parents");

            const osg::Transform* transforms[8];
            std::size_t numTransforms = 0;
            bool sawActorPat = false;
            bool reachedSceneRoot = false;

            osg::Node* cur = skel->getParent(0);
            for (int depth = 0; cur && depth < 8; ++depth)
            {
                if (cur == sceneRoot)
                {
                    reachedSceneRoot = true;
                    break;
                }
                if ((cur->getNodeMask() & actorMask) == 0)
                    return reject("anc_mask");
                if (!isEmptyStateSet(cur->getStateSet()))
                    return reject("anc_stateset");
                if (!isAllowedCullCallbacks(cur))
                    return reject("anc_cullcb");
                if (const auto* pat = dynamic_cast<const SceneUtil::PositionAttitudeTransform*>(cur))
                {
                    if (pat->getNodeMask() != actorMask)
                        return reject("pat_mask");
                    sawActorPat = true;
                }
                if (const osg::Transform* tr = cur->asTransform())
                {
                    if (numTransforms >= std::size(transforms))
                        return reject("tr_depth");
                    transforms[numTransforms++] = tr;
                }
                if (cur->getNumParents() != 1)
                    return reject("anc_parents");
                cur = cur->getParent(0);
            }

            if (!reachedSceneRoot || !sawActorPat || numTransforms == 0)
                return reject(!reachedSceneRoot ? "no_sceneroot" : (!sawActorPat ? "no_pat" : "no_tr"));

            osg::Matrixd m;
            m.makeIdentity();
            for (std::size_t i = numTransforms; i > 0; --i)
                transforms[i - 1]->computeLocalToWorldMatrix(m, nullptr);

            const osg::Vec3d trans = m.getTrans();
            if (std::abs(trans.x()) > 500000.0 || std::abs(trans.y()) > 500000.0 || std::abs(trans.z()) > 500000.0)
                return reject("far_origin");

            // Require positive determinant (no mirrored winding); allow non-uniform race scale
            // (e.g. Bosmer height=0.90, weight=1.00) using exact cofactor normal matrices.
            const osg::Vec3d rx(m(0, 0), m(0, 1), m(0, 2));
            const osg::Vec3d ry(m(1, 0), m(1, 1), m(1, 2));
            const osg::Vec3d rz(m(2, 0), m(2, 1), m(2, 2));
            const double lx2 = rx.length2();
            const double ly2 = ry.length2();
            const double lz2 = rz.length2();
            if (lx2 < 1e-6 || ly2 < 1e-6 || lz2 < 1e-6)
                return reject("zero_scale");
            const double det = (rx ^ ry) * rz;
            if (det <= 1e-6)
                return reject("neg_det");

            const double tol = 2e-3 * lx2;
            outNonUniformScale = (std::abs(ly2 - lx2) > tol || std::abs(lz2 - lx2) > tol || std::abs(rx * ry) > tol
                || std::abs(rx * rz) > tol || std::abs(ry * rz) > tol);

            outSkelToWorld = osg::Matrixf(m);
            outWorldPos.set(
                static_cast<float>(trans.x()), static_cast<float>(trans.y()), static_cast<float>(trans.z()));
            return true;
        }
    }

    void RigGeometry::setWorldSkinRoot(osg::Group* sceneRoot, osg::Node::NodeMask actorMask)
    {
        WorldSkinManager::instance().setSceneRoot(sceneRoot, actorMask);
    }

    osg::Group* RigGeometry::getWorldSkinRoot()
    {
        return WorldSkinManager::instance().root.get();
    }

    struct DynamicSkinBatch
    {
        struct RigSlot
        {
            osg::observer_ptr<RigGeometry> rig;
            const osg::Geometry* sourceGeom = nullptr;
            const osg::StateSet* rigStateSet = nullptr;
            osg::Node::NodeMask effectiveNodeMask = ~0u;
            std::uint32_t vertOffset = 0;
            std::uint32_t vertCount = 0;

            bool matches(const osg::Geometry* source, const osg::StateSet* state) const
            {
                return source && source == sourceGeom && state == rigStateSet && source->getVertexArray()
                    && source->getVertexArray()->getNumElements() == vertCount;
            }
        };

        struct Partition
        {
            osg::ref_ptr<DynamicSkinDrawable> drawable;
            std::shared_ptr<const DynamicSkinDrawable::Snapshot> snapshot;
            std::string worldPartitionKey;
            std::vector<RigSlot> rigs;
            std::uint32_t totalVerts = 0;
            osg::Node::NodeMask effectiveNodeMask = ~0u;
            std::uint8_t uvMask = 0;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasColors = false;
            unsigned int worldBatchedFrame = 0;
        };

        struct UnbatchedLeaf
        {
            osg::observer_ptr<osg::Drawable> drawable;
            std::vector<osg::observer_ptr<osg::Node>> chain;
        };

        struct ExcludedBoundNode
        {
            osg::observer_ptr<osg::Node> node;
            std::vector<osg::observer_ptr<osg::Transform>> transforms;
        };

        struct CullFastPathEntry
        {
            bool built = false;
            bool valid = false;
            bool excludedBoundsValid = false;
            unsigned int version = 0;
            osg::Node::NodeMask travMask = 0;
            osg::Node::NodeMask excludedMaskUnion = 0;
            std::uint64_t lastUseStamp = 0;
            std::vector<UnbatchedLeaf> unbatchedLeaves;
            std::vector<ExcludedBoundNode> excludedBoundNodes;
            std::vector<osg::observer_ptr<osg::Node>> zeroMaskNodes;
        };
        static constexpr std::size_t kCullFastPathCacheSize = 4;

        unsigned int structureVersion = 0;
        unsigned int lastStreamedFrame = 0;
        unsigned int lastValidatedFrame = 0;
        unsigned int lastCullMarkedFrame = 0;
        bool incomplete = false;
        std::vector<Partition> partitions;
        std::unordered_set<const RigGeometry*> batchedSet;

        // Cached Cull fast-path state keyed by traversal mask so main camera,
        // shadow cascades, and water reflection do not thrash each other.
        std::array<CullFastPathEntry, kCullFastPathCacheSize> cullFastPathCache{};
        std::uint64_t cullFastPathClock = 0;

        // Cached Update fast-path state (skips bone MatrixTransform traversal when Skeleton
        // has no Group/Transform UpdateCallbacks beneath it, running any leaf Drawable
        // callbacks like MorphGeometry directly).
        bool updateFastPathBuilt = false;
        bool updateFastPathValid = false;
        unsigned int updateFastPathVersion = 0;
        unsigned int updateFastPathReqCount = 0;
        std::vector<osg::observer_ptr<osg::Drawable>> updateCallbackDrawables;
        std::vector<osg::observer_ptr<osg::Node>> updateZeroMaskNodes;
    };

    namespace
    {
        bool isRigVisibleInSkeleton(const RigGeometry& rig, const Skeleton* skel)
        {
            if (!skel || rig.getNodeMask() == 0 || rig.getNumParents() == 0)
                return false;
            const osg::Node* cur = &rig;
            while (cur && cur != skel)
            {
                if (cur->getNodeMask() == 0)
                    return false;
                const unsigned int np = cur->getNumParents();
                if (np == 0)
                    return false;
                if (np == 1)
                {
                    cur = cur->getParent(0);
                    continue;
                }
                const osg::NodePathList paths = cur->getParentalNodePaths(const_cast<Skeleton*>(skel));
                for (const auto& path : paths)
                {
                    if (path.empty() || path.front() != skel)
                        continue;
                    bool ok = true;
                    for (std::size_t i = 1; i < path.size(); ++i)
                    {
                        if (path[i]->getNodeMask() == 0)
                        {
                            ok = false;
                            break;
                        }
                    }
                    if (ok)
                        return true;
                }
                return false;
            }
            return cur == skel;
        }
    }

    void RigGeometry::queueSkinning()
    {
        skinPool().pending.push_back(this);
    }

    void RigGeometry::clearPendingSkinning()
    {
        skinPool().pending.clear();
    }

    void RigGeometry::cullDynamicSkinBatch(Skeleton& skeleton, osgUtil::CullVisitor* cv)
    {
        const auto& batch = skeleton.getDynamicSkinBatch();
        const unsigned int frameNumber = cv->getTraversalNumber();
        if (!batch || !frameNumber || batch->lastStreamedFrame != frameNumber)
            return;

        // Keep batched RigGeometries marked visible for the next frame's
        // updateBounds() parallel-skinning queue even when Skeleton Cull
        // fast-path or WorldSkinBatcher skips individual RigGeometry submission.
        // Mark once per frame (avoid repeating across reflection/refraction/shadow cameras).
        if (batch->lastCullMarkedFrame != frameNumber)
        {
            batch->lastCullMarkedFrame = frameNumber;
            for (const auto& part : batch->partitions)
            {
                for (const auto& rs : part.rigs)
                {
                    if (osg::ref_ptr<RigGeometry> r; rs.rig.lock(r))
                        r->mLastCullTraversal = frameNumber;
                }
            }
        }

        for (const auto& part : batch->partitions)
        {
            if (part.worldBatchedFrame == frameNumber)
                continue;
            if (part.drawable && cv->validNodeMask(*part.drawable))
            {
                cv->pushOntoNodePath(part.drawable.get());
                cv->apply(*part.drawable);
                cv->popFromNodePath();
            }
        }
    }

    bool RigGeometry::tryCullDynamicSkinFastPath(Skeleton& skeleton, osgUtil::CullVisitor* cv)
    {
        if (!BatchSettings::get().skeletonFastPath)
            return false;

        const auto& batch = skeleton.getDynamicSkinBatch();
        if (!batch || batch->incomplete || !batch->lastStreamedFrame
            || batch->lastStreamedFrame != cv->getTraversalNumber())
            return false;

        const unsigned int cullVer = skeleton.getCullCacheVersion();
        const osg::Node::NodeMask travMask = cv->getTraversalMask();

        DynamicSkinBatch::CullFastPathEntry* entry = nullptr;
        for (auto& slot : batch->cullFastPathCache)
        {
            if (slot.built && slot.version == cullVer && slot.travMask == travMask)
            {
                entry = &slot;
                break;
            }
        }
        bool needBuild = false;
        if (!entry)
        {
            // Reuse an empty/stale slot first; otherwise evict the least-recently-used slot.
            for (auto& slot : batch->cullFastPathCache)
            {
                if (!slot.built || slot.version != cullVer)
                {
                    entry = &slot;
                    break;
                }
            }
            if (!entry)
            {
                entry = &batch->cullFastPathCache[0];
                for (std::size_t i = 1; i < batch->cullFastPathCache.size(); ++i)
                {
                    if (batch->cullFastPathCache[i].lastUseStamp < entry->lastUseStamp)
                        entry = &batch->cullFastPathCache[i];
                }
            }
            needBuild = true;
        }
        else if (entry->valid)
        {
            for (const auto& obs : entry->zeroMaskNodes)
            {
                osg::ref_ptr<osg::Node> n;
                if (!obs.lock(n) || n->getNodeMask() != 0)
                {
                    needBuild = true;
                    break;
                }
            }
        }

        if (needBuild)
        {
            entry->built = true;
            entry->version = cullVer;
            entry->travMask = travMask;
            entry->valid = true;
            entry->excludedBoundsValid = true;
            entry->excludedMaskUnion = 0;
            entry->unbatchedLeaves.clear();
            entry->excludedBoundNodes.clear();
            entry->zeroMaskNodes.clear();

            struct FastPathCollector : osg::NodeVisitor
            {
                const DynamicSkinBatch& batch;
                osg::Node::NodeMask mask;
                std::vector<osg::Node*> stack;
                bool ok = true;
                bool excludedBoundsOk = true;
                osg::Node::NodeMask excludedUnion = 0;
                std::vector<DynamicSkinBatch::UnbatchedLeaf> leaves;
                std::vector<DynamicSkinBatch::ExcludedBoundNode> excludedNodes;
                std::vector<osg::observer_ptr<osg::Node>> zeroMaskNodes;

                FastPathCollector(const DynamicSkinBatch& b, osg::Node::NodeMask m)
                    : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                    , batch(b)
                    , mask(m)
                {
                    // Visit NodeMask == 0 children so checkNodeCommon() can record them in zeroMaskNodes.
                    setNodeMaskOverride(~0u);
                }

                bool checkNodeCommon(osg::Node& node)
                {
                    const osg::Node::NodeMask nm = node.getNodeMask();
                    if ((nm & mask) == 0)
                    {
                        if (nm == 0)
                        {
                            zeroMaskNodes.emplace_back(&node);
                        }
                        else
                        {
                            excludedUnion |= nm;
                            const auto* grp = node.asGroup();
                            if (!grp || grp->getNumChildren() > 0)
                            {
                                DynamicSkinBatch::ExcludedBoundNode exNode;
                                exNode.node = &node;
                                for (osg::Node* anc : stack)
                                {
                                    if (auto* xf = anc->asTransform())
                                    {
                                        if (xf->getReferenceFrame() != osg::Transform::RELATIVE_RF)
                                        {
                                            excludedBoundsOk = false;
                                            return false;
                                        }
                                        exNode.transforms.emplace_back(xf);
                                    }
                                }
                                excludedNodes.push_back(std::move(exNode));
                            }
                        }
                        return false;
                    }
                    if (node.getCullCallback() != nullptr)
                    {
                        ok = false;
                        return false;
                    }
                    return true;
                }

                void apply(osg::Node& node) override
                {
                    if (!ok || !checkNodeCommon(node))
                        return;
                    if (const auto* xf = node.asTransform();
                        xf && xf->getReferenceFrame() != osg::Transform::RELATIVE_RF)
                    {
                        ok = false;
                        return;
                    }
                    if (dynamic_cast<const osg::Switch*>(&node) || dynamic_cast<const osg::LOD*>(&node)
                        || dynamic_cast<const osg::Sequence*>(&node) || dynamic_cast<const osg::Billboard*>(&node)
                        || dynamic_cast<const osg::LightSource*>(&node) || dynamic_cast<const osg::ClipNode*>(&node)
                        || dynamic_cast<const osg::OccluderNode*>(&node))
                    {
                        ok = false;
                        return;
                    }
                    stack.push_back(&node);
                    traverse(node);
                    stack.pop_back();
                }

                void apply(osg::Drawable& drawable) override
                {
                    if (!ok || !checkNodeCommon(drawable))
                        return;
                    if (const auto* rig = dynamic_cast<const RigGeometry*>(&drawable))
                    {
                        if (!batch.batchedSet.contains(rig))
                            ok = false;
                        return;
                    }
                    if (BatchStateUtil::hasDynamicCallbacks(drawable.getStateSet())
                        || dynamic_cast<const osgParticle::ParticleSystem*>(&drawable))
                    {
                        ok = false;
                        return;
                    }
                    if (leaves.size() >= 4)
                    {
                        ok = false;
                        return;
                    }
                    DynamicSkinBatch::UnbatchedLeaf leaf;
                    leaf.drawable = &drawable;
                    leaf.chain.reserve(stack.size());
                    for (osg::Node* n : stack)
                        leaf.chain.emplace_back(n);
                    leaves.push_back(std::move(leaf));
                }
            };

            FastPathCollector collector(*batch, travMask);
            skeleton.osg::Group::traverse(collector);
            entry->valid = collector.ok;
            entry->excludedMaskUnion = collector.excludedUnion;
            entry->excludedBoundsValid = collector.excludedBoundsOk;
            if (collector.ok)
            {
                entry->unbatchedLeaves = std::move(collector.leaves);
                entry->zeroMaskNodes = std::move(collector.zeroMaskNodes);
                if (collector.excludedBoundsOk)
                    entry->excludedBoundNodes = std::move(collector.excludedNodes);
            }
        }

        entry->lastUseStamp = ++batch->cullFastPathClock;
        if (!entry->valid)
            return false;

        // Verify observers are alive before skipping bone traversal.
        for (const auto& leaf : entry->unbatchedLeaves)
        {
            if (!leaf.drawable.valid())
            {
                entry->built = false;
                return false;
            }
            for (const auto& obs : leaf.chain)
            {
                osg::ref_ptr<osg::Node> n;
                if (!obs.lock(n))
                {
                    entry->built = false;
                    return false;
                }
                if (const osg::Transform* tr = n->asTransform();
                    tr && tr->getReferenceFrame() != osg::Transform::RELATIVE_RF)
                {
                    entry->built = false;
                    return false;
                }
            }
        }

        // Cull the 0..4 remaining unbatched drawables (e.g. MorphGeometry head) with their
        // exact bone transform chain and ancestor StateSets.
        for (const auto& leaf : entry->unbatchedLeaves)
        {
            osg::ref_ptr<osg::Drawable> drw;
            if (!leaf.drawable.lock(drw) || !cv->validNodeMask(*drw))
                continue;

            bool maskOk = true;
            bool hasTransform = false;
            osg::Matrix accum;
            unsigned int pushedStateSets = 0;
            osg::Node* pushedNodes[32];
            unsigned int pushedNodeCount = 0;

            for (const auto& obs : leaf.chain)
            {
                osg::ref_ptr<osg::Node> n;
                if (!obs.lock(n) || !cv->validNodeMask(*n))
                {
                    maskOk = false;
                    break;
                }
                if (const osg::Transform* tr = n->asTransform())
                {
                    if (const osg::MatrixTransform* mt = tr->asMatrixTransform())
                    {
                        if (!mt->getMatrix().isIdentity())
                        {
                            accum.preMult(mt->getMatrix());
                            hasTransform = true;
                        }
                    }
                    else
                    {
                        tr->computeLocalToWorldMatrix(accum, cv);
                        hasTransform = true;
                    }
                }
                if (const osg::StateSet* ss = n->getStateSet())
                {
                    cv->pushStateSet(ss);
                    ++pushedStateSets;
                }
                if (pushedNodeCount < std::size(pushedNodes))
                {
                    cv->pushOntoNodePath(n.get());
                    pushedNodes[pushedNodeCount++] = n.get();
                }
            }

            if (maskOk)
            {
                bool pushedMV = false;
                if (hasTransform)
                {
                    osg::RefMatrix* mv = CullStackAccess::reuseMatrix(*cv, *cv->getModelViewMatrix());
                    mv->preMult(accum);
                    cv->pushModelViewMatrix(mv, osg::Transform::RELATIVE_RF);
                    pushedMV = true;
                }
                // Use accept(*cv) rather than cv->apply(*drw) so custom drawables
                // such as SceneUtil::MorphGeometry (NPC faces) execute their own
                // accept() -> cull() path and push their StateSet/NodePath properly.
                drw->accept(*cv);
                if (pushedMV)
                    cv->popModelViewMatrix();
            }

            while (pushedNodeCount-- > 0)
                cv->popFromNodePath();
            while (pushedStateSets-- > 0)
                cv->popStateSet();
        }

        cullDynamicSkinBatch(skeleton, cv);
        return true;
    }

    bool RigGeometry::tryUpdateDynamicSkinFastPath(Skeleton& skeleton, osg::NodeVisitor* nv)
    {
        if (!BatchSettings::get().skeletonFastPath || !BatchStream::skin().available())
            return false;
        const auto& batch = skeleton.getDynamicSkinBatch();
        if (!batch || batch->incomplete || batch->structureVersion != skeleton.getStructureVersion()
            || batch->partitions.empty())
            return false;

        const unsigned int cullVer = skeleton.getCullCacheVersion();
        const unsigned int reqCount = skeleton.getNumChildrenRequiringUpdateTraversal();
        bool updateZeroMaskChanged = false;
        if (batch->updateFastPathBuilt && batch->updateFastPathValid)
        {
            for (const auto& obs : batch->updateZeroMaskNodes)
            {
                osg::ref_ptr<osg::Node> n;
                if (!obs.lock(n) || n->getNodeMask() != 0)
                {
                    updateZeroMaskChanged = true;
                    break;
                }
            }
        }
        if (!batch->updateFastPathBuilt || batch->updateFastPathVersion != cullVer
            || batch->updateFastPathReqCount != reqCount || updateZeroMaskChanged)
        {
            batch->updateFastPathBuilt = true;
            batch->updateFastPathVersion = cullVer;
            batch->updateFastPathReqCount = reqCount;
            batch->updateCallbackDrawables.clear();
            batch->updateZeroMaskNodes.clear();

            struct UpdateProbe final : osg::NodeVisitor
            {
                const DynamicSkinBatch& batch;
                std::vector<osg::observer_ptr<osg::Drawable>>& cbDrawables;
                std::vector<osg::observer_ptr<osg::Node>>& zeroMaskNodes;
                bool ok = true;
                UpdateProbe(const DynamicSkinBatch& b, std::vector<osg::observer_ptr<osg::Drawable>>& cbs,
                    std::vector<osg::observer_ptr<osg::Node>>& zeros)
                    : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                    , batch(b)
                    , cbDrawables(cbs)
                    , zeroMaskNodes(zeros)
                {
                    // Visit NodeMask == 0 children so we can record them and invalidate if unhidden later.
                    setNodeMaskOverride(~0u);
                }
                void apply(osg::Node& node) override
                {
                    if (!ok)
                        return;
                    if (node.getNodeMask() == 0)
                    {
                        zeroMaskNodes.emplace_back(&node);
                        return;
                    }
                    if (node.getUpdateCallback() || BatchStateUtil::hasDynamicCallbacks(node.getStateSet())
                        || dynamic_cast<const osg::Switch*>(&node)
                        || dynamic_cast<const osg::Sequence*>(&node) || dynamic_cast<const osg::LOD*>(&node))
                    {
                        ok = false;
                        return;
                    }
                    if (node.getNumChildrenRequiringUpdateTraversal() > 0)
                        traverse(node);
                }
                void apply(osg::Drawable& drawable) override
                {
                    if (!ok)
                        return;
                    if (drawable.getNodeMask() == 0)
                    {
                        zeroMaskNodes.emplace_back(&drawable);
                        return;
                    }
                    if (dynamic_cast<const osgParticle::ParticleSystem*>(&drawable))
                    {
                        ok = false;
                        return;
                    }
                    if (const auto* rig = dynamic_cast<const RigGeometry*>(&drawable))
                    {
                        if (drawable.getUpdateCallback() != nullptr || !batch.batchedSet.contains(rig))
                            ok = false;
                        return;
                    }
                    if (drawable.getUpdateCallback() != nullptr)
                        cbDrawables.emplace_back(&drawable);
                }
            };
            UpdateProbe probe(*batch, batch->updateCallbackDrawables, batch->updateZeroMaskNodes);
            skeleton.osg::Group::traverse(probe);
            batch->updateFastPathValid = probe.ok;
            if (!probe.ok)
            {
                batch->updateCallbackDrawables.clear();
                batch->updateZeroMaskNodes.clear();
            }
        }

        if (!batch->updateFastPathValid)
            return false;

        // Pre-validate all batched rigs and updateable drawables before executing any
        // callbacks so a bailout to osg::Group::traverse never double-runs callbacks.
        for (const auto& obs : batch->updateCallbackDrawables)
        {
            osg::ref_ptr<osg::Drawable> drw;
            if (!obs.lock(drw))
            {
                batch->updateFastPathBuilt = false;
                return false;
            }
        }
        for (const auto& part : batch->partitions)
        {
            for (const auto& rs : part.rigs)
            {
                osg::ref_ptr<RigGeometry> r;
                if (!rs.rig.lock(r) || r->mSkeleton.get() != &skeleton || !r->hasValidSkinTransformCache(skeleton)
                    || !r->mData)
                    return false;
                if (!isRigVisibleInSkeleton(*r, &skeleton))
                    return false;
            }
        }

        for (const auto& obs : batch->updateCallbackDrawables)
        {
            osg::ref_ptr<osg::Drawable> drw;
            if (!obs.lock(drw) || drw->getNodeMask() == 0)
                continue;
            if (osg::Callback* cb = drw->getUpdateCallback())
                cb->run(drw.get(), nv);
        }

        const unsigned int traversalNumber = nv->getTraversalNumber();
        const unsigned int poseVersion = skeleton.getPoseVersion();
        const bool active = skeleton.getActive();
        skeleton.updateBoneMatrices(traversalNumber);
        skeleton.markBonesUpdatedByFastPath(traversalNumber);

        bool allBatchValid = true;
        for (const auto& part : batch->partitions)
        {
            for (const auto& rs : part.rigs)
            {
                osg::ref_ptr<RigGeometry> r;
                if (!rs.rig.lock(r))
                    continue;
                if (!r->refreshBatchEffectiveNodeMask()
                    || !rs.matches(r->mSourceGeometry.get(), r->getStateSet())
                    || r->mBatchEffectiveNodeMask != rs.effectiveNodeMask || r->mSurfaceDecals
                    || r->mBatchHasAncestorCullCallback)
                {
                    allBatchValid = false;
                }

                if (!active && !r->mBoundsFirstFrame && r->mLastBoundsPoseVersion == poseVersion)
                    continue;
                r->mBoundsFirstFrame = false;
                r->mLastBoundsPoseVersion = poseVersion;

                r->mSkinTransform = r->evaluateCachedSkinTransform();
                r->mBatchLocalToSkeleton = r->evaluateRigToSkeletonMatrix();
                r->mBatchLocalToSkeletonIsIdentity = r->mBatchLocalToSkeleton.isIdentity();

                osg::BoundingBox box;
                const std::size_t boneCount = r->mData->mBones.size();
                const BoneInfo* boneInfos = r->mData->mBones.data();
                const Bone* const* nodes = r->mNodes.data();
                const bool skinIsIdentity = r->mSkinTransform.isIdentity();
                for (std::size_t index = 0; index < boneCount; ++index)
                {
                    if (nodes[index] == nullptr)
                        continue;
                    osg::BoundingSpheref bs = boneInfos[index].mBoundSphere;
                    if (skinIsIdentity)
                        transformBoundingSphere(r->getBoneMatrix(index), bs);
                    else
                        transformBoundingSphere(r->getBoneMatrix(index) * r->mSkinTransform, bs);
                    box.expandBy(bs);
                }

                r->mTightBoundingBox = box;

                bool updateBox = false;
                osg::BoundingBox targetBox = box;
                if (!active)
                {
                    updateBox = (box != r->_boundingBox);
                }
                else if (!r->_boundingBox.valid() || !box.valid() || box.xMin() < r->_boundingBox.xMin()
                    || box.xMax() > r->_boundingBox.xMax() || box.yMin() < r->_boundingBox.yMin()
                    || box.yMax() > r->_boundingBox.yMax() || box.zMin() < r->_boundingBox.zMin()
                    || box.zMax() > r->_boundingBox.zMax())
                {
                    if (box.valid())
                    {
                        constexpr float kPad = 12.f;
                        targetBox.set(box.xMin() - kPad, box.yMin() - kPad, box.zMin() - kPad, box.xMax() + kPad,
                            box.yMax() + kPad, box.zMax() + kPad);
                    }
                    updateBox = true;
                }
                if (updateBox)
                {
                    r->_boundingBox = targetBox;
                    r->_boundingSphere = osg::BoundingSphere(r->_boundingBox);
                    r->_boundingSphereComputed = true;
                    for (unsigned int i = 0; i < r->getNumParents(); ++i)
                        r->getParent(i)->dirtyBound();
                    for (unsigned int i = 0; i < 2; ++i)
                    {
                        osg::Geometry& geom = *r->mGeometry[i];
                        static_cast<CopyBoundingBoxCallback*>(geom.getComputeBoundingBoxCallback())->boundingBox
                            = r->_boundingBox;
                        static_cast<CopyBoundingSphereCallback*>(geom.getComputeBoundingSphereCallback())
                            ->boundingSphere = r->_boundingSphere;
                        geom.dirtyBound();
                    }
                }

                if (r->mSourceGeometry && r->mQueuedSkinFrame != traversalNumber
                    && (active || r->mLastSkinnedPoseVersion != poseVersion)
                    && r->mLastCullTraversal + 2 >= traversalNumber)
                {
                    r->mQueuedSkinFrame = traversalNumber;
                    skinPool().pending.push_back(r.get());
                }
            }
        }
        if (allBatchValid)
            batch->lastValidatedFrame = traversalNumber;
        return true;
    }

    bool RigGeometry::tryComputeDynamicSkinBound(const Skeleton& skeleton, osg::BoundingSphere& outBound)
    {
        const auto& batch = skeleton.getDynamicSkinBatch();
        const unsigned int cullVer = skeleton.getCullCacheVersion();
        if (!batch || batch->incomplete || batch->structureVersion != skeleton.getStructureVersion()
            || batch->partitions.empty())
            return false;

        // Pick a consistent fast-path cache entry for the current cullCacheVersion, preferring
        // entries with no excluded masks (most inclusive camera) and most recent use.
        const DynamicSkinBatch::CullFastPathEntry* entry = nullptr;
        for (const auto& candidate : batch->cullFastPathCache)
        {
            if (!candidate.built || candidate.version != cullVer || !candidate.valid
                || !candidate.unbatchedLeaves.empty())
                continue;
            if (candidate.excludedMaskUnion != 0u && !candidate.excludedBoundsValid)
                continue;
            if (!entry
                || (candidate.excludedMaskUnion == 0u && entry->excludedMaskUnion != 0u)
                || (candidate.excludedMaskUnion == entry->excludedMaskUnion
                    && candidate.lastUseStamp > entry->lastUseStamp))
                entry = &candidate;
        }
        if (!entry)
            return false;
        for (const auto& obs : entry->zeroMaskNodes)
        {
            osg::ref_ptr<osg::Node> n;
            if (!obs.lock(n) || n->getNodeMask() != 0)
                return false;
        }

        osg::BoundingBox totalBox;
        for (const auto& part : batch->partitions)
        {
            for (const auto& rs : part.rigs)
            {
                osg::ref_ptr<RigGeometry> r;
                if (!rs.rig.lock(r) || !r->_boundingBox.valid())
                    return false;
                if (r->mBatchLocalToSkeletonIsIdentity)
                {
                    totalBox.expandBy(r->_boundingBox);
                }
                else
                {
                    const osg::BoundingBox& b = r->_boundingBox;
                    for (int ci = 0; ci < 8; ++ci)
                        totalBox.expandBy(b.corner(ci) * r->mBatchLocalToSkeleton);
                }
            }
        }
        for (const auto& ex : entry->excludedBoundNodes)
        {
            osg::ref_ptr<osg::Node> node;
            if (!ex.node.lock(node))
                return false;
            const osg::BoundingSphere& localBs = node->getBound();
            if (!localBs.valid())
                continue;
            osg::BoundingSpheref bs(localBs.center(), localBs.radius());
            if (!ex.transforms.empty())
            {
                osg::Matrixf mat;
                for (const auto& weakT : ex.transforms)
                {
                    osg::ref_ptr<osg::Transform> xf;
                    if (!weakT.lock(xf) || xf->getReferenceFrame() != osg::Transform::RELATIVE_RF)
                        return false;
                    if (const auto* mt = xf->asMatrixTransform())
                        mat.preMult(osg::Matrixf(mt->getMatrix()));
                    else
                    {
                        osg::Matrix md(mat);
                        xf->computeLocalToWorldMatrix(md, nullptr);
                        mat.set(md);
                    }
                }
                transformBoundingSphere(mat, bs);
            }
            totalBox.expandBy(bs);
        }
        if (!totalBox.valid())
            return false;
        outBound = osg::BoundingSphere(totalBox);
        return true;
    }

    void RigGeometry::releaseDynamicSkinBatchGLObjects(const DynamicSkinBatch& batch, osg::State* state)
    {
        for (const auto& part : batch.partitions)
            if (part.drawable)
                part.drawable->releaseGLObjects(state);
    }

    std::shared_ptr<DynamicSkinBatch> RigGeometry::rebuildSkeletonBatch(
        Skeleton* skel, const std::vector<RigGeometry*>& queuedRigs)
    {
        auto batch = std::make_shared<DynamicSkinBatch>();
        batch->structureVersion = skel->getStructureVersion();

        // Walk the skeleton once to capture all currently visible RigGeometry children
        // (skipping any NodeMask == 0 subtrees such as hidden dismemberment originals).
        struct CollectVisitor : osg::NodeVisitor
        {
            struct CollectedRig
            {
                RigGeometry* rig = nullptr;
                osg::NodePath path;
            };
            std::vector<CollectedRig> rigs;
            std::unordered_set<const RigGeometry*> seenRigs;
            std::unordered_set<const RigGeometry*> duplicateRigs;
            CollectVisitor()
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            {
            }
            void apply(osg::Node& n) override
            {
                if (n.getNodeMask() == 0)
                    return;
                traverse(n);
            }
            void apply(osg::Drawable& d) override
            {
                if (d.getNodeMask() == 0)
                    return;
                if (auto* r = dynamic_cast<RigGeometry*>(&d))
                {
                    if (!seenRigs.insert(r).second)
                        duplicateRigs.insert(r);
                    rigs.push_back(CollectedRig{ r, getNodePath() });
                }
            }
        };
        CollectVisitor collector;
        collector.pushOntoNodePath(skel);
        skel->osg::Group::traverse(collector);
        collector.popFromNodePath();
        if (collector.rigs.empty())
        {
            for (RigGeometry* r : queuedRigs)
            {
                if (r && isRigVisibleInSkeleton(*r, skel))
                {
                    if (!collector.seenRigs.insert(r).second || r->getNumParents() > 1)
                        collector.duplicateRigs.insert(r);
                    collector.rigs.push_back(CollectVisitor::CollectedRig{ r, {} });
                }
            }
        }

        struct Candidate
        {
            RigGeometry* rig = nullptr;
            const osg::Geometry* src = nullptr;
            osg::ref_ptr<const osg::StateSet> effectiveSS;
            std::uint32_t numVerts = 0;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasColors = false;
            std::uint8_t uvMask = 0;
            std::vector<std::uint32_t> localIndices;
        };

        struct PartAccum
        {
            osg::ref_ptr<const osg::StateSet> sampleSS;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasColors = false;
            std::uint8_t uvMask = 0;
            osg::Node::NodeMask effectiveNodeMask = ~0u;
            std::vector<Candidate> candidates;
        };

        std::unordered_map<std::string, PartAccum> partMap;
        std::vector<std::string> partOrder;

        for (const auto& entry : collector.rigs)
        {
            RigGeometry* rig = entry.rig;
            // Exclude any RigGeometry reachable via multiple paths under the same Skeleton so
            // parallel skinning workers never race on RigGeometry::mBoneMatScratch.
            if (!rig || collector.duplicateRigs.contains(rig) || rig->mSkeleton.get() != skel
                || !rig->mSourceGeometry || !rig->mData)
                continue;
            if (!rig->hasValidSkinTransformCache(*skel) && !entry.path.empty())
            {
                rig->buildSkinTransformCache(entry.path);
                rig->mSkinTransform = rig->evaluateCachedSkinTransform();
                rig->mBatchLocalToSkeleton = rig->evaluateRigToSkeletonMatrix();
                rig->mBatchLocalToSkeletonIsIdentity = rig->mBatchLocalToSkeleton.isIdentity();
            }
            if (!rig->hasValidSkinTransformCache(*skel) || rig->mNodes.empty())
            {
                batch->incomplete = true;
                continue;
            }
            if (rig->mSurfaceDecals || rig->mBatchHasAncestorCullCallback || rig->mBatchEffectiveNodeMask == 0)
                continue;

            const osg::Geometry& src = *rig->mSourceGeometry;
            const auto layout = BatchGeometry::inspect(src);
            if (!layout || layout->positions->size() > 65535u)
                continue;
            const auto [posArr, normArr, colors, tangArr, uvMask] = *layout;
            if ((normArr && (normArr->size() != posArr->size() || normArr->getBinding() != osg::Array::BIND_PER_VERTEX))
                || tangArr != rig->mSourceTangents.get())
                continue;

            osg::ref_ptr<const osg::StateSet> effSS
                = mergeRigStateSetStack(rig->mBatchAncestorStateSets, rig->getStateSet(), src.getStateSet());
            if (!effSS || !BatchStateUtil::isEligibleForMultiDrawBatch(effSS.get()))
                continue;

            Candidate cand;
            cand.rig = rig;
            cand.src = &src;
            cand.effectiveSS = effSS;
            cand.numVerts = static_cast<std::uint32_t>(posArr->size());
            cand.hasNormals = (normArr != nullptr);
            cand.hasTangents = (tangArr != nullptr);
            cand.hasColors = colors != nullptr;
            cand.uvMask = uvMask;
            if (!layout->extractTriangles(src, false, cand.localIndices))
                continue;

            const std::string pkey = BatchStateUtil::buildPartitionKey(effSS.get(), cand.hasNormals, cand.hasTangents,
                cand.hasColors, cand.uvMask, static_cast<std::uint32_t>(rig->mBatchEffectiveNodeMask));
            auto [it, inserted] = partMap.try_emplace(pkey);
            if (inserted)
            {
                partOrder.push_back(pkey);
                it->second.sampleSS = effSS;
                it->second.hasNormals = cand.hasNormals;
                it->second.hasTangents = cand.hasTangents;
                it->second.hasColors = cand.hasColors;
                it->second.uvMask = cand.uvMask;
                it->second.effectiveNodeMask = rig->mBatchEffectiveNodeMask;
            }
            it->second.candidates.push_back(std::move(cand));
        }

        for (const std::string& pkey : partOrder)
        {
            PartAccum& acc = partMap[pkey];
            if (acc.candidates.empty())
                continue;

            // Group sub-batches by identical (textures + material uniforms) to minimize switches.
            struct SubGroup
            {
                osg::ref_ptr<const osg::StateSet> sampleSS;
                std::vector<const Candidate*> items;
                std::uint32_t materialIndex = 0;
                std::uint8_t texUnitMask = 0;
                std::array<osg::ref_ptr<const osg::Texture>, BatchTextureUnits> textures;
            };
            std::unordered_map<std::string, SubGroup> subMap;
            std::vector<const osg::StateSet*> subSampleStateSets;
            for (const Candidate& c : acc.candidates)
            {
                const std::string skey = BatchStateUtil::buildSubBatchKey(c.effectiveSS.get());
                auto [sit, ins] = subMap.try_emplace(skey);
                if (ins)
                {
                    sit->second.sampleSS = c.effectiveSS;
                    subSampleStateSets.push_back(c.effectiveSS.get());
                }
                sit->second.items.push_back(&c);
            }

            auto partState = BatchStateUtil::buildPartitionStateSet(acc.sampleSS.get(), subSampleStateSets);
            auto snap = std::make_shared<DynamicSkinDrawable::Snapshot>();
            snap->usedTexUnitMask = partState.usedTexUnitMask;
            snap->samplerNameIDs = partState.samplerNameIDs;
            snap->baseUniforms = std::move(partState.baseUniforms);
            snap->hasAlphaTest = partState.hasAlphaTest;
            snap->hasNormals = acc.hasNormals;
            snap->hasTangents = acc.hasTangents;

            BatchStateUtil::MaterialTable materials(partState, snap->materials);
            std::vector<SubGroup*> orderedSubs;
            orderedSubs.reserve(subMap.size());
            for (auto& [skey, sg] : subMap)
            {
                sg.materialIndex = materials.prepare(*sg.sampleSS, sg.textures, sg.texUnitMask);
                orderedSubs.push_back(&sg);
            }

            std::sort(orderedSubs.begin(), orderedSubs.end(), [](const SubGroup* a, const SubGroup* b) {
                if (a->materialIndex != b->materialIndex)
                    return a->materialIndex < b->materialIndex;
                for (std::size_t u = 0; u < BatchTextureUnits; ++u)
                    if (a->textures[u].get() != b->textures[u].get())
                        return a->textures[u].get() < b->textures[u].get();
                return false;
            });

            std::uint32_t totalVerts = 0;
            std::uint32_t totalIndices = 0;
            for (const SubGroup* sg : orderedSubs)
            {
                for (const Candidate* c : sg->items)
                {
                    totalVerts += c->numVerts;
                    totalIndices += static_cast<std::uint32_t>(c->localIndices.size());
                }
            }
            if (totalVerts == 0 || totalIndices == 0)
                continue;

            const bool needStaticVbo = acc.hasColors || acc.uvMask != 0;
            if (needStaticVbo)
            {
                snap->staticVbo = new osg::VertexBufferObject;
                snap->staticVbo->setUsage(GL_STATIC_DRAW_ARB);
            }
            if (acc.hasColors)
            {
                snap->colors = new osg::Vec4Array;
                snap->colors->reserve(totalVerts);
                snap->colors->setBinding(osg::Array::BIND_PER_VERTEX);
                snap->colors->setVertexBufferObject(snap->staticVbo);
            }
            for (unsigned int u = 0; u < 4; ++u)
            {
                if (acc.uvMask & (1u << u))
                {
                    snap->uvs[u] = new osg::Vec2Array;
                    snap->uvs[u]->reserve(totalVerts);
                    snap->uvs[u]->setBinding(osg::Array::BIND_PER_VERTEX);
                    snap->uvs[u]->setVertexBufferObject(snap->staticVbo);
                }
            }

            snap->ebo = new osg::ElementBufferObject;
            snap->ebo->setUsage(GL_STATIC_DRAW_ARB);
            snap->indices = new osg::DrawElementsUInt(GL_TRIANGLES);
            snap->indices->reserve(totalIndices);
            snap->indices->setElementBufferObject(snap->ebo);
            snap->subBatches.reserve(orderedSubs.size());

            DynamicSkinBatch::Partition part;
            part.hasNormals = acc.hasNormals;
            part.hasTangents = acc.hasTangents;
            part.hasColors = acc.hasColors;
            part.uvMask = acc.uvMask;
            part.effectiveNodeMask = acc.effectiveNodeMask;
            part.totalVerts = totalVerts;
            part.rigs.reserve(acc.candidates.size());

            // Build canonical world-batch partition key: identical keys guarantee identical
            // Partition StateSet (including constant material uniforms), baseUniforms, and varyingUniformNames.
            part.worldPartitionKey = pkey;
            part.worldPartitionKey.push_back('\x1f');
            if (partState.partitionStateSet)
            {
                const auto& ulist = partState.partitionStateSet->getUniformList();
                const std::uint32_t constUniformCount = static_cast<std::uint32_t>(ulist.size());
                part.worldPartitionKey.append(
                    reinterpret_cast<const char*>(&constUniformCount), sizeof(constUniformCount));
                for (const auto& [uname, uval] : ulist)
                {
                    part.worldPartitionKey.append(uname);
                    part.worldPartitionKey.push_back('\0');
                    const std::uint32_t flags = static_cast<std::uint32_t>(uval.second);
                    part.worldPartitionKey.append(reinterpret_cast<const char*>(&flags), sizeof(flags));
                    if (const osg::Uniform* u = dynamic_cast<const osg::Uniform*>(uval.first.get()))
                    {
                        const auto type = static_cast<std::uint32_t>(u->getType());
                        part.worldPartitionKey.append(reinterpret_cast<const char*>(&type), sizeof(type));
                        const osg::Array* arr = nullptr;
                        if (const auto* a = u->getFloatArray())
                            arr = a;
                        else if (const auto* a = u->getIntArray())
                            arr = a;
                        else if (const auto* a = u->getUIntArray())
                            arr = a;
                        else if (const auto* a = u->getDoubleArray())
                            arr = a;
                        else if (const auto* a = u->getInt64Array())
                            arr = a;
                        else if (const auto* a = u->getUInt64Array())
                            arr = a;
                        const std::uint8_t kind = arr ? 0u : 1u;
                        part.worldPartitionKey.push_back(static_cast<char>(kind));
                        if (arr)
                        {
                            const std::uint32_t dataSize = static_cast<std::uint32_t>(arr->getTotalDataSize());
                            part.worldPartitionKey.append(reinterpret_cast<const char*>(&dataSize), sizeof(dataSize));
                            if (dataSize > 0u)
                                part.worldPartitionKey.append(
                                    reinterpret_cast<const char*>(arr->getDataPointer()), dataSize);
                        }
                        else
                        {
                            part.worldPartitionKey.append(reinterpret_cast<const char*>(&u), sizeof(u));
                        }
                    }
                }
            }
            const std::uint32_t baseUniformCount = static_cast<std::uint32_t>(snap->baseUniforms.size());
            part.worldPartitionKey.append(reinterpret_cast<const char*>(&baseUniformCount), sizeof(baseUniformCount));
            for (const auto& u : snap->baseUniforms)
            {
                const osg::Uniform* ptr = u.get();
                part.worldPartitionKey.append(reinterpret_cast<const char*>(&ptr), sizeof(ptr));
            }
            const std::uint32_t varyingCount = static_cast<std::uint32_t>(partState.varyingUniformNames.size());
            part.worldPartitionKey.append(reinterpret_cast<const char*>(&varyingCount), sizeof(varyingCount));
            for (const std::string& name : partState.varyingUniformNames)
            {
                part.worldPartitionKey.append(name);
                part.worldPartitionKey.push_back('\0');
            }

            std::uint32_t baseVert = 0;
            for (const SubGroup* sg : orderedSubs)
            {
                DynamicSkinDrawable::SubBatch sub;
                sub.indexOffset = static_cast<std::uint32_t>(snap->indices->size());
                sub.materialIndex = sg->materialIndex;
                sub.texUnitMask = sg->texUnitMask;
                sub.textures = sg->textures;

                for (const Candidate* c : sg->items)
                {
                    if (acc.hasColors)
                    {
                        const osg::Array* col = c->src->getColorArray();
                        if (const auto* c4 = dynamic_cast<const osg::Vec4Array*>(col))
                        {
                            if (col->getBinding() == osg::Array::BIND_OVERALL)
                                snap->colors->insert(snap->colors->end(), c->numVerts, (*c4)[0]);
                            else
                                snap->colors->insert(snap->colors->end(), c4->begin(), c4->end());
                        }
                        else if (const auto* c3 = dynamic_cast<const osg::Vec3Array*>(col))
                        {
                            if (col->getBinding() == osg::Array::BIND_OVERALL)
                            {
                                const osg::Vec3f& v = (*c3)[0];
                                snap->colors->insert(
                                    snap->colors->end(), c->numVerts, osg::Vec4f(v.x(), v.y(), v.z(), 1.f));
                            }
                            else
                            {
                                for (const osg::Vec3f& v : *c3)
                                    snap->colors->push_back(osg::Vec4f(v.x(), v.y(), v.z(), 1.f));
                            }
                        }
                    }
                    for (unsigned int u = 0; u < 4; ++u)
                    {
                        if (snap->uvs[u])
                        {
                            const auto* uv2 = static_cast<const osg::Vec2Array*>(c->src->getTexCoordArray(u));
                            snap->uvs[u]->insert(snap->uvs[u]->end(), uv2->begin(), uv2->end());
                        }
                    }
                    for (std::uint32_t idx : c->localIndices)
                        snap->indices->push_back(baseVert + idx);

                    part.rigs.push_back({ c->rig, c->src, c->rig->getStateSet(), c->rig->mBatchEffectiveNodeMask,
                        baseVert, c->numVerts });
                    batch->batchedSet.insert(c->rig);
                    baseVert += c->numVerts;
                }

                sub.indexCount = static_cast<std::uint32_t>(snap->indices->size()) - sub.indexOffset;
                if (sub.indexCount > 0)
                    snap->subBatches.push_back(std::move(sub));
            }

            snap->totalVerts = totalVerts;
            snap->totalIndices = static_cast<std::uint32_t>(snap->indices->size());
            if (snap->totalIndices > 0)
            {
                part.snapshot = snap;
                part.drawable = new DynamicSkinDrawable(
                    std::move(snap), partState.partitionStateSet.get(), acc.effectiveNodeMask);
                batch->partitions.push_back(std::move(part));
            }
        }

        skel->setDynamicSkinBatch(batch);
        return batch;
    }

    void RigGeometry::runSkinTasks(unsigned int frameNumber, bool prof)
    {
        auto& pool = skinPool();
        if (prof)
            pool.accums.fill({});
        pool.executor.run(pool.tasks.size(), 6, [&](std::size_t index, std::size_t worker) {
            const SkinTask& task = pool.tasks[index];
            if (task.mode == SkinTask::Mode::WorldCopy)
            {
                if (task.colorDst && task.srcColors)
                    std::memcpy(
                        task.colorDst, task.srcColors, static_cast<std::size_t>(task.copyVerts) * sizeof(osg::Vec4f));
                for (unsigned int u = 0; u < 4; ++u)
                {
                    if (task.uvDst[u] && task.srcUvs[u])
                        std::memcpy(task.uvDst[u], task.srcUvs[u],
                            static_cast<std::size_t>(task.copyVerts) * sizeof(osg::Vec2f));
                }
                if (task.srcIndices && task.idxBase)
                {
                    const auto& copies = pool.worldSubCopies;
                    const std::uint32_t vBase = task.vertBase;
                    for (std::uint32_t ci = 0; ci < task.subCopyCount; ++ci)
                    {
                        const WorldSubIndexCopy& sc = copies[task.subCopyOffset + ci];
                        const std::uint32_t* src = task.srcIndices + sc.srcIndexOffset;
                        std::uint32_t* dst = task.idxBase + sc.dstIndexOffset;
                        for (std::uint32_t k = 0; k < sc.indexCount; ++k)
                            dst[k] = vBase + src[k];
                    }
                }
                return;
            }

            double skinMs = 0.0;
            std::uint32_t verts = 0;
            bool executed = false;
            bool skippedPose = false;
            if (task.mode == SkinTask::Mode::BatchedSkin)
            {
                task.rig->skinToExternalBuffers(task.skinMatrix, task.localToOut, task.useCofactorNormals, task.posDst,
                    task.normDst, task.tangDst, task.expectedVerts, prof ? &skinMs : nullptr, &verts);
                executed = true;
            }
            else
            {
                task.rig->skinForFrame(frameNumber, prof ? &skinMs : nullptr, &verts, &executed, &skippedPose);
            }
            if (prof)
            {
                auto& acc = pool.accums[worker];
                acc.skinMs += skinMs;
                acc.verts += verts;
                if (executed)
                    ++acc.executed;
                if (skippedPose)
                    ++acc.skippedPose;
            }
        });
        if (prof)
        {
            auto& cur = RenderProfiler::current();
            for (const auto& acc : pool.accums)
            {
                cur.rigSkinExecuted += acc.executed;
                cur.rigSkinSkippedPose += acc.skippedPose;
                cur.rigVerticesSkinned += acc.verts;
            }
        }
    }

    namespace
    {
        struct WorldCandidate
        {
            Skeleton* skel = nullptr;
            DynamicSkinBatch::Partition* part = nullptr;
            osg::Matrixf skelToWorld;
            bool nonUniformScale = false;
        };
        struct WorldBucketKey
        {
            WorldSkinTileKey tile;
            std::string partKey;
            bool operator==(const WorldBucketKey& o) const noexcept { return tile == o.tile && partKey == o.partKey; }
        };
        struct WorldBucketKeyHash
        {
            std::size_t operator()(const WorldBucketKey& k) const noexcept
            {
                return WorldSkinTileKeyHash{}(k.tile) ^ (std::hash<std::string>{}(k.partKey) * 0x9e3779b97f4a7c15ull);
            }
        };

        struct ActivePartLayout
        {
            DynamicSkinDrawable::FrameBinding* binding = nullptr;
            DynamicSkinBatch::Partition* part = nullptr;
            std::size_t posOffset = 0;
            std::size_t normOffset = 0;
            std::size_t tangOffset = 0;
        };

        struct WorldBucketPlan
        {
            WorldSkinDrawable* drawable = nullptr;
            WorldSkinDrawable::FrameSlot* slot = nullptr;
            std::vector<WorldCandidate> entries;
            std::vector<std::uint32_t> entryVertBase;
            osg::BoundingBoxf totalBounds;
            std::size_t posOffset = 0;
            std::size_t normOffset = 0;
            std::size_t tangOffset = 0;
            std::size_t colorOffset = 0;
            std::array<std::size_t, 4> uvOffsets{};
            std::uint32_t indexBaseOffset = 0;
            std::uint32_t totalVerts = 0;
            std::uint32_t totalIndices = 0;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasColors = false;
            std::uint8_t uvMask = 0;
            // Per-entry subbatch copy offsets into pool.worldSubCopies (filled once indexStaging exists).
            struct EntrySubCopyPlan
            {
                std::uint32_t subCopyOffset = 0;
                std::uint32_t subCopyCount = 0;
            };
            std::vector<EntrySubCopyPlan> entrySubPlans;
        };

        using WorldGroups = std::unordered_map<WorldBucketKey, std::vector<WorldCandidate>, WorldBucketKeyHash>;

        struct MergedSubAccum
        {
            std::uint32_t materialIndex = 0;
            std::uint8_t texUnitMask = 0;
            std::array<osg::ref_ptr<const osg::Texture>, BatchTextureUnits> textures;
            std::uint32_t totalIndices = 0;
            std::uint32_t indexOffset = 0;
            std::uint32_t cursor = 0;
        };

        struct LocalSubRef
        {
            std::uint32_t mergedSubIdx = 0;
            std::uint32_t srcIndexOffset = 0;
            std::uint32_t indexCount = 0;
        };

        struct FlushScratch
        {
            std::vector<Skeleton*> uniqueSkeletons;
            std::vector<osg::ref_ptr<Skeleton>> liveSkeletons;
            std::unordered_map<Skeleton*, std::vector<RigGeometry*>> rigsBySkeleton;
            std::vector<osg::ref_ptr<RigGeometry>> livePending;
            WorldGroups worldGroups;
            std::vector<DynamicSkinBatch::Partition*> soloParts;
            std::vector<WorldBucketPlan> worldPlans;
            std::vector<ActivePartLayout> activeParts;
            std::unordered_map<std::string, std::uint32_t> mergedMatMap;
            std::unordered_map<std::string, std::uint32_t> mergedSubMap;
            std::vector<MergedSubAccum> mergedSubs;
            std::vector<std::vector<LocalSubRef>> entryLocalSubs;
            std::vector<std::uint32_t> subOrder;
            std::string matKey;
            std::string subKey;

            void clearFrameRefs()
            {
                uniqueSkeletons.clear();
                rigsBySkeleton.clear();
                livePending.clear();
                liveSkeletons.clear();
                worldGroups.clear();
                soloParts.clear();
                worldPlans.clear();
                activeParts.clear();
                mergedMatMap.clear();
                mergedSubMap.clear();
                mergedSubs.clear();
                for (auto& v : entryLocalSubs)
                    v.clear();
                subOrder.clear();
            }
        };

        FlushScratch& flushScratch()
        {
            static FlushScratch sScratch;
            return sScratch;
        }

        // Move compatible partitions into shared world-space draws. Any rejected
        // group still goes through the per-skeleton path in the same frame.
        void planWorldGroups(unsigned int frameNumber, WorldGroups& worldGroups,
            std::vector<DynamicSkinBatch::Partition*>& soloParts, std::vector<WorldBucketPlan>& worldPlans,
            std::size_t& totalStreamBytes, std::size_t& totalWorldIndices)
        {
            auto& pool = skinPool();
            auto& scratch = flushScratch();
            auto& worldMgr = WorldSkinManager::instance();
            pool.worldSubCopies.clear();

            for (auto& [key, entries] : worldGroups)
            {
                if (entries.size() < WorldSkinManager::kMinSkeletonsToMerge)
                {
                    for (const WorldCandidate& wc : entries)
                        soloParts.push_back(wc.part);
                    continue;
                }

                const DynamicSkinBatch::Partition& refPart = *entries[0].part;
                const DynamicSkinDrawable::Snapshot& refSnap = *refPart.snapshot;
                WorldSkinDrawable* drawable = worldMgr.getOrCreateBucket(
                    key.tile, key.partKey, refPart.drawable->getStateSet(), refPart.effectiveNodeMask, frameNumber);
                WorldSkinDrawable::FrameSlot* slot = drawable ? drawable->acquireWriteSlot(frameNumber) : nullptr;
                if (!drawable || !slot)
                {
                    reportBatchFallback(BatchFallback::WorldSlot);
                    if (drawable)
                        drawable->publishEmpty(frameNumber);
                    for (const WorldCandidate& wc : entries)
                        soloParts.push_back(wc.part);
                    continue;
                }

                WorldBucketPlan plan;
                plan.drawable = drawable;
                plan.slot = slot;
                plan.hasNormals = refPart.hasNormals;
                plan.hasTangents = refPart.hasTangents;
                plan.hasColors = refPart.hasColors;
                plan.uvMask = refPart.uvMask;
                plan.entries = std::move(entries);
                plan.entryVertBase.resize(plan.entries.size(), 0);
                plan.entrySubPlans.resize(plan.entries.size());

                // Merge sub-batches across all entries in this bucket by identical (material uniforms + textures).
                auto& mergedMatMap = scratch.mergedMatMap;
                auto& mergedSubMap = scratch.mergedSubMap;
                auto& mergedSubs = scratch.mergedSubs;
                auto& entryLocalSubs = scratch.entryLocalSubs;
                auto& mkey = scratch.matKey;
                auto& skey = scratch.subKey;
                mergedMatMap.clear();
                mergedSubMap.clear();
                mergedSubs.clear();
                if (entryLocalSubs.size() < plan.entries.size())
                    entryLocalSubs.resize(plan.entries.size());
                for (std::size_t ei = 0; ei < plan.entries.size(); ++ei)
                    entryLocalSubs[ei].clear();
                slot->materials.clear();

                for (std::size_t ei = 0; ei < plan.entries.size(); ++ei)
                {
                    const DynamicSkinBatch::Partition& ep = *plan.entries[ei].part;
                    const DynamicSkinDrawable::Snapshot& es = *ep.snapshot;
                    plan.entryVertBase[ei] = plan.totalVerts;
                    plan.totalVerts += ep.totalVerts;
                    entryLocalSubs[ei].reserve(es.subBatches.size());

                    for (const DynamicSkinDrawable::SubBatch& sub : es.subBatches)
                    {
                        if (sub.indexCount == 0)
                            continue;
                        std::uint32_t mergedMatIdx = 0;
                        if (!es.materials.empty() && sub.materialIndex < es.materials.size())
                        {
                            const auto& mset = es.materials[sub.materialIndex];
                            mkey.clear();
                            mkey.reserve(mset.uniforms.size() * sizeof(const osg::Uniform*));
                            for (const auto& u : mset.uniforms)
                            {
                                const osg::Uniform* ptr = u.get();
                                mkey.append(reinterpret_cast<const char*>(&ptr), sizeof(ptr));
                            }
                            auto [mit, mins] = mergedMatMap.try_emplace(
                                mkey, static_cast<std::uint32_t>(slot->materials.size()));
                            if (mins)
                                slot->materials.push_back(mset);
                            mergedMatIdx = mit->second;
                        }

                        skey.clear();
                        skey.reserve(sizeof(mergedMatIdx) + 1 + BatchTextureUnits * sizeof(const osg::Texture*));
                        skey.append(reinterpret_cast<const char*>(&mergedMatIdx), sizeof(mergedMatIdx));
                        skey.push_back(static_cast<char>(sub.texUnitMask));
                        for (std::size_t u = 0; u < BatchTextureUnits; ++u)
                        {
                            const osg::Texture* tp = sub.textures[u].get();
                            skey.append(reinterpret_cast<const char*>(&tp), sizeof(tp));
                        }

                        auto [sit, sins]
                            = mergedSubMap.try_emplace(skey, static_cast<std::uint32_t>(mergedSubs.size()));
                        if (sins)
                        {
                            MergedSubAccum acc;
                            acc.materialIndex = mergedMatIdx;
                            acc.texUnitMask = sub.texUnitMask;
                            acc.textures = sub.textures;
                            mergedSubs.push_back(std::move(acc));
                        }
                        const std::uint32_t msIdx = sit->second;
                        mergedSubs[msIdx].totalIndices += sub.indexCount;
                        plan.totalIndices += sub.indexCount;
                        entryLocalSubs[ei].push_back(LocalSubRef{ msIdx, sub.indexOffset, sub.indexCount });
                    }
                }

                if (plan.totalVerts == 0 || plan.totalIndices == 0 || mergedSubs.empty())
                {
                    if (plan.drawable)
                        plan.drawable->publishEmptySlot(plan.slot, frameNumber);
                    for (const WorldCandidate& wc : plan.entries)
                        soloParts.push_back(wc.part);
                    continue;
                }

                // Order merged sub-batches by (materialIndex, textures) to minimize GL state switches.
                auto& order = scratch.subOrder;
                order.resize(mergedSubs.size());
                for (std::uint32_t i = 0; i < mergedSubs.size(); ++i)
                    order[i] = i;
                std::sort(order.begin(), order.end(), [&](std::uint32_t a, std::uint32_t b) {
                    const auto& ma = mergedSubs[a];
                    const auto& mb = mergedSubs[b];
                    if (ma.materialIndex != mb.materialIndex)
                        return ma.materialIndex < mb.materialIndex;
                    for (std::size_t u = 0; u < BatchTextureUnits; ++u)
                        if (ma.textures[u].get() != mb.textures[u].get())
                            return ma.textures[u].get() < mb.textures[u].get();
                    return false;
                });

                slot->subBatches.clear();
                slot->subBatches.reserve(order.size());
                std::uint32_t idxCursor = 0;
                for (std::uint32_t origIdx : order)
                {
                    MergedSubAccum& ms = mergedSubs[origIdx];
                    ms.indexOffset = idxCursor;
                    ms.cursor = idxCursor;
                    DynamicSkinDrawable::SubBatch wsub;
                    wsub.indexOffset = idxCursor;
                    wsub.indexCount = ms.totalIndices;
                    wsub.materialIndex = ms.materialIndex;
                    wsub.texUnitMask = ms.texUnitMask;
                    wsub.textures = ms.textures;
                    slot->subBatches.push_back(std::move(wsub));
                    idxCursor += ms.totalIndices;
                }

                // Flatten per-entry sub-batch copy descriptors into pool.worldSubCopies.
                for (std::size_t ei = 0; ei < plan.entries.size(); ++ei)
                {
                    plan.entrySubPlans[ei].subCopyOffset = static_cast<std::uint32_t>(pool.worldSubCopies.size());
                    for (const LocalSubRef& ref : entryLocalSubs[ei])
                    {
                        MergedSubAccum& ms = mergedSubs[ref.mergedSubIdx];
                        pool.worldSubCopies.push_back(
                            WorldSubIndexCopy{ ref.srcIndexOffset, ms.cursor, ref.indexCount });
                        ms.cursor += ref.indexCount;
                    }
                    plan.entrySubPlans[ei].subCopyCount
                        = static_cast<std::uint32_t>(pool.worldSubCopies.size()) - plan.entrySubPlans[ei].subCopyOffset;
                }

                // Reserve contiguous VBO + EBO staging offsets for this world bucket.
                plan.posOffset = align16(totalStreamBytes);
                totalStreamBytes = plan.posOffset + static_cast<std::size_t>(plan.totalVerts) * sizeof(osg::Vec3f);
                if (plan.hasNormals)
                {
                    plan.normOffset = align16(totalStreamBytes);
                    totalStreamBytes = plan.normOffset + static_cast<std::size_t>(plan.totalVerts) * sizeof(osg::Vec3f);
                }
                if (plan.hasTangents)
                {
                    plan.tangOffset = align16(totalStreamBytes);
                    totalStreamBytes = plan.tangOffset + static_cast<std::size_t>(plan.totalVerts) * sizeof(osg::Vec4f);
                }
                if (plan.hasColors)
                {
                    plan.colorOffset = align16(totalStreamBytes);
                    totalStreamBytes
                        = plan.colorOffset + static_cast<std::size_t>(plan.totalVerts) * sizeof(osg::Vec4f);
                }
                for (unsigned int u = 0; u < 4; ++u)
                {
                    if (plan.uvMask & (1u << u))
                    {
                        plan.uvOffsets[u] = align16(totalStreamBytes);
                        totalStreamBytes
                            = plan.uvOffsets[u] + static_cast<std::size_t>(plan.totalVerts) * sizeof(osg::Vec2f);
                    }
                }
                plan.indexBaseOffset = static_cast<std::uint32_t>(totalWorldIndices);
                totalWorldIndices += plan.totalIndices;

                slot->usedTexUnitMask = refSnap.usedTexUnitMask;
                slot->samplerNameIDs = refSnap.samplerNameIDs;
                slot->baseUniforms = refSnap.baseUniforms;
                slot->hasAlphaTest = refSnap.hasAlphaTest;
                slot->hasNormals = plan.hasNormals;
                slot->hasTangents = plan.hasTangents;
                slot->hasColors = plan.hasColors;
                slot->uvMask = plan.uvMask;
                slot->posOffset = plan.posOffset;
                slot->normOffset = plan.normOffset;
                slot->tangOffset = plan.tangOffset;
                slot->colorOffset = plan.colorOffset;
                slot->uvOffsets = plan.uvOffsets;
                slot->indexBaseOffset = plan.indexBaseOffset;
                slot->totalIndices = plan.totalIndices;

                for (WorldCandidate& wc : plan.entries)
                    wc.part->worldBatchedFrame = frameNumber;

                worldPlans.push_back(std::move(plan));
            }
        }
    }

    void RigGeometry::flushParallelSkinning(unsigned int frameNumber)
    {
        auto& pool = skinPool();
        auto& worldMgr = WorldSkinManager::instance();
        if (pool.pending.empty())
        {
            worldMgr.publishEmptyStale(frameNumber);
            return;
        }

        static const bool sWorldBatchDebug = [] {
            const char* env = std::getenv("OPENMW_DEBUG_WORLD_SKIN_BATCH");
            return env && env[0] != '\0' && env[0] != '0';
        }();

        const bool prof = RenderProfiler::enabled();
        const auto wallStart = prof ? RenderProfiler::Clock::now() : RenderProfiler::Clock::time_point{};

        // Group queued rigs by Skeleton and update bone matrices only when not already
        // finalized by tryUpdateDynamicSkinFastPath() during this frame's UpdateVisitor.
        auto& scratch = flushScratch();
        scratch.clearFrameRefs();
        auto& uniqueSkeletons = scratch.uniqueSkeletons;
        auto& liveSkeletons = scratch.liveSkeletons;
        auto& rigsBySkeleton = scratch.rigsBySkeleton;
        auto& livePending = scratch.livePending;
        uniqueSkeletons.reserve(32);
        liveSkeletons.reserve(32);
        livePending.reserve(pool.pending.size());
        for (const auto& weakRig : pool.pending)
        {
            osg::ref_ptr<RigGeometry> rig;
            osg::ref_ptr<Skeleton> skel;
            if (!weakRig.lock(rig) || !rig->mSkeleton.lock(skel))
                continue;
            Skeleton* skelPtr = skel.get();
            auto& list = rigsBySkeleton[skelPtr];
            if (list.empty())
            {
                uniqueSkeletons.push_back(skelPtr);
                if (skelPtr->getFastPathBonesUpdatedFrame() != frameNumber || skelPtr->needsBoneMatrixUpdate())
                    skelPtr->forceUpdateBoneMatrices();
                liveSkeletons.push_back(std::move(skel));
            }
            list.push_back(rig.get());
            livePending.push_back(std::move(rig));
        }

        // Step 1: Ensure every active skeleton has an up-to-date DynamicSkinBatch and classify
        // partitions into world-space crowd candidates vs per-skeleton solo partitions.
        osg::ref_ptr<osg::Group> worldSceneRoot;
        const bool worldBatchEnabled = BatchSettings::get().worldSkin && worldMgr.root != nullptr
            && worldMgr.actorMask != 0 && worldMgr.sceneRoot.lock(worldSceneRoot);

        auto& worldGroups = scratch.worldGroups;
        auto& soloParts = scratch.soloParts;
        soloParts.reserve(uniqueSkeletons.size() * 2);

        for (Skeleton* skel : uniqueSkeletons)
        {
            if (!BatchSettings::get().skin || !BatchStream::skin().available() || !frameNumber)
                break;
            const auto& queuedRigs = rigsBySkeleton[skel];
            auto batch = skel->getDynamicSkinBatch();
            bool needRebuild = !batch || batch->structureVersion != skel->getStructureVersion() || batch->incomplete;
            if (!needRebuild && batch->lastValidatedFrame != frameNumber)
            {
                for (const auto& part : batch->partitions)
                {
                    for (const auto& rs : part.rigs)
                    {
                        osg::ref_ptr<RigGeometry> r;
                        if (!rs.rig.lock(r) || !r->mData || r->mSkeleton.get() != skel
                            || !r->refreshBatchEffectiveNodeMask()
                            || !rs.matches(r->mSourceGeometry.get(), r->getStateSet())
                            || r->mBatchEffectiveNodeMask != rs.effectiveNodeMask || r->mSurfaceDecals
                            || r->mBatchHasAncestorCullCallback || !isRigVisibleInSkeleton(*r, skel))
                        {
                            needRebuild = true;
                            break;
                        }
                    }
                    if (needRebuild)
                        break;
                }
            }
            if (needRebuild)
            {
                batch = rebuildSkeletonBatch(skel, queuedRigs);
                skel->bumpCullCacheVersion();
            }

            if (batch && !batch->partitions.empty())
            {
                bool worldEligible = false;
                bool nonUniformScale = false;
                osg::Matrixf skelToWorld;
                WorldSkinTileKey tileKey;
                const char* rejectReason = nullptr;
                bool hasValidCullFastPath = false;
                const unsigned int cullVer = skel->getCullCacheVersion();
                for (const auto& cEntry : batch->cullFastPathCache)
                {
                    if (!cEntry.built || cEntry.version != cullVer)
                        continue;
                    if (!cEntry.valid)
                    {
                        hasValidCullFastPath = false;
                        break;
                    }
                    hasValidCullFastPath = true;
                }
                if (worldBatchEnabled && hasValidCullFastPath)
                {
                    osg::Vec3f worldPos;
                    if (tryExtractWorldTransform(skel, worldSceneRoot.get(), worldMgr.actorMask, skelToWorld, worldPos,
                            nonUniformScale, sWorldBatchDebug ? &rejectReason : nullptr))
                    {
                        worldEligible = true;
                        tileKey = WorldSkinManager::tileForPos(worldPos);
                    }
                }
                if (sWorldBatchDebug && frameNumber % 120 == 0 && !worldEligible && uniqueSkeletons.size() >= 10)
                {
                    static unsigned int sLastRejectLogFrame = 0;
                    if (sLastRejectLogFrame != frameNumber)
                    {
                        sLastRejectLogFrame = frameNumber;
                        Log(Debug::Info) << "WorldSkinBatch reject sample f=" << frameNumber
                                         << " enabled=" << worldBatchEnabled
                                         << " cfValid=" << hasValidCullFastPath
                                         << " reason=" << (rejectReason ? rejectReason : "cf");
                    }
                }

                for (auto& part : batch->partitions)
                {
                    part.worldBatchedFrame = 0;
                    if (worldEligible && part.snapshot && part.drawable
                        && (part.effectiveNodeMask & worldMgr.actorMask) != 0)
                    {
                        worldGroups[WorldBucketKey{ tileKey, part.worldPartitionKey }].push_back(
                            WorldCandidate{ skel, &part, skelToWorld, nonUniformScale });
                    }
                    else
                    {
                        soloParts.push_back(&part);
                    }
                }
            }
        }

        auto& worldPlans = scratch.worldPlans;
        std::size_t totalStreamBytes = 0;
        std::size_t totalWorldIndices = 0;
        planWorldGroups(frameNumber, worldGroups, soloParts, worldPlans, totalStreamBytes, totalWorldIndices);

        // Reserve per-skeleton staging offsets for remaining solo partitions.
        bool bindingsReady = true;
        auto& activeParts = scratch.activeParts;
        activeParts.reserve(soloParts.size());
        for (DynamicSkinBatch::Partition* part : soloParts)
        {
            ActivePartLayout lay;
            lay.part = part;
            lay.binding = part->drawable->reserveBinding(frameNumber);
            if (!lay.binding)
            {
                reportBatchFallback(BatchFallback::SkinBinding);
                bindingsReady = false;
                break;
            }
            lay.posOffset = align16(totalStreamBytes);
            totalStreamBytes = lay.posOffset + static_cast<std::size_t>(part->totalVerts) * sizeof(osg::Vec3f);
            if (part->hasNormals)
            {
                lay.normOffset = align16(totalStreamBytes);
                totalStreamBytes = lay.normOffset + static_cast<std::size_t>(part->totalVerts) * sizeof(osg::Vec3f);
            }
            if (part->hasTangents)
            {
                lay.tangOffset = align16(totalStreamBytes);
                totalStreamBytes = lay.tangOffset + static_cast<std::size_t>(part->totalVerts) * sizeof(osg::Vec4f);
            }
            activeParts.push_back(lay);
        }

        // Step 2: Reserve 1 single contiguous staging slice in the 4-frame ring buffer and build task list.
        pool.tasks.clear();
        pool.tasks.reserve(pool.pending.size() + worldPlans.size() * 16 + 32);

        const auto reservation = bindingsReady
            ? BatchStream::skin().beginFrame(frameNumber, totalStreamBytes, totalWorldIndices)
            : BatchStream::Reservation{};
        const auto slotIdx = reservation.slotIndex;
        const auto frameTag = reservation.tag;
        auto* stagingBase = reservation.vertexBase;
        auto* indexStagingBase = reservation.indexBase;
        if (!reservation.valid)
        {
            for (auto& plan : worldPlans)
            {
                plan.drawable->publishEmptySlot(plan.slot, frameNumber);
                for (auto& wc : plan.entries)
                    wc.part->worldBatchedFrame = 0;
            }
            worldPlans.clear();
            activeParts.clear();
        }

        // Build tasks for WorldSkinBatcher buckets (skinning directly to world space + static UV/color/index copies).
        for (WorldBucketPlan& plan : worldPlans)
        {
            plan.slot->poolSlot = slotIdx;
            plan.slot->poolTag = frameTag;
            plan.totalBounds.init();

            auto* bucketPos = reinterpret_cast<osg::Vec3f*>(stagingBase + plan.posOffset);
            auto* bucketNorm = plan.hasNormals ? reinterpret_cast<osg::Vec3f*>(stagingBase + plan.normOffset) : nullptr;
            auto* bucketTang
                = plan.hasTangents ? reinterpret_cast<osg::Vec4f*>(stagingBase + plan.tangOffset) : nullptr;
            auto* bucketCol = plan.hasColors ? reinterpret_cast<osg::Vec4f*>(stagingBase + plan.colorOffset) : nullptr;
            std::array<osg::Vec2f*, 4> bucketUvs{};
            for (unsigned int u = 0; u < 4; ++u)
                if (plan.uvMask & (1u << u))
                    bucketUvs[u] = reinterpret_cast<osg::Vec2f*>(stagingBase + plan.uvOffsets[u]);
            std::uint32_t* bucketIdxBase = indexStagingBase + plan.indexBaseOffset;

            for (std::size_t ei = 0; ei < plan.entries.size(); ++ei)
            {
                const WorldCandidate& wc = plan.entries[ei];
                const std::uint32_t vertBase = plan.entryVertBase[ei];
                const DynamicSkinDrawable::Snapshot& snap = *wc.part->snapshot;

                // Queue parallel static color/UV/index copy for this skeleton entry.
                {
                    SkinTask copyTask;
                    copyTask.mode = SkinTask::Mode::WorldCopy;
                    copyTask.srcColors = snap.colors ? snap.colors->asVector().data() : nullptr;
                    for (unsigned int u = 0; u < 4; ++u)
                        copyTask.srcUvs[u] = snap.uvs[u] ? snap.uvs[u]->asVector().data() : nullptr;
                    copyTask.srcIndices = snap.indices ? snap.indices->asVector().data() : nullptr;
                    copyTask.colorDst = bucketCol ? (bucketCol + vertBase) : nullptr;
                    for (unsigned int u = 0; u < 4; ++u)
                        copyTask.uvDst[u] = bucketUvs[u] ? (bucketUvs[u] + vertBase) : nullptr;
                    copyTask.idxBase = bucketIdxBase;
                    copyTask.vertBase = vertBase;
                    copyTask.copyVerts = wc.part->totalVerts;
                    copyTask.subCopyOffset = plan.entrySubPlans[ei].subCopyOffset;
                    copyTask.subCopyCount = plan.entrySubPlans[ei].subCopyCount;
                    pool.tasks.push_back(copyTask);
                }

                // Queue parallel world-space skinning for each rig in this partition.
                for (const auto& rs : wc.part->rigs)
                {
                    osg::ref_ptr<RigGeometry> r;
                    if (!rs.rig.lock(r))
                        continue;

                    const osg::Matrixf rigToWorld = r->mBatchLocalToSkeletonIsIdentity
                        ? wc.skelToWorld
                        : (r->mBatchLocalToSkeleton * wc.skelToWorld);

                    if (r->_boundingBox.valid())
                    {
                        const osg::BoundingBox& b = r->_boundingBox;
                        for (int ci = 0; ci < 8; ++ci)
                            plan.totalBounds.expandBy(b.corner(ci) * rigToWorld);
                    }

                    SkinTask task;
                    task.mode = SkinTask::Mode::BatchedSkin;
                    task.useCofactorNormals = wc.nonUniformScale;
                    task.rig = r.get();
                    task.skinMatrix = r->mSkinTransform * rigToWorld;
                    task.localToOut = rigToWorld;
                    task.posDst = bucketPos + vertBase + rs.vertOffset;
                    task.normDst = bucketNorm ? (bucketNorm + vertBase + rs.vertOffset) : nullptr;
                    task.tangDst = bucketTang ? (bucketTang + vertBase + rs.vertOffset) : nullptr;
                    task.expectedVerts = rs.vertCount;
                    pool.tasks.push_back(task);
                }
            }
        }

        // Build tasks for solo per-skeleton DynamicSkinDrawables (frame bindings are committed
        // AFTER parallel skinning workers finish so DrawThread never reads partially written staging memory).
        for (const ActivePartLayout& lay : activeParts)
        {
            auto& fb = *lay.binding;
            fb.poolTag = frameTag;
            fb.poolSlot = slotIdx;
            fb.posOffset = lay.posOffset;
            fb.normOffset = lay.normOffset;
            fb.tangOffset = lay.tangOffset;

            auto* partPos = reinterpret_cast<osg::Vec3f*>(stagingBase + lay.posOffset);
            auto* partNorm
                = lay.part->hasNormals ? reinterpret_cast<osg::Vec3f*>(stagingBase + lay.normOffset) : nullptr;
            auto* partTang
                = lay.part->hasTangents ? reinterpret_cast<osg::Vec4f*>(stagingBase + lay.tangOffset) : nullptr;

            for (const auto& rs : lay.part->rigs)
            {
                osg::ref_ptr<RigGeometry> r;
                if (!rs.rig.lock(r))
                    continue;
                SkinTask task;
                task.mode = SkinTask::Mode::BatchedSkin;
                task.rig = r.get();
                task.skinMatrix = r->mBatchLocalToSkeletonIsIdentity ? r->mSkinTransform
                                                                     : (r->mSkinTransform * r->mBatchLocalToSkeleton);
                task.localToOut = r->mBatchLocalToSkeleton;
                task.posDst = partPos + rs.vertOffset;
                task.normDst = partNorm ? (partNorm + rs.vertOffset) : nullptr;
                task.tangDst = partTang ? (partTang + rs.vertOffset) : nullptr;
                task.expectedVerts = rs.vertCount;
                pool.tasks.push_back(task);
            }
        }

        // Any queued rigs that were NOT eligible for DynamicSkinBatch still skin via their normal path.
        for (Skeleton* skel : uniqueSkeletons)
        {
            const auto& batch = skel->getDynamicSkinBatch();
            for (RigGeometry* rig : rigsBySkeleton[skel])
            {
                if (reservation.valid && batch && batch->batchedSet.contains(rig))
                    continue;
                rig->mBatchedStreamFrame = 0;
                SkinTask task;
                task.mode = SkinTask::Mode::Solo;
                task.rig = rig;
                pool.tasks.push_back(task);
            }
        }

        runSkinTasks(frameNumber, prof);
        if (prof)
            RenderProfiler::current().rigSkinMs += RenderProfiler::elapsedMs(wallStart);

        // Publish streaming pool slot, solo DynamicSkinDrawable bindings, and WorldSkinDrawable
        // slots ONLY after parallel workers have finished writing staging buffers.
        if (reservation.valid)
        {
            BatchStream::skin().commitFrame(reservation);
            for (const auto& lay : activeParts)
                lay.part->drawable->publishBinding(*lay.binding, frameNumber);
            for (WorldBucketPlan& plan : worldPlans)
                plan.drawable->commitWriteSlot(plan.slot, frameNumber, plan.totalBounds);
            for (const auto& task : pool.tasks)
            {
                if (task.mode != SkinTask::Mode::BatchedSkin)
                    continue;
                auto& rig = *task.rig;
                auto& view = rig.mStreamedView;
                view.slot = slotIdx;
                view.frameTag = frameTag;
                view.posByteOffset = reinterpret_cast<const std::uint8_t*>(task.posDst) - stagingBase;
                view.vertCount = task.expectedVerts;
                view.localToOut = task.localToOut;
                view.localToOutIsIdentity = task.localToOut.isIdentity();
                view.skinTransform = rig.mSkinTransform;
                rig.mLastFrameNumber = rig.mBatchedStreamFrame = frameNumber;
                if (osg::ref_ptr<Skeleton> skel; rig.mSkeleton.lock(skel))
                    rig.mLastSkinnedPoseVersion = skel->getPoseVersion();
            }
            for (Skeleton* skel : uniqueSkeletons)
                if (const auto& batch = skel->getDynamicSkinBatch(); batch && !batch->partitions.empty())
                    batch->lastStreamedFrame = frameNumber;
        }
        worldMgr.publishEmptyStale(frameNumber);

        if (sWorldBatchDebug && frameNumber % 60 == 0 && !worldPlans.empty())
        {
            std::size_t mergedSkels = 0, mergedSubs = 0;
            for (const auto& p : worldPlans)
            {
                mergedSkels += p.entries.size();
                mergedSubs += p.slot->subBatches.size();
            }
            Log(Debug::Info) << "WorldSkinBatch f=" << frameNumber << " buckets=" << worldPlans.size()
                             << " mergedSkels=" << mergedSkels << " soloParts=" << activeParts.size()
                             << " mergedSubs=" << mergedSubs << " totalVertsBytes=" << totalStreamBytes
                             << " totalWorldIndices=" << totalWorldIndices;
        }

        scratch.clearFrameRefs();
        pool.pending.clear();
    }

}
