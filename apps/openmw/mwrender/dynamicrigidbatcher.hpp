#ifndef OPENMW_MWRENDER_DYNAMICRIGIDBATCHER_H
#define OPENMW_MWRENDER_DYNAMICRIGIDBATCHER_H

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <osg/BoundingBox>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/Matrixd>
#include <osg/Node>
#include <osg/StateSet>
#include <osg/Vec2f>
#include <osg/Vec3f>
#include <osg/Vec4f>
#include <osg/observer_ptr>
#include <osg/ref_ptr>

#include <components/sceneutil/dynamicrigidbatch.hpp>
#include <components/sceneutil/morphgeometry.hpp>

#include "../mwworld/ptr.hpp"

namespace MWWorld
{
    class CellStore;
    class LiveCellRefBase;
}

namespace SceneUtil
{
    struct Bone;
    class Skeleton;
    class UnrefQueue;
}

namespace MWRender
{
    class ActorAnimation;
    class Animation;
    class ObjectAnimation;

    /// Unified dynamic rigid-body multi-draw batcher for:
    ///   1. Active / unbaked rigid props (Mask_Object)
    ///   2. Non-skinned rigid parts attached to active Skeleton bones (Mask_Actor)
    ///
    /// Built on SceneUtil::BatchStateUtil and SceneUtil::DynamicRigidBatchDrawable:
    ///   - Reuses compatible StateSets and shaders. Eligibility depends on the inherited
    ///     state, geometry layout and callbacks of each branch.
    ///   - Per-piece fallback: transparent, animated, MorphGeometry, RigGeometry, enchanted
    ///     glow, particle, light, SurfaceDecals, and callback-driven branches remain untouched
    ///     on the standard OSG scene graph.
    ///   - Exact crosshair picking, grabbing, and melee raycasting via Mask_ObjectPickOnly /
    ///     Mask_ActorPickOnly while skipping culled subtrees during render/shadow/reflection Cull.
    ///   - Seamless handoff with CorpseBatcher when objects sleep and wake.
    class DynamicRigidBatcher
    {
    public:
        enum class Kind : std::uint8_t
        {
            Prop = 0,
            ActorRigid = 1,
        };

        DynamicRigidBatcher(const osg::ref_ptr<osg::Group>& rootNode, SceneUtil::UnrefQueue& unrefQueue);
        ~DynamicRigidBatcher();

        /// Registers an eligible non-animated ObjectAnimation prop for dynamic rigid batching.
        bool registerProp(const MWWorld::Ptr& ptr, ObjectAnimation* anim);
        bool hasProp(const MWWorld::LiveCellRefBase* ref) const { return mPropEntries.contains(ref); }

        /// Registers an eligible non-player ActorAnimation so its non-skinned rigid bone parts
        /// (heads without MorphGeometry, hair, hands, feet, rigid armor, weapons, shields,
        /// rigid creature bones) are batched while active.
        bool registerActor(const MWWorld::Ptr& ptr, ActorAnimation* anim);

        /// Unregisters an object/actor and restores all original NodeMasks.
        void unregister(const MWWorld::LiveCellRefBase* ref);

        /// Removes all entries belonging to an unloaded cell.
        void removeCell(const MWWorld::CellStore* cell);

        /// Updates MWWorld::Ptr / cell tracking when a ref moves between cells.
        void updatePtr(const MWWorld::LiveCellRefBase* oldRef, const MWWorld::Ptr& cur);

        /// Called by CorpseBatcher when taking ownership of a sleeping object (batched=true)
        /// or returning ownership on wake/unbake (batched=false).
        void setCorpseBatched(const MWWorld::LiveCellRefBase* ref, bool batched);

        /// Updates world transforms and publishes frame instances to all spatial buckets.
        /// Must be called on MainThread after RigGeometry::flushParallelSkinning() and before
        /// Viewer::renderingTraversals().
        void update(unsigned int frameNumber);

        osg::Group* getRoot() const { return mRoot.get(); }

        std::size_t getPropEntryCount() const { return mPropEntries.size(); }
        std::size_t getActorEntryCount() const { return mActorEntries.size(); }

    private:
        struct ProtoGeometry
        {
            std::string protoKey;
            std::string partitionKey;
            std::string subBatchKey;
            osg::ref_ptr<const osg::StateSet> stateSet;
            std::vector<osg::observer_ptr<const osg::Object>> sourceObjects;
            std::vector<osg::Vec3f> positions;
            std::vector<osg::Vec3f> normals;
            std::vector<osg::Vec4f> tangents;
            std::vector<osg::Vec4f> colors;
            std::array<std::vector<osg::Vec2f>, 4> uvs;
            std::vector<std::uint32_t> indices;
            std::uint8_t uvMask = 0;
            osg::BoundingBoxf localBounds;
        };

        struct HiddenNodeRecord
        {
            osg::observer_ptr<osg::Node> node;
            osg::Node::NodeMask savedMask = ~0u;
            osg::Node::NodeMask appliedMask = 0u;
        };

        struct PartitionBucket;

        struct TileKey
        {
            Kind kind = Kind::Prop;
            std::int32_t tx = 0;
            std::int32_t ty = 0;
            std::int32_t tz = 0;

            bool operator==(const TileKey& o) const
            {
                return kind == o.kind && tx == o.tx && ty == o.ty && tz == o.tz;
            }
        };

        struct TileKeyHash
        {
            std::size_t operator()(const TileKey& k) const noexcept
            {
                std::size_t h = static_cast<std::size_t>(k.kind);
                h ^= static_cast<std::size_t>(static_cast<std::uint32_t>(k.tx)) + 0x9e3779b9u + (h << 6) + (h >> 2);
                h ^= static_cast<std::size_t>(static_cast<std::uint32_t>(k.ty)) + 0x9e3779b9u + (h << 6) + (h >> 2);
                h ^= static_cast<std::size_t>(static_cast<std::uint32_t>(k.tz)) + 0x9e3779b9u + (h << 6) + (h >> 2);
                return h;
            }
        };

        struct PropPiece
        {
            std::shared_ptr<const ProtoGeometry> proto;
            osg::observer_ptr<osg::Geometry> sourceGeom;
            osg::observer_ptr<osg::Group> directParent;
            osg::observer_ptr<const osg::StateSet> stateSet;
            TileKey cachedTile{};
            std::uint64_t cachedTileGen = 0;
            PartitionBucket* cachedPart = nullptr;
            std::uint32_t cachedProtoIdx = UINT32_MAX;
        };

        struct WatchedGroup
        {
            osg::observer_ptr<osg::Group> group;
            unsigned int numChildren = 0;
            osg::observer_ptr<const osg::StateSet> stateSet;
        };

        struct PropEntry
        {
            const MWWorld::LiveCellRefBase* ref = nullptr;
            const MWWorld::CellStore* cell = nullptr;
            osg::observer_ptr<osg::Node> baseNode;
            osg::observer_ptr<ObjectAnimation> animation;
            osg::observer_ptr<const osg::StateSet> baseStateSet;
            std::vector<PropPiece> pieces;
            std::vector<HiddenNodeRecord> hiddenNodes;
            std::vector<WatchedGroup> watchedGroups;
            bool fullNodeHidden = false;
            bool corpseBatched = false;
            bool hiddenActive = false;
            bool needsRecollect = false;
        };

        struct ActorPiece
        {
            std::shared_ptr<const ProtoGeometry> proto;
            SceneUtil::Bone* bone = nullptr; // nullptr => directly in skeleton space
            osg::observer_ptr<osg::Geometry> sourceGeom;
            osg::observer_ptr<osg::Group> directParent;
            osg::observer_ptr<SceneUtil::MorphGeometry> morphNode;
            osg::observer_ptr<const osg::StateSet> stateSet;
            osg::observer_ptr<const osg::StateSet> morphStateSet;
            TileKey cachedTile{};
            std::uint64_t cachedTileGen = 0;
            PartitionBucket* cachedPart = nullptr;
            std::uint32_t cachedProtoIdx = UINT32_MAX;
        };

        struct WatchedAncestor
        {
            osg::observer_ptr<osg::Node> node;
            osg::observer_ptr<const osg::StateSet> stateSet;
            bool isBone = false;
        };

        struct ActorEntry
        {
            const MWWorld::LiveCellRefBase* ref = nullptr;
            const MWWorld::CellStore* cell = nullptr;
            osg::observer_ptr<osg::Node> baseNode;
            osg::observer_ptr<ActorAnimation> animation;
            osg::observer_ptr<SceneUtil::Skeleton> skeleton;
            std::uint64_t structureVersion = 0;
            std::vector<ActorPiece> pieces;
            std::vector<HiddenNodeRecord> hiddenNodes;
            std::vector<WatchedAncestor> watchedAncestors;
            bool corpseBatched = false;
            bool hiddenActive = false;
            bool needsRecollect = false;
            bool collectedAsDead = false;
        };

        struct PendingInstance
        {
            std::uint32_t protoIndex = 0;
            osg::Matrixd worldMatrix;
            osg::BoundingBoxf worldBounds;
        };

        struct PartitionBucket
        {
            osg::ref_ptr<SceneUtil::DynamicRigidBatchDrawable> drawable;
            std::shared_ptr<const SceneUtil::DynamicRigidBatchDrawable::Snapshot> snapshot;
            std::vector<std::shared_ptr<const ProtoGeometry>> protos;
            std::unordered_map<std::string, std::uint32_t> protoIndexByKey;
            std::size_t totalVertices = 0;
            bool snapshotDirty = true;
            std::uint32_t emptyFrames = 0;

            // Per-frame scratch (reused across frames, zero steady-state allocations)
            std::vector<PendingInstance> pending;
        };

        struct SpatialTile
        {
            osg::ref_ptr<osg::Group> group;
            std::unordered_map<std::string, PartitionBucket> partitions;
            std::uint32_t emptyFrames = 0;
        };

        struct MergedPlan
        {
            PartitionBucket* part = nullptr;
            SceneUtil::DynamicRigidBatchDrawable::FrameSlot* slot = nullptr;
            std::uint32_t totalVerts = 0;
            std::uint32_t totalIndices = 0;
            std::uintptr_t posOffset = 0;
            std::uintptr_t normOffset = 0;
            std::uintptr_t tangOffset = 0;
            std::uintptr_t colorOffset = 0;
            std::array<std::uintptr_t, 4> uvOffsets{};
            std::uint8_t uvMask = 0;
            bool hasNormals = false;
            bool hasTangents = false;
            bool hasColors = false;
            std::uint32_t indexBaseOffset = 0;
        };
        struct MergedTargetPtrs
        {
            osg::Vec3f* posBase = nullptr;
            osg::Vec3f* normBase = nullptr;
            osg::Vec4f* tangBase = nullptr;
            osg::Vec4f* colorBase = nullptr;
            std::array<osg::Vec2f*, 4> uvBase{};
            std::uint32_t* idxBase = nullptr;
        };
        struct MergedInstanceJob
        {
            std::uint32_t planIdx = 0;
            std::uint32_t pendingIdx = 0;
            std::uint32_t vDst = 0;
            std::uint32_t iDst = 0;
        };
        void gatherProps();
        std::uint32_t gatherActors(unsigned int frameNumber);
        void publishMerged(std::uint64_t frameTag, const std::vector<MergedPlan>& plans,
            std::size_t vertexBytes, std::size_t indexCount, std::size_t vertexCount);
        osg::BoundingBoxf prepareInstances(
            const PartitionBucket& part, SceneUtil::DynamicRigidBatchDrawable::FrameSlot& slot);
        void applyHiddenState(PropEntry& entry, bool hide);
        void applyHiddenState(ActorEntry& entry, bool hide);
        bool collectPropEntry(PropEntry& entry);
        bool collectActorEntry(ActorEntry& entry);
        std::shared_ptr<const ProtoGeometry> getOrBuildProto(const osg::Geometry& geom,
            const osg::Matrixd& localMatrix, const osg::ref_ptr<const osg::StateSet>& effectiveSS, bool flipWinding);
        SpatialTile& getOrCreateTile(const TileKey& key);
        std::uint32_t ensurePrototypeInPartition(
            SpatialTile& tile, Kind kind, const std::shared_ptr<const ProtoGeometry>& proto, PartitionBucket*& outPart);
        void rebuildPartitionSnapshot(PartitionBucket& part);

        osg::ref_ptr<osg::Group> mSceneRoot;
        osg::ref_ptr<osg::Group> mRoot;
        osg::ref_ptr<osg::Group> mPropRoot;
        osg::ref_ptr<osg::Group> mActorRigidRoot;
        SceneUtil::UnrefQueue& mUnrefQueue;

        std::unordered_map<const MWWorld::LiveCellRefBase*, PropEntry> mPropEntries;
        std::unordered_map<const MWWorld::LiveCellRefBase*, ActorEntry> mActorEntries;
        std::unordered_map<TileKey, SpatialTile, TileKeyHash> mTiles;
        std::unordered_map<std::string, std::weak_ptr<const ProtoGeometry>> mProtoCache;

        std::uint64_t mFrameCounter = 0;
        std::uint64_t mTileGeneration = 1;
        std::size_t mNextCachePrune = 256;
        std::size_t mDeferredDropSlot = 0;
        std::array<std::vector<osg::ref_ptr<const osg::Object>>, 3> mDeferredDrops;
        std::vector<PartitionBucket*> mScratchRollbackParts;
        std::vector<std::uint32_t> mScratchCounts;
        std::vector<std::uint32_t> mScratchCursor;
        std::vector<std::uint32_t> mScratchRangeSlot;
        std::vector<std::uint32_t> mScratchSubVertCounts;
        std::vector<std::uint32_t> mScratchSubIdxCounts;
        std::vector<std::uint32_t> mScratchSubVertCursor;
        std::vector<std::uint32_t> mScratchSubIdxCursor;
        std::vector<MergedPlan> mScratchMergedPlans;
        std::vector<osg::BoundingBoxf> mScratchPlanBounds;
        std::vector<MergedTargetPtrs> mScratchPlanPtrs;
        std::vector<MergedInstanceJob> mScratchMergedJobs;
    };
}

#endif
