#ifndef OPENMW_MWRENDER_CORPSEBATCHER_H
#define OPENMW_MWRENDER_CORPSEBATCHER_H

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <osg/Array>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/Matrixd>
#include <osg/StateSet>
#include <osg/Vec3d>
#include <osg/observer_ptr>
#include <osg/ref_ptr>

#include <components/esm3/refnum.hpp>

#include "../mwworld/ptr.hpp"

namespace MWWorld
{
    class CellStore;
    class LiveCellRefBase;
}

namespace SceneUtil
{
    class Skeleton;
    class StaticBatchDrawable;
    class UnrefQueue;
}

namespace MWRender
{
    class Animation;
    class DynamicRigidBatcher;

    /// Merges sleeping ragdoll corpses and sleeping static dynamic props into spatial
    /// static VBO batches grouped by structurally canonical StateSet. Original scene
    /// graphs are hidden while baked and restored instantaneously on wake, move,
    /// loot, blood decal, or cut.
    class CorpseBatcher
    {
    public:
        enum class Kind : std::uint8_t
        {
            Corpse = 0,
            Prop = 1,
        };

        CorpseBatcher(const osg::ref_ptr<osg::Group>& rootNode, SceneUtil::UnrefQueue& unrefQueue);
        ~CorpseBatcher();

        /// Snapshot a sleeping corpse into a spatial batch bucket.
        /// Returns true if accepted into a bucket (or already batched).
        bool registerSleeping(const MWWorld::Ptr& ptr, Animation* anim);

        /// Snapshot a sleeping static dynamic prop/scenery into a spatial batch bucket.
        /// Returns true if accepted into a bucket (or already batched).
        bool registerSleepingProp(const MWWorld::Ptr& ptr);

        /// Immediately restore the live node and schedule its bucket index patch / rebuild.
        void unbake(const MWWorld::LiveCellRefBase* ref);

        /// Remove all batched entries belonging to an unloaded cell.
        void removeCell(const MWWorld::CellStore* cell);

        /// Apply urgent index patches synchronously and amortize new bucket builds.
        void update();

        void setDynamicRigidBatcher(DynamicRigidBatcher* batcher) { mDynamicRigidBatcher = batcher; }

        osg::Group* getBatchRoot() const { return mBatchRoot.get(); }
        osg::Group* getPropBatchRoot() const { return mPropBatchRoot.get(); }

        std::size_t bakedCount() const { return mEntries.size(); }
        std::size_t bucketCount() const { return mBuckets.size(); }
        std::size_t batchDrawableCount() const;

        struct BakedPiece
        {
            osg::ref_ptr<const osg::StateSet> stateSet;
            std::vector<osg::Vec3d> positions;
            std::vector<osg::Vec3f> normals;
            std::vector<osg::Vec4f> tangents;
            std::vector<osg::Vec4f> colors;
            // Up to 4 UV channels (unit 0..3); tangents are always stored in unit 7.
            std::vector<std::pair<unsigned int, std::vector<osg::Vec2f>>> uvs;
            std::vector<unsigned int> indices;
        };

    private:
        struct StateStackKey
        {
            std::vector<const osg::StateSet*> stack;
            bool operator==(const StateStackKey&) const = default;
        };

        struct StateStackHash
        {
            std::size_t operator()(const StateStackKey& k) const noexcept
            {
                std::size_t h = k.stack.size();
                for (const auto* p : k.stack)
                    h ^= std::hash<const void*>{}(p) + 0x9e3779b9 + (h << 6) + (h >> 2);
                return h;
            }
        };

        struct CachedMergedState
        {
            std::vector<osg::observer_ptr<const osg::StateSet>> inputs;
            osg::ref_ptr<const osg::StateSet> merged;
        };

        using MergedStateCache = std::unordered_map<StateStackKey, CachedMergedState, StateStackHash>;

        struct Entry
        {
            const MWWorld::LiveCellRefBase* ref = nullptr;
            const MWWorld::CellStore* cell = nullptr;
            ESM::RefNum refNum;
            Kind kind = Kind::Corpse;
            osg::observer_ptr<osg::Node> baseNode;
            osg::observer_ptr<Animation> animation;
            osg::observer_ptr<SceneUtil::Skeleton> skeleton;
            unsigned int structureVersion = 0;
            unsigned int poseVersion = 0;
            osg::Node::NodeMask savedNodeMask = 0;
            bool hidden = false;
            osg::Node::NodeMask hiddenMask() const;
            osg::Vec3d anchor;
            std::uint64_t bucketId = 0;
            std::vector<BakedPiece> pieces;
        };

        struct BucketKey
        {
            const MWWorld::CellStore* cell = nullptr;
            Kind kind = Kind::Corpse;
            int tileX = 0;
            int tileY = 0;
            int tileZ = 0;
            int sub = 0;
            auto operator<=>(const BucketKey&) const = default;
        };

        struct MemberIndexSlice
        {
            const MWWorld::LiveCellRefBase* ref = nullptr;
            std::uint32_t indexOffset = 0;
            std::uint32_t indexCount = 0;
            bool alive = true;
        };

        struct BucketGroup
        {
            osg::ref_ptr<osg::Geometry> geom;
            std::vector<unsigned int> fullIndices;
            std::vector<MemberIndexSlice> slices;
            std::size_t deadIndices = 0;
            bool needsIndexPatch = false;
        };

        struct StaticBatchGroup
        {
            osg::ref_ptr<SceneUtil::StaticBatchDrawable> drawable;
            std::unordered_set<std::uint64_t> owners;
            std::unordered_set<std::uint64_t> excludedOwners;
            std::size_t initialIndices = 0;
            std::size_t liveIndices = 0;
            bool needsIndexPatch = false;
        };

        struct Bucket
        {
            std::uint64_t id = 0;
            BucketKey key;
            std::vector<const MWWorld::LiveCellRefBase*> members;
            osg::ref_ptr<osg::Group> node;
            std::vector<StaticBatchGroup> staticBatches;
            std::vector<BucketGroup> groups;
            // Keep replaced geometries alive until the whole bucket is dropped so no
            // BufferData on the shared bucket VBO/EBO is ever unreffed concurrently
            // while DrawThreadPerContext is compiling/drawing surviving geometries.
            std::vector<osg::ref_ptr<osg::Object>> retainedObjects;
            bool dirty = false;
            bool needsCompact = false; // >50% dead via index patches; amortized compaction desired.
            bool urgent = false; // Full rebuild needed synchronously.
            bool urgentIndexPatch = false; // Lightweight index-only swap needed synchronously.
        };

        bool snapshot(Kind kind, osg::Node& baseNode, std::vector<BakedPiece>& outPieces);
        std::uint64_t assignBucket(const MWWorld::CellStore* cell, Kind kind, const osg::Vec3f& pos);
        void rebuildBucket(Bucket& bucket);
        void patchBucketIndices(Bucket& bucket);
        void dropBucketNode(Bucket& bucket);
        void pruneMergedStateCache();

        osg::ref_ptr<osg::Group> mRootNode;
        osg::ref_ptr<osg::Group> mBatchRoot;
        osg::ref_ptr<osg::Group> mPropBatchRoot;
        SceneUtil::UnrefQueue& mUnrefQueue;
        DynamicRigidBatcher* mDynamicRigidBatcher = nullptr;
        struct PropRetryEntry
        {
            std::uint64_t retryAfterFrame = 0;
            const MWWorld::CellStore* cell = nullptr;
            osg::observer_ptr<osg::Node> baseNode;
        };

        std::uint64_t mNextBucketId = 1;
        std::uint64_t mUpdateFrame = 0;
        MergedStateCache mMergedStateCache;
        std::size_t mNextCachePrune = 256;
        std::unordered_map<const MWWorld::LiveCellRefBase*, Entry> mEntries;
        std::unordered_map<const MWWorld::LiveCellRefBase*, PropRetryEntry> mPropSnapshotRetry;
        std::unordered_map<std::uint64_t, Bucket> mBuckets;
        std::map<BucketKey, std::uint64_t> mBucketIndex;
        std::array<std::vector<osg::ref_ptr<osg::Object>>, 3> mDeferredDrops;
        std::size_t mDropSlot = 0;
        std::size_t mCorpseRegistrationsThisFrame = 0;
        std::vector<std::uint64_t> mScratchUrgentIds;
        std::vector<std::uint64_t> mScratchPatchIds;
        std::vector<std::uint64_t> mScratchDeferredIds;
    };
}

#endif
