#ifndef OPENMW_MWRENDER_CORPSEBATCHER_H
#define OPENMW_MWRENDER_CORPSEBATCHER_H

#include <array>
#include <cstdint>
#include <map>
#include <unordered_map>
#include <vector>

#include <osg/Array>
#include <osg/Group>
#include <osg/Matrixd>
#include <osg/StateSet>
#include <osg/Vec3d>
#include <osg/observer_ptr>
#include <osg/ref_ptr>

#include "../mwworld/ptr.hpp"

namespace MWWorld
{
    class CellStore;
    class LiveCellRefBase;
}

namespace SceneUtil
{
    class UnrefQueue;
}

namespace MWRender
{
    class Animation;

    /// Merges sleeping ragdoll corpses into small spatial static VBO batches
    /// grouped by shared StateSet. Original actor scene graphs are hidden while
    /// baked and restored instantaneously on wake, loot, blood decal, or cut.
    class CorpseBatcher
    {
    public:
        CorpseBatcher(const osg::ref_ptr<osg::Group>& rootNode, SceneUtil::UnrefQueue& unrefQueue);
        ~CorpseBatcher();

        /// Returns true if the corpse's skinned geometry is ready to snapshot.
        bool canSnapshot(const MWWorld::Ptr& ptr, const Animation& anim) const;

        /// Snapshot a sleeping corpse into a spatial batch bucket.
        /// Returns true if accepted into a bucket (or already batched).
        bool registerSleeping(const MWWorld::Ptr& ptr, Animation* anim);

        /// Immediately restore the live actor node and schedule its bucket rebuild.
        void unbake(const MWWorld::LiveCellRefBase* ref);

        /// Remove all batched corpses belonging to an unloaded cell.
        void removeCell(const MWWorld::CellStore* cell);

        /// Rebuild dirty buckets (unbake removals synchronously, new bakes amortized).
        void update();

        osg::Group* getBatchRoot() const { return mBatchRoot.get(); }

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
            osg::observer_ptr<osg::Node> baseNode;
            osg::observer_ptr<Animation> animation;
            osg::Node::NodeMask savedNodeMask = 0;
            bool hidden = false;
            osg::Vec3d anchor;
            std::uint64_t bucketId = 0;
            std::vector<BakedPiece> pieces;
        };

        struct BucketKey
        {
            const MWWorld::CellStore* cell = nullptr;
            int tileX = 0;
            int tileY = 0;
            int sub = 0;
            auto operator<=>(const BucketKey&) const = default;
        };

        struct Bucket
        {
            std::uint64_t id = 0;
            BucketKey key;
            std::vector<const MWWorld::LiveCellRefBase*> members;
            osg::ref_ptr<osg::Group> node;
            bool dirty = false;
            bool urgent = false; // True when a member was unbaked; rebuild same frame.
        };

        bool snapshotCorpse(osg::Node& baseNode, std::vector<BakedPiece>& outPieces);
        void rebuildBucket(Bucket& bucket);
        void dropBucketNode(Bucket& bucket);
        void pruneMergedStateCache();

        osg::ref_ptr<osg::Group> mRootNode;
        osg::ref_ptr<osg::Group> mBatchRoot;
        SceneUtil::UnrefQueue& mUnrefQueue;
        std::uint64_t mNextBucketId = 1;
        MergedStateCache mMergedStateCache;
        std::unordered_map<const MWWorld::LiveCellRefBase*, Entry> mEntries;
        std::unordered_map<std::uint64_t, Bucket> mBuckets;
        std::map<BucketKey, std::uint64_t> mBucketIndex;
        std::array<std::vector<osg::ref_ptr<osg::Group>>, 2> mDeferredDrops;
        std::size_t mDropSlot = 0;
    };
}

#endif
