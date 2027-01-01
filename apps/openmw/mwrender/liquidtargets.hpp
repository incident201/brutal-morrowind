#ifndef OPENMW_MWRENDER_LIQUIDTARGETS_H
#define OPENMW_MWRENDER_LIQUIDTARGETS_H

#include <components/liquid/trianglemesh.hpp>

#include <osg/Matrixd>
#include <osg/Node>
#include <osg/observer_ptr>

#include "../mwphysics/raycasting.hpp"

namespace MWBase
{
    class World;
}

namespace MWRender
{
    class ActorAnimation;
    struct LiquidRegions;
    struct LiquidCosts;

    // All nodes and world handles are borrowed inside one update. Only
    // bounded copies of near-field triangles and weak resting parts survive.
    class LiquidTargets
    {
    public:
        static constexpr unsigned maxItems = 24;
        LiquidTargets();
        void finishFrame();
        void forget();
        void measure(Liquid::BufferUsage& bytes) const;
        std::span<const MWWorld::ConstPtr> looseItems(
            const MWBase::World& world, const osg::BoundingBox& box, LiquidCosts& costs);
        void intersect(const MWPhysics::RayCastingInterface& world, const MWWorld::Ptr& player, const Liquid::Vec& from,
            const Liquid::Vec& to, float size, bool ignorePlayer, const Liquid::Sweep& sweep, Liquid::SweepHit& hit,
            LiquidCosts& costs);

    private:
        // Cache only the scene traversal of an intact sleeping model.
        // Narrow-phase queries always read live geometry and its vertices.
        struct RestingPart
        {
            osg::observer_ptr<const osg::Drawable> source;
            osg::Matrixd matrix;
            osg::BoundingBox bounds, local;
            std::uintptr_t key;
            osg::Node::NodeMask mask;
        };
        struct RestingBounds
        {
            osg::observer_ptr<const osg::Node> skeleton;
            osg::Matrixd matrix;
            unsigned pose = 0, structure = 0, cull = 0;
            osg::BoundingBox bounds;
            std::vector<RestingPart> parts;
        };
        struct Target
        {
            const osg::Node* root;
            Liquid::Id id;
            Liquid::Surface type;
            bool player;
            const ActorAnimation* split = nullptr;
            bool prepared = false;
            unsigned first = 0, count = 0;
            osg::BoundingBox bounds{};
            osg::BoundingBox hullBounds{};
            const ActorAnimation* sleeping = nullptr;
        };
        struct Part
        {
            const osg::Drawable* drawable;
            osg::Matrixd matrix;
            osg::BoundingBox bounds;
            std::uintptr_t key;
            unsigned region;
            unsigned first = 0, count = 0;
            unsigned firstBlock = 0, blockCount = 0;
            int restingIndex = -1;
            bool tracked = false;
        };
        struct Previous
        {
            Liquid::Id owner;
            std::uintptr_t key;
            osg::Vec3d origin;
            unsigned first, count, firstBlock, blockCount;
            osg::BoundingBox bounds;
        };
        // A pile of articulated bodies can contribute many small parts
        // before any triangles near the jet are needed. Limit the traversal
        // independently of the more expensive triangle work.
        static constexpr unsigned maxRestingParts = 64, maxParts = 1280, maxNodes = 6144;
        static constexpr unsigned maxFaces = 24576, maxCandidates = 262144;
        std::array<osg::BoundingBox, 32> mRegions;
        std::array<Target, 96> mTargets;
        std::array<RestingBounds, 128> mResting;
        std::array<osg::BoundingBox, 8> mItemRegions;
        std::array<MWWorld::ConstPtr, maxItems> mItems;
        unsigned mItemRegionCount = 0, mItemCount = 0;
        unsigned mRegionCount = 0, mTargetCount = 0;
        std::vector<Part> mParts;
        std::vector<Liquid::Triangle> mFaces;
        std::vector<osg::BoundingBox> mBlocks;
        std::vector<Previous> mHistory;
        std::vector<Liquid::Triangle> mOldFaces;
        std::vector<osg::BoundingBox> mOldBlocks;
        std::vector<Liquid::Vec> mVertexScratch;
        std::vector<osg::Vec3f> mSkinScratch;
        osg::NodePath mPath;

        void gather(const MWPhysics::RayCastingInterface& world, const MWWorld::Ptr& player,
            const osg::BoundingBox& box, LiquidCosts& costs);
        void visit(const osg::Node& node, const osg::Matrixd& matrix, LiquidCosts& costs, const LiquidRegions& regions,
            std::uintptr_t branch = 0);
        bool reuseParts(Target& target, LiquidCosts& costs);
        void prepare(Target& target, LiquidCosts& costs);
        void prepare(Target& target, Part& part, LiquidCosts& costs);
    };
}
#endif
