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

    // All nodes and world handles are borrowed inside one update. Only a
    // bounded copy of near-field triangles and weak resting bounds survive.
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
        struct RestingBounds
        {
            osg::observer_ptr<const osg::Node> skeleton;
            osg::Matrixd matrix;
            unsigned pose = 0, cull = 0;
            osg::BoundingBox bounds;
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
        static constexpr unsigned maxParts = 512, maxFaces = 24576, maxCandidates = 262144;
        std::array<osg::BoundingBox, 16> mRegions;
        std::array<Target, 48> mTargets;
        std::array<RestingBounds, 64> mResting;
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
        osg::NodePath mPath;

        void gather(const MWPhysics::RayCastingInterface& world, const MWWorld::Ptr& player,
            const osg::BoundingBox& box, LiquidCosts& costs);
        void visit(const osg::Node& node, const osg::Matrixd& matrix, LiquidCosts& costs, const LiquidRegions& regions,
            std::uintptr_t branch = 0);
        void prepare(Target& target, LiquidCosts& costs);
        void prepare(Part& part, LiquidCosts& costs);
    };
}
#endif
