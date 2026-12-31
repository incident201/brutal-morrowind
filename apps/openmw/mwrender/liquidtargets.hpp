#ifndef OPENMW_MWRENDER_LIQUIDTARGETS_H
#define OPENMW_MWRENDER_LIQUIDTARGETS_H

#include <components/liquid/trianglemesh.hpp>

#include <osg/Matrixd>
#include <osg/Node>

#include "../mwphysics/raycasting.hpp"

namespace MWRender
{
    struct LiquidCosts;

    // Scratch storage is reused, but the actor roots, drawables, and skinned
    // positions are borrowed only inside a single world update.
    class LiquidTargets
    {
    public:
        LiquidTargets();
        void reset();
        void measure(Liquid::BufferUsage& bytes) const { bytes.add(false, mParts, mFaces, mBlocks); }
        void intersect(const MWPhysics::RayCastingInterface& world, const MWWorld::Ptr& player, const Liquid::Vec& from,
            const Liquid::Vec& to, float size, bool ignorePlayer, Liquid::Hit& hit, LiquidCosts& costs);

    private:
        struct Target
        {
            const osg::Node* root;
            Liquid::Id id;
            Liquid::Surface type;
            bool player;
            bool prepared = false;
            unsigned first = 0, count = 0;
            osg::BoundingBox bounds{};
        };
        struct Part
        {
            const osg::Drawable* drawable;
            osg::Matrixd matrix;
            osg::BoundingBox bounds;
            unsigned first = 0, count = 0;
            unsigned firstBlock = 0, blockCount = 0;
        };
        static constexpr unsigned maxParts = 512, maxFaces = 24576;
        std::array<osg::BoundingBox, 16> mRegions;
        std::array<Target, 24> mTargets;
        unsigned mRegionCount = 0, mTargetCount = 0;
        std::vector<Part> mParts;
        std::vector<Liquid::Triangle> mFaces;
        std::vector<osg::BoundingBox> mBlocks;

        void gather(const MWPhysics::RayCastingInterface& world, const MWWorld::Ptr& player,
            const osg::BoundingBox& box, LiquidCosts& costs);
        void visit(const osg::Node& node, const osg::Matrixd& matrix, LiquidCosts& costs);
        void prepare(Part& part, LiquidCosts& costs);
    };
}
#endif
