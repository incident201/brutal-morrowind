#ifndef OPENMW_MWRENDER_PLAYERVIEWCOLLISION_H
#define OPENMW_MWRENDER_PLAYERVIEWCOLLISION_H

#include <array>
#include <string>
#include <vector>

#include <osg/Matrixd>
#include <osg/Node>
#include <osg/observer_ptr>

#include <Jolt/Jolt.h>
#include <Jolt/Core/Array.h>
#include <Jolt/Physics/Collision/TransformedShape.h>

#include <components/esm3/loadarmo.hpp>

namespace MWPhysics
{
    class RayCastingInterface;
}

namespace SceneUtil
{
    class RigGeometry;
}

namespace MWRender
{
    class NpcAnimation;

    // With the face against a wall there can be several collision-free
    // positions. Prefer one where the neck stays out of the forward view
    // without pitching the eyes too far back relative to the head.
    struct PlayerViewGaze
    {
        static constexpr double MinNeckAngle = 65.;
        static constexpr double MaxUpPitch = 20.;
        osg::Vec3d mNeck;
        osg::Vec3d mHighestForward;

        static PlayerViewGaze fromHead(const osg::Vec3d& neck, const osg::Quat& eyes, double minDroop,
            double recovery, const osg::Quat& standing);
        osg::Vec3d correction(const osg::Vec3d& eye) const;
    };

    struct PlayerViewSkin
    {
        osg::observer_ptr<SceneUtil::RigGeometry> mRig;
        std::vector<std::array<unsigned, 3>> mFaces;
        std::vector<JPH::Vec3> mVertices;
        JPH::AABox mBounds;

        JPH::Vec3 escapeFromInside(JPH::Vec3Arg eye, float radius) const;
    };

    // Camera queries only. A shield or a long weapon welded to an arm can
    // support the whole body during a fall. These shapes never enter the world.
    class PlayerViewCollision
    {
    public:
        void resetPose();
        osg::Vec3d resolve(const NpcAnimation& player, const osg::Vec3d& eye, float radius,
            const MWPhysics::RayCastingInterface& world, int mask, const PlayerViewGaze& gaze);

    private:
        struct Piece
        {
            std::string mBone;
            osg::Matrixd mInitialInverse;
            JPH::Array<JPH::Vec3> mPoints;
            JPH::TransformedShape mShape;
            JPH::AABox mBounds;
        };
        struct Attachment
        {
            osg::observer_ptr<osg::Node> mSource;
            std::vector<PlayerViewSkin> mSkins;
            std::vector<Piece> mPieces;
        };
        std::array<Attachment, ESM::PRT_Count> mParts;
        osg::Vec3d mPreviousShift;
        osg::NodePath mScratchPath;

        void updateParts(const NpcAnimation& player);
    };
}

#endif
