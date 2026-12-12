#ifndef OPENMW_COMPONENTS_RESOURCE_PHYSICSSHAPE_H
#define OPENMW_COMPONENTS_RESOURCE_PHYSICSSHAPE_H

#include <array>
#include <map>
#include <memory>
#include <optional>

#include <osg/Matrixd>
#include <osg/Matrixf>
#include <osg/Object>
#include <osg/Vec3f>
#include <osg/ref_ptr>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>

#include <components/vfs/pathutil.hpp>

namespace NifJolt
{
    class JoltNifLoader;
}

namespace Resource
{
    using CollisionShapePtr = JPH::Ref<JPH::Shape>;

    struct CollisionBox
    {
        osg::Vec3f mExtents;
        osg::Vec3f mCenter;
    };

    enum class VisualCollisionType
    {
        None,
        Default,
        Camera
    };

    struct PhysicsShape
    {
        CollisionShapePtr mCollisionShape;
        CollisionShapePtr mAvoidCollisionShape;
        // An optional welded, opaque surface for static scenery whose
        // authored movement hull simplifies the visible steps or slopes.
        CollisionShapePtr mRigidSurface;

        // Used for actors and projectiles. mCollisionShape is used for actors only when we need to autogenerate
        // collision box for creatures. For now, use one file <-> one resource for simplicity.
        CollisionBox mCollisionBox;

        // Stores animated collision shapes.
        // mCollisionShape is a JPH::MutableCompoundShape (which consists of one or more child shapes).
        // In this map, for each animated collision shape,
        // we store the node's record index mapped to the child index of the shape in the JPH::MutableCompoundShape.
        std::map<int, int> mAnimatedShapes;
        // Maps shape record index to controlling NiCollisionSwitch record index.
        std::map<int, int> mCollisionSwitches;

        VFS::Path::Normalized mFileName;
        std::string mFileHash;

        VisualCollisionType mVisualCollisionType = VisualCollisionType::None;

        bool isAnimated() const { return !mAnimatedShapes.empty(); }
    };

    // An instance of a PhysicsShape that may have its own unique scaling set on collision shapes.
    // Vertex data is shallow-copied where possible. A shared_ptr to the original shape is held to keep vertex pointers
    // intact.
    class PhysicsShapeInstance : public PhysicsShape
    {
    public:
        explicit PhysicsShapeInstance(std::shared_ptr<const PhysicsShape> source);

        // A disabled switch passes no transform. Returns whether the shape
        // actually changed, so callers can skip broad phase and navmesh work.
        bool updateAnimatedChild(int index, const std::optional<osg::Matrixf>& transform);

        const std::shared_ptr<const PhysicsShape>& getSource() const { return mSource; }

    private:
        std::shared_ptr<const PhysicsShape> mSource;
    };

    std::shared_ptr<PhysicsShapeInstance> makeInstance(std::shared_ptr<const PhysicsShape> source);
}

#endif
