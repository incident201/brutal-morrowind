#ifndef OPENMW_MWPHYSICS_OBJECT_H
#define OPENMW_MWPHYSICS_OBJECT_H

#include "ptrholder.hpp"
#include <memory>

#include <LinearMath/btTransform.h>
#include <osg/Node>

#include <map>
#include <optional>
#include <mutex>
#include <vector>

class btCollisionShape;
class btRigidBody;

namespace Resource
{
    class BulletShapeInstance;
}

namespace MWPhysics
{
    class PhysicsTaskScheduler;

    enum ScriptedCollisionType : char
    {
        ScriptedCollisionType_None = 0,
        ScriptedCollisionType_Actor = 1,
        // Note that this isn't 3, colliding with a player doesn't count as colliding with an actor
        ScriptedCollisionType_Player = 2
    };

    class Object final : public PtrHolder
    {
    public:
        Object(const MWWorld::Ptr& ptr, std::shared_ptr<Resource::BulletShapeInstance> shapeInstance,
            osg::Quat rotation, int collisionType, PhysicsTaskScheduler* scheduler);
        ~Object() override;

        const std::shared_ptr<Resource::BulletShapeInstance>& getShapeInstance() const;
        void setScale(float scale);
        void setRotation(osg::Quat quat);
        void updatePosition();
        bool commitPositionChange();
        btTransform getTransform() const;
        /// Return solid flag. Not used by the object itself, true by default.
        bool isSolid() const;
        void setSolid(bool solid);
        bool isAnimated() const;
        // Scheduler collision-world lock is required for the following operations.
        void makeDynamic(float mass);
        void makeStatic();
        // Release-only geometry is already expressed in this item's rigid local frame.
        // Call before insertion under the scheduler's collision-world lock.
        void makeReleasedDynamic(float mass, const std::vector<osg::Vec3f>& vertices,
            const osg::Vec3f& frameLinearVelocity, const osg::Vec3f& angularVelocity);
        void makeGrabbableDynamic(float mass, const std::vector<osg::Vec3f>& vertices);
        void restoreDynamicProperties(float mass);
        void applyDynamicImpulse(const osg::Vec3f& impulse, float mass,
            const std::optional<osg::Vec3f>& contactOrigin = std::nullopt);
        bool isDynamic() const { return mDynamicShape != nullptr && mDynamicMass > 0.f; }
        float getDynamicMass() const { return mDynamicMass; }
        osg::Vec3f getDynamicHalfExtents() const;
        btTransform getDynamicBodyTransform(const osg::Vec3f& centerWorld, const btQuaternion& rotation) const;
        btVector3 getDynamicCenterWorldOffset(const osg::Quat& rotation) const;
        void captureDynamicTransform();
        // Scheduler collision-world lock is required; render COM and raw body
        // belong to the same completed-step snapshot.
        bool takeDynamicTransforms(const btTransform& renderedCenterOfMass,
            btTransform& authoritative, btTransform& rendered, bool& authoritativeChanged);
        /// @brief update object shape
        /// @return true if shape changed
        bool animateCollisionShapes();
        bool collidedWith(ScriptedCollisionType type) const;
        void addCollision(ScriptedCollisionType type);
        void resetCollisions();

    private:
        std::shared_ptr<Resource::BulletShapeInstance> mShapeInstance;
        std::map<int, osg::NodePath> mRecordIndexToNodePath;
        bool mSolid;
        btVector3 mScale;
        osg::Vec3f mPosition;
        osg::Quat mRotation;
        bool mScaleUpdatePending = false;
        bool mTransformUpdatePending = false;
        mutable std::mutex mPositionMutex;
        PhysicsTaskScheduler* mTaskScheduler;
        char mCollidedWith;
        std::unique_ptr<btCollisionShape> mDynamicShape;
        btVector3 mDynamicCenter{0, 0, 0};
        float mDynamicInitialScale = 1.f;
        float mDynamicMass = 0.f;
        btTransform mDynamicTransform{btTransform::getIdentity()};
        bool mDynamicTransformReady = false;
    };
}

#endif
