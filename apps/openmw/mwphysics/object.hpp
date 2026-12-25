#ifndef OPENMW_MWPHYSICS_OBJECT_H
#define OPENMW_MWPHYSICS_OBJECT_H

#include "ptrholder.hpp"
#include <array>
#include <memory>

#include <osg/Matrixd>
#include <osg/Node>

#include <map>
#include <optional>
#include <mutex>
#include <vector>

namespace Resource
{
    class PhysicsShapeInstance;
}

namespace MWPhysics
{
    class PhysicsTaskScheduler;
    struct SceneryShape;
    struct SackJoint;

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
        Object(const MWWorld::Ptr& ptr, std::shared_ptr<Resource::PhysicsShapeInstance> shapeInstance,
            osg::Quat rotation, int collisionType, PhysicsTaskScheduler* scheduler);
        ~Object() override;

        const std::shared_ptr<Resource::PhysicsShapeInstance>& getShapeInstance() const;
        void setScale(float scale);
        void setPosition(const osg::Vec3f& position);
        void setRotation(osg::Quat quat);
        void updatePosition();
        bool commitPositionChange();
        osg::Matrixd getTransform() const;
        /// Return solid flag. Not used by the object itself, true by default.
        bool isSolid() const;
        void setSolid(bool solid);
        bool isAnimated() const;
        // Changes to the physics world are made between fixed steps.
        void makeDynamic(float mass);
        void setScenery(std::shared_ptr<const SceneryShape> scenery) { mScenery = std::move(scenery); }
        const SceneryShape* getScenery() const { return mScenery.get(); }
        JPH::ShapeRefC sceneryShape() const;
        struct SceneryLoad
        {
            float mass = 0.f;
            bool liftable = false;
        };
        SceneryLoad sceneryLoad() const;
        bool hasScenerySupport(std::optional<float> waterHeight) const;
        bool updateNavigationRequired(bool moved) const;
        void enableSackJoint(const std::array<float, 6>& bend = {});
        void removeSackJoint(bool restoreShape);
        JPH::Body* getSackTip() const;
        std::array<float, 6> sackMotion() const;
        osg::Vec3f sackDiagnostics() const;
        void advanceSackPose();
        void interpolateSackPose(float fraction);
        osg::Quat sackPose() const;
        void makeStatic();
        // Release-only geometry is already expressed in this item's rigid local frame.
        struct ReleasedHull
        {
            JPH::ShapeRefC mShape;
            JPH::AABox mBounds;
        };
        void makeReleasedDynamic(float mass, const ReleasedHull& hull);
        void makeGrabbableDynamic(float mass, const std::vector<osg::Vec3f>& vertices);
        static JPH::ShapeRefC itemHull(
            const std::vector<osg::Vec3f>& vertices, float scale, bool release, JPH::AABox& bounds);
        void restoreDynamicProperties(float mass);
        void syncDynamicMassProperties();
        void applyDynamicImpulse(const osg::Vec3f& impulse, float mass,
            const std::optional<osg::Vec3f>& contactOrigin = std::nullopt);
        bool isDynamic() const { return mDynamicShape != nullptr && mDynamicMass > 0.f; }
        bool isSimulatingDynamic() const { return isDynamic() && mPhysicsBody != nullptr && mPhysicsBody->IsDynamic(); }
        bool isSheet() const { return mSheet; }
        JPH::Vec3 getSheetNormal() const { return mSheetNormal; }
        static bool isPaperProp(const MWWorld::Ptr& ptr);
        float getDynamicMass() const { return mDynamicMass; }
        osg::Vec3f getDynamicHalfExtents() const;
        JPH::Vec3 getDynamicCenterWorldOffset(const osg::Quat& rotation) const;
        void captureDynamicTransform();
        // Render COM and raw body
        // belong to the same completed-step snapshot.
        bool takeDynamicTransforms(const JPH::RMat44& renderedCenterOfMass,
            JPH::RMat44& authoritative, JPH::RMat44& rendered, bool& authoritativeChanged);
        bool isPagingBlacklisted() const { return mPagingBlacklisted; }
        void setPagingBlacklisted(bool blacklisted) const { mPagingBlacklisted = blacklisted; }
        /// @brief update object shape
        /// @return true if shape changed
        bool animateCollisionShapes();
        bool collidedWith(ScriptedCollisionType type) const;
        void addCollision(ScriptedCollisionType type);
        void resetCollisions();

    private:
        bool canLiftScenery(float mass) const;
        std::shared_ptr<Resource::PhysicsShapeInstance> mShapeInstance;
        std::map<int, osg::NodePath> mRecordIndexToNodePath;
        bool mSolid;
        float mScale;
        JPH::ObjectLayer mStaticLayer;
        JPH::Body* mMovementHull = nullptr;
        osg::Vec3f mPosition;
        osg::Quat mRotation;
        bool mScaleUpdatePending = false;
        bool mTransformUpdatePending = false;
        mutable std::mutex mPositionMutex;
        PhysicsTaskScheduler* mTaskScheduler;
        char mCollidedWith;
        JPH::ShapeRefC mDynamicShape;
        std::shared_ptr<const SceneryShape> mScenery;
        std::unique_ptr<SackJoint> mSack;
        void createStatic();
        void createDynamic(float mass, const std::vector<osg::Vec3f>& vertices, const ReleasedHull* release = nullptr);
        JPH::ShapeRefC scaledShape(bool movement = false) const;
        float mDynamicInitialScale = 1.f;
        float mDynamicMass = 0.f;
        bool mMassPropertiesDirty = false;
        JPH::RMat44 mDynamicTransform{JPH::RMat44::sIdentity()};
        bool mDynamicTransformReady = false;
        bool mSheet = false;
        JPH::Vec3 mSheetNormal = JPH::Vec3::sAxisZ();
        mutable bool mPagingBlacklisted = false;
    };
}

#endif
