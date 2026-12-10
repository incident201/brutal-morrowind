#include "object.hpp"
#include "objectkick.hpp"
#include "mtphysics.hpp"
#include "../mwmechanics/combat.hpp"

#include <components/bullethelpers/collisionobject.hpp>
#include <components/debug/debuglog.hpp>
#include <components/misc/convert.hpp>
#include <components/nifosg/particle.hpp>
#include <components/resource/bulletshape.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include <BulletCollision/CollisionShapes/btCompoundShape.h>
#include <BulletCollision/CollisionShapes/btBoxShape.h>
#include <BulletCollision/CollisionShapes/btConvexHullShape.h>
#include <BulletDynamics/Dynamics/btRigidBody.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <LinearMath/btTransform.h>

#include "dynamictransform.hpp"

namespace MWPhysics
{
    Object::Object(const MWWorld::Ptr& ptr, osg::ref_ptr<Resource::BulletShapeInstance> shapeInstance,
        osg::Quat rotation, int collisionType, PhysicsTaskScheduler* scheduler)
        : PtrHolder(ptr, osg::Vec3f())
        , mShapeInstance(std::move(shapeInstance))
        , mSolid(true)
        , mScale(ptr.getCellRef().getScale(), ptr.getCellRef().getScale(), ptr.getCellRef().getScale())
        , mPosition(ptr.getRefData().getPosition().asVec3())
        , mRotation(rotation)
        , mTaskScheduler(scheduler)
        , mCollidedWith(ScriptedCollisionType_None)
    {
        mCollisionObject = BulletHelpers::makeCollisionObject(mShapeInstance->mCollisionShape.get(),
            Misc::Convert::toBullet(mPosition), Misc::Convert::toBullet(rotation));
        mCollisionObject->setUserPointer(this);
        mShapeInstance->setLocalScaling(mScale);
        mTaskScheduler->addCollisionObject(mCollisionObject.get(), collisionType,
            CollisionType_Actor | CollisionType_HeightMap | CollisionType_Projectile | CollisionType_Dynamic);
    }

    Object::~Object()
    {
        mTaskScheduler->removeCollisionObject(mCollisionObject.get());
        // Destroy the rigid body before its collision shape (base owns the body).
        mCollisionObject.reset();
    }

    // Dynamic bodies (makeStatic, makeDynamic, applyDynamicImpulse) are
    // derived from sunspotdark/morrowind-modern-physics
    // (https://github.com/sunspotdark/morrowind-modern-physics, commit eb50a40), GPLv3.
    void Object::makeStatic()
    {
        if (!btRigidBody::upcast(mCollisionObject.get())) return;
        const auto ptr = getPtr();
        const auto& position = ptr.getRefData().getPosition();
        const auto rotation = Misc::Convert::makeOsgQuat(position);
        mCollisionObject = BulletHelpers::makeCollisionObject(mShapeInstance->mCollisionShape.get(),
            Misc::Convert::toBullet(position.asVec3()), Misc::Convert::toBullet(rotation));
        mCollisionObject->setUserPointer(this);
        mDynamicShape.reset();
        mDynamicMass = 0.f;
        mDynamicTransformReady = false;
    }

    namespace
    {
        // Slender projectiles (arrows, bolts, darts) have 100:1+ principal inertia anisotropy
        // in Bullet, which amplifies oblique contact impulses into perpetual end-over-end
        // cartwheeling ("walking" across stone). Bound the minimum principal inertia to 12%
        // of the maximum so slender items tumble and settle naturally.
        void stabilizeInertia(btVector3& inertia, float mass, bool missile = false)
        {
            for (int axis = 0; axis < 3; ++axis)
                if (!std::isfinite(inertia[axis]) || inertia[axis] <= btScalar(0))
                    inertia[axis] = mass;
            if (!missile)
                return;
            const btScalar maxI = std::max({ inertia[0], inertia[1], inertia[2] });
            const btScalar floorI = maxI * btScalar(0.12);
            for (int axis = 0; axis < 3; ++axis)
                if (inertia[axis] < floorI)
                    inertia[axis] = floorI;
        }

        // Bullet's rolling/spinning friction limits carry length units (torque = mu * normalImpulse),
        // and OpenMW runs at ~70 units/m with gravity = -627.2 u/s^2. Scale rolling/spinning
        // resistance to the contact radius. Ordinary props retain their geometric inertia
        // and can roll on their convex hull; projectile stabilization is kept separate.
        void configureDynamicBody(btRigidBody& body, const btVector3& halfExtent, btScalar restitution,
            bool missile = false)
        {
            const btScalar radius = std::clamp<btScalar>(halfExtent[halfExtent.minAxis()], btScalar(.5), btScalar(12));
            body.setFriction(missile ? btScalar(.85) : btScalar(.75));
            body.setRollingFriction(missile
                ? std::clamp<btScalar>(radius * btScalar(.45), btScalar(1.4), btScalar(4))
                : std::clamp<btScalar>(radius * btScalar(.03), btScalar(.015), btScalar(.24)));
            body.setSpinningFriction(missile
                ? std::clamp<btScalar>(radius * btScalar(.65), btScalar(1.8), btScalar(5.5))
                : std::clamp<btScalar>(radius * btScalar(.015), btScalar(.01), btScalar(.12)));
            body.setRestitution(missile ? btScalar(0) : restitution);
            body.setDamping(missile ? btScalar(.14) : btScalar(.08), missile ? btScalar(.72) : btScalar(.08));
            body.setSleepingThresholds(missile ? btScalar(8) : btScalar(6), missile ? btScalar(.65) : btScalar(.35));
        }
    }

    void Object::makeDynamic(float mass)
    {
        if (btRigidBody::upcast(mCollisionObject.get()))
            return;
        btVector3 minimum, maximum;
        mCollisionObject->getCollisionShape()->getAabb(btTransform::getIdentity(), minimum, maximum);
        btVector3 extent = (maximum - minimum) * 0.5f;
        for (int axis = 0; axis < 3; ++axis)
            extent[axis] = std::clamp(extent[axis], btScalar(0.5), btScalar(256));
        mDynamicCenter = (maximum + minimum) * 0.5f;
        mDynamicInitialScale = mScale.x();
        mDynamicMass = mass;
        mDynamicShape = std::make_unique<btBoxShape>(extent);
        mDynamicShape->setMargin(0.05f);
        btVector3 inertia;
        mDynamicShape->calculateLocalInertia(mass, inertia);
        stabilizeInertia(inertia, mass, MWMechanics::isMissileItem(getPtr()));
        auto body = std::make_unique<btRigidBody>(mass, nullptr, mDynamicShape.get(), inertia);
        btTransform transform = mCollisionObject->getWorldTransform();
        transform.setOrigin(transform * mDynamicCenter);
        body->setWorldTransform(transform);
        body->setInterpolationWorldTransform(transform);
        body->setUserPointer(this);
        configureDynamicBody(*body, extent, btScalar(0.08), MWMechanics::isMissileItem(getPtr()));
        body->setCcdMotionThreshold(std::max(btScalar(0.5), extent[extent.minAxis()]));
        body->setCcdSweptSphereRadius(std::max(btScalar(0.25), std::min(btScalar(1.5), extent[extent.minAxis()] * btScalar(0.5))));
        mCollisionObject = std::move(body);
    }

    void Object::makeReleasedDynamic(float mass, const std::vector<osg::Vec3f>& vertices,
        const osg::Vec3f& frameLinearVelocity, const osg::Vec3f& angularVelocity)
    {
        if (btRigidBody::upcast(mCollisionObject.get()))
            throw std::runtime_error("Released equipment already has a rigid body");
        if (!std::isfinite(mass) || mass < .05f || mass > 500.f || vertices.size() < 4
            || vertices.size() > 262144)
            throw std::runtime_error("Invalid released equipment mass or geometry");
        btVector3 minimum(BT_LARGE_FLOAT, BT_LARGE_FLOAT, BT_LARGE_FLOAT), maximum = -minimum;
        for (const auto& vertex : vertices)
        {
            for (int axis = 0; axis < 3; ++axis)
                if (!std::isfinite(vertex[axis]) || std::abs(vertex[axis]) > 4096.f)
                    throw std::runtime_error("Invalid released equipment vertex");
            const auto point = Misc::Convert::toBullet(vertex) * mScale.x();
            minimum.setMin(point);
            maximum.setMax(point);
        }
        const btVector3 center = (minimum + maximum) * .5f;
        auto hull = std::make_unique<btConvexHullShape>();
        // Keep a modest contact margin so thin blades keep valid floor normals without rounding
        // into rolling cylinders on uneven stone floors.
        hull->setMargin(.15f);
        for (const auto& vertex : vertices)
            hull->addPoint(Misc::Convert::toBullet(vertex) * mScale.x() - center, false);
        hull->recalcLocalAabb();
        hull->optimizeConvexHull();
        btVector3 inertia;
        hull->calculateLocalInertia(mass, inertia);
        std::unique_ptr<btCollisionShape> shape = std::move(hull);
        if (!std::isfinite(inertia[0]) || !std::isfinite(inertia[1]) || !std::isfinite(inertia[2])
            || inertia[0] <= 0.f || inertia[1] <= 0.f || inertia[2] <= 0.f)
            throw std::runtime_error("Invalid released equipment motion or inertia");
        stabilizeInertia(inertia, mass, MWMechanics::isMissileItem(getPtr()));
        btTransform transform = mCollisionObject->getWorldTransform();
        const auto offset = transform.getBasis() * center;
        const auto angular = Misc::Convert::toBullet(angularVelocity);
        const auto linear = Misc::Convert::toBullet(frameLinearVelocity) + angular.cross(offset);
        for (int axis = 0; axis < 3; ++axis)
            if (!std::isfinite(linear[axis]) || !std::isfinite(angular[axis]))
                throw std::runtime_error("Invalid released equipment motion or inertia");
        if (linear.length2() > 2000.f * 2000.f || angular.length2() > 200.f * 200.f)
            throw std::runtime_error("Released equipment motion exceeds numeric bound");
        transform.setOrigin(transform.getOrigin() + offset);
        auto body = std::make_unique<btRigidBody>(mass, nullptr, shape.get(), inertia);
        body->setWorldTransform(transform);
        body->setInterpolationWorldTransform(transform);
        body->setLinearVelocity(linear);
        body->setInterpolationLinearVelocity(linear);
        body->setAngularVelocity(angular);
        body->setInterpolationAngularVelocity(angular);
        body->setUserPointer(this);
        const auto halfExtent = (maximum - minimum) * .5f;
        configureDynamicBody(*body, halfExtent, btScalar(0), MWMechanics::isMissileItem(getPtr()));
        const float inscribedRadius = std::max(.01f, float(halfExtent[halfExtent.minAxis()]));
        body->setCcdMotionThreshold(std::max(.05f, inscribedRadius));
        body->setCcdSweptSphereRadius(std::min(.5f, inscribedRadius * .5f));
        mDynamicCenter = center;
        mDynamicInitialScale = mScale.x();
        mDynamicMass = mass;
        mDynamicTransform = dynamicItemRoot(body->getWorldTransform(), mDynamicCenter, 1.f);
        mDynamicTransformReady = false;
        mDynamicShape = std::move(shape);
        mCollisionObject = std::move(body);
    }

    void Object::makeGrabbableDynamic(float mass, const std::vector<osg::Vec3f>& vertices)
    {
        mass = std::clamp(mass, .1f, 500.f);
        if (auto* existing = btRigidBody::upcast(mCollisionObject.get()))
        {
            if (mDynamicShape && mass != mDynamicMass)
            {
                btVector3 inertia;
                mDynamicShape->calculateLocalInertia(mass, inertia);
                stabilizeInertia(inertia, mass, MWMechanics::isMissileItem(getPtr()));
                existing->setMassProps(mass, inertia);
                existing->updateInertiaTensor();
                mDynamicMass = mass;
            }
            existing->setLinearVelocity(btVector3(0, 0, 0));
            existing->setAngularVelocity(btVector3(0, 0, 0));
            existing->clearForces();
            existing->activate(true);
            return;
        }
        btVector3 minimum(BT_LARGE_FLOAT, BT_LARGE_FLOAT, BT_LARGE_FLOAT), maximum = -minimum;
        bool validVerts = vertices.size() >= 4 && vertices.size() <= 262144;
        if (validVerts)
        {
            for (const auto& vertex : vertices)
            {
                for (int axis = 0; axis < 3; ++axis)
                {
                    if (!std::isfinite(vertex[axis]) || std::abs(vertex[axis]) > 4096.f)
                    {
                        validVerts = false;
                        break;
                    }
                }
                if (!validVerts)
                    break;
                const auto point = Misc::Convert::toBullet(vertex) * mScale.x();
                minimum.setMin(point);
                maximum.setMax(point);
            }
        }
        btVector3 center(0, 0, 0);
        std::unique_ptr<btCollisionShape> shape;
        btVector3 halfExtent(4.f, 4.f, 4.f);
        if (validVerts)
        {
            center = (minimum + maximum) * .5f;
            halfExtent = (maximum - minimum) * .5f;
            auto hull = std::make_unique<btConvexHullShape>();
            hull->setMargin(.05f);
            for (const auto& vertex : vertices)
                hull->addPoint(Misc::Convert::toBullet(vertex) * mScale.x() - center, false);
            hull->recalcLocalAabb();
            hull->optimizeConvexHull();
            btVector3 inertia(0, 0, 0);
            hull->calculateLocalInertia(mass, inertia);
            if (std::isfinite(inertia[0]) && std::isfinite(inertia[1]) && std::isfinite(inertia[2])
                && inertia[0] > 1e-4f && inertia[1] > 1e-4f && inertia[2] > 1e-4f)
                shape = std::move(hull);
        }
        if (!shape)
        {
            if (!validVerts && mShapeInstance && mShapeInstance->mCollisionShape)
            {
                btVector3 aabbMin, aabbMax;
                mShapeInstance->mCollisionShape->getAabb(btTransform::getIdentity(), aabbMin, aabbMax);
                center = (aabbMin + aabbMax) * .5f;
                halfExtent = (aabbMax - aabbMin) * .5f;
            }
            btVector3 clampedHalf(std::max<btScalar>(halfExtent.x(), 1.5f),
                std::max<btScalar>(halfExtent.y(), 1.5f), std::max<btScalar>(halfExtent.z(), 1.5f));
            shape = std::make_unique<btBoxShape>(clampedHalf);
        }
        btVector3 inertia(0, 0, 0);
        shape->calculateLocalInertia(mass, inertia);
        stabilizeInertia(inertia, mass, MWMechanics::isMissileItem(getPtr()));
        btTransform transform = mCollisionObject->getWorldTransform();
        transform.setOrigin(transform.getOrigin() + transform.getBasis() * center);
        auto body = std::make_unique<btRigidBody>(mass, nullptr, shape.get(), inertia);
        body->setWorldTransform(transform);
        body->setInterpolationWorldTransform(transform);
        body->setUserPointer(this);
        configureDynamicBody(*body, halfExtent, btScalar(0.08), MWMechanics::isMissileItem(getPtr()));
        const float inscribedRadius = std::max(.5f, float(halfExtent[halfExtent.minAxis()]));
        body->setCcdMotionThreshold(std::max(.5f, inscribedRadius));
        body->setCcdSweptSphereRadius(std::min(2.f, inscribedRadius * .5f));
        mDynamicCenter = center;
        mDynamicInitialScale = mScale.x();
        mDynamicMass = mass;
        mDynamicTransform = dynamicItemRoot(body->getWorldTransform(), mDynamicCenter, 1.f);
        mDynamicTransformReady = false;
        mDynamicShape = std::move(shape);
        mCollisionObject = std::move(body);
    }

    osg::Vec3f Object::getDynamicHalfExtents() const
    {
        const btCollisionShape* shape = mDynamicShape
            ? mDynamicShape.get()
            : (mShapeInstance ? mShapeInstance->mCollisionShape.get() : nullptr);
        if (!shape)
            return osg::Vec3f(4.f, 4.f, 4.f);
        btVector3 aabbMin, aabbMax;
        shape->getAabb(btTransform::getIdentity(), aabbMin, aabbMax);
        return Misc::Convert::toOsg((aabbMax - aabbMin) * .5f);
    }

    btTransform Object::getDynamicBodyTransform(const osg::Vec3f& centerWorld, const btQuaternion& rotation) const
    {
        return btTransform(rotation, Misc::Convert::toBullet(centerWorld));
    }

    btVector3 Object::getDynamicCenterWorldOffset(const osg::Quat& rotation) const
    {
        const btScalar ratio = mDynamicInitialScale > 0.f ? btScalar(mScale.x() / mDynamicInitialScale) : btScalar(1);
        return quatRotate(Misc::Convert::toBullet(rotation), mDynamicCenter * ratio);
    }

    void Object::applyDynamicImpulse(const osg::Vec3f& impulse, float mass,
        const std::optional<osg::Vec3f>& contactOrigin)
    {
        auto* body = btRigidBody::upcast(mCollisionObject.get());
        if (!body)
            return;
        if (mass != mDynamicMass)
        {
            btVector3 inertia;
            mDynamicShape->calculateLocalInertia(mass, inertia);
            stabilizeInertia(inertia, mass, MWMechanics::isMissileItem(getPtr()));
            body->setMassProps(mass, inertia);
            body->updateInertiaTensor();
            mDynamicMass = mass;
        }
        body->activate(true);
        const btVector3 btImpulse = Misc::Convert::toBullet(impulse);
        ObjectKick::apply(*body, btImpulse, contactOrigin
            ? std::optional(Misc::Convert::toBullet(*contactOrigin)) : std::nullopt);
        btVector3 velocity = body->getLinearVelocity();
        if (velocity.length2() > 1400.f * 1400.f)
            body->setLinearVelocity(velocity.normalized() * 1400.f);
    }

    void Object::captureDynamicTransform()
    {
        const auto* body = btRigidBody::upcast(mCollisionObject.get());
        if (!body)
            return;
        std::lock_guard<std::mutex> lock(mPositionMutex);
        // A script teleport takes precedence over a completed older simulation.
        if (mTransformUpdatePending || mScaleUpdatePending)
            return;
        btTransform transform = body->getWorldTransform();
        transform = dynamicItemRoot(transform, mDynamicCenter, mScale.x() / mDynamicInitialScale);
        mDynamicTransformReady = mDynamicTransformReady || !(transform == mDynamicTransform);
        mDynamicTransform = transform;
        mPosition = Misc::Convert::toOsg(transform.getOrigin());
        mRotation = Misc::Convert::toOsg(transform.getRotation());
    }

    bool Object::takeDynamicTransforms(const btTransform& renderedCenterOfMass,
        btTransform& authoritative, btTransform& rendered, bool& authoritativeChanged)
    {
        std::lock_guard<std::mutex> lock(mPositionMutex);
        const auto* body = btRigidBody::upcast(mCollisionObject.get());
        if (!body || mTransformUpdatePending || mScaleUpdatePending)
            return false;
        const auto ratio = mScale.x() / mDynamicInitialScale;
        authoritative = dynamicItemRoot(body->getWorldTransform(), mDynamicCenter, ratio);
        rendered = dynamicItemRoot(renderedCenterOfMass, mDynamicCenter, ratio);
        authoritativeChanged = mDynamicTransformReady || !(authoritative == mDynamicTransform);
        mDynamicTransform = authoritative;
        mDynamicTransformReady = false;
        mPosition = Misc::Convert::toOsg(authoritative.getOrigin());
        mRotation = Misc::Convert::toOsg(authoritative.getRotation());
        return true;
    }

    const Resource::BulletShapeInstance* Object::getShapeInstance() const
    {
        return mShapeInstance.get();
    }

    void Object::setScale(float scale)
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mScale = { scale, scale, scale };
        mScaleUpdatePending = true;
    }

    void Object::setRotation(osg::Quat quat)
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mRotation = quat;
        mTransformUpdatePending = true;
    }

    void Object::updatePosition()
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mPosition = getPtr().getRefData().getPosition().asVec3();
        mTransformUpdatePending = true;
    }

    bool Object::commitPositionChange()
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        bool changed = false;
        if (mScaleUpdatePending)
        {
            mShapeInstance->setLocalScaling(mScale);
            if (auto* body = btRigidBody::upcast(mCollisionObject.get()))
            {
                mDynamicShape->setLocalScaling(mScale / mDynamicInitialScale);
                btVector3 inertia;
                mDynamicShape->calculateLocalInertia(mDynamicMass, inertia);
                body->setMassProps(mDynamicMass, inertia);
                body->updateInertiaTensor();
                body->activate(true);
                mTransformUpdatePending = true;
            }
            mScaleUpdatePending = false;
        }
        if (mTransformUpdatePending)
        {
            changed = true;
            btTransform trans;
            trans.setOrigin(Misc::Convert::toBullet(mPosition));
            trans.setRotation(Misc::Convert::toBullet(mRotation));
            if (auto* body = btRigidBody::upcast(mCollisionObject.get()))
            {
                trans.setOrigin(trans * (mDynamicCenter * (mScale.x() / mDynamicInitialScale)));
                body->setLinearVelocity(btVector3(0, 0, 0));
                body->setAngularVelocity(btVector3(0, 0, 0));
                body->clearForces();
                body->setInterpolationWorldTransform(trans);
                body->activate(true);
            }
            mCollisionObject->setWorldTransform(trans);
            mTransformUpdatePending = false;
        }
        return changed;
    }

    btTransform Object::getTransform() const
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        btTransform trans;
        trans.setOrigin(Misc::Convert::toBullet(mPosition));
        trans.setRotation(Misc::Convert::toBullet(mRotation));
        return trans;
    }

    bool Object::isSolid() const
    {
        return mSolid;
    }

    void Object::setSolid(bool solid)
    {
        mSolid = solid;
    }

    bool Object::isAnimated() const
    {
        return mShapeInstance->isAnimated();
    }

    bool Object::animateCollisionShapes()
    {
        if (mShapeInstance->mAnimatedShapes.empty())
            return false;

        if (!getPtr().getRefData().getBaseNode())
            return false;

        assert(mShapeInstance->mCollisionShape->isCompound());

        btCompoundShape* compound = static_cast<btCompoundShape*>(mShapeInstance->mCollisionShape.get());
        bool result = false;
        for (const auto& [recordIndex, shapeIndex] : mShapeInstance->mAnimatedShapes)
        {
            auto nodePathFound = mRecordIndexToNodePath.find(recordIndex);
            if (nodePathFound == mRecordIndexToNodePath.end())
            {
                NifOsg::FindGroupByRecordIndex visitor(recordIndex);
                getPtr().getRefData().getBaseNode()->accept(visitor);
                if (!visitor.mFound)
                {
                    Log(Debug::Warning) << "Warning: animateCollisionShapes can't find node " << recordIndex << " for "
                                        << mPtr.getCellRef().getRefId();

                    // Remove nonexistent nodes from animated shapes map and early out
                    mShapeInstance->mAnimatedShapes.erase(recordIndex);
                    return false;
                }
                osg::NodePath nodePath = visitor.mFoundPath;
                nodePath.erase(nodePath.begin());
                nodePathFound = mRecordIndexToNodePath.emplace(recordIndex, nodePath).first;
            }

            osg::NodePath& nodePath = nodePathFound->second;
            osg::Matrixf matrix = osg::computeLocalToWorld(nodePath);
            btVector3 scale = Misc::Convert::toBullet(matrix.getScale());
            matrix.orthoNormalize(matrix);

            btTransform transform;
            transform.setOrigin(Misc::Convert::toBullet(matrix.getTrans()) * compound->getLocalScaling());
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    transform.getBasis()[i][j] = matrix(j, i); // NB column/row major difference

            btCollisionShape* childShape = compound->getChildShape(shapeIndex);
            btVector3 newScale = compound->getLocalScaling() * scale;

            if (childShape->getLocalScaling() != newScale)
            {
                childShape->setLocalScaling(newScale);
                result = true;
            }

            if (!(transform == compound->getChildTransform(shapeIndex)))
            {
                compound->updateChildTransform(shapeIndex, transform);
                result = true;
            }
        }
        return result;
    }

    bool Object::collidedWith(ScriptedCollisionType type) const
    {
        return mCollidedWith & type;
    }

    void Object::addCollision(ScriptedCollisionType type)
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mCollidedWith |= type;
    }

    void Object::resetCollisions()
    {
        mCollidedWith = ScriptedCollisionType_None;
    }
}
