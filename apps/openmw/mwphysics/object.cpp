#include "object.hpp"
#include "dynamics.hpp"
#include "mtphysics.hpp"

#include <components/debug/debuglog.hpp>
#include <components/misc/convert.hpp>
#include <components/nifosg/nifloader.hpp>
#include <components/nifosg/particle.hpp>
#include "objectkick.hpp"
#include "dynamictransform.hpp"
#include <components/resource/physicsshape.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>

#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>

#include <cmath>
#include <stdexcept>

namespace MWPhysics
{
    Object::Object(const MWWorld::Ptr& ptr, std::shared_ptr<Resource::PhysicsShapeInstance> shapeInstance,
        osg::Quat rotation, int collisionType, PhysicsTaskScheduler* scheduler)
        : PtrHolder(ptr, osg::Vec3f())
        , mShapeInstance(std::move(shapeInstance))
        , mSolid(true)
        , mScale(ptr.getCellRef().getScale())
        , mStaticLayer(static_cast<JPH::ObjectLayer>(collisionType))
        , mPosition(ptr.getRefData().getPosition().asVec3())
        , mRotation(rotation)
        , mTaskScheduler(scheduler)
        , mCollidedWith(ScriptedCollisionType_None)
    {
        createStatic();
    }

    Object::~Object()
    {
        mTaskScheduler->destroyCollisionObject(mMovementHull);
        mTaskScheduler->destroyCollisionObject(mPhysicsBody);
    }

    JPH::ShapeRefC Object::scaledShape(bool movement) const
    {
        const auto scale = isDynamic() ? mScale / mDynamicInitialScale : mScale;
        const JPH::Shape* shape = isDynamic() ? mDynamicShape.GetPtr()
            : (!movement && mMovementHull ? mShapeInstance->mRigidSurface : mShapeInstance->mCollisionShape).GetPtr();
        if (scale == 1.f)
            return shape;
        return new JPH::ScaledShape(shape, JPH::Vec3::sReplicate(scale));
    }

    void Object::createStatic()
    {
        const bool detailed = mStaticLayer == Layers::WORLD && mShapeInstance->mRigidSurface
            && getPtr().getType() == ESM::REC_STAT;
        const auto create = [&](JPH::ObjectLayer layer) {
            JPH::BodyCreationSettings settings(scaledShape(layer == Layers::MOVEMENT_HULL),
                Misc::Convert::toJolt<JPH::RVec3>(mPosition), Misc::Convert::toJolt(mRotation).Normalized(),
                JPH::EMotionType::Static, layer);
            settings.mUserData = reinterpret_cast<std::uintptr_t>(static_cast<PtrHolder*>(this));
            auto* body = mTaskScheduler->createPhysicsBody(settings);
            mTaskScheduler->addCollisionObject(body);
            return body;
        };
        if (detailed)
            mMovementHull = create(Layers::MOVEMENT_HULL);
        try
        {
            mPhysicsBody = create(detailed ? Layers::RIGID_SURFACE : mStaticLayer);
        }
        catch (...)
        {
            mTaskScheduler->destroyCollisionObject(mMovementHull);
            mMovementHull = nullptr;
            throw;
        }
    }

    // Dynamic bodies (makeStatic, makeDynamic, applyDynamicImpulse) are
    // derived from sunspotdark/morrowind-modern-physics
    // (https://github.com/sunspotdark/morrowind-modern-physics, commit eb50a40), GPLv3.
    void Object::makeStatic()
    {
        if (!isDynamic())
            return;
        mTaskScheduler->destroyCollisionObject(mPhysicsBody);
        mDynamicShape = nullptr;
        mDynamicMass = 0.f;
        mDynamicTransformReady = false;
        createStatic();
    }

    void Object::createDynamic(float mass, const std::vector<osg::Vec3f>& vertices,
        const osg::Vec3f& frameLinearVelocity, const osg::Vec3f& angularVelocity, bool release)
    {
        if (!std::isfinite(mass) || mass <= 0.f || mass > 500.f || (release && mass < 0.05f))
            throw std::runtime_error("Invalid dynamic item mass");

        JPH::ShapeRefC shape;
        JPH::AABox bounds;
        if (vertices.size() >= 4 && vertices.size() <= 262144)
        {
            JPH::ConvexHullShapeSettings hull;
            hull.mPoints.reserve(vertices.size());
            hull.mMaxConvexRadius = release ? .15f : .05f;
            for (const auto& vertex : vertices)
            {
                const auto point = Misc::Convert::toJolt<JPH::Vec3>(vertex);
                if (point.IsNaN() || point.Abs().ReduceMax() > 4096.f)
                    throw std::runtime_error("Invalid dynamic item vertex");
                hull.mPoints.push_back(point * mScale);
                bounds.Encapsulate(hull.mPoints.back());
            }
            const auto result = hull.Create();
            if (result.IsValid() && result.Get()->GetVolume() > 0.0001f && result.Get()->GetInnerRadius() > 0.001f)
                shape = result.Get();
        }
        else
        {
            if (release)
                throw std::runtime_error("Invalid released equipment geometry");
            const auto* original = mPhysicsBody->GetShape();
            bounds = original->GetLocalBounds();
            bounds.Translate(original->GetCenterOfMass());
            if (original->GetType() == JPH::EShapeType::Convex)
                shape = original;
        }

        if (!shape)
        {
            // Flat or degenerate meshes need a non-zero moment of inertia and
            // an inner radius for the continuous collision sweep.
            const auto extent = JPH::Vec3::sClamp(bounds.GetExtent(), JPH::Vec3::sReplicate(0.5f),
                JPH::Vec3::sReplicate(256.f));
            shape = new JPH::RotatedTranslatedShape(bounds.GetCenter(), JPH::Quat::sIdentity(),
                new JPH::BoxShape(extent, 0.05f));
        }

        // Jolt takes the model origin in creation settings. Velocities and
        // interpolation, on the other hand, are defined at the center of mass.
        const auto rotation = mPhysicsBody->GetRotation();
        JPH::BodyCreationSettings settings(shape, mPhysicsBody->GetPosition(), rotation,
            JPH::EMotionType::Dynamic, release ? Layers::PROP | Layers::RELEASED : Layers::PROP);
        settings.mAngularVelocity = Misc::Convert::toJolt<JPH::Vec3>(angularVelocity);
        settings.mLinearVelocity = Misc::Convert::toJolt<JPH::Vec3>(frameLinearVelocity)
            + settings.mAngularVelocity.Cross(rotation * shape->GetCenterOfMass());
        if (settings.mLinearVelocity.IsNaN() || settings.mAngularVelocity.IsNaN()
            || settings.mLinearVelocity.LengthSq() > 2000.f * 2000.f
            || settings.mAngularVelocity.LengthSq() > 200.f * 200.f)
            throw std::runtime_error("Invalid dynamic item motion");
        configureProp(settings, mass, release);
        settings.mUserData = reinterpret_cast<std::uintptr_t>(static_cast<PtrHolder*>(this));

        JPH::Body* body = mTaskScheduler->createPhysicsBody(settings);
        mTaskScheduler->destroyCollisionObject(mMovementHull);
        mMovementHull = nullptr;
        mTaskScheduler->destroyCollisionObject(mPhysicsBody);
        mPhysicsBody = body;
        mDynamicMass = mass;
        mDynamicInitialScale = mScale;
        mDynamicShape = shape;
        mDynamicTransform = body->GetWorldTransform();
        mDynamicTransformReady = false;
        mTaskScheduler->addCollisionObject(body, true);
    }

    void Object::makeDynamic(float mass)
    {
        if (!isDynamic())
            createDynamic(mass, {}, {}, {}, false);
    }

    void Object::makeReleasedDynamic(float mass, const std::vector<osg::Vec3f>& vertices,
        const osg::Vec3f& frameLinearVelocity, const osg::Vec3f& angularVelocity)
    {
        if (isDynamic())
            throw std::runtime_error("Released equipment already has a rigid body");
        createDynamic(mass, vertices, frameLinearVelocity, angularVelocity, true);
    }

    void Object::makeGrabbableDynamic(float mass, const std::vector<osg::Vec3f>& vertices)
    {
        mass = std::clamp(mass, .1f, 500.f);
        if (!isDynamic())
            createDynamic(mass, vertices, {}, {}, false);
        else
        {
            restoreDynamicProperties(mass);
            mPhysicsBody->ResetMotion();
            mTaskScheduler->bodies().ActivateBody(getPhysicsBody());
        }
    }

    void Object::restoreDynamicProperties(float mass)
    {
        if (!isDynamic())
            return;
        mass = std::clamp(mass, .05f, 500.f);
        auto properties = mPhysicsBody->GetShape()->GetMassProperties();
        properties.ScaleToMass(mass);
        mPhysicsBody->GetMotionProperties()->SetMassProperties(JPH::EAllowedDOFs::All, properties);
        mDynamicMass = mass;
    }

    osg::Vec3f Object::getDynamicHalfExtents() const
    {
        return Misc::Convert::toOsg(mPhysicsBody->GetShape()->GetLocalBounds().GetExtent());
    }

    JPH::Vec3 Object::getDynamicCenterWorldOffset(const osg::Quat& rotation) const
    {
        return Misc::Convert::toJolt(rotation) * mPhysicsBody->GetShape()->GetCenterOfMass();
    }

    void Object::applyDynamicImpulse(const osg::Vec3f& impulse, float mass,
        const std::optional<osg::Vec3f>& contactOrigin)
    {
        if (!isDynamic() || !mPhysicsBody->IsDynamic())
            return;
        if (mass != mDynamicMass)
            restoreDynamicProperties(mass);
        mTaskScheduler->bodies().ActivateBody(getPhysicsBody());
        ObjectKick::apply(*mPhysicsBody, Misc::Convert::toJolt<JPH::Vec3>(impulse), contactOrigin
            ? std::optional(Misc::Convert::toJolt<JPH::RVec3>(*contactOrigin)) : std::nullopt);
        const auto velocity = mPhysicsBody->GetLinearVelocity();
        if (velocity.LengthSq() > 1400.f * 1400.f)
            mPhysicsBody->SetLinearVelocity(velocity.Normalized() * 1400.f);
    }

    void Object::captureDynamicTransform()
    {
        std::lock_guard lock(mPositionMutex);
        if (!isDynamic() || mTransformUpdatePending || mScaleUpdatePending)
            return;
        const auto transform = mPhysicsBody->GetWorldTransform();
        mDynamicTransformReady |= transform != mDynamicTransform;
        mDynamicTransform = transform;
        mPosition = Misc::Convert::toOsg(transform.GetTranslation());
        mRotation = Misc::Convert::toOsg(transform.GetQuaternion());
    }

    bool Object::takeDynamicTransforms(const JPH::RMat44& renderedCenterOfMass,
        JPH::RMat44& authoritative, JPH::RMat44& rendered, bool& authoritativeChanged)
    {
        std::lock_guard lock(mPositionMutex);
        if (!isDynamic() || mTransformUpdatePending || mScaleUpdatePending)
            return false;
        authoritative = mPhysicsBody->GetWorldTransform();
        rendered = dynamicItemRoot(renderedCenterOfMass, mPhysicsBody->GetShape()->GetCenterOfMass(), 1.f);
        authoritativeChanged = mDynamicTransformReady || authoritative != mDynamicTransform;
        mDynamicTransform = authoritative;
        mDynamicTransformReady = false;
        mPosition = Misc::Convert::toOsg(authoritative.GetTranslation());
        mRotation = Misc::Convert::toOsg(authoritative.GetQuaternion());
        return true;
    }

    const std::shared_ptr<Resource::PhysicsShapeInstance>& Object::getShapeInstance() const
    {
        return mShapeInstance;
    }

    void Object::setScale(float scale)
    {
        std::unique_lock<std::mutex> lock(mPositionMutex);
        mScale = scale;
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
        std::lock_guard lock(mPositionMutex);
        if (!mScaleUpdatePending && !mTransformUpdatePending)
            return false;
        auto& bodies = mTaskScheduler->bodies();
        const auto activation = isDynamic() ? JPH::EActivation::Activate : JPH::EActivation::DontActivate;
        if (mScaleUpdatePending)
        {
            if (mMovementHull)
                bodies.SetShape(mMovementHull->GetID(), scaledShape(true), false, activation);
            bodies.SetShape(getPhysicsBody(), scaledShape(), false, activation);
            if (isDynamic())
                restoreDynamicProperties(mDynamicMass);
            mScaleUpdatePending = false;
        }
        if (isDynamic())
            mPhysicsBody->ResetMotion();
        const auto position = Misc::Convert::toJolt<JPH::RVec3>(mPosition);
        const auto rotation = Misc::Convert::toJolt(mRotation).Normalized();
        if (mMovementHull)
            bodies.SetPositionAndRotation(mMovementHull->GetID(), position, rotation, activation);
        bodies.SetPositionAndRotation(getPhysicsBody(), position, rotation, activation);
        mTransformUpdatePending = false;
        return true;
    }

    osg::Matrixd Object::getTransform() const
    {
        std::lock_guard lock(mPositionMutex);
        return osg::Matrixd::scale(mScale, mScale, mScale) * osg::Matrixd::rotate(mRotation)
            * osg::Matrixd::translate(mPosition);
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

        if (!mPtr.getRefData().getBaseNode())
            return false;

        auto* compound = static_cast<JPH::MutableCompoundShape*>(mShapeInstance->mCollisionShape.GetPtr());
        const auto* source = static_cast<const JPH::MutableCompoundShape*>(
            mShapeInstance->getSource()->mCollisionShape.GetPtr());

        const auto getNodePathByRecordIndex = [this](int recordIndex) -> osg::NodePath* {
            auto nodePathFound = mRecordIndexToNodePath.find(recordIndex);
            if (nodePathFound == mRecordIndexToNodePath.end())
            {
                NifOsg::FindGroupByRecordIndex visitor(static_cast<unsigned int>(recordIndex));
                mPtr.getRefData().getBaseNode()->accept(visitor);
                if (!visitor.mFound)
                    return nullptr;

                osg::NodePath nodePath = visitor.mFoundPath;
                nodePath.erase(nodePath.begin());
                nodePathFound = mRecordIndexToNodePath.emplace(recordIndex, std::move(nodePath)).first;
            }

            return &nodePathFound->second;
        };

        bool result = false;
        for (const auto& [recordIndex, shapeIndex] : mShapeInstance->mAnimatedShapes)
        {
            osg::NodePath* nodePath = getNodePathByRecordIndex(recordIndex);
            if (!nodePath)
            {
                Log(Debug::Warning) << "Warning: animateCollisionShapes can't find node " << recordIndex << " for "
                                    << mPtr.getCellRef().getRefId();

                // Remove nonexistent nodes from animated shapes map and early out
                mShapeInstance->mAnimatedShapes.erase(recordIndex);
                break;
            }

            assert(static_cast<int>(compound->GetNumSubShapes()) > shapeIndex);

            const JPH::uint shapeIndexUnsigned = static_cast<JPH::uint>(shapeIndex);
            const JPH::CompoundShape::SubShape& subShape = compound->GetSubShape(shapeIndexUnsigned);
            JPH::RefConst<JPH::Shape> childShape = subShape.mShape;
            auto subShapePosition = subShape.GetPositionCOM();
            auto subShapeRotation = subShape.GetRotation();

            if (const auto collisionSwitch = mShapeInstance->mCollisionSwitches.find(recordIndex);
                collisionSwitch != mShapeInstance->mCollisionSwitches.end())
            {
                osg::NodePath* switchNodePath = getNodePathByRecordIndex(collisionSwitch->second);
                if (switchNodePath && !switchNodePath->empty()
                    && switchNodePath->back()->getNodeMask() == NifOsg::Loader::getIntersectionDisabledNodeMask())
                {
                    if (childShape->GetSubType() != JPH::EShapeSubType::Empty)
                    {
                        // A disabled switch has no triangles. Keep its index and
                        // original resource so it can be re-enabled in place.
                        compound->ModifyShape(shapeIndexUnsigned, JPH::Vec3::sZero(), JPH::Quat::sIdentity(),
                            new JPH::EmptyShape());
                        result = true;
                    }
                    continue;
                }
            }

            osg::Matrixf matrix = osg::computeLocalToWorld(*nodePath);
            osg::Vec3f scale = matrix.getScale();
            matrix.orthoNormalize(matrix);

            auto origin = Misc::Convert::toJolt<JPH::Vec3>(matrix.getTrans());
            auto rotation = Misc::Convert::toJolt(matrix.getRotate()).Normalized();
            const auto newScale = Misc::Convert::toJolt<JPH::Vec3>(scale);
            if (newScale.Abs().ReduceMin() < 1.e-6f)
                continue;
            const auto* scaled = dynamic_cast<const JPH::ScaledShape*>(childShape.GetPtr());
            const auto currentScale = scaled ? scaled->GetScale() : JPH::Vec3::sReplicate(1);
            if (childShape->GetSubType() == JPH::EShapeSubType::Empty || currentScale != newScale)
            {
                const auto* base = source->GetSubShape(shapeIndexUnsigned).mShape.GetPtr();
                if (const auto* originalScale = dynamic_cast<const JPH::ScaledShape*>(base))
                    base = originalScale->GetInnerShape();
                compound->ModifyShape(shapeIndexUnsigned, origin, rotation, new JPH::ScaledShape(base, newScale));
                result = true;
            }
            else if (!subShapeRotation.IsClose(rotation)
                || !subShapePosition.IsClose(origin - compound->GetCenterOfMass() + rotation * childShape->GetCenterOfMass()))
            {
                compound->ModifyShape(shapeIndexUnsigned, origin, rotation);
                result = true;
            }
        }
        if (result && !isDynamic())
            mTaskScheduler->bodies().NotifyShapeChanged(getPhysicsBody(), mPhysicsBody->GetShape()->GetCenterOfMass(),
                false, JPH::EActivation::DontActivate);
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
