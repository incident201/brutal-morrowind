#include "actor.hpp"
#include "dynamics.hpp"

#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>

#include <components/debug/debuglog.hpp>
#include <components/misc/convert.hpp>
#include <components/resource/physicsshape.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwrender/actoranimation.hpp"
#include "../mwrender/limbsevering.hpp"
#include "../mwworld/class.hpp"

#include "joltlayers.hpp"
#include "joltfilters.hpp"
#include "mtphysics.hpp"
#include "playerkinetics.hpp"
#include "trace.h"

#include <algorithm>
#include <cmath>

namespace MWPhysics
{
    void wakeActorOverheadSupport(JPH::BodyInterface& bodies, const JPH::AABox& oldBounds)
    {
        if (!oldBounds.IsValid())
            return;
        const float height = oldBounds.mMax.GetZ() - oldBounds.mMin.GetZ();
        if (height <= 0.f)
            return;
        // Wake sleeping ragdolls or dynamic props resting on the actor's head/shoulders
        // without disturbing corpses lying on the floor beside the actor's feet.
        const float minZ = std::max(oldBounds.mMin.GetZ() + height * .5f, oldBounds.mMax.GetZ() - 48.f);
        const JPH::AABox overhead(
            JPH::Vec3(oldBounds.mMin.GetX() - 6.f, oldBounds.mMin.GetY() - 6.f, minZ),
            JPH::Vec3(oldBounds.mMax.GetX() + 6.f, oldBounds.mMax.GetY() + 6.f, oldBounds.mMax.GetZ() + 14.f));
        struct OverheadFilter final : JPH::ObjectLayerFilter
        {
            bool ShouldCollide(JPH::ObjectLayer layer) const override
            {
                return layer == ObjectLayers::RAGDOLL || layer == ObjectLayers::PROP
                    || layer == ObjectLayers::FURNITURE;
            }
        };
        bodies.ActivateBodiesInAABox(
            overhead, JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::MOVING), OverheadFilter{});
    }

    namespace
    {
        JPH::ShapeRefC makeActorShape(DetourNavigator::CollisionShapeType type, osg::Vec3f extents)
        {
            const JPH::Vec3 size = JPH::Vec3::sMax(Misc::Convert::toJolt<JPH::Vec3>(extents), JPH::Vec3::sReplicate(0.01f));
            if (type == DetourNavigator::CollisionShapeType::Cylinder)
            {
                const float radius = std::min({ JPH::cDefaultConvexRadius, 0.25f * size.GetX(), 0.25f * size.GetZ() });
                return new JPH::RotatedTranslatedShape(JPH::Vec3::sZero(),
                    JPH::Quat::sRotation(JPH::Vec3::sAxisX(), JPH::JPH_PI / 2),
                    new JPH::CylinderShape(size.GetZ(), size.GetX(), radius));
            }
            const float radius = std::min(JPH::cDefaultConvexRadius, 0.25f * size.ReduceMin());
            return new JPH::BoxShape(size, radius);
        }

        class StandingClearanceLayerFilter final : public JPH::ObjectLayerFilter
        {
        public:
            explicit StandingClearanceLayerFilter(int mask)
                : mBase(mask, Layers::ACTOR)
            {
            }

            bool ShouldCollide(JPH::ObjectLayer layer) const override
            {
                if (Layers::group(layer) == Layers::PROP && layer != ObjectLayers::FURNITURE)
                    return false;
                return mBase.ShouldCollide(layer);
            }

        private:
            MaskedObjectLayerFilter mBase;
        };

        class StandingClearanceCallback final : public JPH::CollideShapeCollector
        {
        public:
            void AddHit(const JPH::CollideShapeResult& hit) override
            {
                if (hit.mPenetrationDepth > 0.01f)
                    ForceEarlyOut();
            }
        };
    }

    Actor::Actor(const MWWorld::Ptr& ptr, const Resource::PhysicsShape& shape, PhysicsTaskScheduler* scheduler,
        bool canWaterWalk, DetourNavigator::CollisionShapeType collisionShapeType)
        : PtrHolder(ptr, ptr.getRefData().getPosition().asVec3())
        , mStandingOnPtr(nullptr)
        , mCanWaterWalk(canWaterWalk)
        , mWalkingOnWater(false)
        , mMeshTranslation(shape.mCollisionBox.mCenter)
        , mOriginalHalfExtents(shape.mCollisionBox.mExtents)
        , mStuckFrames(0)
        , mLastStuckPosition{ 0, 0, 0 }
        , mForce(0.f, 0.f, 0.f)
        , mOnGround(ptr.getClass().getCreatureStats(ptr).getFallHeight() == 0)
        , mOnSlope(false)
        , mInternalCollisionMode(true)
        , mExternalCollisionMode(true)
        , mActive(false)
        , mTaskScheduler(scheduler)
    {
        // We can not create actor without collisions - he will fall through the ground.
        // In this case we should autogenerate collision box based on mesh shape
        // (NPCs have bodyparts and use a different approach)
        if (!ptr.getClass().isNpc() && mOriginalHalfExtents.length2() == 0.f)
        {
            if (shape.mCollisionShape)
            {
                mOriginalHalfExtents = Misc::Convert::toOsg(shape.mCollisionShape->GetLocalBounds().GetExtent());
                mMeshTranslation = osg::Vec3f(0.f, 0.f, mOriginalHalfExtents.z());
            }

            if (mOriginalHalfExtents.length2() == 0.f)
                Log(Debug::Error) << "Error: Failed to calculate bounding box for actor \""
                                  << ptr.getCellRef().getRefId() << "\".";
        }

        float extRatio = 0.f;
        if (mOriginalHalfExtents.y() != 0.f)
            extRatio = mOriginalHalfExtents.x() / mOriginalHalfExtents.y();

        if (mMeshTranslation.x() == 0.0 && mMeshTranslation.y() == 0.0 && extRatio >= 1.f / 1.1f && extRatio <= 1.1f)
        {
            mCollisionShapeType = collisionShapeType;
        }
        else
            mCollisionShapeType = DetourNavigator::CollisionShapeType::RotatingBox;

        mRotationallyInvariant = mCollisionShapeType != DetourNavigator::CollisionShapeType::RotatingBox;
        updateScaleUnsafe();

        if (!mRotationallyInvariant)
        {
            const SceneUtil::PositionAttitudeTransform* baseNode = mPtr.getRefData().getBaseNode();
            if (baseNode)
            {
                const osg::Quat att = baseNode->getAttitude();
                const double len2 = att.length2();
                if (std::isfinite(len2) && len2 > 1e-12)
                    mRotation = att / std::sqrt(len2);
            }
        }

        const JPH::Quat initRot = Misc::Convert::toJolt(mRotation);
        const JPH::Quat safeInitRot
            = (std::isfinite(initRot.LengthSq()) && initRot.LengthSq() > 1e-12f) ? initRot.Normalized() : JPH::Quat::sIdentity();
        JPH::BodyCreationSettings settings(mStandingShape,
            Misc::Convert::toJolt<JPH::RVec3>(getScaledMeshTranslation() + mPosition),
            safeInitRot, JPH::EMotionType::Kinematic, ObjectLayers::ACTOR);
        settings.mUserData = reinterpret_cast<std::uintptr_t>(static_cast<PtrHolder*>(this));
        mPhysicsBody = mTaskScheduler->createPhysicsBody(settings);
        mTaskScheduler->addCollisionObject(mPhysicsBody);
    }

    void Actor::updateSeveredHands()
    {
        auto& wound = mPtr.getClass().getCreatureStats(mPtr).mWristWound;
        if (!mActive || !mPtr.getRefData().isEnabled() || !wound.active()
            || !Settings::game().mBrutalDismemberment || !Settings::game().mBrutalRagdoll)
        {
            for (auto& body : mHands)
                if (body)
                    mTaskScheduler->destroyCollisionObject(std::exchange(body, nullptr));
            return;
        }
        const unsigned mask = wound.resolvedMask();
        auto* animation
            = dynamic_cast<MWRender::ActorAnimation*>(MWBase::Environment::get().getWorld()->getAnimation(mPtr));
        if (!animation)
        {
            for (auto& body : mHands)
                if (body)
                    mTaskScheduler->destroyCollisionObject(std::exchange(body, nullptr));
            return;
        }
        if (!animation->severWrists(mask))
            return;

        // Like loose pieces on creature rigs, these have no item identity.
        // Leave the actual gauntlets in the inventory of the original NPC.
        MWRender::LimbSeveringGeometry::CollisionVertices vertices;
        if (((mask & 1u) && !mHands[0]) || ((mask & 2u) && !mHands[1]))
            vertices = animation->getDetachedLimbGeometry()->getCollisionVertices();
        for (unsigned side = 0; side < 2; ++side)
        {
            if (!(mask & (1u << side)))
            {
                if (mHands[side])
                    mTaskScheduler->destroyCollisionObject(std::exchange(mHands[side], nullptr));
                continue;
            }
            auto& body = mHands[side];
            if (!body)
            {
                const char* name = side ? "Bip01 R Hand" : "Bip01 L Hand";
                const auto pose = animation->getBoneWorldMatrix(name);
                if (!pose)
                    continue;
                const auto scale = osg::Matrixf::scale(pose->getScale());
                const float* saved = wound.mHands.data() + side * 7;
                osg::Vec3f position(saved[0], saved[1], saved[2]);
                osg::Quat rotation(saved[3], saved[4], saved[5], saved[6]);
                const bool resume = std::abs(rotation.length2() - 1.) < .001
                    && (position - pose->getTrans()).length2() < 8192.f * 8192.f;
                if (!resume)
                {
                    position = pose->getTrans();
                    rotation = pose->getRotate();
                }
                const float len = static_cast<float>(rotation.length());
                if (std::isfinite(len) && len > 1e-6f)
                    rotation /= len;
                else
                    rotation = osg::Quat();
                JPH::Array<JPH::Vec3> points;
                for (const auto& v : vertices[name])
                    if (v.length2() < 24.f * 24.f)
                        points.push_back(Misc::Convert::toJolt<JPH::Vec3>(v * scale));
                JPH::ShapeRefC shape;
                if (points.size() >= 4)
                {
                    auto hull = JPH::ConvexHullShapeSettings(points, .1f).Create();
                    if (!hull.HasError() && hull.Get()->GetVolume() > 0.f)
                        shape = hull.Get();
                }
                if (!shape)
                    shape = new JPH::BoxShape(JPH::Vec3(3.f, 2.f, 2.f));
                JPH::BodyCreationSettings settings(shape, Misc::Convert::toJolt<JPH::RVec3>(position),
                    Misc::Convert::toJolt(rotation), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
                settings.mUserData = reinterpret_cast<std::uintptr_t>(static_cast<PtrHolder*>(this));
                configureDynamicBody(settings, .65f);
                settings.mFriction = .8f;
                settings.mRestitution = .05f;
                settings.mMaxAngularVelocity = 20 * JPH::JPH_PI;
                if (!resume)
                {
                    const float sign = side ? 1.f : -1.f;
                    const auto* baseNode = mPtr.getRefData().getBaseNode();
                    const osg::Quat facing = baseNode ? baseNode->getAttitude() : mRotation;
                    settings.mLinearVelocity = Misc::Convert::toJolt<JPH::Vec3>(
                        facing * osg::Vec3f(sign * 56.f, 44.f, 52.f));
                    settings.mAngularVelocity = JPH::Vec3(5.f, sign * 8.f, 2.f);
                }
                body = mTaskScheduler->bodies().CreateBody(settings);
                if (!body)
                    continue;
                mTaskScheduler->addCollisionObject(body, true);
                if (!resume && mPhysicsBody)
                    mTaskScheduler->excludeBodyCollision(*body, *mPhysicsBody, .35f);
            }
        }
    }

    JPH::Body* Actor::getDetachedHandBody(unsigned fragment) const
    {
        if (!isDetachedHandFragment(fragment))
            return nullptr;
        return mHands[detachedHandSide(fragment)];
    }

    unsigned Actor::detachedHandFragment(const JPH::Body* body) const
    {
        if (!body)
            return 0u;
        if (mHands[0] == body)
            return LeftHandFragment;
        if (mHands[1] == body)
            return RightHandFragment;
        return 0u;
    }

    bool Actor::hasResidentHandFragment(unsigned fragment) const
    {
        const JPH::Body* body = getDetachedHandBody(fragment);
        return body != nullptr && body->IsInBroadPhase();
    }

    void Actor::syncSeveredHand(unsigned side)
    {
        if (side >= mHands.size() || !mHands[side])
            return;
        auto* animation
            = dynamic_cast<MWRender::ActorAnimation*>(MWBase::Environment::get().getWorld()->getAnimation(mPtr));
        if (!animation)
            return;
        const auto* body = mHands[side];
        auto& wound = mPtr.getClass().getCreatureStats(mPtr).mWristWound;
        // Save the completed physics step, independent of the render clock.
        float* saved = wound.mHands.data() + side * 7;
        JPH::RVec3 pos;
        JPH::Quat rot;
        mTaskScheduler->bodies().GetPositionAndRotation(body->GetID(), pos, rot);
        for (int i = 0; i < 3; ++i)
            saved[i] = pos[i];
        for (int i = 0; i < 4; ++i)
            saved[i + 3] = rot.GetXYZW()[i];
        const auto pose = animation->getBoneWorldMatrix(side ? "Bip01 R Hand" : "Bip01 L Hand");
        if (!pose)
            return;
        const auto rendered = mTaskScheduler->renderedSeveredHandTransform(*body);
        auto transform = osg::Matrixf::scale(pose->getScale())
            * osg::Matrixf::rotate(Misc::Convert::toOsg(rendered.GetQuaternion()));
        transform.setTrans(Misc::Convert::toOsg(rendered.GetTranslation()));
        animation->setSeveredHandPose(side, transform);
    }

    void Actor::syncSeveredHands()
    {
        for (unsigned side = 0; side < mHands.size(); ++side)
            syncSeveredHand(side);
    }

    Actor::~Actor()
    {
        for (auto* body : mHands)
            mTaskScheduler->destroyCollisionObject(body);
        const bool wasActiveActor = mPhysicsBody && mPhysicsBody->IsInBroadPhase()
            && mPhysicsBody->GetObjectLayer() == ObjectLayers::ACTOR;
        const JPH::AABox oldBounds = wasActiveActor ? mPhysicsBody->GetWorldSpaceBounds() : JPH::AABox();
        mTaskScheduler->destroyCollisionObject(mPhysicsBody);
        if (wasActiveActor)
            wakeActorOverheadSupport(mTaskScheduler->bodies(), oldBounds);
    }

    void Actor::enableCollisionMode(bool collision)
    {
        mInternalCollisionMode = collision;
    }

    void Actor::enableCollisionBody(bool collision)
    {
        if (mExternalCollisionMode != collision)
        {
            mExternalCollisionMode = collision;
            updateCollisionMask();
        }
    }

    void Actor::updateCollisionMask()
    {
        const JPH::ObjectLayer nextLayer
            = mRagdoll || !mExternalCollisionMode ? ObjectLayers::INACTIVE : ObjectLayers::ACTOR;
        const bool losingSupport = nextLayer == ObjectLayers::INACTIVE && mPhysicsBody->IsInBroadPhase()
            && mPhysicsBody->GetObjectLayer() == ObjectLayers::ACTOR;
        const JPH::AABox oldBounds = losingSupport ? mPhysicsBody->GetWorldSpaceBounds() : JPH::AABox();
        auto& bodies = mTaskScheduler->bodies();
        bodies.SetObjectLayer(getPhysicsBody(), nextLayer);
        if (losingSupport)
            wakeActorOverheadSupport(bodies, oldBounds);
    }

    void Actor::setRagdoll(bool value)
    {
        mRagdoll = value;
        updateCollisionMask();
    }

    int Actor::getCollisionMask() const
    {
        if (mRagdoll)
            return 0;
        int collisionMask = Layers::WORLD | Layers::HEIGHTMAP;
        if (mExternalCollisionMode)
            collisionMask |= Layers::ACTOR | Layers::PROJECTILE | Layers::DOOR;
        if (mCanWaterWalk)
            collisionMask |= Layers::WATER;
        return collisionMask;
    }

    void Actor::updatePosition()
    {
        std::scoped_lock lock(mPositionMutex);
        const auto worldPosition = mPtr.getRefData().getPosition().asVec3();
        mPreviousPosition = worldPosition;
        mPosition = worldPosition;
        mSimulationPosition = worldPosition;
        // A scripted relocation is not a measured movement for ragdoll inheritance.
        mSimulationVelocity = osg::Vec3f();
        mPositionOffset = osg::Vec3f();
        mStandingOnPtr = nullptr;
        mSkipSimulation = true;
        clearExternalVelocity();
    }

    bool Actor::setSimulationPosition(const osg::Vec3f& position)
    {
        if (std::exchange(mSkipSimulation, false))
            return false;
        mSimulationPosition = position;
        return true;
    }

    osg::Vec3f Actor::getScaledMeshTranslation() const
    {
        osg::Vec3f translation = osg::componentMultiply(mMeshTranslation, mScale);
        if (mSlideCollisionLow)
            translation.z() -= mOriginalHalfExtents.z() * mScale.z() * (1.f - PlayerKinetics::SlideHeightFraction);
        return mRotation * translation;
    }

    bool Actor::updateSlideCollision(bool low, JPH::PhysicsSystem* world)
    {
        std::scoped_lock lock(mPositionMutex);
        if (!mSlideCollisionLow && !low)
            return false;

        bool blocked = false;
        if (mSlideCollisionLow && mInternalCollisionMode)
        {
            // Probe a separate standing shape. Never temporarily enlarge the
            // live body: other queries must only see a shape we can occupy.
            const auto center = Misc::Convert::toJolt<JPH::RVec3>(
                mPosition + mRotation * osg::componentMultiply(mMeshTranslation, mScale));
            StandingClearanceCallback callback;
            const int clearanceMask = getCollisionMask() & ~Layers::PROJECTILE;
            const JPH::Quat rawRot = Misc::Convert::toJolt(mRotation);
            const JPH::Quat safeRot
                = (std::isfinite(rawRot.LengthSq()) && rawRot.LengthSq() > 1e-12f) ? rawRot.Normalized() : JPH::Quat::sIdentity();
            world->GetNarrowPhaseQuery().CollideShape(mStandingShape, JPH::Vec3::sReplicate(1.f),
                JPH::RMat44::sRotationTranslation(safeRot, center), {}, center,
                callback, MaskedBroadPhaseLayerFilter(clearanceMask | Layers::DYNAMIC_WORLD, Layers::ACTOR),
                StandingClearanceLayerFilter(clearanceMask),
                JPH::IgnoreSingleBodyFilter(getPhysicsBody()));
            blocked = callback.ShouldEarlyOut();
            if (blocked && !low)
                return true;
        }

        // Report overhead clearance even while the low hull is still requested.
        // Camera/exit animation must know before they begin rising, rather than
        // finding out after a standing shape has already been requested.
        if (mSlideCollisionLow == low)
            return blocked;

        mSlideCollisionLow = low;
        mHalfExtents.z() = mOriginalHalfExtents.z() * mScale.z()
            * (low ? PlayerKinetics::SlideHeightFraction : 1.f);
        updateCollisionObjectPositionUnsafe();
        return blocked;
    }

    void Actor::updateCollisionObjectPosition(float kinematicDt)
    {
        std::scoped_lock lock(mPositionMutex);
        updateCollisionObjectPositionUnsafe(kinematicDt);
    }

    void Actor::snapKinematicPosition()
    {
        std::scoped_lock lock(mPositionMutex);
        if (!mPhysicsBody || !mPhysicsBody->IsInBroadPhase() || !mPhysicsBody->IsActive())
            return;
        auto& bodies = mTaskScheduler->bodies();
        const JPH::RVec3 targetPos = Misc::Convert::toJolt<JPH::RVec3>(getScaledMeshTranslation() + mPosition);
        const JPH::Quat rawRot = Misc::Convert::toJolt(mRotation);
        const JPH::Quat safeRot
            = (std::isfinite(rawRot.LengthSq()) && rawRot.LengthSq() > 1e-12f) ? rawRot.Normalized() : JPH::Quat::sIdentity();
        bodies.SetPositionAndRotationWhenChanged(
            getPhysicsBody(), targetPos, safeRot, JPH::EActivation::DontActivate);
        bodies.SetLinearAndAngularVelocity(getPhysicsBody(), JPH::Vec3::sZero(), JPH::Vec3::sZero());
        bodies.DeactivateBody(getPhysicsBody());
    }

    void Actor::updateCollisionObjectPositionUnsafe(float kinematicDt)
    {
        const JPH::Shape* shape = mSlideCollisionLow ? mSlideShape : mStandingShape;
        auto& bodies = mTaskScheduler->bodies();
        const bool wasActiveActor
            = mPhysicsBody->IsInBroadPhase() && mPhysicsBody->GetObjectLayer() == ObjectLayers::ACTOR;
        const JPH::AABox oldBounds = wasActiveActor ? mPhysicsBody->GetWorldSpaceBounds() : JPH::AABox();
        const JPH::RVec3 oldPos = wasActiveActor ? mPhysicsBody->GetPosition() : JPH::RVec3::sZero();
        const bool shapeChanged = mPhysicsBody->GetShape() != shape;
        if (shapeChanged)
            bodies.SetShape(getPhysicsBody(), shape, false, JPH::EActivation::DontActivate);
        const JPH::RVec3 newPos = Misc::Convert::toJolt<JPH::RVec3>(getScaledMeshTranslation() + mPosition);
        const JPH::Quat rawNewRot = Misc::Convert::toJolt(mRotation);
        const JPH::Quat newRot = (std::isfinite(rawNewRot.LengthSq()) && rawNewRot.LengthSq() > 1e-12f)
            ? rawNewRot.Normalized()
            : JPH::Quat::sIdentity();
        const double distSq = (newPos - oldPos).LengthSq();
        if (kinematicDt > 0.f && wasActiveActor && !shapeChanged && distSq > 1e-2 && distSq < 256.0 * 256.0)
        {
            // Only activate the kinematic body (MoveKinematic) when dynamic bodies
            // actually lie within its swept AABB. Avoids activating/deactivating
            // distant pacing actors on every physics step when nothing is nearby.
            JPH::AABox swept = oldBounds;
            JPH::AABox targetBounds = oldBounds;
            targetBounds.Translate(JPH::Vec3(newPos - oldPos));
            swept.Encapsulate(targetBounds);
            swept.ExpandBy(JPH::Vec3::sReplicate(4.f));
            if (mTaskScheduler->hasDynamicBodyInBox(swept))
                bodies.MoveKinematic(getPhysicsBody(), newPos, newRot, kinematicDt);
            else
                bodies.SetPositionAndRotationWhenChanged(
                    getPhysicsBody(), newPos, newRot, JPH::EActivation::DontActivate);
        }
        else
        {
            bodies.SetPositionAndRotationWhenChanged(
                getPhysicsBody(), newPos, newRot, JPH::EActivation::DontActivate);
        }
        if (wasActiveActor && (shapeChanged || distSq > .25))
            wakeActorOverheadSupport(bodies, oldBounds);
    }

    osg::Vec3f Actor::getCollisionObjectPosition() const
    {
        std::scoped_lock lock(mPositionMutex);
        return getScaledMeshTranslation() + mPosition;
    }

    bool Actor::setPosition(const osg::Vec3f& position)
    {
        std::scoped_lock lock(mPositionMutex);
        const bool worldPositionChanged = mPositionOffset.length2() != 0;
        applyOffsetChangeUnsafe();
        if (worldPositionChanged || mSkipSimulation)
            return true;
        mPreviousPosition = mPosition;
        mPosition = position;
        return mPreviousPosition != mPosition;
    }

    void Actor::adjustPosition(const osg::Vec3f& offset)
    {
        std::scoped_lock lock(mPositionMutex);
        mPositionOffset += offset;
    }

    osg::Vec3f Actor::applyOffsetChange()
    {
        std::scoped_lock lock(mPositionMutex);
        return applyOffsetChangeUnsafe();
    }

    osg::Vec3f Actor::applyOffsetChangeUnsafe()
    {
        if (mPositionOffset.length2() != 0)
        {
            mPosition += mPositionOffset;
            mPreviousPosition += mPositionOffset;
            mSimulationPosition += mPositionOffset;
            mPositionOffset = osg::Vec3f();
        }
        return mPosition;
    }

    void Actor::setRotation(osg::Quat quat)
    {
        std::scoped_lock lock(mPositionMutex);
        mRotation = quat;
    }

    bool Actor::isRotationallyInvariant() const
    {
        return mRotationallyInvariant;
    }

    void Actor::updateScale()
    {
        std::scoped_lock lock(mPositionMutex);
        updateScaleUnsafe();
    }

    void Actor::updateScaleUnsafe()
    {
        float scale = mPtr.getCellRef().getScale();
        osg::Vec3f scaleVec(scale, scale, scale);

        mPtr.getClass().adjustScale(mPtr, scaleVec, false);
        if (!mStandingShape || mScale != scaleVec)
        {
            osg::Vec3f extents = osg::componentMultiply(mOriginalHalfExtents, scaleVec);
            mStandingShape = makeActorShape(mCollisionShapeType, extents);
            extents.z() *= PlayerKinetics::SlideHeightFraction;
            mSlideShape = makeActorShape(mCollisionShapeType, extents);
        }
        mScale = scaleVec;
        mHalfExtents = osg::componentMultiply(mOriginalHalfExtents, scaleVec);
        if (mSlideCollisionLow)
            mHalfExtents.z() *= PlayerKinetics::SlideHeightFraction;

        scaleVec = osg::Vec3f(scale, scale, scale);
        mPtr.getClass().adjustScale(mPtr, scaleVec, true);
        mRenderingHalfExtents = osg::componentMultiply(mOriginalHalfExtents, scaleVec);
    }

    osg::Vec3f Actor::getHalfExtents() const
    {
        return mHalfExtents;
    }

    osg::Vec3f Actor::getOriginalHalfExtents() const
    {
        return mOriginalHalfExtents;
    }

    osg::Vec3f Actor::getRenderingHalfExtents() const
    {
        return mRenderingHalfExtents;
    }

    void Actor::addExternalVelocity(const osg::Vec3f& delta)
    {
        if (!delta.valid() || !std::isfinite(delta.x()) || !std::isfinite(delta.y()) || !std::isfinite(delta.z()))
            return;
        mPendingExternalVelocity += delta;
        const float speed = mPendingExternalVelocity.length();
        if (!mPendingExternalVelocity.valid() || !std::isfinite(speed))
            mPendingExternalVelocity = osg::Vec3f();
        else if (speed > 2000.f)
            mPendingExternalVelocity *= 2000.f / speed;
    }

    void Actor::rejectOpposingLocomotion(const osg::Vec3f& pushDir)
    {
        osg::Vec3f dir(pushDir.x(), pushDir.y(), 0.f);
        if (!dir.valid() || !std::isfinite(dir.x()) || !std::isfinite(dir.y()) || dir.normalize() < 1e-4f)
            return;
        mPendingRejectLocomotionDir = dir;
        const float pendingAlong = mPendingExternalVelocity.x() * dir.x() + mPendingExternalVelocity.y() * dir.y();
        if (pendingAlong < 0.f)
        {
            mPendingExternalVelocity.x() -= dir.x() * pendingAlong;
            mPendingExternalVelocity.y() -= dir.y() * pendingAlong;
        }
    }

    void Actor::clearExternalVelocity()
    {
        mSimulationVelocity=osg::Vec3f();
        mPendingExternalVelocity = osg::Vec3f();
        mPendingRejectLocomotionDir = osg::Vec3f();
        mPushbackResistDir = osg::Vec3f();
        mPushbackResistTime = 0.f;
        mSlideActorContactTime = 0.f;
        mClearExternalVelocity = true;
    }

    osg::Vec3f Actor::consumeExternalVelocity(bool& clear)
    {
        const osg::Vec3f delta = mPendingExternalVelocity;
        mPendingExternalVelocity = osg::Vec3f();
        clear = mClearExternalVelocity;
        mClearExternalVelocity = false;
        return delta;
    }

    osg::Vec3f Actor::consumeRejectLocomotionDir()
    {
        const osg::Vec3f dir = mPendingRejectLocomotionDir;
        mPendingRejectLocomotionDir = osg::Vec3f();
        return dir;
    }

    void Actor::setInertialForce(const osg::Vec3f& force)
    {
        mForce = force;
    }

    void Actor::setOnGround(bool grounded)
    {
        mOnGround = grounded;
    }

    void Actor::setOnSlope(bool slope)
    {
        mOnSlope = slope;
    }

    bool Actor::isWalkingOnWater() const
    {
        return mWalkingOnWater;
    }

    void Actor::setWalkingOnWater(bool walkingOnWater)
    {
        mWalkingOnWater = walkingOnWater;
    }

    void Actor::setCanWaterWalk(bool waterWalk)
    {
        mCanWaterWalk = waterWalk;
    }

    MWWorld::Ptr Actor::getStandingOnPtr() const
    {
        std::scoped_lock lock(mPositionMutex);
        return mStandingOnPtr;
    }

    void Actor::setStandingOnPtr(const MWWorld::Ptr& ptr)
    {
        std::scoped_lock lock(mPositionMutex);
        mStandingOnPtr = ptr;
    }

    bool Actor::canMoveToWaterSurface(float waterlevel, const JPH::PhysicsSystem* world) const
    {
        const float halfZ = getHalfExtents().z();
        const osg::Vec3f actorPosition = getPosition();
        const osg::Vec3f startingPosition(actorPosition.x(), actorPosition.y(), actorPosition.z() + halfZ);
        const osg::Vec3f destinationPosition(actorPosition.x(), actorPosition.y(), waterlevel + halfZ);
        MWPhysics::ActorTracer tracer;
        tracer.doTrace(getPhysicsBody(), startingPosition, destinationPosition, world, getCollisionMask(), false,
            waterlevel);
        return (tracer.mFraction >= 1.0f);
    }

}
