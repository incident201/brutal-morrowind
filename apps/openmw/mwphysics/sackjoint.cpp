#include "sackjoint.hpp"

#include "dynamics.hpp"
#include "mtphysics.hpp"
#include "object.hpp"
#include "scenery.hpp"

#include <components/misc/convert.hpp>
#include <components/physicshelpers/runtime.hpp>

#include <cmath>
#include <mutex>

#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>

namespace MWPhysics
{
    namespace
    {
        JPH::Quat relativeRotation(const JPH::Body& base, const JPH::Body& tip)
        {
            return (base.GetRotation().Conjugated() * tip.GetRotation()).Normalized();
        }

        JPH::ShapeRefC scaleShape(JPH::ShapeRefC shape, float scale)
        {
            if (!shape || !std::isfinite(scale) || scale <= 1e-4f || scale == 1.f)
                return shape;
            const JPH::Vec3 s = JPH::Vec3::sReplicate(scale);
            if (!shape->IsValidScale(s))
                return shape;
            return new JPH::ScaledShape(shape, s);
        }

        JPH::Ref<JPH::GroupFilterTable> getSharedSackFilter()
        {
            static std::mutex sMutex;
            static JPH::Ref<JPH::GroupFilterTable> sFilter;
            static bool sHooked = false;
            std::lock_guard lock(sMutex);
            if (!sHooked)
            {
                sHooked = true;
                PhysicsSystemHelpers::Runtime::addShutdownHook([] {
                    std::lock_guard guard(sMutex);
                    sFilter = nullptr;
                });
            }
            if (!sFilter)
                sFilter = new JPH::GroupFilterTable(1);
            return sFilter;
        }
    }

    void Object::enableSackJoint(const std::array<float, 6>& bend)
    {
        if (mSack || !mScenery || !mScenery->sections || !isSimulatingDynamic())
            return;
        if (!std::isfinite(mScale) || mScale <= 1e-4f)
            return;

        const auto& sections = *mScenery->sections;
        const auto lower = scaleShape(sections.base, mScale);
        const auto upper = scaleShape(sections.tip, mScale);
        const auto hinge = Misc::Convert::toJolt<JPH::Vec3>(sections.pivot) * mScale;
        const auto axis = Misc::Convert::toJolt<JPH::Vec3>(sections.axis);
        const auto rotation = mPhysicsBody->GetRotation();
        const JPH::Vec3 xyz(bend[0], bend[1], bend[2]);
        const JPH::Quat relative(bend[0], bend[1], bend[2], std::sqrt(std::max(0.f, 1.f - xyz.LengthSq())));
        const auto tipRotation = (rotation * relative).Normalized();
        const auto pivot = mPhysicsBody->GetWorldTransform() * hinge;
        auto& bodies = mTaskScheduler->bodies();
        const auto id = getPhysicsBody();
        const auto sharedSackFilter = getSharedSackFilter();
        const JPH::CollisionGroup group(sharedSackFilter, id.GetIndexAndSequenceNumber(), 0);

        // Allocate before changing the main body. An exhausted body pool can
        // still simulate the intact hull and keeps the original reference.
        const float tipMass = mDynamicMass * (1.f - sections.baseFraction);
        JPH::BodyCreationSettings settings(
            upper, pivot - tipRotation * hinge, tipRotation, JPH::EMotionType::Dynamic, ObjectLayers::FURNITURE);
        configureFurnishing(settings, tipMass);
        settings.mFriction = .82f;
        settings.mRestitution = 0.f;
        settings.mAngularDamping = .42f;
        settings.mUserData = mPhysicsBody->GetUserData();
        settings.mCollisionGroup = group;
        auto* tip = bodies.CreateBody(settings);
        if (!tip)
            return;

        const JPH::ShapeRefC prevShape = mPhysicsBody->GetShape();
        const JPH::CollisionGroup prevGroup = mPhysicsBody->GetCollisionGroup();
        const float prevFriction = mPhysicsBody->GetFriction();
        const float prevRestitution = mPhysicsBody->GetRestitution();
        bool committed = false;
        struct Rollback
        {
            PhysicsTaskScheduler* scheduler;
            JPH::Body* base;
            JPH::Body* tip;
            JPH::BodyID id;
            JPH::ShapeRefC shape;
            JPH::CollisionGroup group;
            float friction;
            float restitution;
            bool* committed;
            ~Rollback()
            {
                if (*committed)
                    return;
                scheduler->destroyCollisionObject(tip);
                auto& iface = scheduler->bodies();
                iface.SetShape(id, shape.GetPtr(), false, JPH::EActivation::DontActivate);
                iface.SetCollisionGroup(id, group);
                base->SetFriction(friction);
                base->SetRestitution(restitution);
            }
        } rollback{ mTaskScheduler, mPhysicsBody, tip, id, prevShape, prevGroup, prevFriction, prevRestitution,
            &committed };

        auto link = std::make_unique<SackJoint>();
        link->tip = tip;
        link->current = link->previous = link->rendered = relative;

        const auto active = mPhysicsBody->IsActive();
        bodies.SetShape(id, lower, false, JPH::EActivation::DontActivate);
        bodies.SetCollisionGroup(id, group);
        mPhysicsBody->SetFriction(.82f);
        mPhysicsBody->SetRestitution(0.f);
        mTaskScheduler->addCollisionObject(tip, active);

        // Soft, grain-filled burlap joint: allow a visible 38-degree fold with internal
        // cloth friction so sacks slump over edges/crates instead of snapping back like bricks.
        const float gravity = mTaskScheduler->world().GetGravity().Length();
        const float lever = std::max(4.f, sections.halfBand * mScale);
        const float torqueScale = std::max(1.f, tipMass * gravity * lever);

        JPH::SwingTwistConstraintSettings joint;
        joint.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
        joint.mPosition1 = JPH::RVec3(hinge - lower->GetCenterOfMass());
        joint.mPosition2 = JPH::RVec3(hinge - upper->GetCenterOfMass());
        joint.mTwistAxis1 = joint.mTwistAxis2 = axis;
        joint.mPlaneAxis1 = joint.mPlaneAxis2 = axis.GetNormalizedPerpendicular();
        joint.mNormalHalfConeAngle = joint.mPlaneHalfConeAngle = JPH::DegreesToRadians(38.f);
        joint.mTwistMaxAngle = JPH::DegreesToRadians(18.f);
        joint.mTwistMinAngle = -joint.mTwistMaxAngle;
        joint.mMaxFrictionTorque = .45f * torqueScale;
        joint.mNumVelocityStepsOverride = 12;
        joint.mNumPositionStepsOverride = 4;
        joint.mSwingMotorSettings.mSpringSettings = { JPH::ESpringMode::FrequencyAndDamping, .65f, .95f };
        joint.mSwingMotorSettings.SetTorqueLimit(.28f * torqueScale);
        joint.mTwistMotorSettings.mSpringSettings = { JPH::ESpringMode::FrequencyAndDamping, .85f, .95f };
        joint.mTwistMotorSettings.SetTorqueLimit(.22f * torqueScale);
        link->constraint = new JPH::SwingTwistConstraint(*mPhysicsBody, *tip, joint);
        link->constraint->SetTargetOrientationBS(JPH::Quat::sIdentity());
        link->constraint->SetSwingMotorState(JPH::EMotorState::Position);
        link->constraint->SetTwistMotorState(JPH::EMotorState::Position);
        mTaskScheduler->world().AddConstraint(link->constraint);
        mSack = std::move(link);
        committed = true;
        restoreDynamicProperties(mDynamicMass);
        if (active)
        {
            const auto spin = JPH::Vec3(bend[3], bend[4], bend[5]);
            tip->SetAngularVelocityClamped(spin);
            tip->SetLinearVelocityClamped(
                mPhysicsBody->GetPointVelocity(pivot) + spin.Cross(JPH::Vec3(tip->GetCenterOfMassPosition() - pivot)));
        }
        mTaskScheduler->resetDynamicObjectHistory(*this);
    }

    void Object::removeSackJoint(bool restoreShape)
    {
        if (!mSack)
            return;
        mTaskScheduler->world().RemoveConstraint(mSack->constraint);
        mSack->constraint = nullptr;
        mTaskScheduler->destroyCollisionObject(mSack->tip);
        mSack.reset();
        if (restoreShape)
        {
            auto& bodies = mTaskScheduler->bodies();
            bodies.SetCollisionGroup(getPhysicsBody(), {});
            bodies.SetShape(getPhysicsBody(), sceneryShape(), false, JPH::EActivation::DontActivate);
            restoreDynamicProperties(mDynamicMass);
            mTaskScheduler->resetDynamicObjectHistory(*this);
        }
    }

    JPH::Body* Object::getSackTip() const
    {
        return mSack ? mSack->tip : nullptr;
    }

    std::array<float, 6> Object::sackMotion() const
    {
        if (!mSack)
            return {};
        const auto q = relativeRotation(*mPhysicsBody, *mSack->tip);
        const auto v = q.GetXYZ() * (q.GetW() >= 0.f ? 1.f : -1.f);
        const auto w = mSack->tip->IsActive() ? mSack->tip->GetAngularVelocity() : JPH::Vec3::sZero();
        if (!(v.LengthSq() <= .25f && w.LengthSq() <= 200.f * 200.f))
            return {};
        return { v.GetX(), v.GetY(), v.GetZ(), w.GetX(), w.GetY(), w.GetZ() };
    }

    osg::Vec3f Object::sackDiagnostics() const
    {
        if (!mSack)
            return {};
        const auto& tip = *mSack->tip;
        const auto q = relativeRotation(*mPhysicsBody, tip);
        const auto hinge = Misc::Convert::toJolt<JPH::Vec3>(mScenery->sections->pivot) * mScale;
        const auto error = mPhysicsBody->GetWorldTransform() * hinge - tip.GetWorldTransform() * hinge;
        return { 2.f * std::acos(std::min(std::abs(q.GetW()), 1.f)), static_cast<float>(error.Length()),
            tip.IsActive() ? 1.f : 0.f };
    }

    void Object::advanceSackPose()
    {
        if (mSack)
        {
            mSack->previous = mSack->current;
            mSack->current = relativeRotation(*mPhysicsBody, *mSack->tip);
        }
    }

    void Object::interpolateSackPose(float fraction)
    {
        if (mSack)
            mSack->rendered = mSack->previous.SLERP(mSack->current, fraction);
    }

    osg::Quat Object::sackPose() const
    {
        return mSack ? Misc::Convert::toOsg(mSack->rendered) : osg::Quat();
    }
}
