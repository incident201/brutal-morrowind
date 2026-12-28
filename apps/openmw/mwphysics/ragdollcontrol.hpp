#ifndef OPENMW_MWPHYSICS_RAGDOLLCONTROL_H
#define OPENMW_MWPHYSICS_RAGDOLLCONTROL_H

#include "ragdollstep.hpp"
#include "ragdollkick.hpp"
#include "ragdollenhancement.hpp"
#include "limbsevering.hpp"
#include "joltfilters.hpp"
#include <components/debug/debuglog.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>

namespace MWPhysics
{
    inline bool safeInverse3x3(const JPH::Mat44& m, JPH::Mat44& out, float minDet = 1e-6f)
    {
        const float det = m.GetDeterminant3x3();
        const float colScale = m.GetColumn3(0).Length() * m.GetColumn3(1).Length() * m.GetColumn3(2).Length();
        if (!std::isfinite(det) || !std::isfinite(colScale) || det <= minDet || det <= 1e-6f * colScale)
            return false;
        const JPH::Mat44 inv = m.Inversed3x3();
        for (int c = 0; c < 3; ++c)
        {
            const JPH::Vec3 col = inv.GetColumn3(c);
            if (!std::isfinite(col.GetX()) || !std::isfinite(col.GetY()) || !std::isfinite(col.GetZ()))
                return false;
        }
        out = inv;
        return true;
    }

    struct RagdollJointControl
    {
        RagdollEnhancement::ConeTwist* joint = nullptr;
        std::size_t parent = 0, child = 0;
        JPH::Mat44 baselineA, baselineB, enhancedA, enhancedB;
        JPH::Quat neutral{ 0, 0, 0, 1 };
        JPH::Vec3 baselineSpans{ 0, 0, 0 }, enhancedSpans{ 0, 0, 0 };
        bool limbRoot = false;
        bool neck = false;
        bool elbow = false;
        float softWidth = 0.f;
        float gravityTorque = 0.f;
        float frequency = 0.f;
        float drag = 0.f;
        JPH::SwingTwistConstraintPart cushion{};
        enum class Drive { Off, Soft, Tone };
        Drive swingDrive = Drive::Off;
        Drive twistDrive = Drive::Off;

        void configureDrive(bool creature, float gravity)
        {
            const auto& childBody = joint->child();
            const auto& parentBody = joint->parent();
            softWidth = JPH::DegreesToRadians(creature ? 5.f : 12.f);
            // During a grip both bodies are temporarily kinematic. A settings
            // change must keep their dynamic mass and inertia calibration.
            if (childBody.IsDynamic())
            {
                const float mass = 1.f / inverseMass(childBody);
                const auto axis = childBody.GetRotation() * joint->childFrame().GetAxisZ();
                const float inertia = RagdollEnhancement::effectiveInertia(parentBody, childBody, axis);
                // The radius of gyration keeps centred pivots well-defined. Long
                // pendulums naturally have a slower response than short segments.
                const float radius = std::sqrt(joint->childFrame().GetTranslation().LengthSq() + inertia / mass);
                gravityTorque = mass * gravity * radius;
                const float omega = std::sqrt(gravity / radius);
                frequency = omega / (2.f * JPH::JPH_PI * std::sqrt(softWidth));
                drag = 2.f * inertia * omega * (neck ? 1.f : .15f);
            }
            joint->configureLimits(cushion, softWidth);
            joint->constraint()->SetMaxFrictionTorque(gravityTorque * (creature ? .025f : .08f));
            swingDrive = twistDrive = Drive::Off;
        }

        // Jolt 5.7 solves position and velocity drives together with contacts
        // and joint limits. Give the solver targets, never integrate a second
        // set of torques or overwrite the velocities it produced.
        void drive(bool creature, bool footWake, float soft, float tone)
        {
            auto& motor = *joint->constraint();
            constexpr JPH::uint twistMask = JPH::SwingTwistConstraintPart::cClampedTwistMin
                | JPH::SwingTwistConstraintPart::cClampedTwistMax;
            JPH::Quat swing, twist;
            JPH::uint clamped = 0;
            if (soft > 0.f)
            {
                JPH::Quat nearSwing, nearTwist;
                motor.GetRotationInConstraintSpace().GetSwingTwist(nearSwing, nearTwist);
                cushion.ClampSwingTwist(nearSwing, nearTwist, clamped);
                if (clamped)
                {
                    neutral.GetSwingTwist(swing, twist);
                    if (clamped & twistMask)
                        twist = nearTwist;
                    if (clamped & ~twistMask)
                        swing = nearSwing;
                }
            }
            const auto setup = [&](JPH::MotorSettings& settings, bool nearLimit) {
                if (nearLimit)
                {
                    settings.mSpringSettings = { JPH::ESpringMode::FrequencyAndDamping,
                        frequency * std::sqrt(soft * (creature ? .25f : .5f)), 1.f };
                    settings.SetTorqueLimit(gravityTorque * soft * (creature ? .25f : .5f));
                    return Drive::Soft;
                }
                if (tone <= 0.f)
                    return Drive::Off;
                if (!footWake && (!creature || elbow))
                    settings.mSpringSettings = { JPH::ESpringMode::FrequencyAndDamping,
                        (creature ? .35f : .55f) * std::sqrt(tone), creature ? .5f : 2.f };
                else
                    settings.mSpringSettings = { JPH::ESpringMode::StiffnessAndDamping, 0.f, drag * tone };
                settings.SetTorqueLimit(gravityTorque * tone * (creature && !neck ? .08f : .3f));
                return Drive::Tone;
            };
            swingDrive = setup(motor.GetSwingMotorSettings(), (clamped & ~twistMask) != 0);
            twistDrive = setup(motor.GetTwistMotorSettings(), (clamped & twistMask) != 0);
            const auto motorMode = [&](Drive d, const JPH::MotorSettings& s) {
                if (d == Drive::Off)
                    return JPH::EMotorState::Off;
                // Pure damping drives (zero stiffness) use Jolt's Velocity motor mode cleanly.
                if (d == Drive::Tone && s.mSpringSettings.mMode == JPH::ESpringMode::StiffnessAndDamping
                    && s.mSpringSettings.mStiffness == 0.f)
                    return JPH::EMotorState::Velocity;
                return JPH::EMotorState::PositionAndVelocity;
            };
            const auto swingMode = motorMode(swingDrive, motor.GetSwingMotorSettings());
            const auto twistMode = motorMode(twistDrive, motor.GetTwistMotorSettings());
            motor.SetSwingMotorState(swingMode);
            motor.SetTwistMotorState(twistMode);
            if (swingMode == JPH::EMotorState::PositionAndVelocity || twistMode == JPH::EMotorState::PositionAndVelocity)
                motor.SetTargetOrientationCS(clamped ? swing * twist : neutral);
            if (swingMode == JPH::EMotorState::Velocity || twistMode == JPH::EMotorState::Velocity)
                motor.SetTargetAngularVelocityCS(JPH::Vec3::sZero());
        }
    };

    struct RagdollShapeControl
    {
        enum class Kind { Hand, Foot };
        JPH::Body* body = nullptr;
        std::size_t part = 0;
        Kind kind = Kind::Hand;
        const JPH::Shape* baseline = nullptr;
        const JPH::Shape* enhanced = nullptr;
        float mass = 0;
        std::vector<JPH::Vec3> surfaceVertices;
        std::size_t hullVertices = 0;
    };

    // A single controller follows the connected parts and any severed fragments.
    // The scheduler calls these hooks outside Jolt's parallel update.
    class RagdollController final : public RagdollStepAction
    {
    public:
        // The layout is immutable. The live filter follows cuts, toggles
        // and contacts that become safe after leaving the starting pose.
        JPH::RefConst<JPH::GroupFilterTable> mAnatomy;
        JPH::Ref<JPH::GroupFilterTable> mFilter;
        JPH::PhysicsSystem* mWorld = nullptr;
        std::vector<JPH::Body*> mBodies;
        std::vector<RagdollJointControl> mLinks;
        std::vector<RagdollShapeControl> mShapes;
        std::vector<std::pair<JPH::Body*, float>> mWaterBodies; // body, density relative to water
        JPH::Body* mDetachedHead = nullptr;
        std::atomic<unsigned int> mHeadCollisionPairsEnabled{ 0 };
        bool mTorsoDetached = false;
        bool mCreature = false;
        bool mStartFromAnimation = false;
        unsigned mSeveredLimbsMask = 0;
        std::vector<unsigned> mPartFragment;
        // Populated only before the locked controller handoff, cleared by inherit.
        std::vector<RagdollEnhancement::ConeTwist*> mRemovedConstraints;
        std::atomic<unsigned int> mFragmentCollisionPairsEnabled{ 0 };
        RagdollControlConfig mConfig;
        std::uint64_t mGeneration = 0;
        std::uint64_t mSerial = 0;
        std::uint64_t mImpactCount = 0, mDuplicateCount = 0;
        std::uint64_t mInvalidCount = 0, mImpactCapHits = 0;
        std::uint64_t mMotorLimitHits = 0;
        double mSimulatedAge = 0;
        JPH::Vec3 mLastImpulse{ 0, 0, 0 }, mLastPrimaryAngularImpulse{ 0, 0, 0 };
        float mLastProceduralH = 0, mLastImpactScale = 1;
        std::uint64_t mFragmentKickCount = 0;
        std::uint64_t mMeleeCorpseHitCount = 0;
        std::uint64_t mThrownCorpseHitCount = 0;
        std::array<bool, 7> mFootWoken{};
        std::array<float, 7> mCalmTime{};
        std::array<float, 7> mFragActiveAge{};
        std::array<bool, 7> mDiscreteQuality{};
        float mActiveAge = 0.f;
        static constexpr float sSettlingTime = 2.5f;
        float mSleepingTime = 0.f;
        bool mHasSettled = false;
        float mPendingCheckAccum = float(0.05);
        bool mFirstActiveStep = false;
        float mLastKickMass = 0, mLastKickLocalSpeed = 0;
        JPH::Vec3 mLastKickVelocity{ 0, 0, 0 }, mLastKickPoint{ 0, 0, 0 };
        std::size_t mLastKickPart = 0;
        std::vector<std::pair<std::size_t, unsigned>> mKickPositionOverrides;
        float mMaxSoftTorque = 0, mMaxToneTorque = 0, mMaxAddedAngularSpeed = 0;
        float mMaxSelfPenetration = 0, mCurrentSelfPenetration = 0;
        float mInitialAngularViolation = 0;
        float mRestoredAngularViolation = 0;
        float mRestoredJointCorrection = 0;
        std::array<std::uint64_t, 64> mSeen{};
        std::size_t mSeenCursor = 0;
        bool mConfigured = false;
        std::vector<unsigned char> mDirtyContacts;
        std::vector<std::pair<std::size_t, std::size_t>> mCollisionPairs, mPendingCollisionPairs;

        struct WallPinCarryState
        {
            WallPinCarryStatus status = WallPinCarryStatus::None;
            WallPinCarryParams params;
            float age = 0.f;
            int stallTicks = 0;
            JPH::RVec3 arrivedWallPos{ 0, 0, 0 };
            JPH::Vec3 arrivedWallNormal{ 0, 1, 0 };
            JPH::BodyID arrivedSurfaceId;
        };
        WallPinCarryState mWallPinCarry;
        bool mWallPinned = false;
        std::size_t mWallPinPart = 0;

        // During construction keep Jolt's bind filter shared unless it
        // excludes a pair known to belong to separate articulated chains.
        void enableIndependentPair(unsigned a, unsigned b)
        {
            if (mAnatomy->IsCollisionEnabled(a, b))
                return;
            JPH::Ref<JPH::GroupFilterTable> table = new JPH::GroupFilterTable(*mAnatomy);
            table->EnableCollision(a, b);
            mAnatomy = table;
        }

        unsigned fragmentIndex(std::size_t part) const
        {
            if (part < mPartFragment.size()) return mPartFragment[part];
            if (mDetachedHead && part < mBodies.size() && mBodies[part] == mDetachedHead) return 6;
            if (const unsigned limb = LimbSevering::fragment(part, mSeveredLimbsMask)) return limb;
            if (mTorsoDetached && part >= 1 && part <= 6) return 5;
            return 0;
        }

        bool sameFragment(std::size_t a, std::size_t b) const
        {
            return fragmentIndex(a) == fragmentIndex(b);
        }

        void notifyShapeChanged(std::size_t part, JPH::Vec3Arg delta)
        {
            // Jolt keeps anchors in the centre of mass frame. Update the
            // live constraint and both frames used by settings changes.
            for (auto& link : mLinks)
            {
                if (link.parent != part && link.child != part)
                    continue;
                auto& baseline = link.parent == part ? link.baselineA : link.baselineB;
                auto& enhanced = link.parent == part ? link.enhancedA : link.enhancedB;
                baseline.SetTranslation(baseline.GetTranslation() - delta);
                enhanced.SetTranslation(enhanced.GetTranslation() - delta);
                link.joint->notifyShapeChanged(*mBodies[part], delta);
                link.configureDrive(mCreature, mWorld->GetGravity().Length());
            }
        }

        // Preserve the same contact envelope as the resting pose fit.
        // Waking a sleeping arm on a shallow contact can roll a balanced
        // head off it, even when neither shape has changed since saving.
        unsigned overlappingIslands() const
        {
            if (!mFilter || !mWorld)
                return 0;
            unsigned mask = 0;
            const float distance = mWorld->GetPhysicsSettings().mSpeculativeContactDistance;
            for (std::size_t a = 0; a < mBodies.size(); ++a)
                for (std::size_t b = a + 1; b < mBodies.size(); ++b)
                    if (mFilter->IsCollisionEnabled(a, b) && !aabbClear(mBodies[a], mBodies[b], 0.f)
                        && separation(mBodies[a], mBodies[b]) < -distance)
                        mask |= (1u << fragmentIndex(a)) | (1u << fragmentIndex(b));
            return mask;
        }

        void activate(JPH::Body* body) const
        {
            // May run inside parallelFor(mRagdollActions) via stepWallPinCarry — keep locking BodyInterface.
            if (body->IsInBroadPhase() && body->IsDynamic() && !body->IsActive())
                mWorld->GetBodyInterface().ActivateBody(body->GetID());
        }

        bool allowCollision(const JPH::Body* a, const JPH::Body* b, bool enabled)
        {
            if (!mFilter || !a || !b)
                return false;
            const auto i = a->GetCollisionGroup().GetSubGroupID();
            const auto j = b->GetCollisionGroup().GetSubGroupID();
            if (mFilter->IsCollisionEnabled(i, j) == enabled)
                return false;
            if (enabled)
                mFilter->EnableCollision(i, j);
            else
                mFilter->DisableCollision(i, j);
            if (mDirtyContacts.empty())
                mDirtyContacts.resize(mBodies.size());
            mDirtyContacts[i] = mDirtyContacts[j] = 1;
            return true;
        }

        void flushCollisionFilters(JPH::PhysicsSystem* world)
        {
            if (!world || mDirtyContacts.empty())
                return;
            // May run inside parallelFor(mRagdollActions) in beforeStep/afterStep — keep locking BodyInterface.
            for (std::size_t i = 0; i < mDirtyContacts.size(); ++i)
                if (mDirtyContacts[i] && mBodies[i]->IsInBroadPhase())
                    world->GetBodyInterface().InvalidateContactCache(mBodies[i]->GetID());
            mDirtyContacts.clear();
        }

        static bool aabbClear(const JPH::Body* a, const JPH::Body* b, float pad)
        {
            auto bounds = a->GetWorldSpaceBounds();
            bounds.ExpandBy(JPH::Vec3::sReplicate(pad));
            return !bounds.Overlaps(b->GetWorldSpaceBounds());
        }

        void setFragmentMotionQuality(unsigned frag, JPH::EMotionQuality quality)
        {
            if (frag >= mDiscreteQuality.size() || !mWorld)
                return;
            const bool discrete = quality == JPH::EMotionQuality::Discrete;
            if (mDiscreteQuality[frag] == discrete)
                return;
            mDiscreteQuality[frag] = discrete;
            // May run inside parallelFor(mRagdollActions) in afterStep — keep locking BodyInterface.
            auto& iface = mWorld->GetBodyInterface();
            for (std::size_t i = 0; i < mBodies.size(); ++i)
                if (fragmentIndex(i) == frag && mBodies[i]->IsDynamic())
                    iface.SetMotionQuality(mBodies[i]->GetID(), quality);
        }

        void resetCalm(unsigned frag, bool restoreLinearCast = true)
        {
            if (frag >= mCalmTime.size())
                return;
            mCalmTime[frag] = 0.f;
            mFragActiveAge[frag] = 0.f;
            if (restoreLinearCast)
                setFragmentMotionQuality(frag, JPH::EMotionQuality::LinearCast);
        }

        float calmMotorScale(unsigned frag) const
        {
            float scale = 1.f;
            if (frag < mCalmTime.size())
            {
                if (mCalmTime[frag] > .35f)
                    scale = std::clamp(1.f - (mCalmTime[frag] - .35f) / .4f, 0.f, 1.f);
                if (mFragActiveAge[frag] > 2.5f)
                    scale = std::min(scale, std::clamp(1.f - (mFragActiveAge[frag] - 2.5f) / 1.5f, 0.f, 1.f));
            }
            return scale;
        }

        void setFragmentFootWake(unsigned frag, bool footWake)
        {
            if (frag >= mFootWoken.size())
                return;
            mFootWoken[frag] = footWake;
            resetCalm(frag, !footWake);
        }

        void clearFootWake()
        {
            mFootWoken.fill(false);
            mCalmTime.fill(0.f);
            mFragActiveAge.fill(0.f);
            mActiveAge = 0.f;
        }

        // Only small positive separations matter for rearming contacts.
        static float separation(const JPH::Body* a, const JPH::Body* b)
        {
            JPH::CollideShapeSettings settings;
            settings.mMaxSeparationDistance = .2f;
            JPH::ClosestHitCollisionCollector<JPH::CollideShapeCollector> hits;
            b->GetTransformedShape().CollideShape(a->GetShape(), JPH::Vec3::sReplicate(1),
                a->GetCenterOfMassTransform(), settings, b->GetCenterOfMassPosition(), hits);
            return hits.HadHit() ? -hits.mHit.mPenetrationDepth : 1.f;
        }

        void configure(const RagdollControlConfig& config, JPH::PhysicsSystem* world) override
        {
            if (!std::isfinite(config.softStrength) || !std::isfinite(config.toneStrength)
                || !std::isfinite(config.impactStrength) || config.softStrength < 0
                || config.toneStrength < 0 || config.impactStrength < 0)
            {
                ++mInvalidCount;
                throw std::runtime_error("Ragdoll strengths must be finite and nonnegative");
            }
            mWorld = world;
            if (!mFilter && !mBodies.empty())
            {
                mFilter = new JPH::GroupFilterTable(static_cast<unsigned>(mBodies.size()));
                const auto group = mBodies.front()->GetID().GetIndexAndSequenceNumber();
                for (unsigned i = 0; i < mBodies.size(); ++i)
                    mBodies[i]->SetCollisionGroup(JPH::CollisionGroup(mFilter, group, i));
            }
            const bool wasConfigured = mConfigured;
            const bool shapesChanged = !mConfigured || config.enabled != mConfig.enabled;
            const bool changed = !mConfigured || config.enabled != mConfig.enabled
                || config.softStops != mConfig.softStops || config.selfCollision != mConfig.selfCollision;
            // Losing buoyancy matters as much as gaining it. Loose meshes
            // participate in applyWater even though they have no skeleton link.
            if (wasConfigured && (config.waterEnabled != mConfig.waterEnabled
                    || (config.waterEnabled && config.waterHeight != mConfig.waterHeight)))
            {
                for (const auto& [body, density] : mWaterBodies)
                {
                    const auto bottom = body->GetWorldSpaceBounds().mMin.GetZ();
                    if ((mConfig.waterEnabled && bottom < mConfig.waterHeight)
                        || (config.waterEnabled && bottom < config.waterHeight))
                        activate(body);
                }
            }
            const bool wake = wasConfigured && (changed || config.neutralPose != mConfig.neutralPose
                || config.limbResponse != mConfig.limbResponse || config.softStrength != mConfig.softStrength
                || config.toneStrength != mConfig.toneStrength || config.impactStrength != mConfig.impactStrength);
            mConfig = config;
            if (!changed)
            {
                flushCollisionFilters(world);
                if (wake) for (auto* body : mBodies) activate(body);
                return;
            }
            if (shapesChanged)
                for (const auto& shape : mShapes)
                {
                    // A detached link keeps its cut surface across profile changes.
                    if (const auto fragment = fragmentIndex(shape.part); fragment >= 1 && fragment <= 4)
                        continue;
                    auto* selected = config.enabled ? shape.enhanced : shape.baseline;
                    if (shape.body->GetShape() == selected)
                        continue;
                    world->GetBodyInterfaceNoLock().SetShape(shape.body->GetID(), selected, false,
                        JPH::EActivation::DontActivate);
                    auto properties = selected->GetMassProperties();
                    properties.ScaleToMass(shape.mass);
                    shape.body->GetMotionProperties()->SetMassProperties(JPH::EAllowedDOFs::All, properties);
                }
            for (auto& link : mLinks)
            {
                const auto& spans = config.enabled ? link.enhancedSpans : link.baselineSpans;
                if (shapesChanged && mConfigured)
                    link.joint->configure(config.enabled ? link.enhancedA : link.baselineA,
                        config.enabled ? link.enhancedB : link.baselineB, spans, world);
                link.configureDrive(mCreature, world->GetGravity().Length());
                if (config.enabled)
                {
                    const float violation = link.joint->limitViolation(link.neutral);
                    if (violation > float(1e-3))
                    {
                        if (!RagdollEnhancement::validRotation(link.neutral))
                            link.neutral = JPH::Quat::sIdentity();
                        else
                            link.neutral = link.neutral.Normalized();
                        link.joint->clampToLimits(link.neutral);
                        Log(Debug::Warning) << "Clamped ragdoll neutral target outside anatomical joint limits (violation="
                                            << violation << " rad)";
                    }
                }
                mInitialAngularViolation = std::max(mInitialAngularViolation, link.joint->limitViolation(link.joint->relativeRotation()));
            }
            for (auto* body : mBodies)
                body->SetRestitution(config.enabled ? float(0) : float(.05));
            mCollisionPairs.clear();
            mPendingCollisionPairs.clear();
            for (std::size_t a = 0; a < mBodies.size(); ++a)
                for (std::size_t b = a + 1; b < mBodies.size(); ++b)
                {
                    if (fragmentIndex(a) == 6 || fragmentIndex(b) == 6) continue;
                    if (!sameFragment(a, b)) continue; // Detached pieces collide even without self-collision.
                    const bool candidate = config.enabled && config.selfCollision && collisionCandidate(a, b);
                    bool enable = false;
                    if (candidate)
                    {
                        // Animated limbs can fold across each other. Resolve them
                        // on the first step using Jolt's bind-pose exclusions.
                        // A loaded pose or a live toggle must clear first.
                        enable = (!mConfigured && mStartFromAnimation)
                            || aabbClear(mBodies[a], mBodies[b], 0.f)
                            || separation(mBodies[a], mBodies[b]) >= -.15f;
                        (enable ? mCollisionPairs : mPendingCollisionPairs).emplace_back(a, b);
                    }
                    allowCollision(mBodies[a], mBodies[b], enable);
                }
            mFirstActiveStep = mCreature && !mPendingCollisionPairs.empty();
            mConfigured = true;
            clearFootWake();
            mPendingCheckAccum = float(0.05);
            flushCollisionFilters(world);
            // A deliberate toggle can wake an island once; initial setup on a
            // restored sleeping corpse must not wake its neighbours.
            if (wasConfigured)
                for (auto* body : mBodies) activate(body);
        }

        bool isCreature() const override { return mCreature; }
        void armContacts(float minDistance)
        {
            std::erase_if(mPendingCollisionPairs, [&](const auto& pair) {
                auto* a = mBodies[pair.first];
                auto* b = mBodies[pair.second];
                if (!a->IsActive() && !b->IsActive())
                    return false;
                // The world's penetration limit may exceed the entire
                // width of a forearm. A saved arm embedded past its own
                // radius must clear the torso before contacts can push it
                // out on the wrong side of the elbow.
                const float clearance = minDistance < 0.f
                    ? std::max(minDistance, -std::min(a->GetShape()->GetInnerRadius(), b->GetShape()->GetInnerRadius()))
                    : minDistance;
                if (!aabbClear(a, b, std::max(0.f, clearance)) && separation(a, b) < clearance)
                    return false;
                allowCollision(a, b, true);
                mCollisionPairs.push_back(pair);
                return true;
            });
        }

        void beforeStep(float dt) override
        {
            if (!std::isfinite(dt) || dt <= 0) { ++mInvalidCount; return; }
            // The physical clock also advances with the enhancement disabled or
            // asleep. Render updates and configuration changes do not advance it.
            mSimulatedAge += dt;
            if (mWallPinCarry.status == WallPinCarryStatus::Carrying
                || mWallPinCarry.status == WallPinCarryStatus::Arrived)
            {
                stepWallPinCarry(dt);
            }
            if (std::none_of(mBodies.begin(), mBodies.end(), [](const auto* body) { return body->IsActive(); }))
            {
                mActiveAge = 0.f;
                mFragActiveAge.fill(0.f);
                mSleepingTime += dt;
                if (mSleepingTime >= sSettlingTime)
                    mHasSettled = true;
                return;
            }
            mSleepingTime = 0.f;
            mActiveAge += dt;
            applyWater(dt);
            if (!mConfig.enabled) return;
            if (mFirstActiveStep)
            {
                // A sleeping, restored pose may still be refitted after configure().
                // Only let the solver separate shallow skin overlaps when it can
                // immediately solve them. Interlocked links need real clearance.
                mFirstActiveStep = false;
                armContacts(-.5f * mWorld->GetPhysicsSettings().mMaxPenetrationDistance);
                flushCollisionFilters(mWorld);
            }
            for (auto& link : mLinks)
            {
                const auto& a = *mBodies[link.parent];
                const auto& b = *mBodies[link.child];
                if ((!a.IsActive() && !b.IsActive()) || !link.joint->constraint()->GetEnabled())
                    continue;
                const auto frag = fragmentIndex(link.child);
                // An isolated limb has no muscle tone pulling it back to
                // the standing pose. That drive can walk a loose elbow
                // across the floor. Keep the joint's limits and friction.
                const bool detached = (frag >= 1 && frag <= 4) || frag == LimbSevering::Head;
                const float calmScale = calmMotorScale(frag);
                const float soft = mConfig.softStops ? mConfig.softStrength * calmScale : 0.f;
                const float tone = mConfig.neutralPose && !detached ? mConfig.toneStrength * calmScale : 0.f;
                if (soft <= 0.f && tone <= 0.f && link.swingDrive == RagdollJointControl::Drive::Off
                    && link.twistDrive == RagdollJointControl::Drive::Off)
                    continue;
                link.drive(mCreature, frag < mFootWoken.size() && mFootWoken[frag], soft, tone);
            }
        }

        bool impact(const RagdollImpact& event) override
        {
            using namespace RagdollEnhancement;
            if (!mConfig.enabled) return false;
            if (event.part >= mBodies.size() || !event.id || !finite(event.point)
                || !finite(event.impulse) || event.impulse.LengthSq() > float(200000) * 200000)
            { ++mInvalidCount; return false; }
            if (std::find(mSeen.begin(), mSeen.end(), event.id) != mSeen.end())
            { ++mDuplicateCount; return false; }
            JPH::Body* hit = mBodies[event.part];
            if (!hit->IsDynamic()) return false;
            const JPH::Vec3 arm = event.point - centerOfMass(*hit);
            // Validate the full point impulse before mutating
            // either velocity. Finite inputs alone do not prevent cross-product
            // overflow for a malformed point far outside the struck body.
            const JPH::Vec3 primaryH = arm.Cross(event.impulse);
            const JPH::Vec3 deltaLinear = event.impulse * inverseMass(*hit);
            const JPH::Vec3 deltaAngular = (hit->GetInverseInertia().Multiply3x3(primaryH));
            const JPH::Vec3 nextLinear = hit->GetLinearVelocity() + deltaLinear;
            const JPH::Vec3 nextAngular = hit->GetAngularVelocity() + deltaAngular;
            if (!finite(arm) || !finite(primaryH) || !finite(primaryH.LengthSq())
                || (!event.alreadyApplied && (!finite(deltaLinear) || !finite(deltaAngular)
                    || !finite(nextLinear) || !finite(nextAngular)
                    || !finite(nextLinear.LengthSq()) || !finite(nextAngular.LengthSq()))))
            { ++mInvalidCount; return false; }
            mSeen[mSeenCursor++ % mSeen.size()] = event.id;
            mLastImpulse = event.impulse;
            mLastPrimaryAngularImpulse = primaryH;
            mLastProceduralH = 0;
            mLastImpactScale = 1;
            if (!event.alreadyApplied)
                hit->AddImpulse(event.impulse, JPH::RVec3(event.point));
            for (std::size_t i = 0; i < mBodies.size(); ++i)
                if (sameFragment(event.part, i)) activate(mBodies[i]);
            setFragmentFootWake(fragmentIndex(event.part), false);
            ++mImpactCount;
            if (!mConfig.limbResponse || fragmentIndex(event.part) == 6) return true;
            std::vector<AngularImpulse> impulses;
            impulses.reserve(mLinks.size() + 1);
            std::uint64_t random = mGeneration * 0x9e3779b97f4a7c15ULL ^ event.id;
            for (const auto& link : mLinks)
            {
                if (!link.limbRoot) continue;
                if (!sameFragment(event.part, link.child)) continue;
                auto* child = mBodies[link.child];
                auto* parent = mBodies[link.parent];
                if (!parent->IsDynamic() || !child->IsDynamic()) continue;
                const auto lever = -(child->GetRotation() * link.joint->childFrame().GetTranslation());
                if (!finite(lever)) { ++mInvalidCount; continue; }
                if (lever.LengthSq() < float(.01)) continue;
                random ^= random >> 12; random ^= random << 25; random ^= random >> 27;
                const float variation = float(.9) + float(.2) * float(random & 0xffff) / 65535;
                const float gain = float(.012) * mConfig.impactStrength * variation;
                const JPH::Vec3 candidate = lever.Cross(-event.impulse) * gain;
                if (!finite(candidate)) { ++mInvalidCount; continue; }
                const JPH::Vec3 raw = link.joint->allowedTorqueWorld(candidate);
                if (!finite(raw.LengthSq())) { ++mInvalidCount; continue; }
                const float childMass = inverseMass(*child) > 0 ? float(1) / inverseMass(*child) : float(0);
                const float rawCap = mCreature ? std::max(float(1800), childMass * float(300)) : float(1800);
                if (raw.LengthSq() > rawCap * rawCap) ++mImpactCapHits;
                const JPH::Vec3 h = clampMagnitude(raw, rawCap);
                mLastProceduralH += h.Length();
                accumulateAngularImpulse(impulses, child, h, float(.8));
                accumulateAngularImpulse(impulses, parent, -h, float(.5));
            }
            const float scale = commonImpulseScale(impulses);
            mLastImpactScale = scale;
            mLastProceduralH *= scale; // Sum of joint |H|, before cancelling parent pairs.
            if (scale < float(1)) ++mImpactCapHits;
            for (const auto& entry : impulses)
            {
                const auto h = entry.impulse * scale;
                mMaxAddedAngularSpeed = std::max(mMaxAddedAngularSpeed,
                    (entry.body->GetInverseInertia().Multiply3x3(h)).Length());
                entry.body->AddAngularImpulse(h);
            }
            return true;
        }

        bool kick(std::size_t part, const JPH::Vec3& point, const JPH::Vec3& velocity,
            std::uint64_t id) override
        {
            if (part >= mBodies.size() || !mBodies[part]->IsInBroadPhase() || !id) { ++mInvalidCount; return false; }
            std::vector<JPH::Body*> component;
            for (std::size_t i = 0; i < mBodies.size(); ++i)
                if (sameFragment(part, i)) component.push_back(mBodies[i]);
            const auto plan = RagdollKick::prepare(component, mBodies[part], point, velocity);
            if (!plan) { ++mInvalidCount; return false; }
            // This contact has one physical recipient. Do not route it through
            // impact()'s optional procedural torques on the other limbs.
            if (std::find(mSeen.begin(), mSeen.end(), id) != mSeen.end())
            { ++mDuplicateCount; return false; }
            mSeen[mSeenCursor++ % mSeen.size()] = id;
            mLastImpulse = plan->totalImpulse;
            mLastProceduralH = 0;
            mLastImpactScale = 1;
            if (mConfig.enabled) ++mImpactCount;
            plan->apply(mWorld->GetBodyInterfaceNoLock());
            setFragmentFootWake(fragmentIndex(part), false);
            mLastPrimaryAngularImpulse = plan->pointAngularImpulse;
            mLastKickMass = plan->mass;
            mLastKickLocalSpeed = plan->totalImpulse.Length() * inverseMass(*mBodies[part]);

            // A point kick sized for the whole fragment can saturate a light limb's
            // velocity. Give its island more position iterations for this update
            // without reducing the kick or substepping the whole world.
            constexpr unsigned kickPositionSteps = 12;
            auto* motion = mBodies[part]->GetMotionProperties();
            if (component.size() > 1 && mLastKickLocalSpeed > motion->GetMaxLinearVelocity()
                && motion->GetNumPositionStepsOverride() < kickPositionSteps)
            {
                mKickPositionOverrides.emplace_back(part, motion->GetNumPositionStepsOverride());
                motion->SetNumPositionStepsOverride(kickPositionSteps);
            }

            mLastKickVelocity = velocity; mLastKickPoint = point; mLastKickPart = part;
            ++mFragmentKickCount;
            return true;
        }

        bool corpseImpulse(std::size_t part, const JPH::Vec3& point,
            const JPH::Vec3& localDeltaV, const JPH::Vec3& carryDeltaV, bool isMelee) override
        {
            if (part >= mBodies.size() || !RagdollEnhancement::finite(point)
                || !RagdollEnhancement::finite(localDeltaV) || !RagdollEnhancement::finite(carryDeltaV)
                || localDeltaV.LengthSq() > float(800) * 800 || carryDeltaV.LengthSq() > float(500) * 500)
                return false;
            auto* hit = mBodies[part];
            if (!hit || !hit->IsInBroadPhase() || !hit->IsDynamic()
                || !std::isfinite(inverseMass(*hit)) || inverseMass(*hit) <= 0)
                return false;

            std::vector<JPH::Body*> fragmentBodies;
            fragmentBodies.reserve(mBodies.size());
            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                auto* b = mBodies[i];
                if (sameFragment(part, i) && b && b->IsInBroadPhase() && !!b->IsDynamic()
                    && std::isfinite(inverseMass(*b)) && inverseMass(*b) > 0)
                    fragmentBodies.push_back(b);
            }
            if (fragmentBodies.empty())
                return false;

            const JPH::Vec3 localTotalImpulse = localDeltaV / inverseMass(*hit);
            if (!RagdollEnhancement::finite(localTotalImpulse)
                || localTotalImpulse.LengthSq() > float(120000) * 120000)
                return false;

            JPH::Vec3 pointImpulse = localTotalImpulse * float(0.35);
            const JPH::Vec3 arm = point - centerOfMass(*hit);
            JPH::Vec3 angular = (hit->GetInverseInertia().Multiply3x3(arm.Cross(pointImpulse)));
            if (!RagdollEnhancement::finite(arm) || !RagdollEnhancement::finite(angular)
                || !RagdollEnhancement::finite(angular.LengthSq()))
                return false;
            constexpr float maxSpin = float(6);
            if (angular.LengthSq() > maxSpin * maxSpin)
                pointImpulse *= maxSpin / angular.Length();
            const JPH::Vec3 centralImpulse = localTotalImpulse - pointImpulse;

            const unsigned frag = fragmentIndex(part);
            const bool wasAsleep = std::none_of(fragmentBodies.begin(), fragmentBodies.end(),
                [](const JPH::Body* b) { return b->IsActive(); });
            for (auto* b : fragmentBodies)
                activate(b);
            if (frag < mFootWoken.size() && (wasAsleep || mFootWoken[frag]))
                setFragmentFootWake(frag, true);

            if (fragmentBodies.size() > 1 && carryDeltaV.LengthSq() > float(1e-4))
            {
                for (auto* b : fragmentBodies)
                    if (b != hit)
                        b->AddImpulse(carryDeltaV / inverseMass(*b));
            }
            hit->AddImpulse(centralImpulse);
            hit->AddImpulse(pointImpulse, hit->GetCenterOfMassPosition() + arm);
            if (isMelee)
                ++mMeleeCorpseHitCount;
            else
                ++mThrownCorpseHitCount;
            return true;
        }

        bool corpseImpulseAtPoint(const JPH::Vec3& point,
            const JPH::Vec3& localDeltaV, const JPH::Vec3& carryDeltaV, bool isMelee,
            unsigned ignoredFragmentMask = 0) override
        {
            if (mBodies.empty() || !RagdollEnhancement::finite(point))
                return false;
            std::size_t bestPart = mBodies.size();
            float bestDist2 = std::numeric_limits<float>::max();
            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                const JPH::Body* body = mBodies[i];
                if (!body || !body->IsInBroadPhase())
                    continue;
                const float d2 = (centerOfMass(*body) - point).LengthSq();
                if (std::isfinite(d2) && d2 < bestDist2)
                {
                    bestDist2 = d2;
                    bestPart = i;
                }
            }
            if (bestPart >= mBodies.size())
                return false;
            if (ignoredFragmentMask & (1u << fragmentIndex(bestPart)))
                return false;
            return corpseImpulse(bestPart, point, localDeltaV, carryDeltaV, isMelee);
        }

        bool groundFinisherImpulse(const JPH::Vec3& point, float strength, bool pullOut) override
        {
            if (mBodies.empty() || !RagdollEnhancement::finite(point) || !std::isfinite(strength))
                return false;
            std::size_t bestPart = mBodies.size();
            float bestDist2 = std::numeric_limits<float>::max();
            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                const JPH::Body* body = mBodies[i];
                if (!body || !body->IsInBroadPhase() || !body->IsDynamic()
                    || !std::isfinite(inverseMass(*body)) || inverseMass(*body) <= 0)
                    continue;
                const float d2 = (centerOfMass(*body) - point).LengthSq();
                if (std::isfinite(d2) && d2 < bestDist2)
                {
                    bestDist2 = d2;
                    bestPart = i;
                }
            }
            if (bestPart >= mBodies.size())
                return false;

            const unsigned frag = fragmentIndex(bestPart);
            std::vector<std::size_t> activeParts;
            activeParts.reserve(mBodies.size());
            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                auto* b = mBodies[i];
                if (sameFragment(bestPart, i) && b && b->IsInBroadPhase() && !!b->IsDynamic()
                    && std::isfinite(inverseMass(*b)) && inverseMass(*b) > 0)
                    activeParts.push_back(i);
            }
            if (activeParts.empty())
                return false;

            for (std::size_t i : activeParts)
                activate(mBodies[i]);
            setFragmentFootWake(frag, true);

            const float s = std::clamp(strength, float(0.5), float(1.6));
            std::uint64_t rng = mGeneration * 0x9e3779b97f4a7c15ULL
                ^ (static_cast<std::uint64_t>(++mImpactCount) * 0xbf58476d1ce4e5b9ULL)
                ^ (pullOut ? 0x94d049bb133111ebULL : 0ULL);
            const auto nextUnit = [&]() -> float {
                rng ^= rng >> 12;
                rng ^= rng << 25;
                rng ^= rng >> 27;
                return float(rng & 0xffff) / float(65535);
            };
            const auto signedUnit = [&]() -> float { return nextUnit() * float(2) - float(1); };

            const JPH::Vec3 anchor = centerOfMass(*mBodies[bestPart]);
            const bool humanoid = !mCreature && mBodies.size() == 11;

            const auto applyBodyJolt = [&](JPH::Body* b, const JPH::Vec3& deltaV, const JPH::Vec3& deltaW) {
                if (deltaV.LengthSq() > float(1e-6))
                    b->AddImpulse(deltaV / inverseMass(*b));
                if (deltaW.LengthSq() > float(1e-6))
                {
                    const JPH::Vec3 nextW = b->GetAngularVelocity() + deltaW;
                    if (RagdollEnhancement::finite(nextW) && nextW.LengthSq() <= float(144))
                        b->SetAngularVelocityClamped(nextW);
                }
            };

            if (pullOut)
            {
                // Extracting a buried blade briefly lifts the chest and adjoining shoulders/head
                // a few centimetres before gravity drops the corpse limp again.
                for (std::size_t i : activeParts)
                {
                    auto* b = mBodies[i];
                    float lift = 0;
                    float spin = 0;
                    if (humanoid)
                    {
                        if (i == 1) { lift = float(85); spin = float(2.0); }
                        else if (i == 0 || i == 2) { lift = float(48); spin = float(1.5); }
                        else if (i == 3 || i == 5) { lift = float(44); spin = float(1.2); }
                        else if (i == 4 || i == 6) { lift = float(28); spin = float(1.0); }
                    }
                    else
                    {
                        lift = (i == bestPart) ? float(55) : float(22);
                        spin = (i == bestPart) ? float(1.4) : float(0.6);
                    }
                    if (lift <= 0)
                        continue;
                    const float jitter = float(0.88) + float(0.24) * nextUnit();
                    const JPH::Vec3 deltaV(signedUnit() * float(6) * s, signedUnit() * float(6) * s,
                        lift * s * jitter);
                    const JPH::Vec3 deltaW(signedUnit() * spin * s, signedUnit() * spin * s,
                        signedUnit() * spin * float(0.5) * s);
                    applyBodyJolt(b, deltaV, deltaW);
                }
                return true;
            }

            // Strike impact: pin the struck torso down against the floor so the corpse never
            // slides away from the blade, while the head and limbs spasm sharply upward/outward
            // and fall limp back onto the ground (matching Dark Messiah's pinned ground-impale recoil).
            for (std::size_t i : activeParts)
            {
                auto* b = mBodies[i];
                JPH::Vec3 radial = centerOfMass(*b) - anchor;
                radial.SetZ(0);
                const float rlen = radial.Length();
                if (rlen > float(1e-3))
                    radial /= rlen;
                else
                    radial = JPH::Vec3(signedUnit(), signedUnit(), 0);

                const float jitter = float(0.85) + float(0.30) * nextUnit();
                JPH::Vec3 deltaV(0, 0, 0);
                JPH::Vec3 deltaW(0, 0, 0);

                if (humanoid)
                {
                    switch (i)
                    {
                        case 1: // Spine1 / Chest: pinned down beneath the strike
                            deltaV = JPH::Vec3(signedUnit() * float(10) * s, signedUnit() * float(10) * s,
                                float(-60) * s);
                            deltaW = JPH::Vec3(signedUnit() * float(2.2) * s, signedUnit() * float(2.2) * s,
                                signedUnit() * float(1.0) * s);
                            break;
                        case 0: // Pelvis: braced down, minimal planar drift
                            deltaV = JPH::Vec3(signedUnit() * float(8) * s, signedUnit() * float(8) * s,
                                float(-30) * s);
                            deltaW = JPH::Vec3(signedUnit() * float(1.5) * s, signedUnit() * float(1.5) * s,
                                signedUnit() * float(0.7) * s);
                            break;
                        case 2: // Head: sharp jolt up and back off the floor
                            deltaV = radial * (float(34) * s * jitter)
                                + JPH::Vec3(0, 0, float(130) * s * jitter);
                            deltaW = JPH::Vec3(signedUnit() * float(4.8) * s, signedUnit() * float(4.8) * s,
                                signedUnit() * float(3.2) * s);
                            break;
                        case 3:
                        case 5: // Upper arms
                            deltaV = radial * (float(24) * s * jitter)
                                + JPH::Vec3(0, 0, float(72) * s * jitter);
                            deltaW = JPH::Vec3(signedUnit() * float(2.8) * s, signedUnit() * float(2.8) * s,
                                signedUnit() * float(1.8) * s);
                            break;
                        case 4:
                        case 6: // Forearms / hands: strongest visible recoil spasm
                            deltaV = radial * (float(40) * s * jitter)
                                + JPH::Vec3(0, 0, float(110) * s * jitter);
                            deltaW = JPH::Vec3(signedUnit() * float(4.0) * s, signedUnit() * float(4.0) * s,
                                signedUnit() * float(2.5) * s);
                            break;
                        case 7:
                        case 9: // Thighs
                            deltaV = radial * (float(16) * s * jitter)
                                + JPH::Vec3(0, 0, float(52) * s * jitter);
                            deltaW = JPH::Vec3(signedUnit() * float(2.0) * s, signedUnit() * float(2.0) * s,
                                signedUnit() * float(1.2) * s);
                            break;
                        case 8:
                        case 10: // Calves / feet
                            deltaV = radial * (float(30) * s * jitter)
                                + JPH::Vec3(0, 0, float(88) * s * jitter);
                            deltaW = JPH::Vec3(signedUnit() * float(3.2) * s, signedUnit() * float(3.2) * s,
                                signedUnit() * float(2.0) * s);
                            break;
                    }
                }
                else
                {
                    if (i == bestPart)
                    {
                        deltaV = JPH::Vec3(signedUnit() * float(10) * s, signedUnit() * float(10) * s,
                            float(-55) * s);
                        deltaW = JPH::Vec3(signedUnit() * float(2.0) * s, signedUnit() * float(2.0) * s,
                            signedUnit() * float(1.0) * s);
                    }
                    else
                    {
                        deltaV = radial * (float(26) * s * jitter)
                            + JPH::Vec3(0, 0, float(75) * s * jitter);
                        deltaW = JPH::Vec3(signedUnit() * float(2.8) * s, signedUnit() * float(2.8) * s,
                            signedUnit() * float(1.5) * s);
                    }
                }
                applyBodyJolt(b, deltaV, deltaW);
            }
            return true;
        }

        bool startWallPinCarry(const WallPinCarryParams& params) override
        {
            const auto finiteVec = [](const auto& v) {
                return std::isfinite(v.GetX()) && std::isfinite(v.GetY()) && std::isfinite(v.GetZ());
            };
            if (!mWorld || params.part >= mBodies.size()
                || !finiteVec(params.targetWallPos) || !finiteVec(params.targetWallNormal)
                || !finiteVec(params.pinDir) || !params.pinDir.IsNormalized()
                || !params.targetWallNormal.IsNormalized()
                || !std::isfinite(params.carrySpeed) || params.carrySpeed <= 0.f
                || !std::isfinite(params.maxTime) || params.maxTime <= 0.f
                || !std::isfinite(params.partClearance))
                return false;
            auto* pinned = mBodies[params.part];
            if (!pinned || !pinned->IsDynamic() || !pinned->IsInBroadPhase())
                return false;
            const float incidence = -params.targetWallNormal.Dot(params.pinDir);
            if (incidence < 0.24f)
                return false;
            mWallPinCarry = {};
            mWallPinCarry.status = WallPinCarryStatus::Carrying;
            mWallPinCarry.params = params;
            mWallPinCarry.arrivedWallPos = params.targetWallPos;
            mWallPinCarry.arrivedWallNormal = params.targetWallNormal;
            mWallPinCarry.age = 0.f;
            mWallPinned = false;

            const unsigned frag = fragmentIndex(params.part);
            setFragmentFootWake(frag, false);
            setFragmentMotionQuality(frag, JPH::EMotionQuality::LinearCast);

            // Approach the measured impact point along the shaft. Sliding
            // sideways along a sloped normal can steer a short blade off an edge.
            const JPH::RVec3 targetCenter = params.targetWallPos - params.pinDir * (params.partClearance / incidence);
            const JPH::RVec3 startPos = pinned->GetCenterOfMassPosition();
            JPH::Vec3 toTarget(targetCenter - startPos);
            const float dist = toTarget.Length();
            const JPH::Vec3 launchDir = dist > 1e-3f ? (toTarget / dist) : params.pinDir;
            const float speed = std::clamp(params.carrySpeed, 400.f, 1400.f);
            // Compensate part of gravity on initial kick so the torso drives straight into the wall.
            const float flightTime = std::clamp(dist / speed, 0.02f, 0.35f);
            const JPH::Vec3 gravityComp = -mWorld->GetGravity() * (flightTime * 0.45f);
            const JPH::Vec3 primaryVel = launchDir * speed + gravityComp;

            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                if (fragmentIndex(i) != frag)
                    continue;
                auto* b = mBodies[i];
                if (!b || !b->IsDynamic() || !b->IsInBroadPhase())
                    continue;
                activate(b);
                if (i == params.part)
                {
                    b->SetLinearVelocityClamped(primaryVel);
                    b->SetAngularVelocityClamped(b->GetAngularVelocity() * 0.20f);
                }
                else
                {
                    // Trailing limbs inherit moderate momentum so the impaled torso/head leads
                    // cleanly into the wall and limbs never punch ahead into sloped bases.
                    const float share = (!mCreature && i >= 7) ? 0.50f : 0.65f;
                    b->SetLinearVelocityClamped(primaryVel * share);
                    b->SetAngularVelocityClamped(b->GetAngularVelocity() * 0.35f);
                }
            }
            return true;
        }

        WallPinCarryStatus pollWallPinCarry(
            JPH::RVec3& outWallPos, JPH::Vec3& outWallNormal, JPH::BodyID& outSurfaceId) const override
        {
            outWallPos = mWallPinCarry.arrivedWallPos;
            outWallNormal = mWallPinCarry.arrivedWallNormal;
            outSurfaceId = mWallPinCarry.arrivedSurfaceId;
            return mWallPinCarry.status;
        }

        void clearWallPinCarry() override
        {
            mWallPinCarry = {};
        }

        void setWallPinned(bool pinned, std::size_t part = 0) override
        {
            mWallPinned = pinned;
            mWallPinPart = pinned ? part : 0;
            if (pinned)
                mWallPinCarry = {};
        }

        void collectCalmBodies(std::vector<JPH::Body*>& outSleep) const override
        {
            // Preserve initial settling. Once the ragdoll has slept, a neighbour can wake a
            // fragment during Update before afterStep clears its calm timer. Gate per fragment
            // on mFragActiveAge so waking one fragment never delays sibling fragment settling.
            if (mSimulatedAge < sSettlingTime)
                return;
            std::array<bool, 7> fragHasActive{};
            std::array<bool, 7> fragCalm{};
            for (unsigned f = 0; f < mCalmTime.size(); ++f)
                fragCalm[f] = (mCalmTime[f] >= .75f && !mFootWoken[f]
                    && (!mHasSettled || mFragActiveAge[f] >= sSettlingTime));
            if (mWallPinned)
            {
                const unsigned pinnedFrag = fragmentIndex(mWallPinPart);
                if (pinnedFrag < fragCalm.size())
                    fragCalm[pinnedFrag] = false;
            }
            if (mWallPinCarry.status == WallPinCarryStatus::Carrying
                || mWallPinCarry.status == WallPinCarryStatus::Arrived)
            {
                const unsigned carryFrag = fragmentIndex(mWallPinCarry.params.part);
                if (carryFrag < fragCalm.size())
                    fragCalm[carryFrag] = false;
            }
            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                const auto* body = mBodies[i];
                if (!body || !body->IsActive() || !body->IsDynamic())
                    continue;
                const unsigned f = fragmentIndex(i);
                if (f >= fragCalm.size())
                    continue;
                fragHasActive[f] = true;
                if (!fragCalm[f])
                    continue;
                const auto lv = body->GetLinearVelocity();
                const auto av = body->GetAngularVelocity();
                if (lv.LengthSq() >= 16.f || av.LengthSq() >= .64f || lv.GetZ() <= -6.f)
                    fragCalm[f] = false;
            }
            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                auto* body = mBodies[i];
                if (!body || !body->IsActive() || !body->IsDynamic())
                    continue;
                const unsigned f = fragmentIndex(i);
                if (f < fragCalm.size() && fragHasActive[f] && fragCalm[f])
                    outSleep.push_back(body);
            }
        }

        void collectGlobalCrowdSleepBodies(
            std::vector<JPH::Body*>& outSleep, bool waterEnabled, float waterHeight) const override
        {
            // PhysicsTaskScheduler only calls this after the entire active crowd (>160 bodies)
            // has been globally calm for 0.75s. Requiring the full 2.5s per-ragdoll sSettlingTime
            // after a neighbour bump leaves calm bodies awake to re-wake the entire island.
            if (mSimulatedAge < 1.0f || (mHasSettled && mActiveAge < 0.35f))
                return;
            std::array<bool, 7> fragBlocked{};
            for (unsigned f = 0; f < mFootWoken.size(); ++f)
                fragBlocked[f] = mFootWoken[f];
            if (mWallPinned)
            {
                const unsigned pinnedFrag = fragmentIndex(mWallPinPart);
                if (pinnedFrag < fragBlocked.size())
                    fragBlocked[pinnedFrag] = true;
            }
            if (mWallPinCarry.status == WallPinCarryStatus::Carrying
                || mWallPinCarry.status == WallPinCarryStatus::Arrived)
            {
                const unsigned carryFrag = fragmentIndex(mWallPinCarry.params.part);
                if (carryFrag < fragBlocked.size())
                    fragBlocked[carryFrag] = true;
            }
            if (waterEnabled)
            {
                for (std::size_t i = 0; i < mBodies.size(); ++i)
                {
                    const auto* body = mBodies[i];
                    if (!body || !body->IsActive() || !body->IsDynamic())
                        continue;
                    const unsigned f = fragmentIndex(i);
                    if (f < fragBlocked.size() && body->GetWorldSpaceBounds().mMin.GetZ() < waterHeight)
                        fragBlocked[f] = true;
                }
            }
            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                auto* body = mBodies[i];
                if (!body || !body->IsActive() || !body->IsDynamic())
                    continue;
                const unsigned f = fragmentIndex(i);
                if (f < fragBlocked.size() && fragBlocked[f])
                    continue;
                outSleep.push_back(body);
            }
        }

        void wakeAllForUnpin(const JPH::Vec3& nudge) override
        {
            mWallPinned = false;
            mWallPinPart = 0;
            mWallPinCarry = {};
            mHasSettled = false;
            mActiveAge = 0.f;
            mCalmTime.fill(0.f);
            mFragActiveAge.fill(0.f);
            mFootWoken.fill(false);
            if (!mWorld)
                return;
            auto& iface = mWorld->GetBodyInterfaceNoLock();
            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                auto* b = mBodies[i];
                if (!b || !b->IsDynamic() || !b->IsInBroadPhase())
                    continue;
                iface.SetMotionQuality(b->GetID(), JPH::EMotionQuality::LinearCast);
                iface.ActivateBody(b->GetID());
                b->SetLinearVelocityClamped(b->GetLinearVelocity() + nudge);
            }
            mDiscreteQuality.fill(false);
        }

        void stepWallPinCarry(float dt)
        {
            if (!mWorld || mWallPinCarry.params.part >= mBodies.size())
            {
                mWallPinCarry.status = WallPinCarryStatus::Failed;
                return;
            }
            auto* pinned = mBodies[mWallPinCarry.params.part];
            if (!pinned || !pinned->IsDynamic() || !pinned->IsInBroadPhase())
            {
                mWallPinCarry.status = WallPinCarryStatus::Failed;
                return;
            }
            if (mWallPinCarry.status == WallPinCarryStatus::Arrived)
            {
                // Hold the struck part flush at the wall until the main thread locks the SixDOF pin.
                pinned->SetLinearVelocityClamped(JPH::Vec3::sZero());
                pinned->SetAngularVelocityClamped(pinned->GetAngularVelocity() * 0.2f);
                return;
            }

            mWallPinCarry.age += dt;
            const auto& p = mWallPinCarry.params;
            const JPH::RVec3 cur = pinned->GetCenterOfMassPosition();
            const JPH::Vec3 pinDir = p.pinDir;

            // Check real geometry right behind the carried part along the flight line so the
            // impaled part brakes smoothly right up to contact (zero mid-air gap, zero tunneling).
            const float probeLen = p.partClearance + std::max(40.f, p.carrySpeed * dt * 2.5f);
            JPH::RRayCast ray{ cur - JPH::Vec3(pinDir * 6.f), pinDir * (probeLen + 6.f) };
            JPH::RayCastResult hit;
            bool hasLiveSurface = false;
            JPH::RVec3 surfacePos = p.targetWallPos;
            JPH::Vec3 surfaceNormal = p.targetWallNormal;
            JPH::BodyID surfaceId;
            float surfaceDist = JPH::Vec3(p.targetWallPos - cur).Dot(pinDir);

            if (mWorld->GetNarrowPhaseQuery().CastRay(ray, hit, {}, FixedScenery{}) && hit.mFraction > 0.f)
            {
                const float hitDist = hit.mFraction * (probeLen + 6.f) - 6.f;
                if (const auto* other = mWorld->GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID))
                {
                    const JPH::RVec3 point = ray.GetPointOnRay(hit.mFraction);
                    JPH::Vec3 normal = other->GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, point);
                    if (normal.LengthSq() > 1e-6f)
                    {
                        normal = normal.Normalized();
                        if (normal.Dot(pinDir) > 0.f)
                            normal = -normal;
                        const float incidence = -pinDir.Dot(normal);
                        const bool floorOk = normal.GetZ() <= 0.70f ? incidence >= 0.24f : incidence >= 0.42f;
                        if (floorOk)
                        {
                            hasLiveSurface = true;
                            surfacePos = point;
                            surfaceNormal = normal;
                            surfaceId = hit.mBodyID;
                            surfaceDist = hitDist;
                        }
                    }
                }
            }

            const float incidence = std::max(-surfaceNormal.Dot(pinDir), 0.24f);
            const JPH::RVec3 targetCenter = surfacePos - pinDir * (p.partClearance / incidence);
            const JPH::Vec3 toTarget(targetCenter - cur);
            const float remDist = toTarget.Length();
            const float outwardGap = JPH::Vec3(cur - surfacePos).Dot(surfaceNormal) - p.partClearance;
            const float forwardGap = surfaceDist - p.partClearance;
            const float wallGap = std::min(forwardGap, std::max(0.f, outwardGap));
            const float forwardSpeed = pinned->GetLinearVelocity().Dot(pinDir);

            if (mWallPinCarry.age >= 0.04f && wallGap <= 16.f && forwardSpeed < 45.f)
                ++mWallPinCarry.stallTicks;
            else
                mWallPinCarry.stallTicks = 0;

            const bool flushArrived = outwardGap <= 2.0f || forwardGap <= 2.0f || toTarget.Dot(pinDir) <= 0.f;
            const bool blockedArrived = (hasLiveSurface && wallGap <= 12.f && mWallPinCarry.stallTicks >= 2)
                || (wallGap <= 16.f && mWallPinCarry.stallTicks >= 4);

            // The original plane can outlive an opening door or a moved crate.
            if (hasLiveSurface && (flushArrived || blockedArrived))
            {
                mWallPinCarry.status = WallPinCarryStatus::Arrived;
                mWallPinCarry.arrivedWallPos = surfacePos;
                mWallPinCarry.arrivedWallNormal = surfaceNormal;
                mWallPinCarry.arrivedSurfaceId = surfaceId;
                pinned->SetLinearVelocityClamped(JPH::Vec3::sZero());
                pinned->SetAngularVelocityClamped(pinned->GetAngularVelocity() * 0.2f);
                return;
            }

            if (mWallPinCarry.age >= p.maxTime)
            {
                mWallPinCarry.status = WallPinCarryStatus::Failed;
                return;
            }

            // Guided carry ("дотягивание"): drive the impaled part cleanly toward the wall,
            // braking proportionally over the final ~20u so it seats flush without penetrating.
            // Connected limbs receive light carry assist only in open air (far from the wall)
            // so they coast naturally around sloped walls/columns on arrival.
            const JPH::Vec3 dir = remDist > 1e-4f ? (toTarget / remDist) : pinDir;
            const float maxCarrySpeed = std::max(90.f, p.carrySpeed);
            const float approachSpeed
                = std::clamp(std::max(0.f, wallGap) / std::max(dt * 1.35f, 0.022f), 90.f, maxCarrySpeed);
            const JPH::Vec3 desiredVel = dir * approachSpeed - mWorld->GetGravity() * dt;
            const float steer = std::clamp(dt * 28.f, 0.f, 1.f);
            const JPH::Vec3 curVel = pinned->GetLinearVelocity();
            const JPH::Vec3 nextVel = curVel + (desiredVel - curVel) * steer;
            const unsigned frag = fragmentIndex(p.part);
            activate(pinned);
            pinned->SetLinearVelocityClamped(nextVel);
            pinned->SetAngularVelocityClamped(pinned->GetAngularVelocity() * std::exp(-dt * 14.f));

            const float limbCarryWeight = std::clamp((wallGap - 24.f) / 28.f, 0.f, 0.65f);
            const float antiGravScale = 0.45f + 0.45f * (limbCarryWeight / 0.65f);
            const JPH::Vec3 antiGravity = -mWorld->GetGravity() * (dt * antiGravScale);
            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                if (i == p.part || fragmentIndex(i) != frag)
                    continue;
                auto* b = mBodies[i];
                if (!b || !b->IsDynamic() || !b->IsInBroadPhase())
                    continue;
                activate(b);
                JPH::Vec3 v = b->GetLinearVelocity() + antiGravity;
                if (limbCarryWeight > 0.01f)
                {
                    const JPH::Vec3 limbTarget = dir * (approachSpeed * limbCarryWeight);
                    v += (limbTarget - v) * std::clamp(dt * 8.f, 0.f, 0.35f);
                }
                b->SetLinearVelocityClamped(v);
            }
        }

        void inherit(const RagdollStepAction& previous, RagdollEnhancement::ConeTwist* removed,
            JPH::PhysicsSystem* world = nullptr) override
        {
            // Called exclusively inside the scheduler's detach transaction.
            const auto& old = static_cast<const RagdollController&>(previous);
            mFilter = old.mFilter;
            mWorld = world;
            mBodies = old.mBodies; mConfig = old.mConfig; mGeneration = old.mGeneration;
            mCreature = old.mCreature;
            mWaterBodies = old.mWaterBodies;
            mShapes = old.mShapes; // Part owns both shapes across the head-cut controller handoff.
            mSerial = old.mSerial; mSeen = old.mSeen; mSeenCursor = old.mSeenCursor;
            mImpactCount = old.mImpactCount; mDuplicateCount = old.mDuplicateCount;
            mInvalidCount = old.mInvalidCount; mImpactCapHits = old.mImpactCapHits;
            mMotorLimitHits = old.mMotorLimitHits;
            mLastImpulse = old.mLastImpulse; mLastPrimaryAngularImpulse = old.mLastPrimaryAngularImpulse;
            mLastProceduralH = old.mLastProceduralH; mLastImpactScale = old.mLastImpactScale;
            mSimulatedAge = old.mSimulatedAge;
            mHasSettled = old.mHasSettled;
            mWallPinned = old.mWallPinned;
            mWallPinPart = old.mWallPinPart;
            mWallPinCarry = {};
            mFragmentKickCount = old.mFragmentKickCount;
            mMeleeCorpseHitCount = old.mMeleeCorpseHitCount;
            mThrownCorpseHitCount = old.mThrownCorpseHitCount;
            // Fresh dismemberment (live or corpse cut) must clear latched sleep timers so
            // newly detached heads/torsos/limbs and the recoiling stump simulate cleanly.
            clearFootWake();
            mDiscreteQuality.fill(false);
            if (world)
            {
                auto& iface = world->GetBodyInterfaceNoLock();
                for (auto* body : mBodies)
                    if (body->IsDynamic())
                        iface.SetMotionQuality(body->GetID(), JPH::EMotionQuality::LinearCast);
            }
            mPendingCheckAccum = float(0.05);
            mLastKickMass = old.mLastKickMass; mLastKickLocalSpeed = old.mLastKickLocalSpeed;
            mLastKickVelocity = old.mLastKickVelocity; mLastKickPoint = old.mLastKickPoint;
            mLastKickPart = old.mLastKickPart;
            mKickPositionOverrides = old.mKickPositionOverrides;
            mFirstActiveStep = old.mFirstActiveStep;
            mAnatomy = old.mAnatomy;
            mDirtyContacts = old.mDirtyContacts;
            mMaxSoftTorque = old.mMaxSoftTorque; mMaxToneTorque = old.mMaxToneTorque;
            mMaxAddedAngularSpeed = old.mMaxAddedAngularSpeed;
            for (const auto& link : old.mLinks)
                if (link.joint != removed && std::find(mRemovedConstraints.begin(), mRemovedConstraints.end(),
                        link.joint) == mRemovedConstraints.end()) mLinks.push_back(link);
            mRemovedConstraints.clear();
            // The surviving links/shapes keep their joint frames, inertia
            // and anatomical exclusions across the locked handoff.
            mConfigured = old.mConfigured;
            mCurrentSelfPenetration = old.mCurrentSelfPenetration;
            mMaxSelfPenetration = old.mMaxSelfPenetration;
            for (const auto& pair : old.mCollisionPairs)
                if (sameFragment(pair.first, pair.second)) mCollisionPairs.push_back(pair);
            for (const auto& pair : old.mPendingCollisionPairs)
                if (sameFragment(pair.first, pair.second)) mPendingCollisionPairs.push_back(pair);

            // Once the joint is gone, Jolt must be able to separate even
            // touching pieces. Waiting for an air gap lets them fall asleep
            // inside one another, especially when reloading a split torso.
            if (!mFilter && !mBodies.empty())
            {
                mFilter = new JPH::GroupFilterTable(static_cast<unsigned>(mBodies.size()));
                const auto group = mBodies.front()->GetID().GetIndexAndSequenceNumber();
                for (std::size_t i = 0; i < mBodies.size(); ++i)
                    mBodies[i]->SetCollisionGroup(JPH::CollisionGroup(mFilter, group, i));
            }
            mFragmentCollisionPairsEnabled = 0;
            mHeadCollisionPairsEnabled = 0;
            for (std::size_t a = 0; a < mBodies.size(); ++a)
                for (std::size_t b = a + 1; b < mBodies.size(); ++b)
                    if (!sameFragment(a, b))
                    {
                        allowCollision(mBodies[a], mBodies[b], true);
                        ++mFragmentCollisionPairsEnabled;
                        if (fragmentIndex(a) == 6 || fragmentIndex(b) == 6)
                            ++mHeadCollisionPairsEnabled;
                    }
            flushCollisionFilters(world);
        }

        void applyWater(float dt)
        {
            if (!mConfig.waterEnabled) return;
            for (const auto& [body, density] : mWaterBodies)
                if (body->IsInBroadPhase())
                    applyWaterForces(*body, mConfig.waterHeight, density, mWorld->GetGravity(), dt);
        }

        void afterStep(JPH::PhysicsSystem* world, float dt) override
        {
            for (const auto& [part, steps] : mKickPositionOverrides)
                mBodies[part]->GetMotionProperties()->SetNumPositionStepsOverride(steps);
            mKickPositionOverrides.clear();

            unsigned active = 0;
            std::array<float, 7> peakVel{};
            std::array<float, 7> minVelZ{};
            minVelZ.fill(0.f);
            std::array<bool, 7> fragInWater{};
            std::array<float, 7> fragMaxTopZ{};
            std::array<float, 7> fragMaxVelZ{};
            std::array<float, 7> fragMass{};
            std::array<float, 7> fragDisplaced{};
            if (mConfig.waterEnabled)
            {
                fragMaxTopZ.fill(-std::numeric_limits<float>::max());
                fragMaxVelZ.fill(-std::numeric_limits<float>::max());
            }
            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                const auto* body = mBodies[i];
                if (body->IsActive() && body->IsDynamic())
                {
                    const unsigned f = fragmentIndex(i);
                    active |= 1u << f;
                    if (f < peakVel.size())
                    {
                        const auto lv = body->GetLinearVelocity();
                        const float av = body->GetAngularVelocity().Length();
                        // Cap lever arm so giant wings/tails at tiny spin still settle cleanly.
                        const float extent = std::min(body->GetShape()->GetLocalBounds().GetExtent().Length(), 20.f);
                        peakVel[f] = std::max(peakVel[f], lv.Length() + av * extent);
                        minVelZ[f] = std::min(minVelZ[f], lv.GetZ());
                        if (mConfig.waterEnabled)
                        {
                            const auto bounds = body->GetWorldSpaceBounds();
                            if (bounds.mMin.GetZ() < mConfig.waterHeight)
                            {
                                fragInWater[f] = true;
                                fragMaxTopZ[f] = std::max(fragMaxTopZ[f], bounds.mMax.GetZ());
                                fragMaxVelZ[f] = std::max(fragMaxVelZ[f], lv.GetZ());
                                const float invM = body->GetMotionProperties()->GetInverseMass();
                                const float mass = invM > 0.f ? 1.f / invM : 1.f;
                                const float density = (i < mWaterBodies.size() && mWaterBodies[i].first == body
                                                          && mWaterBodies[i].second > 0.f)
                                    ? mWaterBodies[i].second
                                    : 1.f;
                                fragMass[f] += mass;
                                fragDisplaced[f] += mass / density;
                            }
                        }
                    }
                }
            }
            const bool carryingWallPin = mWallPinCarry.status == WallPinCarryStatus::Carrying
                || mWallPinCarry.status == WallPinCarryStatus::Arrived;
            for (unsigned i = 0; i < mFootWoken.size(); ++i)
            {
                if (!(active & (1u << i)))
                {
                    mFootWoken[i] = false;
                    mCalmTime[i] = 0.f;
                    mFragActiveAge[i] = 0.f;
                    continue;
                }
                mFragActiveAge[i] += dt;
                if (mFootWoken[i] && mFragActiveAge[i] >= 0.45f && peakVel[i] < 12.f && minVelZ[i] > -20.f)
                    mFootWoken[i] = false;
                if (fragInWater[i])
                {
                    if (peakVel[i] > 55.f)
                    {
                        mCalmTime[i] = 0.f;
                        mFragActiveAge[i] = 0.f;
                        if (peakVel[i] > 80.f)
                            setFragmentMotionQuality(i, JPH::EMotionQuality::LinearCast);
                    }
                    const float buoyancy = fragMass[i] > 0.f ? fragDisplaced[i] / fragMass[i] : 1.f;
                    const bool rising = buoyancy > 1.01f && fragMaxTopZ[i] < mConfig.waterHeight - 0.5f
                        && fragMaxVelZ[i] > 2.f;
                    const bool sinking = buoyancy < 0.99f && minVelZ[i] < -4.f;
                    if (rising || sinking)
                    {
                        mCalmTime[i] = 0.f;
                    }
                    else
                    {
                        const float waterCalmLimit = mFragActiveAge[i] >= 6.0f ? 14.f
                            : (mFragActiveAge[i] >= 4.0f ? 10.f : 7.5f);
                        if (!carryingWallPin && mFragActiveAge[i] >= 2.0f && mSimulatedAge >= 1.5
                            && peakVel[i] < waterCalmLimit && minVelZ[i] > -12.f && !mFootWoken[i])
                        {
                            mCalmTime[i] += dt;
                            if (mCalmTime[i] >= .75f)
                                setFragmentMotionQuality(i, JPH::EMotionQuality::Discrete);
                        }
                        else if (peakVel[i] > waterCalmLimit + 4.f || minVelZ[i] <= -12.f)
                        {
                            mCalmTime[i] = 0.f;
                        }
                    }
                }
                else
                {
                    const float calmLimit = mActiveAge >= 3.0f ? 20.f : 12.f;
                    if (!carryingWallPin && mSimulatedAge >= .5 && peakVel[i] < calmLimit && minVelZ[i] > -25.f
                        && !mFootWoken[i])
                    {
                        mCalmTime[i] += dt;
                        if (mCalmTime[i] >= .35f)
                            setFragmentMotionQuality(i, JPH::EMotionQuality::Discrete);
                    }
                    else if (peakVel[i] > calmLimit + 6.f || minVelZ[i] <= -25.f)
                    {
                        mCalmTime[i] = 0.f;
                        if (peakVel[i] > 80.f)
                            setFragmentMotionQuality(i, JPH::EMotionQuality::LinearCast);
                    }
                }
            }
            if (active && dt > 0.f)
            {
                const float linDecay = std::exp(-8.f * dt);
                const float angDecay = std::exp(-12.f * dt);
                const float pinAngDecay = std::exp(-10.f * dt);
                const float waterLinDecay = std::exp(-3.f * dt);
                const float waterAngDecay = std::exp(-4.5f * dt);
                for (std::size_t i = 0; i < mBodies.size(); ++i)
                {
                    auto* body = mBodies[i];
                    if (!body->IsActive() || !body->IsDynamic())
                        continue;
                    const unsigned f = fragmentIndex(i);
                    auto* mp = body->GetMotionProperties();
                    if (f < fragInWater.size() && fragInWater[f])
                    {
                        if (mCalmTime[f] >= .75f)
                        {
                            if (mCalmTime[f] >= 1.5f && peakVel[f] < 4.5f)
                            {
                                mp->SetLinearVelocity(JPH::Vec3::sZero());
                                mp->SetAngularVelocity(JPH::Vec3::sZero());
                            }
                            else
                            {
                                mp->SetLinearVelocity(mp->GetLinearVelocity() * waterLinDecay);
                                mp->SetAngularVelocity(mp->GetAngularVelocity() * waterAngDecay);
                            }
                        }
                        else if (mFragActiveAge[f] >= 5.0f && mp->GetLinearVelocity().LengthSq() < 36.f
                            && mp->GetAngularVelocity().LengthSq() > .25f)
                        {
                            mp->SetAngularVelocity(mp->GetAngularVelocity() * waterAngDecay);
                        }
                    }
                    else if (f < mCalmTime.size() && mCalmTime[f] >= .35f)
                    {
                        if (mCalmTime[f] >= .75f && peakVel[f] < 6.f)
                        {
                            mp->SetLinearVelocity(JPH::Vec3::sZero());
                            mp->SetAngularVelocity(JPH::Vec3::sZero());
                        }
                        else
                        {
                            mp->SetLinearVelocity(mp->GetLinearVelocity() * linDecay);
                            mp->SetAngularVelocity(mp->GetAngularVelocity() * angDecay);
                        }
                    }
                    else if (mActiveAge >= 2.0f && mp->GetLinearVelocity().LengthSq() < 64.f
                        && mp->GetAngularVelocity().LengthSq() > .25f)
                    {
                        // A limb pinned inside a dense corpse stack can rattle in place
                        // with negligible COM translation. Damp its residual spin so the
                        // island can converge and sleep cleanly.
                        mp->SetAngularVelocity(mp->GetAngularVelocity() * pinAngDecay);
                    }
                }
            }
            if (active && mConfig.enabled && dt > 0.f)
                for (const auto& link : mLinks)
                {
                    const auto& joint = *link.joint->constraint();
                    if (!joint.GetEnabled() || !joint.IsActive())
                        continue;
                    const auto torque = joint.GetTotalLambdaMotor().Abs() / dt;
                    const auto record = [&](RagdollJointControl::Drive drive, float value, float limit) {
                        if (drive == RagdollJointControl::Drive::Off)
                            return;
                        auto& peak = drive == RagdollJointControl::Drive::Soft ? mMaxSoftTorque : mMaxToneTorque;
                        peak = std::max(peak, value);
                        if (limit > 0.f && value >= limit * .999f)
                            ++mMotorLimitHits;
                    };
                    record(link.swingDrive, std::max(torque.GetY(), torque.GetZ()), joint.GetSwingMotorSettings().mMaxTorqueLimit);
                    record(link.twistDrive, torque.GetX(), joint.GetTwistMotorSettings().mMaxTorqueLimit);
                }
            if (!active)
                return;
            mPendingCheckAccum += dt;
            const bool runPendingChecks = mPendingCheckAccum >= float(0.04);
            if (runPendingChecks)
                mPendingCheckAccum = float(0);
            if (mConfig.enabled && runPendingChecks && !mPendingCollisionPairs.empty())
                armContacts(.15f);
            flushCollisionFilters(world);
        }

        std::map<std::string, double> snapshot() const override
        {
            unsigned active = 0;
            for (auto* body : mBodies) active += body->IsActive();
            float liveSelfPen = 0.f;
            float pendingSelfPen = 0.f;
            if (mConfig.enabled && mConfig.selfCollision)
            {
                liveSelfPen = 0;
                for (auto [a, b] : mCollisionPairs)
                    if (!aabbClear(mBodies[a], mBodies[b], float(0)))
                        liveSelfPen = std::max(liveSelfPen, -separation(mBodies[a], mBodies[b]));
                for (auto [a, b] : mPendingCollisionPairs)
                    if (!aabbClear(mBodies[a], mBodies[b], float(0)))
                        pendingSelfPen = std::max(pendingSelfPen, -separation(mBodies[a], mBodies[b]));
            }
            float fragmentPenetration = 0, waistPenetration = 0, headPenetration = 0;
            if (mTorsoDetached || mDetachedHead || mSeveredLimbsMask)
                for (std::size_t a = 0; a < mBodies.size(); ++a)
                    for (std::size_t b = a + 1; b < mBodies.size(); ++b)
                    {
                        const unsigned fa = fragmentIndex(a), fb = fragmentIndex(b);
                        if (fa == fb || aabbClear(mBodies[a], mBodies[b], 0.f))
                            continue;
                        const float depth = -separation(mBodies[a], mBodies[b]);
                        fragmentPenetration = std::max(fragmentPenetration, depth);
                        if (fa == 6 || fb == 6)
                            headPenetration = std::max(headPenetration, depth);
                        if ((fa == 0 && fb == 5) || (fa == 5 && fb == 0))
                            waistPenetration = std::max(waistPenetration, depth);
                    }
            const float combinedPenetration = std::max(pendingSelfPen, liveSelfPen);
            const float reportedMaxSelfPen = std::max(mMaxSelfPenetration, combinedPenetration);
            std::map<std::string, double> result{ {"enabled", mConfig.enabled}, {"softStops", mConfig.enabled && mConfig.softStops},
                {"neutralPose", mConfig.enabled && mConfig.neutralPose}, {"limbResponse", mConfig.enabled && mConfig.limbResponse},
                {"selfCollision", mConfig.enabled && mConfig.selfCollision}, {"generation", double(mGeneration)},
                {"impactCount", double(mImpactCount)}, {"duplicateCount", double(mDuplicateCount)},
                {"simulatedAge", mSimulatedAge},
                {"fragmentKickCount", double(mFragmentKickCount)},
                {"meleeCorpseHitCount", double(mMeleeCorpseHitCount)},
                {"thrownCorpseHitCount", double(mThrownCorpseHitCount)}, {"lastKickMass", mLastKickMass},
                {"lastKickPart", double(mLastKickPart)}, {"lastKickLocalSpeed", mLastKickLocalSpeed},
                {"lastKickVelocityX", mLastKickVelocity.GetX()}, {"lastKickVelocityY", mLastKickVelocity.GetY()},
                {"lastKickVelocityZ", mLastKickVelocity.GetZ()}, {"lastKickPointX", mLastKickPoint.GetX()},
                {"lastKickPointY", mLastKickPoint.GetY()}, {"lastKickPointZ", mLastKickPoint.GetZ()},
                {"fragmentCollisionPairsEnabled", mFragmentCollisionPairsEnabled.load(std::memory_order_relaxed)},
                {"fragmentPenetration", fragmentPenetration}, {"waistPenetration", waistPenetration},
                {"headPenetration", headPenetration},
                {"limbsMask", mSeveredLimbsMask},
                {"invalidCount", double(mInvalidCount)}, {"impactCapHits", double(mImpactCapHits)},
                {"motorLimitHits", double(mMotorLimitHits)},
                {"lastImpulseX", mLastImpulse.GetX()}, {"lastImpulseY", mLastImpulse.GetY()},
                {"lastImpulseZ", mLastImpulse.GetZ()}, {"lastImpulseMagnitude", mLastImpulse.Length()},
                {"lastPrimaryAngularImpulseMagnitude", mLastPrimaryAngularImpulse.Length()},
                {"lastProceduralAngularImpulse", mLastProceduralH}, {"lastImpactScale", mLastImpactScale},
                {"activeJoints", double(mLinks.size())}, {"collisionPairs", double(mCollisionPairs.size())},
                {"pendingCollisionPairs", double(mPendingCollisionPairs.size())}, {"maxSoftTorque", mMaxSoftTorque},
                {"maxToneTorque", mMaxToneTorque}, {"maxAddedAngularSpeed", mMaxAddedAngularSpeed},
                {"maxSelfPenetration", reportedMaxSelfPen}, {"selfPenetration", combinedPenetration},
                {"enabledPairPenetration", liveSelfPen}, {"pendingPairPenetration", pendingSelfPen},
                {"initialAngularViolation", mInitialAngularViolation}, {"activeBodies", active},
                {"restoredAngularViolation", mRestoredAngularViolation}, {"restoredJointCorrection", mRestoredJointCorrection} };
            unsigned availableHandProxies = 0, activeHandProxies = 0;
            unsigned availableFootProxies = 0, activeFootProxies = 0;
            for (const auto& shape : mShapes)
            {
                const bool enhanced = shape.body->GetShape() == shape.enhanced;
                const bool foot = shape.kind == RagdollShapeControl::Kind::Foot;
                if (foot) { ++availableFootProxies; activeFootProxies += enhanced; }
                else { ++availableHandProxies; activeHandProxies += enhanced; }
                const std::string prefix = std::string(foot ? "foot" : "hand") + std::to_string(shape.part) + ".";
                result[prefix + "active"] = enhanced;
                result[prefix + "baselineShape"] = shape.body->GetShape() == shape.baseline;
                result[prefix + "sourceVertices"] = shape.surfaceVertices.size();
                result[prefix + "hullVertices"] = shape.hullVertices;
                // Project the frozen activation surface through the latest physical
                // body pose. These are not interpolated render-vertex measurements.
                JPH::Vec3 meshLowest(0, 0, std::numeric_limits<float>::max());
                for (const auto& vertex : shape.surfaceVertices)
                {
                    const JPH::Vec3 world(shape.body->GetWorldTransform() * vertex);
                    if (world.GetZ() < meshLowest.GetZ())
                        meshLowest = world;
                }
                const auto* selected = shape.body->GetShape();
                result[prefix + "physicalMeshLowestX"] = meshLowest.GetX();
                result[prefix + "physicalMeshLowestY"] = meshLowest.GetY();
                result[prefix + "physicalMeshLowestZ"] = meshLowest.GetZ();
                result[prefix + "physicalProxyBottomZ"] = shapeBottom(*selected, shape.body->GetCenterOfMassTransform());
                auto expected = selected->GetMassProperties();
                expected.ScaleToMass(shape.mass);
                const auto error = expected.mInertia.Inversed3x3()
                    - shape.body->GetMotionProperties()->GetLocalSpaceInverseInertiaUnchecked();
                result[prefix + "localInertiaError"] = std::sqrt(error.GetAxisX().LengthSq()
                    + error.GetAxisY().LengthSq() + error.GetAxisZ().LengthSq());
            }
            result["availableHandProxies"] = availableHandProxies;
            result["activeHandProxies"] = activeHandProxies;
            result["availableFootProxies"] = availableFootProxies;
            result["activeFootProxies"] = activeFootProxies;
            float maxViolation = 0.f;
            for (const auto& link : mLinks)
            {
                const std::string prefix = "joint" + std::to_string(link.child) + ".";
                const auto current = link.joint->relativeRotation();
                maxViolation = std::max(maxViolation, link.joint->limitViolation(current));
                const auto rotation = RagdollEnhancement::rotationVector(current);
                const auto neutral = RagdollEnhancement::rotationVector(link.neutral);
                const auto frame = link.joint->parent().GetCenterOfMassTransform() * link.joint->parentFrame();
                result[prefix + "rotationX"] = rotation.GetX();
                result[prefix + "rotationY"] = rotation.GetY();
                result[prefix + "rotationZ"] = rotation.GetZ();
                result[prefix + "neutralX"] = neutral.GetX();
                result[prefix + "neutralY"] = neutral.GetY();
                result[prefix + "neutralZ"] = neutral.GetZ();
                result[prefix + "neutralError"] = RagdollEnhancement::rotationVector(link.neutral * current.Conjugated()).Length();
                result[prefix + "hardSwing1"] = link.joint->spans().GetX();
                result[prefix + "hardSwing2"] = link.joint->spans().GetY();
                result[prefix + "hardTwist"] = link.joint->spans().GetZ();
                result[prefix + "softWidth"] = mConfig.enabled && mConfig.softStops ? link.softWidth : 0;
                for (int axis = 0; axis < 3; ++axis)
                    result[prefix + "allowedAxis" + std::to_string(axis)] =
                        link.joint->allowedTorqueWorld(frame.GetColumn3(axis)).LengthSq() > float(.5);
            }
            result["maxAngularViolation"] = maxViolation;
            return result;
        }

        float simulatedAge() const override { return mSimulatedAge; }

        bool collisionCandidate(std::size_t a, std::size_t b) const
        {
            if (mCreature)
                return mAnatomy && mAnatomy->IsCollisionEnabled(a, b);
            if (a >= 11 || b >= 11) return false;
            // Keep overlapping proximal shoulder/hip proxies excluded. Explicit
            // head/chest contact is necessary even though they share a joint.
            if (a == 2 || b == 2) return true;
            if ((a <= 1 && (b == 4 || b == 6 || b == 8 || b == 10))) return true;
            if ((a == 3 || a == 4) && (b == 5 || b == 6 || b >= 7)) return true;
            if ((a == 5 || a == 6) && b >= 7) return true;
            return (a == 7 || a == 8) && (b == 9 || b == 10);
        }
    };
}
#endif
