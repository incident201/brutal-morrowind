#ifndef OPENMW_MWPHYSICS_RAGDOLLCONTROL_H
#define OPENMW_MWPHYSICS_RAGDOLLCONTROL_H

#include "ragdollstep.hpp"
#include "ragdollkick.hpp"
#include "ragdollenhancement.hpp"
#include "limbsevering.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>

namespace MWPhysics
{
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
            RagdollEnhancement::setLimits(cushion, joint->spans(), softWidth);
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
            motor.SetSwingMotorState(swingDrive == Drive::Off ? JPH::EMotorState::Off : JPH::EMotorState::PositionAndVelocity);
            motor.SetTwistMotorState(twistDrive == Drive::Off ? JPH::EMotorState::Off : JPH::EMotorState::PositionAndVelocity);
            if (swingDrive != Drive::Off || twistDrive != Drive::Off)
                motor.SetTargetOrientationCS(clamped ? swing * twist : neutral);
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
        JPH::Ref<JPH::GroupFilterTable> mFilter;
        JPH::PhysicsSystem* mWorld = nullptr;
        std::vector<JPH::Body*> mBodies;
        std::vector<RagdollJointControl> mLinks;
        std::vector<RagdollShapeControl> mShapes;
        std::vector<std::pair<JPH::Body*, float>> mWaterBodies; // body, density relative to water
        JPH::Body* mDetachedHead = nullptr;
        std::vector<std::pair<JPH::Body*, JPH::Body*>> mHeadCollisionPending;
        std::atomic<unsigned int> mHeadCollisionPairsEnabled{ 0 };
        bool mTorsoDetached = false;
        bool mCreature = false;
        unsigned mSeveredLimbsMask = 0;
        std::vector<unsigned> mPartFragment;
        // Populated only before the locked controller handoff, cleared by inherit.
        std::vector<RagdollEnhancement::ConeTwist*> mRemovedConstraints;
        std::vector<std::pair<std::size_t, std::size_t>> mFragmentCollisionPending;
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
        std::uint64_t mFootNudgeCount = 0;
        std::uint64_t mSlideCorpseHitCount = 0;
        std::uint64_t mMeleeCorpseHitCount = 0;
        std::uint64_t mThrownCorpseHitCount = 0;
        std::array<bool, 7> mFootWoken{};
        float mPendingCheckAccum = float(0.05);
        float mLastKickMass = 0, mLastKickLocalSpeed = 0;
        JPH::Vec3 mLastKickVelocity{ 0, 0, 0 }, mLastKickPoint{ 0, 0, 0 };
        std::size_t mLastKickPart = 0;
        float mMaxSoftTorque = 0, mMaxToneTorque = 0, mMaxAddedAngularSpeed = 0;
        float mMaxSelfPenetration = 0, mCurrentSelfPenetration = 0;
        float mInitialAngularViolation = 0;
        std::array<std::uint64_t, 64> mSeen{};
        std::size_t mSeenCursor = 0;
        bool mConfigured = false;
        bool mCollisionFiltersDirty = false;
        std::vector<std::pair<std::size_t, std::size_t>> mCollisionPairs, mPendingCollisionPairs;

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

        void activate(JPH::Body* body) const
        {
            if (body->IsDynamic() && !body->IsActive())
                mWorld->GetBodyInterface().ActivateBody(body->GetID());
        }

        void allowCollision(const JPH::Body* a, const JPH::Body* b, bool enabled)
        {
            const auto i = a->GetCollisionGroup().GetSubGroupID();
            const auto j = b->GetCollisionGroup().GetSubGroupID();
            if (mFilter->IsCollisionEnabled(i, j) == enabled)
                return;
            if (enabled)
                mFilter->EnableCollision(i, j);
            else
                mFilter->DisableCollision(i, j);
            mCollisionFiltersDirty = true;
        }

        void flushCollisionFilters(JPH::PhysicsSystem* world)
        {
            if (!world || !mCollisionFiltersDirty)
                return;
            for (const auto* body : mBodies)
                world->GetBodyInterface().InvalidateContactCache(body->GetID());
            mCollisionFiltersDirty = false;
        }

        static bool aabbClear(const JPH::Body* a, const JPH::Body* b, float pad)
        {
            auto bounds = a->GetWorldSpaceBounds();
            bounds.ExpandBy(JPH::Vec3::sReplicate(pad));
            return !bounds.Overlaps(b->GetWorldSpaceBounds());
        }

        void setFragmentFootWake(unsigned frag, bool footWake)
        {
            if (frag >= mFootWoken.size())
                return;
            mFootWoken[frag] = footWake;
        }

        void clearFootWake()
        {
            mFootWoken.fill(false);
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
            const bool shapesChanged = !mConfigured || config.enabled != mConfig.enabled;
            const bool changed = !mConfigured || config.enabled != mConfig.enabled
                || config.softStops != mConfig.softStops || config.selfCollision != mConfig.selfCollision;
            const bool wake = !mConfigured || changed || config.neutralPose != mConfig.neutralPose
                || config.limbResponse != mConfig.limbResponse || config.softStrength != mConfig.softStrength
                || config.toneStrength != mConfig.toneStrength || config.impactStrength != mConfig.impactStrength
                || config.waterEnabled != mConfig.waterEnabled || config.waterHeight != mConfig.waterHeight;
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
                    auto* selected = config.enabled ? shape.enhanced : shape.baseline;
                    if (shape.body->GetShape() == selected)
                        continue;
                    world->GetBodyInterface().SetShape(shape.body->GetID(), selected, false,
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
                if (config.enabled && link.joint->limitViolation(link.neutral) > float(1e-3))
                    throw std::runtime_error("Ragdoll neutral target is outside its anatomical joint limits");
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
                    if (!sameFragment(a, b)) continue; // Independently rearmed after physical clearance.
                    allowCollision(mBodies[a], mBodies[b], false);
                    if (!config.enabled || !config.selfCollision || !collisionCandidate(a, b)) continue;
                    // Start contacts only from non-overlapping proxies. Already-folded
                    // animation poses are handled by anatomical limits, not ejection.
                    if (separation(mBodies[a], mBodies[b]) >= float(-.15))
                    {
                        allowCollision(mBodies[a], mBodies[b], true);
                        mCollisionPairs.emplace_back(a, b);
                    }
                    else mPendingCollisionPairs.emplace_back(a, b);
                }
            mConfigured = true;
            clearFootWake();
            mPendingCheckAccum = float(0.05);
            flushCollisionFilters(world);
            // A deliberate toggle can wake an island once; error at rest never does.
            for (auto* body : mBodies) activate(body);
        }

        bool isCreature() const override { return mCreature; }
        bool needsFastSubsteps() const override
        {
            return std::any_of(mBodies.begin(), mBodies.end(),
                [](const auto* body) { return body->IsActive() && body->IsDynamic(); });
        }

        void beforeStep(float dt) override
        {
            if (!std::isfinite(dt) || dt <= 0) { ++mInvalidCount; return; }
            // The physical clock also advances with the enhancement disabled or
            // asleep. Render updates and configuration changes do not advance it.
            mSimulatedAge += dt;
            if (std::none_of(mBodies.begin(), mBodies.end(), [](const auto* body) { return body->IsActive(); }))
                return;
            applyWater(dt);
            if (!mConfig.enabled) return;
            for (auto& link : mLinks)
            {
                const auto& a = *mBodies[link.parent];
                const auto& b = *mBodies[link.child];
                if ((!a.IsActive() && !b.IsActive()) || !link.joint->constraint()->GetEnabled())
                    continue;
                const auto frag = fragmentIndex(link.child);
                link.drive(mCreature, frag < mFootWoken.size() && mFootWoken[frag],
                    mConfig.softStops ? mConfig.softStrength : 0.f, mConfig.neutralPose ? mConfig.toneStrength : 0.f);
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
            if (part >= mBodies.size() || !id) { ++mInvalidCount; return false; }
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
            plan->apply(mWorld->GetBodyInterface());
            setFragmentFootWake(fragmentIndex(part), false);
            mLastPrimaryAngularImpulse = plan->pointAngularImpulse;
            mLastKickMass = plan->mass;
            mLastKickLocalSpeed = plan->totalImpulse.Length() * inverseMass(*mBodies[part]);
            mLastKickVelocity = velocity; mLastKickPoint = point; mLastKickPart = part;
            ++mFragmentKickCount;
            return true;
        }

        unsigned footNudge(const RagdollFootContact& contact) override
        {
            if (mBodies.empty() || !RagdollEnhancement::finite(contact.position)
                || !RagdollEnhancement::finite(contact.velocity)
                || !std::isfinite(contact.radius) || contact.radius <= 0
                || !std::isfinite(contact.zMin) || !std::isfinite(contact.zMax)
                || contact.zMax < contact.zMin)
                return 0;
            const float speedXY = std::sqrt(contact.velocity.GetX() * contact.velocity.GetX()
                + contact.velocity.GetY() * contact.velocity.GetY());
            if (!std::isfinite(speedXY) || speedXY < float(40))
                return 0;
            const JPH::Vec3 moveDir(contact.velocity.GetX() / speedXY, contact.velocity.GetY() / speedXY, 0);
            const float radiusSq = contact.radius * contact.radius;
            const JPH::Vec3 footRef(contact.position.GetX(), contact.position.GetY(), contact.position.GetZ() + float(10));
            const float footHalfHeight = std::max(float(0.5) * (contact.zMax - contact.zMin), float(0.01));
            const float footMidZ = float(0.5) * (contact.zMin + contact.zMax);
            JPH::CylinderShape footShape(footHalfHeight, contact.radius,
                std::min({ .02f, .25f * footHalfHeight, .25f * contact.radius }));
            footShape.SetEmbedded();
            const auto footTransform = JPH::RMat44::sRotationTranslation(JPH::Quat::sRotation(
                JPH::Vec3::sAxisX(), .5f * JPH::JPH_PI), JPH::RVec3(contact.position.GetX(), contact.position.GetY(), footMidZ));

            struct TouchedPart
            {
                std::size_t part = 0;
                float distSq = std::numeric_limits<float>::max();
                float depth = 0;
                JPH::Vec3 hitPoint{ 0, 0, 0 };
                JPH::Vec3 outwardNormal{ 0, 0, 0 };
            };
            std::array<TouchedPart, 7> best{};
            std::array<std::vector<TouchedPart>, 7> touchedParts{};
            unsigned touchedMask = 0;

            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                auto* body = mBodies[i];
                if (!body || !body->IsInBroadPhase() || !body->IsDynamic()
                    || !std::isfinite(inverseMass(*body)) || inverseMass(*body) <= 0)
                    continue;
                const unsigned frag = fragmentIndex(i);
                if (contact.ignoredFragmentMask & (1u << frag))
                    continue;
                const auto& bMin = body->GetWorldSpaceBounds().mMin;
                const auto& bMax = body->GetWorldSpaceBounds().mMax;
                if (bMax.GetZ() < contact.zMin || bMin.GetZ() > contact.zMax)
                    continue;
                const float cx = std::clamp(contact.position.GetX(), bMin.GetX(), bMax.GetX());
                const float cy = std::clamp(contact.position.GetY(), bMin.GetY(), bMax.GetY());
                const float dx = cx - contact.position.GetX();
                const float dy = cy - contact.position.GetY();
                if (dx * dx + dy * dy > radiusSq)
                    continue;

                // Do not pull a resting part backward into the actor's heels after stepping past it.
                const JPH::Vec3 bodyOrigin = centerOfMass(*body);
                const JPH::Vec3 toBodyXY(bodyOrigin.GetX() - contact.position.GetX(), bodyOrigin.GetY() - contact.position.GetY(), 0);
                const float toBodyLenSq = toBodyXY.LengthSq();
                if (toBodyLenSq > radiusSq * float(0.36))
                {
                    const float approach = moveDir.Dot(toBodyXY) / std::sqrt(toBodyLenSq);
                    if (approach < float(-0.35))
                        continue;
                }

                // Resolve against the actual convex pieces, including feet
                // and compound creature limbs at the edge of the cylinder.
                JPH::ClosestHitCollisionCollector<JPH::CollideShapeCollector> hits;
                body->GetTransformedShape().CollideShape(&footShape, JPH::Vec3::sReplicate(1), footTransform,
                    {}, footTransform.GetTranslation(), hits);
                if (!hits.HadHit() || hits.mHit.mPenetrationDepth < 0.f)
                    continue;
                const auto hitPoint = JPH::Vec3(footTransform.GetTranslation()) + hits.mHit.mContactPointOn2;
                const auto outwardNormal = hits.mHit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
                const auto penDepth = hits.mHit.mPenetrationDepth;

                const float distSq = (hitPoint - footRef).LengthSq();
                const TouchedPart tp{ i, distSq, penDepth, hitPoint, outwardNormal };
                touchedParts[frag].push_back(tp);
                if (!(touchedMask & (1u << frag)) || penDepth > best[frag].depth + float(0.5)
                    || (std::abs(penDepth - best[frag].depth) <= float(0.5) && distSq < best[frag].distSq))
                {
                    best[frag] = tp;
                    touchedMask |= (1u << frag);
                }
            }

            if (!touchedMask)
                return 0;

            unsigned nudgedMask = 0;
            const float localTargetXY = contact.sliding
                ? std::clamp(speedXY * float(1.30), float(200), float(380))
                : std::min(speedXY * float(0.45), float(90));
            const float carryTargetXY = contact.sliding
                ? std::clamp(speedXY * float(0.68), float(130), float(260))
                : std::min(speedXY * float(0.14), float(32));
            for (unsigned frag = 0; frag < 7; ++frag)
            {
                if (!(touchedMask & (1u << frag)))
                    continue;
                const auto& cand = best[frag];
                auto* hit = mBodies[cand.part];
                const JPH::Vec3 bodyPos = centerOfMass(*hit);
                JPH::Vec3 awayXY(bodyPos.GetX() - contact.position.GetX(), bodyPos.GetY() - contact.position.GetY(), 0);
                const float awayLenSq = awayXY.LengthSq();
                if (awayLenSq > float(1e-4))
                    awayXY /= std::sqrt(awayLenSq);
                else
                    awayXY = moveDir;

                // Use the true GJK/EPA outward horizontal normal when available so the corpse
                // clears the walking actor's capsule cleanly instead of being walked through.
                JPH::Vec3 normalXY(cand.outwardNormal.GetX(), cand.outwardNormal.GetY(), 0);
                if (normalXY.LengthSq() > float(1e-4))
                {
                    normalXY = normalXY.Normalized();
                    if (normalXY.Dot(awayXY) < float(0))
                        normalXY = -normalXY;
                }
                else
                    normalXY = awayXY;

                // For large creature corpses, combine the true capsule-outward normal with a
                // lateral deflection out of the walking NPC's lane so the corpse visibly parts
                // around the passer-by without blocking narrow corridors.
                JPH::Vec3 lateralDir = (normalXY * float(0.65) + awayXY * float(0.35));
                if (lateralDir.LengthSq() > float(1e-4))
                    lateralDir = lateralDir.Normalized();
                else
                    lateralDir = awayXY;
                if (mCreature && !contact.sliding)
                {
                    const JPH::Vec3 side(-moveDir.GetY(), moveDir.GetX(), 0);
                    const float sideSign = lateralDir.Dot(side) >= float(0) ? float(1) : float(-1);
                    lateralDir = (lateralDir * float(0.60) + side * (sideSign * float(0.40))).Normalized();
                }

                JPH::Vec3 pushDir = contact.sliding
                    ? (moveDir * float(0.82) + awayXY * float(0.18))
                    : (mCreature
                        ? (moveDir * float(0.35) + lateralDir * float(0.65))
                        : (moveDir * float(0.65) + awayXY * float(0.35)));
                const float pushLenSq = pushDir.LengthSq();
                if (pushLenSq > float(1e-4))
                    pushDir /= std::sqrt(pushLenSq);
                else
                    pushDir = moveDir;

                std::vector<JPH::Body*> fragmentBodies;
                fragmentBodies.reserve(mBodies.size());
                for (std::size_t i = 0; i < mBodies.size(); ++i)
                {
                    auto* b = mBodies[i];
                    if (sameFragment(cand.part, i) && b && b->IsInBroadPhase() && !!b->IsDynamic()
                        && std::isfinite(inverseMass(*b)) && inverseMass(*b) > 0)
                        fragmentBodies.push_back(b);
                }
                if (fragmentBodies.empty())
                    continue;

                float fragmentMass = 0;
                for (const auto* body : fragmentBodies)
                    fragmentMass += float(1) / inverseMass(*body);
                // Ordinary contact supplies a bounded impulse: a heavy carcass
                // must not acquire the same clearance speed as a severed hand.
                const float walkScale = contact.sliding
                    ? float(1)
                    : std::clamp(std::pow(float(64) / fragmentMass, float(0.75)), float(0.12), float(1));
                const bool singleBody = fragmentBodies.size() == 1;
                const float currentAlong = hit->GetLinearVelocity().Dot(pushDir);
                // Add bounded depth-proportional clearance speed so deep overlap resolves promptly.
                const float depthBoost = mCreature && !contact.sliding
                    ? std::clamp(cand.depth * float(0.5), float(0), float(8))
                    : float(0);
                const float desiredLocalXY = singleBody
                    ? (contact.sliding ? std::clamp(speedXY * float(1.15), float(180), float(360))
                                       : std::min(speedXY * float(0.35), float(70)) * walkScale)
                    : std::min(float(340), (localTargetXY + depthBoost) * walkScale);
                const float neededLocalXY = desiredLocalXY - std::max(float(0), currentAlong);
                const float minNeeded = contact.sliding ? float(28) : float(4);
                if (neededLocalXY < minNeeded)
                    continue;

                const float localDeltaZ = contact.sliding
                    ? std::clamp(neededLocalXY * float(0.24), float(25), float(75))
                    : float(0);
                const JPH::Vec3 localDeltaV = pushDir * neededLocalXY + JPH::Vec3(0, 0, localDeltaZ);
                const JPH::Vec3 localTotalImpulse = localDeltaV / inverseMass(*hit);
                const float maxImpulse = mCreature ? float(180000) : float(80000);
                if (!RagdollEnhancement::finite(localTotalImpulse)
                    || localTotalImpulse.LengthSq() > maxImpulse * maxImpulse)
                    continue;

                JPH::Vec3 pointImpulse = localTotalImpulse * float(0.30);
                const JPH::Vec3 arm = cand.hitPoint - bodyPos;
                JPH::Vec3 angular = (hit->GetInverseInertia().Multiply3x3(arm.Cross(pointImpulse)));
                if (!RagdollEnhancement::finite(arm) || !RagdollEnhancement::finite(angular)
                    || !RagdollEnhancement::finite(angular.LengthSq()))
                    continue;
                const float maxSpin = contact.sliding ? float(6) : walkScale;
                if (angular.LengthSq() > maxSpin * maxSpin)
                {
                    const float scale = maxSpin / angular.Length();
                    pointImpulse *= scale;
                }
                const JPH::Vec3 centralImpulse = localTotalImpulse - pointImpulse;

                // Wake only the struck connected fragment so unrelated resting parts stay asleep.
                const bool wasAsleep = std::none_of(fragmentBodies.begin(), fragmentBodies.end(),
                    [](const JPH::Body* b) { return b->IsActive(); });
                for (auto* b : fragmentBodies)
                    activate(b);
                if (wasAsleep || mFootWoken[frag])
                    setFragmentFootWake(frag, true);

                // For multi-body fragments (e.g. a full corpse), add a shared carry so
                // brushing a creature/limb smoothly shifts the connected body out of the actor's lane.
                if (!singleBody)
                {
                    float avgAlong = 0;
                    for (auto* b : fragmentBodies)
                        avgAlong += b->GetLinearVelocity().Dot(pushDir);
                    avgAlong /= float(fragmentBodies.size());
                    const float carryGoal = std::min(float(210), carryTargetXY * walkScale);
                    const float neededCarryXY = carryGoal - std::max(float(0), avgAlong);
                    if (neededCarryXY > float(6))
                    {
                        const float carryDeltaZ = contact.sliding
                            ? std::clamp(neededCarryXY * float(0.28), float(25), float(70))
                            : float(0);
                        const JPH::Vec3 carryDeltaV = pushDir * neededCarryXY + JPH::Vec3(0, 0, carryDeltaZ);
                        for (auto* b : fragmentBodies)
                            if (b != hit)
                                b->AddImpulse(carryDeltaV / inverseMass(*b));
                    }
                    // Also nudge any secondary parts directly overlapping the actor's capsule.
                    if (mCreature && contact.sliding && touchedParts[frag].size() > 1)
                    {
                        for (const auto& tp : touchedParts[frag])
                        {
                            if (tp.part == cand.part)
                                continue;
                            auto* other = mBodies[tp.part];
                            const float cur = other->GetLinearVelocity().Dot(pushDir);
                            const float need = std::min(float(220), speedXY * float(1.10) + tp.depth * float(3.5))
                                - std::max(float(0), cur);
                            if (need > float(12))
                                other->AddImpulse((pushDir * (need * float(0.65))) / inverseMass(*other));
                        }
                    }
                }

                hit->AddImpulse(centralImpulse);
                hit->AddImpulse(pointImpulse, hit->GetCenterOfMassPosition() + arm);
                nudgedMask |= (1u << frag);
                ++mFootNudgeCount;
                if (contact.sliding)
                    ++mSlideCorpseHitCount;
            }
            return nudgedMask;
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
            mFragmentKickCount = old.mFragmentKickCount;
            mFootNudgeCount = old.mFootNudgeCount;
            mSlideCorpseHitCount = old.mSlideCorpseHitCount;
            mMeleeCorpseHitCount = old.mMeleeCorpseHitCount;
            mThrownCorpseHitCount = old.mThrownCorpseHitCount;
            // Fresh dismemberment (live or corpse cut) must clear latched sleep timers so
            // newly detached heads/torsos/limbs and the recoiling stump simulate cleanly.
            clearFootWake();
            mPendingCheckAccum = float(0.05);
            mLastKickMass = old.mLastKickMass; mLastKickLocalSpeed = old.mLastKickLocalSpeed;
            mLastKickVelocity = old.mLastKickVelocity; mLastKickPoint = old.mLastKickPoint;
            mLastKickPart = old.mLastKickPart;
            mCollisionFiltersDirty = old.mCollisionFiltersDirty;
            mMaxSoftTorque = old.mMaxSoftTorque; mMaxToneTorque = old.mMaxToneTorque;
            mMaxAddedAngularSpeed = old.mMaxAddedAngularSpeed;
            for (const auto& link : old.mLinks)
                if (link.joint != removed && std::find(mRemovedConstraints.begin(), mRemovedConstraints.end(),
                        link.joint) == mRemovedConstraints.end()) mLinks.push_back(link);
            mRemovedConstraints.clear();
            const bool hadHead = old.mDetachedHead != nullptr;
            if (mDetachedHead && !mTorsoDetached && !mSeveredLimbsMask)
                for (std::size_t a = 0; a < mBodies.size(); ++a)
                    if (fragmentIndex(a) == 6)
                        for (std::size_t b = 0; b < mBodies.size(); ++b)
                            if (fragmentIndex(b) != 6)
                                allowCollision(mBodies[a], mBodies[b], false);
            if (mTorsoDetached || mSeveredLimbsMask)
            {
                // The surviving links/shapes already have their configured frames
                // and inertia. Do not run a throwable reconfiguration after commit.
                mConfigured = old.mConfigured;
                mCurrentSelfPenetration = old.mCurrentSelfPenetration;
                mMaxSelfPenetration = old.mMaxSelfPenetration;
                for (const auto& pair : old.mCollisionPairs)
                    if (sameFragment(pair.first, pair.second)) mCollisionPairs.push_back(pair);
                for (const auto& pair : old.mPendingCollisionPairs)
                    if (sameFragment(pair.first, pair.second)) mPendingCollisionPairs.push_back(pair);
                for (const auto& pair : old.mFragmentCollisionPending)
                    if (!sameFragment(pair.first, pair.second)) mFragmentCollisionPending.push_back(pair);
                if (hadHead && mDetachedHead)
                    mHeadCollisionPending = old.mHeadCollisionPending;
                else if (mDetachedHead)
                    mHeadCollisionPending.clear();
                for (std::size_t a = 0; a < mBodies.size(); ++a)
                    for (std::size_t b = a + 1; b < mBodies.size(); ++b)
                        if (!sameFragment(a, b) && old.sameFragment(a, b))
                        {
                            allowCollision(mBodies[a], mBodies[b], false);
                            mFragmentCollisionPending.emplace_back(a, b);
                        }
            }
            // Keep head-contact rearming atomic with the locked detach transaction.
            flushCollisionFilters(world);
        }

        void applyWater(float dt)
        {
            if (!mConfig.waterEnabled) return;
            for (const auto& [body, density] : mWaterBodies)
                applyWaterForces(*body, mConfig.waterHeight, density, mWorld->GetGravity(), dt);
        }

        void afterStep(JPH::PhysicsSystem* world, float dt) override
        {
            unsigned active = 0;
            for (std::size_t i = 0; i < mBodies.size(); ++i)
                if (mBodies[i]->IsActive() && mBodies[i]->IsDynamic())
                    active |= 1u << fragmentIndex(i);
            for (unsigned i = 0; i < mFootWoken.size(); ++i)
                if (!(active & (1u << i)))
                    mFootWoken[i] = false;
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
            // Keep detached-fragment and severed-head clearance responsive every step
            // (guarded by O(1) AABB check first; only a few pairs exist briefly after a cut).
            if (!mFragmentCollisionPending.empty())
            {
                for (auto it = mFragmentCollisionPending.begin(); it != mFragmentCollisionPending.end();)
                {
                    const auto [a, b] = *it;
                    const bool clear = aabbClear(mBodies[a], mBodies[b], float(.01))
                        || [&]() {
                            const auto distance = separation(mBodies[a], mBodies[b]);
                            return std::isfinite(distance) && distance < std::numeric_limits<float>::max() && distance >= float(.01);
                        }();
                    if (!clear) { ++it; continue; }
                    allowCollision(mBodies[a], mBodies[b], true);
                    ++mFragmentCollisionPairsEnabled;
                    it = mFragmentCollisionPending.erase(it);
                }
            }
            flushCollisionFilters(world);
            if (mDetachedHead && !mHeadCollisionPending.empty())
                for (auto it = mHeadCollisionPending.begin(); it != mHeadCollisionPending.end();)
                {
                    auto* headBody = it->first;
                    auto* otherBody = it->second;
                    bool clear = aabbClear(headBody, otherBody, float(.01));
                    if (!clear && mConfig.enabled)
                        clear = separation(headBody, otherBody) >= float(.01);
                    if (!clear) { ++it; continue; }
                    allowCollision(headBody, otherBody, true);
                    mHeadCollisionPairsEnabled.fetch_add(1, std::memory_order_relaxed);
                    it = mHeadCollisionPending.erase(it);
                }
            mPendingCheckAccum += dt;
            const bool runPendingChecks = mPendingCheckAccum >= float(0.04);
            if (runPendingChecks)
                mPendingCheckAccum = float(0);
            if (mConfig.enabled)
            {
                if (runPendingChecks && !mPendingCollisionPairs.empty())
                {
                    for (auto it = mPendingCollisionPairs.begin(); it != mPendingCollisionPairs.end();)
                    {
                        auto [a, b] = *it;
                        if (!aabbClear(mBodies[a], mBodies[b], float(.15))
                            && separation(mBodies[a], mBodies[b]) < float(.15))
                        { ++it; continue; }
                        allowCollision(mBodies[a], mBodies[b], true);
                        mCollisionPairs.push_back(*it);
                        it = mPendingCollisionPairs.erase(it);
                    }
                }
                flushCollisionFilters(world);
                return;
            }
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
            const float combinedPenetration = std::max(pendingSelfPen, liveSelfPen);
            const float reportedMaxSelfPen = std::max(mMaxSelfPenetration, combinedPenetration);
            std::map<std::string, double> result{ {"enabled", mConfig.enabled}, {"softStops", mConfig.enabled && mConfig.softStops},
                {"neutralPose", mConfig.enabled && mConfig.neutralPose}, {"limbResponse", mConfig.enabled && mConfig.limbResponse},
                {"selfCollision", mConfig.enabled && mConfig.selfCollision}, {"generation", double(mGeneration)},
                {"impactCount", double(mImpactCount)}, {"duplicateCount", double(mDuplicateCount)},
                {"simulatedAge", mSimulatedAge},
                {"fragmentKickCount", double(mFragmentKickCount)}, {"footNudgeCount", double(mFootNudgeCount)},
                {"slideCorpseHitCount", double(mSlideCorpseHitCount)}, {"meleeCorpseHitCount", double(mMeleeCorpseHitCount)},
                {"thrownCorpseHitCount", double(mThrownCorpseHitCount)}, {"lastKickMass", mLastKickMass},
                {"lastKickPart", double(mLastKickPart)}, {"lastKickLocalSpeed", mLastKickLocalSpeed},
                {"lastKickVelocityX", mLastKickVelocity.GetX()}, {"lastKickVelocityY", mLastKickVelocity.GetY()},
                {"lastKickVelocityZ", mLastKickVelocity.GetZ()}, {"lastKickPointX", mLastKickPoint.GetX()},
                {"lastKickPointY", mLastKickPoint.GetY()}, {"lastKickPointZ", mLastKickPoint.GetZ()},
                {"fragmentCollisionPairsEnabled", mFragmentCollisionPairsEnabled.load(std::memory_order_relaxed)},
                {"fragmentCollisionPairsPending", double(mFragmentCollisionPending.size())},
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
                {"initialAngularViolation", mInitialAngularViolation}, {"activeBodies", active} };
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
            for (const auto& link : mLinks)
            {
                const std::string prefix = "joint" + std::to_string(link.child) + ".";
                const auto current = link.joint->relativeRotation();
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
            return result;
        }

        bool collisionCandidate(std::size_t a, std::size_t b) const
        {
            if (mCreature)
            {
                // Graph-based self-collision for arbitrary creature topologies: exclude directly
                // linked parent-child pairs, grandparent-grandchild pairs (e.g. Pelvis<->Calf,
                // Pelvis<->UpperArm, Spine1<->Forearm), and siblings sharing the same joint parent
                // so bulky compound hulls (armor, claws, horns) never wedge limbs against the torso.
                auto parentOf = [&](std::size_t idx) -> std::size_t {
                    for (const auto& link : mLinks)
                        if (link.child == idx)
                            return link.parent;
                    return static_cast<std::size_t>(-1);
                };
                const std::size_t pA = parentOf(a);
                const std::size_t pB = parentOf(b);
                if (pA == b || pB == a)
                    return false;
                if (pA != static_cast<std::size_t>(-1) && pA == pB)
                    return false;
                const std::size_t gpA = pA != static_cast<std::size_t>(-1) ? parentOf(pA) : static_cast<std::size_t>(-1);
                const std::size_t gpB = pB != static_cast<std::size_t>(-1) ? parentOf(pB) : static_cast<std::size_t>(-1);
                if (gpA == b || gpB == a)
                    return false;
                return true;
            }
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
