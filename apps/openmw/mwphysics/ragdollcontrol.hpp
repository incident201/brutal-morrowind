#ifndef OPENMW_MWPHYSICS_RAGDOLLCONTROL_H
#define OPENMW_MWPHYSICS_RAGDOLLCONTROL_H

#include "ragdollstep.hpp"
#include "ragdollkick.hpp"
#include "ragdollenhancement.hpp"
#include "limbsevering.hpp"
#include "collisiontype.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <LinearMath/btIDebugDraw.h>
#include <BulletCollision/BroadphaseCollision/btBroadphaseInterface.h>
#include <BulletCollision/BroadphaseCollision/btOverlappingPairCache.h>
#include <BulletCollision/CollisionDispatch/btCollisionWorld.h>
#include <BulletCollision/CollisionShapes/btCompoundShape.h>
#include <BulletCollision/CollisionShapes/btConvexShape.h>
#include <BulletCollision/CollisionShapes/btCylinderShape.h>
#include <BulletCollision/NarrowPhaseCollision/btGjkPairDetector.h>
#include <BulletCollision/NarrowPhaseCollision/btGjkEpaPenetrationDepthSolver.h>
#include <BulletCollision/NarrowPhaseCollision/btPointCollector.h>
#include <BulletCollision/NarrowPhaseCollision/btVoronoiSimplexSolver.h>
#include <BulletDynamics/Dynamics/btRigidBody.h>

namespace MWPhysics
{
    struct RagdollJointControl
    {
        RagdollEnhancement::ConeTwist* joint = nullptr;
        std::size_t parent = 0, child = 0;
        btTransform baselineA, baselineB, enhancedA, enhancedB;
        btQuaternion neutral{ 0, 0, 0, 1 };
        btVector3 baselineSpans{ 0, 0, 0 }, enhancedSpans{ 0, 0, 0 };
        RagdollEnhancement::SoftStopSettings soft;
        RagdollEnhancement::ToneSettings tone;
        bool limbRoot = false;
    };

    struct RagdollShapeControl
    {
        enum class Kind { Hand, Foot };
        btRigidBody* body = nullptr;
        std::size_t part = 0;
        Kind kind = Kind::Hand;
        btCollisionShape* baseline = nullptr;
        btCollisionShape* enhanced = nullptr;
        btScalar mass = 0;
        btVector3 baselineInertia{ 0, 0, 0 }, enhancedInertia{ 0, 0, 0 };
        std::vector<btVector3> surfaceVertices;
        std::size_t hullVertices = 0;
    };

    // Post-step action retains the original friction/head-separation duties.
    // The scheduler explicitly calls beforeStep while owning its world lock.
    class JointFriction final : public RagdollStepAction
    {
    public:
        std::vector<std::pair<btRigidBody*, btRigidBody*>> mPairs;
        std::vector<btRigidBody*> mBodies;
        std::vector<RagdollJointControl> mLinks;
        std::vector<RagdollShapeControl> mShapes;
        std::vector<std::pair<btRigidBody*, btScalar>> mWaterBodies; // body, density relative to water
        std::vector<btVector3> mStepTorques;
        btRigidBody* mDetachedHead = nullptr;
        std::vector<std::pair<btRigidBody*, btRigidBody*>> mHeadCollisionPending;
        std::atomic<unsigned int> mHeadCollisionPairsEnabled{ 0 };
        bool mTorsoDetached = false;
        bool mCreature = false;
        unsigned mSeveredLimbsMask = 0;
        std::vector<unsigned> mPartFragment;
        // Populated only before the locked controller handoff, cleared by inherit.
        std::vector<btTypedConstraint*> mRemovedConstraints;
        std::vector<std::pair<std::size_t, std::size_t>> mFragmentCollisionPending;
        std::atomic<unsigned int> mFragmentCollisionPairsEnabled{ 0 };
        RagdollControlConfig mConfig;
        std::uint64_t mGeneration = 0;
        std::uint64_t mSerial = 0;
        std::uint64_t mImpactCount = 0, mDuplicateCount = 0;
        std::uint64_t mInvalidCount = 0, mImpactCapHits = 0;
        std::uint64_t mDampingCapHits = 0;
        btScalar mMinDampingScale = 1;
        double mSimulatedAge = 0;
        btVector3 mLastImpulse{ 0, 0, 0 }, mLastPrimaryAngularImpulse{ 0, 0, 0 };
        btScalar mLastProceduralH = 0, mLastImpactScale = 1;
        std::uint64_t mFragmentKickCount = 0;
        std::uint64_t mFootNudgeCount = 0;
        std::uint64_t mSlideCorpseHitCount = 0;
        std::uint64_t mMeleeCorpseHitCount = 0;
        std::uint64_t mThrownCorpseHitCount = 0;
        std::array<btScalar, 7> mFootWakeTime{ -1, -1, -1, -1, -1, -1, -1 };
        std::array<btScalar, 7> mFootQuietTime{};
        std::array<bool, 7> mFragmentSettled{};
        std::array<btScalar, 7> mFragActiveAge{};
        std::array<btScalar, 7> mFragInPlaceTime{};
        std::array<btScalar, 7> mFragAnchorAge{};
        std::array<btVector3, 7> mFragAnchorPos{};
        std::array<bool, 7> mFragAnchorValid{};
        std::array<bool, 7> mFragResting{};
        btScalar mPendingCheckAccum = btScalar(0.05);
        btScalar mLastKickMass = 0, mLastKickLocalSpeed = 0;
        btVector3 mLastKickVelocity{ 0, 0, 0 }, mLastKickPoint{ 0, 0, 0 };
        std::size_t mLastKickPart = 0;
        btScalar mMaxSoftTorque = 0, mMaxToneTorque = 0, mMaxAddedAngularSpeed = 0;
        btScalar mMaxSelfPenetration = 0, mCurrentSelfPenetration = 0;
        btScalar mInitialAngularViolation = 0;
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

        void allowCollision(btRigidBody* a, btRigidBody* b, bool enabled)
        {
            // Bullet's ignore list is not a set; don't insert duplicate exclusions.
            if (a->checkCollideWith(b) != enabled)
            { a->setIgnoreCollisionCheck(b, !enabled); mCollisionFiltersDirty = true; }
            if (b->checkCollideWith(a) != enabled)
            { b->setIgnoreCollisionCheck(a, !enabled); mCollisionFiltersDirty = true; }
        }

        void flushCollisionFilters(btCollisionWorld* world)
        {
            if (!world || !mCollisionFiltersDirty) return;
            // Changing an ignore flag does not remove Bullet's cached contact
            // manifold. Without this cleanup the solver can keep applying its
            // old contacts even after the pair has been disabled.
            auto* cache = world->getBroadphase()->getOverlappingPairCache();
            for (auto* body : mBodies)
                if (auto* proxy = body->getBroadphaseHandle())
                    cache->cleanProxyFromPairs(proxy, world->getDispatcher());
            mCollisionFiltersDirty = false;
        }

        static btScalar convexPairSeparation(const btConvexShape* shapeA, const btTransform& trA,
            const btConvexShape* shapeB, const btTransform& trB)
        {
            btVoronoiSimplexSolver simplex;
            btGjkEpaPenetrationDepthSolver penetration;
            btGjkPairDetector detector(shapeA, shapeB, &simplex, &penetration);
            btDiscreteCollisionDetectorInterface::ClosestPointInput input;
            input.m_transformA = trA;
            input.m_transformB = trB;
            btPointCollector result;
            detector.getClosestPoints(input, result, nullptr);
            return result.m_hasResult ? result.m_distance : BT_LARGE_FLOAT;
        }

        static bool aabbClear(btRigidBody* a, btRigidBody* b, btScalar pad)
        {
            btVector3 aMin, aMax, bMin, bMax;
            a->getAabb(aMin, aMax);
            b->getAabb(bMin, bMax);
            return aMin.x() > bMax.x() + pad || bMin.x() > aMax.x() + pad
                || aMin.y() > bMax.y() + pad || bMin.y() > aMax.y() + pad
                || aMin.z() > bMax.z() + pad || bMin.z() > aMax.z() + pad;
        }

        void resetFragmentSettle(unsigned frag, bool footWake)
        {
            if (frag >= mFootWakeTime.size())
                return;
            mFootWakeTime[frag] = footWake ? btScalar(0) : btScalar(-1);
            mFootQuietTime[frag] = btScalar(0);
            mFragActiveAge[frag] = btScalar(0);
            mFragInPlaceTime[frag] = btScalar(0);
            mFragAnchorAge[frag] = btScalar(0);
            mFragAnchorValid[frag] = false;
            mFragResting[frag] = false;
            if (!footWake)
                mFragmentSettled[frag] = false;
        }

        void resetAllFragmentSettle()
        {
            for (unsigned f = 0; f < mFootWakeTime.size(); ++f)
                resetFragmentSettle(f, false);
        }

        static btScalar separation(btRigidBody* a, btRigidBody* b)
        {
            const btCollisionShape* shapeA = a->getCollisionShape();
            const btCollisionShape* shapeB = b->getCollisionShape();
            const btTransform& trA = a->getWorldTransform();
            const btTransform& trB = b->getWorldTransform();
            if (shapeA->isConvex() && shapeB->isConvex())
                return convexPairSeparation(static_cast<const btConvexShape*>(shapeA), trA,
                    static_cast<const btConvexShape*>(shapeB), trB);
            btScalar best = BT_LARGE_FLOAT;
            const auto forEachConvex = [](const btCollisionShape* s, const btTransform& tr, auto&& fn) {
                if (s->isConvex())
                    fn(static_cast<const btConvexShape*>(s), tr);
                else if (s->isCompound())
                {
                    const auto* comp = static_cast<const btCompoundShape*>(s);
                    for (int i = 0; i < comp->getNumChildShapes(); ++i)
                        if (const auto* child = comp->getChildShape(i); child && child->isConvex())
                            fn(static_cast<const btConvexShape*>(child), tr * comp->getChildTransform(i));
                }
            };
            forEachConvex(shapeA, trA, [&](const btConvexShape* cA, const btTransform& tA) {
                forEachConvex(shapeB, trB, [&](const btConvexShape* cB, const btTransform& tB) {
                    best = btMin(best, convexPairSeparation(cA, tA, cB, tB));
                });
            });
            return best;
        }

        void configure(const RagdollControlConfig& config, btCollisionWorld* world) override
        {
            if (!std::isfinite(config.softStrength) || !std::isfinite(config.toneStrength)
                || !std::isfinite(config.impactStrength) || config.softStrength < 0
                || config.toneStrength < 0 || config.impactStrength < 0)
            {
                ++mInvalidCount;
                throw std::runtime_error("Ragdoll strengths must be finite and nonnegative");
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
                if (wake) for (auto* body : mBodies) body->activate(true);
                return;
            }
            if (shapesChanged)
                for (const auto& shape : mShapes)
                {
                    auto* selected = config.enabled ? shape.enhanced : shape.baseline;
                    if (shape.body->getCollisionShape() == selected)
                        continue;
                    shape.body->setCollisionShape(selected);
                    shape.body->setMassProps(shape.mass,
                        config.enabled ? shape.enhancedInertia : shape.baselineInertia);
                    shape.body->updateInertiaTensor();
                    if (world && shape.body->getBroadphaseHandle())
                        world->updateSingleAabb(shape.body);
                    // The existing cleanup also drops cached algorithms/manifolds
                    // using the old shape. configure owns the scheduler's world lock.
                    mCollisionFiltersDirty = true;
                }
            for (auto& link : mLinks)
            {
                const auto& spans = config.enabled ? link.enhancedSpans : link.baselineSpans;
                link.joint->setFrames(config.enabled ? link.enhancedA : link.baselineA,
                    config.enabled ? link.enhancedB : link.baselineB);
                link.joint->setLimit(spans.x(), spans.y(), spans.z(),
                    config.enabled && config.softStops ? btScalar(1) : btScalar(.9),
                    config.enabled ? btScalar(.15) : btScalar(.6), btScalar(1));
                // Positional joint recovery is a real velocity bias in Bullet.
                // Correct supported anchor drift over several substeps instead
                // of turning a small floor correction into a launch velocity.
                // Heavy multi-part creatures use firmer linear ERP so limbs/tails
                // stay pinned to their sockets under kicks without stretching.
                const btScalar linearErp = config.enabled ? (mCreature ? btScalar(.55) : btScalar(.25)) : btScalar(.9);
                for (int axis = 0; axis < 3; ++axis)
                    link.joint->setParam(BT_CONSTRAINT_ERP, linearErp, axis);
                if (config.enabled && link.joint->limitViolation(link.neutral) > btScalar(1e-3))
                    throw std::runtime_error("Ragdoll neutral target is outside its anatomical joint limits");
                mInitialAngularViolation = btMax(mInitialAngularViolation, link.joint->limitViolation(link.joint->relativeRotation()));
            }
            for (auto* body : mBodies)
                body->setRestitution(config.enabled ? btScalar(0) : btScalar(.05));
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
                    if (separation(mBodies[a], mBodies[b]) >= btScalar(-.15))
                    {
                        allowCollision(mBodies[a], mBodies[b], true);
                        mCollisionPairs.emplace_back(a, b);
                    }
                    else mPendingCollisionPairs.emplace_back(a, b);
                }
            mConfigured = true;
            resetAllFragmentSettle();
            mPendingCheckAccum = btScalar(0.05);
            flushCollisionFilters(world);
            // A deliberate toggle can wake an island once; error at rest never does.
            for (auto* body : mBodies) body->activate(true);
        }

        int solverIterations() const override
        {
            bool anyActive = false;
            bool anyFast = false;
            for (const auto* body : mBodies)
            {
                if (!body || !body->isActive() || body->isStaticOrKinematicObject())
                    continue;
                anyActive = true;
                if (body->getLinearVelocity().length2() > btScalar(30 * 30)
                    || body->getAngularVelocity().length2() > btScalar(3 * 3))
                {
                    anyFast = true;
                    break;
                }
            }
            if (!anyActive)
                return 20;
            // Joints inherit the same world budget as contacts. Keep the full
            // convergence budget for impacts in either enhancement mode.
            if (anyFast)
                return mCreature ? 80 : 120;
            if (!mConfig.enabled)
                return 20;
            if (mCreature)
                return 36;
            return 48;
        }
        bool isCreature() const override { return mCreature; }
        bool needsFastSubsteps() const override
        {
            if (mSimulatedAge < 0.35)
            {
                for (const auto* body : mBodies)
                    if (body && body->isActive() && !body->isStaticOrKinematicObject())
                        return true;
                return false;
            }
            for (const auto* body : mBodies)
            {
                if (!body || !body->isActive() || body->isStaticOrKinematicObject())
                    continue;
                if (body->getLinearVelocity().length2() > btScalar(28 * 28)
                    || body->getAngularVelocity().length2() > btScalar(2.8 * 2.8))
                    return true;
            }
            return false;
        }

        void beforeStep(btScalar dt) override
        {
            if (!std::isfinite(dt) || dt <= 0) { ++mInvalidCount; return; }
            // The physical clock also advances with the enhancement disabled or
            // asleep. Render updates and configuration changes do not advance it.
            mSimulatedAge += dt;
            applyWater(dt);
            if (!mConfig.enabled) return;
            // Evaluate every link from the same pre-step velocities, preserving
            // the degree-four damping bound and independence of link order.
            mStepTorques.assign(mBodies.size(), btVector3(0, 0, 0));
            for (auto& link : mLinks)
            {
                auto& a = *mBodies[link.parent];
                auto& b = *mBodies[link.child];
                if (!a.isActive() && !b.isActive()) continue;
                const unsigned frag = fragmentIndex(link.child);
                const bool footWoken = frag < mFootWakeTime.size() && mFootWakeTime[frag] >= btScalar(0);
                const bool resting = frag < mFragResting.size() && mFragResting[frag];
                RagdollEnhancement::TorqueComponents softParts, toneParts;
                if (mConfig.softStops && !resting)
                {
                    auto soft = link.soft;
                    soft.springAtLimit *= mConfig.softStrength;
                    soft.damping *= mConfig.softStrength;
                    soft.maxDamping *= mConfig.softStrength;
                    link.joint->softStopTorqueWorld(soft, &softParts);
                }
                if (mConfig.neutralPose)
                {
                    auto tone = link.tone;
                    // A settled or resting corpse keeps joint damping, but drops
                    // neutral-pose spring torque so resting limbs do not creep on the floor.
                    const btScalar springScale = (footWoken || resting) ? btScalar(0) : btScalar(mConfig.toneStrength);
                    tone.stiffness *= springScale;
                    tone.maxSpring *= springScale;
                    tone.damping *= mConfig.toneStrength;
                    tone.maxDamping *= mConfig.toneStrength;
                    link.joint->neutralTorqueWorld(link.neutral, tone, &toneParts);
                }
                const auto spring = softParts.spring + toneParts.spring;
                const auto requestedDamping = softParts.damping + toneParts.damping;
                if (!RagdollEnhancement::finite(spring) || !RagdollEnhancement::finite(requestedDamping))
                { ++mInvalidCount; continue; }
                btScalar dampingScale;
                const auto damping = RagdollEnhancement::boundedDampingTorqueWorld(requestedDamping,
                    b.getAngularVelocity() - a.getAngularVelocity(),
                    a.getInvInertiaTensorWorld() + b.getInvInertiaTensorWorld(), dt, &dampingScale);
                if (dampingScale < 1)
                {
                    ++mDampingCapHits;
                    mMinDampingScale = btMin(mMinDampingScale, dampingScale);
                }
                mMaxSoftTorque = btMax(mMaxSoftTorque, (softParts.spring + softParts.damping * dampingScale).length());
                mMaxToneTorque = btMax(mMaxToneTorque, (toneParts.spring + toneParts.damping * dampingScale).length());
                const auto torque = spring + damping;
                if (!RagdollEnhancement::finite(torque)) { ++mInvalidCount; continue; }
                mStepTorques[link.child] += torque;
                mStepTorques[link.parent] -= torque;
            }
            // Bullet 3.24 omits external torque from friction-row RHS setup.
            // applyTorque would therefore leave a tau*dt/I slip even when the
            // contact has enough static friction to hold. Integrate the paired
            // moments exactly once here, so all contact rows see their velocity.
            // Subsequent native body damping also damps this increment.
            for (std::size_t i = 0; i < mBodies.size(); ++i)
                mBodies[i]->applyTorqueImpulse(mStepTorques[i] * dt);
        }

        bool impact(const RagdollImpact& event) override
        {
            using namespace RagdollEnhancement;
            if (!mConfig.enabled) return false;
            if (event.part >= mBodies.size() || !event.id || !finite(event.point)
                || !finite(event.impulse) || event.impulse.length2() > btScalar(200000) * 200000)
            { ++mInvalidCount; return false; }
            if (std::find(mSeen.begin(), mSeen.end(), event.id) != mSeen.end())
            { ++mDuplicateCount; return false; }
            btRigidBody* hit = mBodies[event.part];
            const btVector3 arm = event.point - hit->getCenterOfMassPosition();
            // Match Bullet's point-impulse factors, but validate before mutating
            // either velocity. Finite inputs alone do not prevent cross-product
            // overflow for a malformed point far outside the struck body.
            const btVector3 primaryH = arm.cross(event.impulse * hit->getLinearFactor());
            const btVector3 deltaLinear = event.impulse * hit->getLinearFactor() * hit->getInvMass();
            const btVector3 deltaAngular = (hit->getInvInertiaTensorWorld() * primaryH) * hit->getAngularFactor();
            const btVector3 nextLinear = hit->getLinearVelocity() + deltaLinear;
            const btVector3 nextAngular = hit->getAngularVelocity() + deltaAngular;
            if (!finite(arm) || !finite(primaryH) || !finite(primaryH.length2())
                || (!event.alreadyApplied && (!finite(deltaLinear) || !finite(deltaAngular)
                    || !finite(nextLinear) || !finite(nextAngular)
                    || !finite(nextLinear.length2()) || !finite(nextAngular.length2()))))
            { ++mInvalidCount; return false; }
            mSeen[mSeenCursor++ % mSeen.size()] = event.id;
            mLastImpulse = event.impulse;
            mLastPrimaryAngularImpulse = primaryH;
            mLastProceduralH = 0;
            mLastImpactScale = 1;
            if (!event.alreadyApplied)
                hit->applyImpulse(event.impulse, arm);
            for (std::size_t i = 0; i < mBodies.size(); ++i)
                if (sameFragment(event.part, i)) mBodies[i]->activate(true);
            resetFragmentSettle(fragmentIndex(event.part), false);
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
                const auto pivot = child->getWorldTransform() * link.joint->getBFrame().getOrigin();
                btVector3 lever = child->getCenterOfMassPosition() - pivot;
                if (!finite(lever)) { ++mInvalidCount; continue; }
                if (lever.length2() < btScalar(.01)) continue;
                random ^= random >> 12; random ^= random << 25; random ^= random >> 27;
                const btScalar variation = btScalar(.9) + btScalar(.2) * btScalar(random & 0xffff) / 65535;
                const btScalar gain = btScalar(.012) * mConfig.impactStrength * variation;
                const btVector3 candidate = lever.cross(-event.impulse) * gain;
                if (!finite(candidate)) { ++mInvalidCount; continue; }
                const btVector3 raw = link.joint->allowedTorqueWorld(candidate);
                if (!finite(raw.length2())) { ++mInvalidCount; continue; }
                const btScalar childMass = child->getInvMass() > 0 ? btScalar(1) / child->getInvMass() : btScalar(0);
                const btScalar rawCap = mCreature ? btMax(btScalar(1800), childMass * btScalar(300)) : btScalar(1800);
                if (raw.length2() > rawCap * rawCap) ++mImpactCapHits;
                const btVector3 h = clampMagnitude(raw, rawCap);
                mLastProceduralH += h.length();
                accumulateAngularImpulse(impulses, child, h, btScalar(.8));
                accumulateAngularImpulse(impulses, parent, -h, btScalar(.5));
            }
            const btScalar scale = commonImpulseScale(impulses);
            mLastImpactScale = scale;
            mLastProceduralH *= scale; // Sum of joint |H|, before cancelling parent pairs.
            if (scale < btScalar(1)) ++mImpactCapHits;
            for (const auto& entry : impulses)
            {
                const auto h = entry.impulse * scale;
                mMaxAddedAngularSpeed = btMax(mMaxAddedAngularSpeed,
                    (entry.body->getInvInertiaTensorWorld() * h).length());
                entry.body->applyTorqueImpulse(h);
            }
            return true;
        }

        bool kick(std::size_t part, const btVector3& point, const btVector3& velocity,
            std::uint64_t id) override
        {
            if (part >= mBodies.size() || !id) { ++mInvalidCount; return false; }
            std::vector<btRigidBody*> component;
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
            plan->apply();
            resetFragmentSettle(fragmentIndex(part), false);
            mLastPrimaryAngularImpulse = plan->pointAngularImpulse;
            mLastKickMass = plan->mass;
            mLastKickLocalSpeed = plan->totalImpulse.length() * mBodies[part]->getInvMass();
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
            const btScalar speedXY = btSqrt(contact.velocity.x() * contact.velocity.x()
                + contact.velocity.y() * contact.velocity.y());
            if (!std::isfinite(speedXY) || speedXY < btScalar(40))
                return 0;
            const btVector3 moveDir(contact.velocity.x() / speedXY, contact.velocity.y() / speedXY, 0);
            const btScalar radiusSq = contact.radius * contact.radius;
            const btVector3 footRef(contact.position.x(), contact.position.y(), contact.position.z() + btScalar(10));
            const btScalar footHalfHeight = btMax(btScalar(0.5) * (contact.zMax - contact.zMin), btScalar(0.01));
            const btScalar footMidZ = btScalar(0.5) * (contact.zMin + contact.zMax);
            btTransform footTransform = btTransform::getIdentity();
            footTransform.setOrigin(btVector3(contact.position.x(), contact.position.y(), footMidZ));

            struct TouchedPart
            {
                std::size_t part = 0;
                btScalar distSq = BT_LARGE_FLOAT;
                btScalar depth = 0;
                btVector3 hitPoint{ 0, 0, 0 };
                btVector3 outwardNormal{ 0, 0, 0 };
            };
            std::array<TouchedPart, 7> best{};
            std::array<std::vector<TouchedPart>, 7> touchedParts{};
            unsigned touchedMask = 0;

            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                auto* body = mBodies[i];
                if (!body || !body->isInWorld() || body->isStaticOrKinematicObject()
                    || !std::isfinite(body->getInvMass()) || body->getInvMass() <= 0
                    || body->getLinearFactor() != btVector3(1, 1, 1))
                    continue;
                const unsigned frag = fragmentIndex(i);
                if (contact.ignoredFragmentMask & (1u << frag))
                    continue;
                btVector3 bMin, bMax;
                body->getAabb(bMin, bMax);
                if (bMax.z() < contact.zMin || bMin.z() > contact.zMax)
                    continue;
                const btScalar cx = btClamped(contact.position.x(), bMin.x(), bMax.x());
                const btScalar cy = btClamped(contact.position.y(), bMin.y(), bMax.y());
                const btScalar dx = cx - contact.position.x();
                const btScalar dy = cy - contact.position.y();
                if (dx * dx + dy * dy > radiusSq)
                    continue;

                // Do not pull a resting part backward into the actor's heels after stepping past it.
                const btVector3 bodyOrigin = body->getCenterOfMassPosition();
                const btVector3 toBodyXY(bodyOrigin.x() - contact.position.x(), bodyOrigin.y() - contact.position.y(), 0);
                const btScalar toBodyLenSq = toBodyXY.length2();
                if (toBodyLenSq > radiusSq * btScalar(0.36))
                {
                    const btScalar approach = moveDir.dot(toBodyXY) / btSqrt(toBodyLenSq);
                    if (approach < btScalar(-0.35))
                        continue;
                }

                btVector3 hitPoint(cx, cy, btClamped(footRef.z(), bMin.z(), bMax.z()));
                btScalar penDepth = btScalar(0);
                btVector3 outwardNormal(0, 0, 0);
                const btCollisionShape* shape = body->getCollisionShape();
                if (!shape)
                    continue;
                if (shape->isConvex() || shape->isCompound())
                {
                    // AABB overlap alone overestimates tilted long limbs (empty AABB corners).
                    // Verify actual surface contact against the actor's vertical body cylinder.
                    btCylinderShapeZ footShape(btVector3(contact.radius, contact.radius, footHalfHeight));
                    const btScalar maxMargin = btMin(contact.radius, footHalfHeight) * btScalar(0.25);
                    if (footShape.getMargin() > maxMargin)
                        footShape.setMargin(maxMargin);
                    bool hitAny = false;
                    btScalar bestDist = BT_LARGE_FLOAT;
                    btVector3 bestPoint = hitPoint;
                    btVector3 bestNormal(0, 0, 0);
                    const auto probeConvex = [&](const btConvexShape* convex, const btTransform& tr) {
                        btVoronoiSimplexSolver simplex;
                        btGjkEpaPenetrationDepthSolver penetration;
                        btGjkPairDetector detector(convex, &footShape, &simplex, &penetration);
                        btDiscreteCollisionDetectorInterface::ClosestPointInput input;
                        input.m_transformA = tr;
                        input.m_transformB = footTransform;
                        btPointCollector result;
                        detector.getClosestPoints(input, result, nullptr);
                        if (!result.m_hasResult || !std::isfinite(result.m_distance)
                            || result.m_distance > btScalar(0))
                            return;
                        if (result.m_distance < bestDist)
                        {
                            const btVector3 contactOnBody
                                = result.m_pointInWorld + result.m_normalOnBInWorld * result.m_distance;
                            bestDist = result.m_distance;
                            hitAny = true;
                            if (RagdollEnhancement::finite(contactOnBody))
                                bestPoint = contactOnBody;
                            if (RagdollEnhancement::finite(result.m_normalOnBInWorld))
                                bestNormal = result.m_normalOnBInWorld;
                        }
                    };
                    if (shape->isConvex())
                        probeConvex(static_cast<const btConvexShape*>(shape), body->getWorldTransform());
                    else
                    {
                        const auto* comp = static_cast<const btCompoundShape*>(shape);
                        for (int ci = 0; ci < comp->getNumChildShapes(); ++ci)
                            if (const auto* child = comp->getChildShape(ci); child && child->isConvex())
                                probeConvex(static_cast<const btConvexShape*>(child),
                                    body->getWorldTransform() * comp->getChildTransform(ci));
                    }
                    if (!hitAny)
                        continue;
                    hitPoint = bestPoint;
                    penDepth = btMax(btScalar(0), -bestDist);
                    outwardNormal = bestNormal;
                }

                const btScalar distSq = (hitPoint - footRef).length2();
                const TouchedPart tp{ i, distSq, penDepth, hitPoint, outwardNormal };
                touchedParts[frag].push_back(tp);
                if (!(touchedMask & (1u << frag)) || penDepth > best[frag].depth + btScalar(0.5)
                    || (std::abs(penDepth - best[frag].depth) <= btScalar(0.5) && distSq < best[frag].distSq))
                {
                    best[frag] = tp;
                    touchedMask |= (1u << frag);
                }
            }

            if (!touchedMask)
                return 0;

            unsigned nudgedMask = 0;
            const btScalar localTargetXY = contact.sliding
                ? btClamped(speedXY * btScalar(1.30), btScalar(200), btScalar(380))
                : btMin(speedXY * btScalar(0.45), btScalar(90));
            const btScalar carryTargetXY = contact.sliding
                ? btClamped(speedXY * btScalar(0.68), btScalar(130), btScalar(260))
                : btMin(speedXY * btScalar(0.14), btScalar(32));
            for (unsigned frag = 0; frag < 7; ++frag)
            {
                if (!(touchedMask & (1u << frag)))
                    continue;
                const auto& cand = best[frag];
                auto* hit = mBodies[cand.part];
                const btVector3 bodyPos = hit->getCenterOfMassPosition();
                btVector3 awayXY(bodyPos.x() - contact.position.x(), bodyPos.y() - contact.position.y(), 0);
                const btScalar awayLenSq = awayXY.length2();
                if (awayLenSq > btScalar(1e-4))
                    awayXY /= btSqrt(awayLenSq);
                else
                    awayXY = moveDir;

                // Use the true GJK/EPA outward horizontal normal when available so the corpse
                // clears the walking actor's capsule cleanly instead of being walked through.
                btVector3 normalXY(cand.outwardNormal.x(), cand.outwardNormal.y(), 0);
                if (normalXY.length2() > btScalar(1e-4))
                {
                    normalXY.normalize();
                    if (normalXY.dot(awayXY) < btScalar(0))
                        normalXY = -normalXY;
                }
                else
                    normalXY = awayXY;

                // For large creature corpses, combine the true capsule-outward normal with a
                // lateral deflection out of the walking NPC's lane so the corpse visibly parts
                // around the passer-by without blocking narrow corridors.
                btVector3 lateralDir = (normalXY * btScalar(0.65) + awayXY * btScalar(0.35));
                if (lateralDir.length2() > btScalar(1e-4))
                    lateralDir.normalize();
                else
                    lateralDir = awayXY;
                if (mCreature && !contact.sliding)
                {
                    const btVector3 side(-moveDir.y(), moveDir.x(), 0);
                    const btScalar sideSign = lateralDir.dot(side) >= btScalar(0) ? btScalar(1) : btScalar(-1);
                    lateralDir = (lateralDir * btScalar(0.60) + side * (sideSign * btScalar(0.40))).normalized();
                }

                btVector3 pushDir = contact.sliding
                    ? (moveDir * btScalar(0.82) + awayXY * btScalar(0.18))
                    : (mCreature
                        ? (moveDir * btScalar(0.35) + lateralDir * btScalar(0.65))
                        : (moveDir * btScalar(0.65) + awayXY * btScalar(0.35)));
                const btScalar pushLenSq = pushDir.length2();
                if (pushLenSq > btScalar(1e-4))
                    pushDir /= btSqrt(pushLenSq);
                else
                    pushDir = moveDir;

                std::vector<btRigidBody*> fragmentBodies;
                fragmentBodies.reserve(mBodies.size());
                for (std::size_t i = 0; i < mBodies.size(); ++i)
                {
                    auto* b = mBodies[i];
                    if (sameFragment(cand.part, i) && b && b->isInWorld() && !b->isStaticOrKinematicObject()
                        && std::isfinite(b->getInvMass()) && b->getInvMass() > 0
                        && b->getLinearFactor() == btVector3(1, 1, 1))
                        fragmentBodies.push_back(b);
                }
                if (fragmentBodies.empty())
                    continue;

                btScalar fragmentMass = 0;
                for (const auto* body : fragmentBodies)
                    fragmentMass += btScalar(1) / body->getInvMass();
                // Ordinary contact supplies a bounded impulse: a heavy carcass
                // must not acquire the same clearance speed as a severed hand.
                const btScalar walkScale = contact.sliding
                    ? btScalar(1)
                    : btClamped(btPow(btScalar(64) / fragmentMass, btScalar(0.75)), btScalar(0.12), btScalar(1));
                const bool singleBody = fragmentBodies.size() == 1;
                const btScalar currentAlong = hit->getLinearVelocity().dot(pushDir);
                // Add bounded depth-proportional clearance speed so deep overlap resolves promptly.
                const btScalar depthBoost = mCreature && !contact.sliding
                    ? btClamped(cand.depth * btScalar(0.5), btScalar(0), btScalar(8))
                    : btScalar(0);
                const btScalar desiredLocalXY = singleBody
                    ? (contact.sliding ? btClamped(speedXY * btScalar(1.15), btScalar(180), btScalar(360))
                                       : btMin(speedXY * btScalar(0.35), btScalar(70)) * walkScale)
                    : btMin(btScalar(340), (localTargetXY + depthBoost) * walkScale);
                const btScalar neededLocalXY = desiredLocalXY - btMax(btScalar(0), currentAlong);
                const btScalar minNeeded = contact.sliding ? btScalar(28) : btScalar(4);
                if (neededLocalXY < minNeeded)
                    continue;

                const btScalar localDeltaZ = contact.sliding
                    ? btClamped(neededLocalXY * btScalar(0.24), btScalar(25), btScalar(75))
                    : btScalar(0);
                const btVector3 localDeltaV = pushDir * neededLocalXY + btVector3(0, 0, localDeltaZ);
                const btVector3 localTotalImpulse = localDeltaV / hit->getInvMass();
                const btScalar maxImpulse = mCreature ? btScalar(180000) : btScalar(80000);
                if (!RagdollEnhancement::finite(localTotalImpulse)
                    || localTotalImpulse.length2() > maxImpulse * maxImpulse)
                    continue;

                btVector3 pointImpulse = localTotalImpulse * btScalar(0.30);
                const btVector3 arm = cand.hitPoint - bodyPos;
                btVector3 angular = (hit->getInvInertiaTensorWorld() * arm.cross(pointImpulse)) * hit->getAngularFactor();
                if (!RagdollEnhancement::finite(arm) || !RagdollEnhancement::finite(angular)
                    || !RagdollEnhancement::finite(angular.length2()))
                    continue;
                const btScalar maxSpin = contact.sliding ? btScalar(6) : walkScale;
                if (angular.length2() > maxSpin * maxSpin)
                {
                    const btScalar scale = maxSpin / angular.length();
                    pointImpulse *= scale;
                }
                const btVector3 centralImpulse = localTotalImpulse - pointImpulse;

                // Wake only the struck connected fragment so unrelated resting parts stay asleep.
                const bool wasAsleep = std::none_of(fragmentBodies.begin(), fragmentBodies.end(),
                    [](const btRigidBody* b) { return b->isActive(); });
                for (auto* b : fragmentBodies)
                    b->activate(true);
                if (wasAsleep || mFootWakeTime[frag] >= btScalar(0))
                    resetFragmentSettle(frag, true);

                // For multi-body fragments (e.g. a full corpse), add a shared carry so
                // brushing a creature/limb smoothly shifts the connected body out of the actor's lane.
                if (!singleBody)
                {
                    btScalar avgAlong = 0;
                    for (auto* b : fragmentBodies)
                        avgAlong += b->getLinearVelocity().dot(pushDir);
                    avgAlong /= btScalar(fragmentBodies.size());
                    const btScalar carryGoal = btMin(btScalar(210), carryTargetXY * walkScale);
                    const btScalar neededCarryXY = carryGoal - btMax(btScalar(0), avgAlong);
                    if (neededCarryXY > btScalar(6))
                    {
                        const btScalar carryDeltaZ = contact.sliding
                            ? btClamped(neededCarryXY * btScalar(0.28), btScalar(25), btScalar(70))
                            : btScalar(0);
                        const btVector3 carryDeltaV = pushDir * neededCarryXY + btVector3(0, 0, carryDeltaZ);
                        for (auto* b : fragmentBodies)
                            if (b != hit)
                                b->applyCentralImpulse(carryDeltaV / b->getInvMass());
                    }
                    // Also nudge any secondary parts directly overlapping the actor's capsule.
                    if (mCreature && contact.sliding && touchedParts[frag].size() > 1)
                    {
                        for (const auto& tp : touchedParts[frag])
                        {
                            if (tp.part == cand.part)
                                continue;
                            auto* other = mBodies[tp.part];
                            const btScalar cur = other->getLinearVelocity().dot(pushDir);
                            const btScalar need = btMin(btScalar(220), speedXY * btScalar(1.10) + tp.depth * btScalar(3.5))
                                - btMax(btScalar(0), cur);
                            if (need > btScalar(12))
                                other->applyCentralImpulse((pushDir * (need * btScalar(0.65))) / other->getInvMass());
                        }
                    }
                }

                hit->applyCentralImpulse(centralImpulse);
                hit->applyImpulse(pointImpulse, arm);
                nudgedMask |= (1u << frag);
                ++mFootNudgeCount;
                if (contact.sliding)
                    ++mSlideCorpseHitCount;
            }
            return nudgedMask;
        }

        bool corpseImpulse(std::size_t part, const btVector3& point,
            const btVector3& localDeltaV, const btVector3& carryDeltaV, bool isMelee) override
        {
            if (part >= mBodies.size() || !RagdollEnhancement::finite(point)
                || !RagdollEnhancement::finite(localDeltaV) || !RagdollEnhancement::finite(carryDeltaV)
                || localDeltaV.length2() > btScalar(800) * 800 || carryDeltaV.length2() > btScalar(500) * 500)
                return false;
            auto* hit = mBodies[part];
            if (!hit || !hit->isInWorld() || hit->isStaticOrKinematicObject()
                || !std::isfinite(hit->getInvMass()) || hit->getInvMass() <= 0
                || hit->getLinearFactor() != btVector3(1, 1, 1))
                return false;

            std::vector<btRigidBody*> fragmentBodies;
            fragmentBodies.reserve(mBodies.size());
            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                auto* b = mBodies[i];
                if (sameFragment(part, i) && b && b->isInWorld() && !b->isStaticOrKinematicObject()
                    && std::isfinite(b->getInvMass()) && b->getInvMass() > 0
                    && b->getLinearFactor() == btVector3(1, 1, 1))
                    fragmentBodies.push_back(b);
            }
            if (fragmentBodies.empty())
                return false;

            const btVector3 localTotalImpulse = localDeltaV / hit->getInvMass();
            if (!RagdollEnhancement::finite(localTotalImpulse)
                || localTotalImpulse.length2() > btScalar(120000) * 120000)
                return false;

            btVector3 pointImpulse = localTotalImpulse * btScalar(0.35);
            const btVector3 arm = point - hit->getCenterOfMassPosition();
            btVector3 angular = (hit->getInvInertiaTensorWorld() * arm.cross(pointImpulse)) * hit->getAngularFactor();
            if (!RagdollEnhancement::finite(arm) || !RagdollEnhancement::finite(angular)
                || !RagdollEnhancement::finite(angular.length2()))
                return false;
            constexpr btScalar maxSpin = btScalar(6);
            if (angular.length2() > maxSpin * maxSpin)
                pointImpulse *= maxSpin / angular.length();
            const btVector3 centralImpulse = localTotalImpulse - pointImpulse;

            const unsigned frag = fragmentIndex(part);
            const bool wasAsleep = std::none_of(fragmentBodies.begin(), fragmentBodies.end(),
                [](const btRigidBody* b) { return b->isActive(); });
            for (auto* b : fragmentBodies)
                b->activate(true);
            if (frag < mFootWakeTime.size() && (wasAsleep || mFootWakeTime[frag] >= btScalar(0)))
                resetFragmentSettle(frag, true);

            if (fragmentBodies.size() > 1 && carryDeltaV.length2() > btScalar(1e-4))
            {
                for (auto* b : fragmentBodies)
                    if (b != hit)
                        b->applyCentralImpulse(carryDeltaV / b->getInvMass());
            }
            hit->applyCentralImpulse(centralImpulse);
            hit->applyImpulse(pointImpulse, arm);
            if (isMelee)
                ++mMeleeCorpseHitCount;
            else
                ++mThrownCorpseHitCount;
            return true;
        }

        bool corpseImpulseAtPoint(const btVector3& point,
            const btVector3& localDeltaV, const btVector3& carryDeltaV, bool isMelee,
            unsigned ignoredFragmentMask = 0) override
        {
            if (mBodies.empty() || !RagdollEnhancement::finite(point))
                return false;
            std::size_t bestPart = mBodies.size();
            btScalar bestDist2 = BT_LARGE_FLOAT;
            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                const btRigidBody* body = mBodies[i];
                if (!body || !body->isInWorld())
                    continue;
                const btScalar d2 = (body->getWorldTransform().getOrigin() - point).length2();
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

        bool groundFinisherImpulse(const btVector3& point, btScalar strength, bool pullOut) override
        {
            if (mBodies.empty() || !RagdollEnhancement::finite(point) || !std::isfinite(strength))
                return false;
            std::size_t bestPart = mBodies.size();
            btScalar bestDist2 = BT_LARGE_FLOAT;
            for (std::size_t i = 0; i < mBodies.size(); ++i)
            {
                const btRigidBody* body = mBodies[i];
                if (!body || !body->isInWorld() || body->isStaticOrKinematicObject()
                    || !std::isfinite(body->getInvMass()) || body->getInvMass() <= 0
                    || body->getLinearFactor() != btVector3(1, 1, 1))
                    continue;
                const btScalar d2 = (body->getWorldTransform().getOrigin() - point).length2();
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
                if (sameFragment(bestPart, i) && b && b->isInWorld() && !b->isStaticOrKinematicObject()
                    && std::isfinite(b->getInvMass()) && b->getInvMass() > 0
                    && b->getLinearFactor() == btVector3(1, 1, 1))
                    activeParts.push_back(i);
            }
            if (activeParts.empty())
                return false;

            for (std::size_t i : activeParts)
                mBodies[i]->activate(true);
            resetFragmentSettle(frag, true);
            if (frag < mFragmentSettled.size())
                mFragmentSettled[frag] = false;

            const btScalar s = btClamped(strength, btScalar(0.5), btScalar(1.6));
            std::uint64_t rng = mGeneration * 0x9e3779b97f4a7c15ULL
                ^ (static_cast<std::uint64_t>(++mImpactCount) * 0xbf58476d1ce4e5b9ULL)
                ^ (pullOut ? 0x94d049bb133111ebULL : 0ULL);
            const auto nextUnit = [&]() -> btScalar {
                rng ^= rng >> 12;
                rng ^= rng << 25;
                rng ^= rng >> 27;
                return btScalar(rng & 0xffff) / btScalar(65535);
            };
            const auto signedUnit = [&]() -> btScalar { return nextUnit() * btScalar(2) - btScalar(1); };

            const btVector3 anchor = mBodies[bestPart]->getCenterOfMassPosition();
            const bool humanoid = !mCreature && mBodies.size() == 11;

            const auto applyBodyJolt = [&](btRigidBody* b, const btVector3& deltaV, const btVector3& deltaW) {
                if (deltaV.length2() > btScalar(1e-6))
                    b->applyCentralImpulse(deltaV / b->getInvMass());
                if (deltaW.length2() > btScalar(1e-6))
                {
                    const btVector3 nextW = b->getAngularVelocity() + deltaW;
                    if (RagdollEnhancement::finite(nextW) && nextW.length2() <= btScalar(144))
                        b->setAngularVelocity(nextW);
                }
            };

            if (pullOut)
            {
                // Extracting a buried blade briefly lifts the chest and adjoining shoulders/head
                // a few centimetres before gravity drops the corpse limp again.
                for (std::size_t i : activeParts)
                {
                    auto* b = mBodies[i];
                    btScalar lift = 0;
                    btScalar spin = 0;
                    if (humanoid)
                    {
                        if (i == 1) { lift = btScalar(85); spin = btScalar(2.0); }
                        else if (i == 0 || i == 2) { lift = btScalar(48); spin = btScalar(1.5); }
                        else if (i == 3 || i == 5) { lift = btScalar(44); spin = btScalar(1.2); }
                        else if (i == 4 || i == 6) { lift = btScalar(28); spin = btScalar(1.0); }
                    }
                    else
                    {
                        lift = (i == bestPart) ? btScalar(55) : btScalar(22);
                        spin = (i == bestPart) ? btScalar(1.4) : btScalar(0.6);
                    }
                    if (lift <= 0)
                        continue;
                    const btScalar jitter = btScalar(0.88) + btScalar(0.24) * nextUnit();
                    const btVector3 deltaV(signedUnit() * btScalar(6) * s, signedUnit() * btScalar(6) * s,
                        lift * s * jitter);
                    const btVector3 deltaW(signedUnit() * spin * s, signedUnit() * spin * s,
                        signedUnit() * spin * btScalar(0.5) * s);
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
                btVector3 radial = b->getCenterOfMassPosition() - anchor;
                radial.setZ(0);
                const btScalar rlen = radial.length();
                if (rlen > btScalar(1e-3))
                    radial /= rlen;
                else
                    radial.setValue(signedUnit(), signedUnit(), 0);

                const btScalar jitter = btScalar(0.85) + btScalar(0.30) * nextUnit();
                btVector3 deltaV(0, 0, 0);
                btVector3 deltaW(0, 0, 0);

                if (humanoid)
                {
                    switch (i)
                    {
                        case 1: // Spine1 / Chest: pinned down beneath the strike
                            deltaV = btVector3(signedUnit() * btScalar(10) * s, signedUnit() * btScalar(10) * s,
                                btScalar(-60) * s);
                            deltaW = btVector3(signedUnit() * btScalar(2.2) * s, signedUnit() * btScalar(2.2) * s,
                                signedUnit() * btScalar(1.0) * s);
                            break;
                        case 0: // Pelvis: braced down, minimal planar drift
                            deltaV = btVector3(signedUnit() * btScalar(8) * s, signedUnit() * btScalar(8) * s,
                                btScalar(-30) * s);
                            deltaW = btVector3(signedUnit() * btScalar(1.5) * s, signedUnit() * btScalar(1.5) * s,
                                signedUnit() * btScalar(0.7) * s);
                            break;
                        case 2: // Head: sharp jolt up and back off the floor
                            deltaV = radial * (btScalar(34) * s * jitter)
                                + btVector3(0, 0, btScalar(130) * s * jitter);
                            deltaW = btVector3(signedUnit() * btScalar(4.8) * s, signedUnit() * btScalar(4.8) * s,
                                signedUnit() * btScalar(3.2) * s);
                            break;
                        case 3:
                        case 5: // Upper arms
                            deltaV = radial * (btScalar(24) * s * jitter)
                                + btVector3(0, 0, btScalar(72) * s * jitter);
                            deltaW = btVector3(signedUnit() * btScalar(2.8) * s, signedUnit() * btScalar(2.8) * s,
                                signedUnit() * btScalar(1.8) * s);
                            break;
                        case 4:
                        case 6: // Forearms / hands: strongest visible recoil spasm
                            deltaV = radial * (btScalar(40) * s * jitter)
                                + btVector3(0, 0, btScalar(110) * s * jitter);
                            deltaW = btVector3(signedUnit() * btScalar(4.0) * s, signedUnit() * btScalar(4.0) * s,
                                signedUnit() * btScalar(2.5) * s);
                            break;
                        case 7:
                        case 9: // Thighs
                            deltaV = radial * (btScalar(16) * s * jitter)
                                + btVector3(0, 0, btScalar(52) * s * jitter);
                            deltaW = btVector3(signedUnit() * btScalar(2.0) * s, signedUnit() * btScalar(2.0) * s,
                                signedUnit() * btScalar(1.2) * s);
                            break;
                        case 8:
                        case 10: // Calves / feet
                            deltaV = radial * (btScalar(30) * s * jitter)
                                + btVector3(0, 0, btScalar(88) * s * jitter);
                            deltaW = btVector3(signedUnit() * btScalar(3.2) * s, signedUnit() * btScalar(3.2) * s,
                                signedUnit() * btScalar(2.0) * s);
                            break;
                    }
                }
                else
                {
                    if (i == bestPart)
                    {
                        deltaV = btVector3(signedUnit() * btScalar(10) * s, signedUnit() * btScalar(10) * s,
                            btScalar(-55) * s);
                        deltaW = btVector3(signedUnit() * btScalar(2.0) * s, signedUnit() * btScalar(2.0) * s,
                            signedUnit() * btScalar(1.0) * s);
                    }
                    else
                    {
                        deltaV = radial * (btScalar(26) * s * jitter)
                            + btVector3(0, 0, btScalar(75) * s * jitter);
                        deltaW = btVector3(signedUnit() * btScalar(2.8) * s, signedUnit() * btScalar(2.8) * s,
                            signedUnit() * btScalar(1.5) * s);
                    }
                }
                applyBodyJolt(b, deltaV, deltaW);
            }
            return true;
        }

        void inherit(const RagdollStepAction& previous, btTypedConstraint* removed,
            btCollisionWorld* world = nullptr) override
        {
            // Called exclusively inside the scheduler's detach transaction.
            const auto& old = static_cast<const JointFriction&>(previous);
            mBodies = old.mBodies; mConfig = old.mConfig; mGeneration = old.mGeneration;
            mCreature = old.mCreature;
            mWaterBodies = old.mWaterBodies;
            mShapes = old.mShapes; // Part owns both shapes across the head-cut controller handoff.
            mSerial = old.mSerial; mSeen = old.mSeen; mSeenCursor = old.mSeenCursor;
            mImpactCount = old.mImpactCount; mDuplicateCount = old.mDuplicateCount;
            mInvalidCount = old.mInvalidCount; mImpactCapHits = old.mImpactCapHits;
            mDampingCapHits = old.mDampingCapHits; mMinDampingScale = old.mMinDampingScale;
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
            resetAllFragmentSettle();
            mPendingCheckAccum = btScalar(0.05);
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

        // Lift by the submerged share of each part, and the thick drag that stops a body in water.
        void applyWater(btScalar dt)
        {
            if (!mConfig.waterEnabled || dt <= 0) return;
            constexpr btScalar gravity = 627.2f, linearDrag = 2.2f, angularDrag = 3.f;
            for (const auto& [body, density] : mWaterBodies)
            {
                const btScalar inverseMass = body->getInvMass();
                if (!body->isActive() || inverseMass <= 0 || body->isStaticOrKinematicObject()) continue;
                btVector3 lo, hi;
                body->getCollisionShape()->getAabb(body->getWorldTransform(), lo, hi);
                const btScalar height = hi.z() - lo.z();
                const btScalar submerged = height > 1e-3f
                    ? btClamped((btScalar(mConfig.waterHeight) - lo.z()) / height, btScalar(0), btScalar(1)) : btScalar(0);
                if (submerged <= 0) continue;
                body->applyCentralImpulse(btVector3(0, 0, gravity * dt * submerged / (density * inverseMass)));
                body->setLinearVelocity(body->getLinearVelocity() * btExp(-linearDrag * submerged * dt));
                body->setAngularVelocity(body->getAngularVelocity() * btExp(-angularDrag * submerged * dt));
            }
        }

        void updateAction(btCollisionWorld* world, btScalar dt) override
        {
            // A sleeping pose cannot separate a pending collision pair. External
            // kicks/configuration wake it; explicit filter changes still flush below.
            if (!mCollisionFiltersDirty
                && std::none_of(mBodies.begin(), mBodies.end(), [](const auto* body) { return body->isActive(); }))
            {
                for (std::size_t i = 0; i < mBodies.size(); ++i)
                    if (const unsigned frag = fragmentIndex(i); frag < mFragmentSettled.size())
                        mFragmentSettled[frag] = true;
                mFootWakeTime.fill(btScalar(-1));
                mFootQuietTime.fill(btScalar(0));
                return;
            }
            settleFootWokenFragments(world, dt);
            // Keep detached-fragment and severed-head clearance responsive every step
            // (guarded by O(1) AABB check first; only a few pairs exist briefly after a cut).
            if (!mFragmentCollisionPending.empty())
            {
                for (auto it = mFragmentCollisionPending.begin(); it != mFragmentCollisionPending.end();)
                {
                    const auto [a, b] = *it;
                    const bool clear = aabbClear(mBodies[a], mBodies[b], btScalar(.01))
                        || [&]() {
                            const auto distance = separation(mBodies[a], mBodies[b]);
                            return std::isfinite(distance) && distance < BT_LARGE_FLOAT && distance >= btScalar(.01);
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
                    bool clear = aabbClear(headBody, otherBody, btScalar(.01));
                    if (!clear && mConfig.enabled)
                        clear = separation(headBody, otherBody) >= btScalar(.01);
                    if (!clear) { ++it; continue; }
                    allowCollision(headBody, otherBody, true);
                    mHeadCollisionPairsEnabled.fetch_add(1, std::memory_order_relaxed);
                    it = mHeadCollisionPending.erase(it);
                }
            mPendingCheckAccum += dt;
            const bool runPendingChecks = mPendingCheckAccum >= btScalar(0.04);
            if (runPendingChecks)
                mPendingCheckAccum = btScalar(0);
            if (mConfig.enabled)
            {
                if (runPendingChecks && !mPendingCollisionPairs.empty())
                {
                    for (auto it = mPendingCollisionPairs.begin(); it != mPendingCollisionPairs.end();)
                    {
                        auto [a, b] = *it;
                        if (!aabbClear(mBodies[a], mBodies[b], btScalar(.15))
                            && separation(mBodies[a], mBodies[b]) < btScalar(.15))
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
            // Standard ragdoll friction, mass-weighted on the angular part.
            // Creatures use plain joints without the anatomical NPC controller; keep creature
            // damping gentle so raised arms fall under gravity and knees/spine fold naturally,
            // while keeping NPC baseline behavior unchanged from main.
            const btScalar fraction = 1 - std::exp((mCreature ? btScalar(-2.2) : btScalar(-14)) * dt);
            for (const auto& [a, b] : mPairs)
            {
                if (!a->isActive() && !b->isActive()) continue;
                const auto relative = b->getAngularVelocity() - a->getAngularVelocity();
                if (relative.length2() < btScalar(1e-4)) continue;
                const auto ma = a->getInvMass() > 0 ? 1 / a->getInvMass() : 0;
                const auto mb = b->getInvMass() > 0 ? 1 / b->getInvMass() : 0;
                if (ma + mb <= 0) continue;
                const auto change = relative * fraction;
                a->setAngularVelocity(a->getAngularVelocity() + change * (mb / (ma + mb)));
                b->setAngularVelocity(b->getAngularVelocity() - change * (ma / (ma + mb)));
            }
        }

        std::map<std::string, double> snapshot() const override
        {
            unsigned active = 0;
            for (auto* body : mBodies) active += body->isActive();
            btScalar liveSelfPen = mCurrentSelfPenetration;
            if (mConfig.enabled && mConfig.selfCollision)
            {
                liveSelfPen = 0;
                for (auto [a, b] : mCollisionPairs)
                    if (!aabbClear(mBodies[a], mBodies[b], btScalar(0)))
                        liveSelfPen = btMax(liveSelfPen, -separation(mBodies[a], mBodies[b]));
                for (auto [a, b] : mPendingCollisionPairs)
                    if (!aabbClear(mBodies[a], mBodies[b], btScalar(0)))
                        liveSelfPen = btMax(liveSelfPen, -separation(mBodies[a], mBodies[b]));
            }
            const btScalar reportedMaxSelfPen = btMax(mMaxSelfPenetration, liveSelfPen);
            std::map<std::string, double> result{ {"enabled", mConfig.enabled}, {"softStops", mConfig.enabled && mConfig.softStops},
                {"neutralPose", mConfig.enabled && mConfig.neutralPose}, {"limbResponse", mConfig.enabled && mConfig.limbResponse},
                {"selfCollision", mConfig.enabled && mConfig.selfCollision}, {"generation", double(mGeneration)},
                {"impactCount", double(mImpactCount)}, {"duplicateCount", double(mDuplicateCount)},
                {"simulatedAge", mSimulatedAge},
                {"fragmentKickCount", double(mFragmentKickCount)}, {"footNudgeCount", double(mFootNudgeCount)},
                {"slideCorpseHitCount", double(mSlideCorpseHitCount)}, {"meleeCorpseHitCount", double(mMeleeCorpseHitCount)},
                {"thrownCorpseHitCount", double(mThrownCorpseHitCount)}, {"lastKickMass", mLastKickMass},
                {"lastKickPart", double(mLastKickPart)}, {"lastKickLocalSpeed", mLastKickLocalSpeed},
                {"lastKickVelocityX", mLastKickVelocity.x()}, {"lastKickVelocityY", mLastKickVelocity.y()},
                {"lastKickVelocityZ", mLastKickVelocity.z()}, {"lastKickPointX", mLastKickPoint.x()},
                {"lastKickPointY", mLastKickPoint.y()}, {"lastKickPointZ", mLastKickPoint.z()},
                {"fragmentCollisionPairsEnabled", mFragmentCollisionPairsEnabled.load(std::memory_order_relaxed)},
                {"fragmentCollisionPairsPending", double(mFragmentCollisionPending.size())},
                {"limbsMask", mSeveredLimbsMask},
                {"invalidCount", double(mInvalidCount)}, {"impactCapHits", double(mImpactCapHits)},
                {"dampingCapHits", double(mDampingCapHits)}, {"minDampingScale", mMinDampingScale},
                {"lastImpulseX", mLastImpulse.x()}, {"lastImpulseY", mLastImpulse.y()},
                {"lastImpulseZ", mLastImpulse.z()}, {"lastImpulseMagnitude", mLastImpulse.length()},
                {"lastPrimaryAngularImpulseMagnitude", mLastPrimaryAngularImpulse.length()},
                {"lastProceduralAngularImpulse", mLastProceduralH}, {"lastImpactScale", mLastImpactScale},
                {"activeJoints", double(mLinks.size())}, {"collisionPairs", double(mCollisionPairs.size())},
                {"pendingCollisionPairs", double(mPendingCollisionPairs.size())}, {"maxSoftTorque", mMaxSoftTorque},
                {"maxToneTorque", mMaxToneTorque}, {"maxAddedAngularSpeed", mMaxAddedAngularSpeed},
                {"maxSelfPenetration", reportedMaxSelfPen}, {"selfPenetration", liveSelfPen},
                {"initialAngularViolation", mInitialAngularViolation}, {"activeBodies", active} };
            unsigned availableHandProxies = 0, activeHandProxies = 0;
            unsigned availableFootProxies = 0, activeFootProxies = 0;
            for (const auto& shape : mShapes)
            {
                const bool enhanced = shape.body->getCollisionShape() == shape.enhanced;
                const bool foot = shape.kind == RagdollShapeControl::Kind::Foot;
                if (foot) { ++availableFootProxies; activeFootProxies += enhanced; }
                else { ++availableHandProxies; activeHandProxies += enhanced; }
                const std::string prefix = std::string(foot ? "foot" : "hand") + std::to_string(shape.part) + ".";
                result[prefix + "active"] = enhanced;
                result[prefix + "baselineShape"] = shape.body->getCollisionShape() == shape.baseline;
                result[prefix + "sourceVertices"] = shape.surfaceVertices.size();
                result[prefix + "hullVertices"] = shape.hullVertices;
                // Project the frozen activation surface through the latest physical
                // body pose. These are not interpolated render-vertex measurements.
                btVector3 meshLowest(0, 0, BT_LARGE_FLOAT);
                for (const auto& vertex : shape.surfaceVertices)
                {
                    const auto world = shape.body->getWorldTransform() * vertex;
                    if (world.z() < meshLowest.z())
                        meshLowest = world;
                }
                const auto& bodyWorld = shape.body->getWorldTransform();
                const btVector3 localDown = bodyWorld.getBasis().transpose() * btVector3(0, 0, -1);
                // A rotated cached local AABB can extend well below a convex
                // surface. Query the actual support point, including its margin.
                const auto support = bodyWorld * static_cast<const btConvexShape*>(
                    shape.body->getCollisionShape())->localGetSupportingVertex(localDown);
                result[prefix + "physicalMeshLowestX"] = meshLowest.x();
                result[prefix + "physicalMeshLowestY"] = meshLowest.y();
                result[prefix + "physicalMeshLowestZ"] = meshLowest.z();
                result[prefix + "physicalProxyBottomZ"] = support.z();
                const auto& expectedInertia = enhanced ? shape.enhancedInertia : shape.baselineInertia;
                const btVector3 expectedInverse(1 / expectedInertia.x(), 1 / expectedInertia.y(),
                    1 / expectedInertia.z());
                result[prefix + "localInertiaError"]
                    = (shape.body->getInvInertiaDiagLocal() - expectedInverse).length();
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
                const auto frame = link.joint->getRigidBodyA().getWorldTransform() * link.joint->getAFrame();
                result[prefix + "rotationX"] = rotation.x();
                result[prefix + "rotationY"] = rotation.y();
                result[prefix + "rotationZ"] = rotation.z();
                result[prefix + "neutralX"] = neutral.x();
                result[prefix + "neutralY"] = neutral.y();
                result[prefix + "neutralZ"] = neutral.z();
                result[prefix + "neutralError"] = RagdollEnhancement::rotationVector(link.neutral * current.inverse()).length();
                result[prefix + "hardSwing1"] = link.joint->getSwingSpan1();
                result[prefix + "hardSwing2"] = link.joint->getSwingSpan2();
                result[prefix + "hardTwist"] = link.joint->getTwistSpan();
                result[prefix + "softWidth"] = mConfig.enabled && mConfig.softStops ? link.soft.widthRad : 0;
                for (int axis = 0; axis < 3; ++axis)
                    result[prefix + "allowedAxis" + std::to_string(axis)] =
                        link.joint->allowedTorqueWorld(frame.getBasis().getColumn(axis)).length2() > btScalar(.5);
            }
            return result;
        }

        void debugDraw(btIDebugDraw* draw) override
        {
            if (!draw || !mConfig.enabled) return;
            for (const auto& link : mLinks)
            {
                const auto frame = link.joint->getRigidBodyA().getWorldTransform() * link.joint->getAFrame();
                for (int axis = 0; axis < 3; ++axis)
                {
                    btVector3 color(0, 0, 0); color[axis] = 1;
                    draw->drawLine(frame.getOrigin(), frame.getOrigin() + frame.getBasis().getColumn(axis) * 8, color);
                }
            }
        }

    private:
        unsigned supportedFragmentMask(btCollisionWorld* world, unsigned* penetrating = nullptr) const
        {
            if (!world || !world->getDispatcher())
                return 0;
            const auto partIndex = [this](const btCollisionObject* body) {
                return std::find(mBodies.begin(), mBodies.end(), body) - mBodies.begin();
            };
            unsigned result = 0;
            auto* dispatcher = world->getDispatcher();
            for (int i = 0; i < dispatcher->getNumManifolds(); ++i)
            {
                const auto* manifold = dispatcher->getManifoldByIndexInternal(i);
                const auto* a = manifold->getBody0();
                const auto* b = manifold->getBody1();
                if (!a->hasContactResponse() || !b->hasContactResponse())
                    continue;
                const std::size_t ia = partIndex(a), ib = partIndex(b);
                const bool ownsA = ia < mBodies.size(), ownsB = ib < mBodies.size();
                if ((!ownsA && !ownsB) || (ownsA && ownsB && sameFragment(ia, ib)))
                    continue;
                for (int c = 0; c < manifold->getNumContacts(); ++c)
                {
                    const auto& contact = manifold->getContactPoint(c);
                    if (contact.getDistance() > btScalar(.25))
                        continue;
                    if (penetrating && ownsA != ownsB && contact.getDistance() < btScalar(-1)
                        && a->getBroadphaseHandle() && b->getBroadphaseHandle()
                        && a->getBroadphaseHandle()->m_collisionFilterGroup == CollisionType_Dynamic
                        && b->getBroadphaseHandle()->m_collisionFilterGroup == CollisionType_Dynamic)
                    {
                        if (ownsA)
                            *penetrating |= 1u << fragmentIndex(ia);
                        if (ownsB)
                            *penetrating |= 1u << fragmentIndex(ib);
                    }
                    if (ownsA && contact.m_normalWorldOnB.z() > btScalar(.45))
                        result |= 1u << fragmentIndex(ia);
                    if (ownsB && contact.m_normalWorldOnB.z() < btScalar(-.45))
                        result |= 1u << fragmentIndex(ib);
                }
            }
            return result;
        }

        void settleFootWokenFragments(btCollisionWorld* world, btScalar dt)
        {
            if (!std::isfinite(dt) || dt <= btScalar(0))
                return;
            // Reuse solved contact manifolds: no extra raycasts or GJK queries.
            // Read them at most once per controller, and only for slow fragments.
            std::optional<unsigned> supported;
            unsigned penetrating = 0;
            for (unsigned frag = 0; frag < mFootWakeTime.size(); ++frag)
            {
                bool hasBodies = false;
                bool anyActive = false;
                bool allQuiet = true;
                bool allSlow = true;
                btVector3 comSum(0, 0, 0);
                btVector3 velSum(0, 0, 0);
                btScalar massSum = 0;
                for (std::size_t i = 0; i < mBodies.size(); ++i)
                {
                    if (fragmentIndex(i) != frag)
                        continue;
                    auto* body = mBodies[i];
                    if (!body || !body->isInWorld() || body->isStaticOrKinematicObject())
                        continue;
                    hasBodies = true;
                    const btScalar invM = body->getInvMass();
                    if (invM > btScalar(0))
                    {
                        const btScalar m = btScalar(1) / invM;
                        comSum += body->getCenterOfMassPosition() * m;
                        velSum += body->getLinearVelocity() * m;
                        massSum += m;
                    }
                    if (!body->isActive())
                        continue;
                    anyActive = true;
                    const btScalar linSq = body->getLinearVelocity().length2();
                    const btScalar angSq = body->getAngularVelocity().length2();
                    if (linSq > btScalar(49) || angSq > btScalar(1.2))
                        allQuiet = false;
                    if (linSq > btScalar(225) || angSq > btScalar(6.25))
                        allSlow = false;
                }
                if (!hasBodies)
                    continue;
                if (!anyActive)
                {
                    mFragmentSettled[frag] = true;
                    mFootWakeTime[frag] = btScalar(-1);
                    mFootQuietTime[frag] = btScalar(0);
                    mFragActiveAge[frag] = btScalar(0);
                    mFragInPlaceTime[frag] = btScalar(0);
                    mFragAnchorValid[frag] = false;
                    mFragResting[frag] = false;
                    continue;
                }

                const btVector3 com = massSum > btScalar(0) ? (comSum / massSum) : btVector3(0, 0, 0);
                const btVector3 comVel = massSum > btScalar(0) ? (velSum / massSum) : btVector3(0, 0, 0);
                const bool fallingOrFlying = std::abs(comVel.z()) > btScalar(22)
                    || (comVel.x() * comVel.x() + comVel.y() * comVel.y()) > btScalar(35 * 35);

                bool grounded = false;
                if (std::abs(comVel.z()) <= btScalar(22))
                {
                    if (!supported)
                        supported = supportedFragmentMask(world, &penetrating);
                    grounded = (*supported & (1u << frag)) != 0;
                }
                if (!grounded)
                {
                    // A small velocity can be buoyant drift, an apex, or motion
                    // just after losing a ledge. Never damp or force-sleep it as
                    // a grounded corpse, and discard previously latched timers.
                    mFootQuietTime[frag] = btScalar(0);
                    mFragActiveAge[frag] = btScalar(0);
                    mFragInPlaceTime[frag] = btScalar(0);
                    mFragAnchorValid[frag] = false;
                    mFragResting[frag] = false;
                    continue;
                }

                if (penetrating & (1u << frag))
                {
                    // Low COM motion is not proof of rest when two corpses
                    // still overlap deeply. Let bounded contacts separate the
                    // chains before either Bullet or our in-place timer sleeps
                    // them. Disable neutral springs while they find support.
                    mFootQuietTime[frag] = btScalar(0);
                    mFragInPlaceTime[frag] = btScalar(0);
                    mFragAnchorValid[frag] = false;
                    mFragResting[frag] = true;
                    for (std::size_t i = 0; i < mBodies.size(); ++i)
                        if (fragmentIndex(i) == frag && mBodies[i] && !mBodies[i]->isStaticOrKinematicObject())
                            mBodies[i]->activate(true);
                    continue;
                }

                mFragActiveAge[frag] += dt;
                if (!mFragAnchorValid[frag] || fallingOrFlying)
                {
                    mFragAnchorPos[frag] = com;
                    mFragAnchorAge[frag] = btScalar(0);
                    mFragAnchorValid[frag] = true;
                    mFragInPlaceTime[frag] = btScalar(0);
                    mFragResting[frag] = false;
                }
                else
                {
                    mFragAnchorAge[frag] += dt;
                    const btScalar driftSq = (com - mFragAnchorPos[frag]).length2();
                    const btScalar maxDrift = mCreature ? btScalar(8.0) : btScalar(3.0);
                    if (driftSq > maxDrift * maxDrift)
                    {
                        mFragAnchorPos[frag] = com;
                        mFragAnchorAge[frag] = btScalar(0);
                        mFragInPlaceTime[frag] = btScalar(0);
                        mFragResting[frag] = false;
                    }
                    else
                    {
                        mFragInPlaceTime[frag] += dt;
                    }
                }

                // Track post-settle passive wakeups through the fast foot-wake settle path too.
                if (mFootWakeTime[frag] < btScalar(0) && mFragmentSettled[frag])
                {
                    mFootWakeTime[frag] = btScalar(0);
                    mFootQuietTime[frag] = btScalar(0);
                }
                if (mFootWakeTime[frag] >= btScalar(0))
                    mFootWakeTime[frag] += dt;

                // Progressive settling for BOTH initial death falls and later passive wakeups:
                // once a corpse's COM has stopped translating on the floor, cut joint springs
                // and smoothly damp micro-jitter so multi-hull creature corpses never tremble
                // forever or lock the solver in 240 Hz.
                const bool footSettle = mFootWakeTime[frag] > btScalar(0.5) && allSlow;
                const bool inPlaceSettle = !fallingOrFlying
                    && ((allSlow && mFragInPlaceTime[frag] >= btScalar(0.45))
                        || (mCreature && mFragInPlaceTime[frag] >= btScalar(0.95))
                        || (!mCreature && mFragInPlaceTime[frag] >= btScalar(1.6)));

                if (footSettle || inPlaceSettle)
                {
                    mFragResting[frag] = true;
                    const btScalar settleAge = btMax(mFragInPlaceTime[frag], mFootWakeTime[frag]);
                    const btScalar ramp = btClamped((settleAge - btScalar(0.45)) / btScalar(0.9), btScalar(0), btScalar(1));
                    const btScalar rate = btScalar(4.0) + btScalar(11.0) * ramp;
                    const btScalar damp = btExp(-rate * dt);
                    for (std::size_t i = 0; i < mBodies.size(); ++i)
                    {
                        if (fragmentIndex(i) != frag)
                            continue;
                        auto* body = mBodies[i];
                        if (!body || !body->isActive() || body->isStaticOrKinematicObject())
                            continue;
                        body->setLinearVelocity(body->getLinearVelocity() * damp);
                        body->setAngularVelocity(body->getAngularVelocity() * damp);
                    }
                }

                if (allQuiet && !fallingOrFlying)
                    mFootQuietTime[frag] += dt;
                else if (!allSlow || fallingOrFlying)
                    mFootQuietTime[frag] = btScalar(0);

                const btScalar quietThreshold = (mFootWakeTime[frag] >= btScalar(0) || mCreature)
                    ? btScalar(0.45) : btScalar(0.8);
                const btScalar forceThreshold = mCreature ? btScalar(1.85) : btScalar(3.0);
                const bool forceSleepInPlace = (!fallingOrFlying
                    && mFragInPlaceTime[frag] >= forceThreshold);
                if (mFootQuietTime[frag] >= quietThreshold || forceSleepInPlace)
                {
                    for (std::size_t i = 0; i < mBodies.size(); ++i)
                    {
                        if (fragmentIndex(i) != frag)
                            continue;
                        auto* body = mBodies[i];
                        if (!body || !body->isInWorld() || body->isStaticOrKinematicObject())
                            continue;
                        body->setLinearVelocity(btVector3(0, 0, 0));
                        body->setAngularVelocity(btVector3(0, 0, 0));
                        body->setInterpolationLinearVelocity(btVector3(0, 0, 0));
                        body->setInterpolationAngularVelocity(btVector3(0, 0, 0));
                        body->clearForces();
                        body->setDeactivationTime(btScalar(0));
                        body->setActivationState(ISLAND_SLEEPING);
                    }
                    mFragmentSettled[frag] = true;
                    // Keep quiet/in-place timers latched so two touching corpses in a pile
                    // cannot ping-pong each other awake across consecutive substeps; any real
                    // impulse/kick/nudge or fast motion clears them via resetFragmentSettle().
                    mFootQuietTime[frag] = quietThreshold;
                    mFragInPlaceTime[frag] = btMax(mFragInPlaceTime[frag], forceThreshold);
                    mFragResting[frag] = true;
                }
            }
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
