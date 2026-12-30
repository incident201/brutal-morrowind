#ifndef OPENMW_MWPHYSICS_JOLTLISTENERS_H
#define OPENMW_MWPHYSICS_JOLTLISTENERS_H

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyActivationListener.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/SimShapeFilter.h>
#include <Jolt/Physics/Collision/CollideShape.h>

#include "fallingimpact.hpp"
#include "joltlayers.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace JPH
{
    class PhysicsSystem;
}

namespace MWPhysics
{
    // Contact callbacks run inside Jolt jobs. All gameplay changes, including
    // body removal, happen outside Update. Never call back into the world here.
    class ContactEvents final : public JPH::ContactListener, public JPH::SimShapeFilter
    {
    public:
        struct Contact
        {
            const JPH::Body* a;
            const JPH::Body* b;
            JPH::RVec3 point;
            JPH::Vec3 normal;
            JPH::Vec3 velocityA;
            JPH::Vec3 velocityB;
            JPH::Quat rotA;
            JPH::Quat rotB;
            float closingSpeed;
            float depth;
            bool fallingImpact;
            bool directImpact;
            float sourceIntoActor;
            float propNudge;
            std::uint64_t sequence;
        };

        float mSpeculativeContactDistance = 0.f;
        bool mCrowdIsolation = false;
        std::vector<JPH::BodyID> mFlyingBodyIds;
        struct SuperKickFilterEntry
        {
            JPH::CollisionGroup::GroupID ragdollGroup;
            JPH::BodyID attackerId;
        };
        std::vector<SuperKickFilterEntry> mSuperKickGroups;
        bool excluded(const JPH::Body& a, const JPH::Body& b) const
        {
            const std::uint64_t maskA = bloomBit(a.GetID());
            if ((mExcludedMask & maskA) == 0)
                return false;
            const std::uint64_t maskB = bloomBit(b.GetID());
            if ((mExcludedMask & maskB) == 0)
                return false;
            return mExcluded.contains(key(a, b));
        }
        void exclude(JPH::PhysicsSystem& world, const JPH::Body& a, const JPH::Body& b, float minimumTime = 0.f);
        void forget(JPH::PhysicsSystem& world, const JPH::Body& body);
        void expireExclusions(JPH::PhysicsSystem& world, float dt);
        int countExclusions(const JPH::Body& body) const;

        // Filter before both discrete collision detection and CCD. Rejecting
        // a whole pair in OnContactValidate is too late when Jolt's internal
        // edge collector is flushing several delayed hits for that pair.
        bool ShouldCollide(const JPH::Body& a, const JPH::Shape*, const JPH::SubShapeID&,
            const JPH::Body& b, const JPH::Shape*, const JPH::SubShapeID&) const override
        {
            return !excluded(a, b);
        }

        struct alignas(64) ContactStatsShard
        {
            std::atomic<std::uint64_t> validated{ 0 };
            std::atomic<std::uint64_t> rejected{ 0 };
            std::atomic<std::uint64_t> added{ 0 };
            std::atomic<std::uint64_t> persisted{ 0 };
            std::atomic<std::uint64_t> removed{ 0 };
            std::atomic<std::uint64_t> queued{ 0 };
            std::atomic<float> maxPenetration{ 0.f };
        };
        std::array<ContactStatsShard, 16> mStatsShards;

        struct ContactStatsSnapshot
        {
            std::uint64_t validated = 0;
            std::uint64_t rejected = 0;
            std::uint64_t added = 0;
            std::uint64_t persisted = 0;
            std::uint64_t removed = 0;
            std::uint64_t queued = 0;
            float maxPenetration = 0.f;
        };

        ContactStatsSnapshot takeStats()
        {
            ContactStatsSnapshot out;
            for (auto& shard : mStatsShards)
            {
                out.validated += shard.validated.exchange(0, std::memory_order_relaxed);
                out.rejected += shard.rejected.exchange(0, std::memory_order_relaxed);
                out.added += shard.added.exchange(0, std::memory_order_relaxed);
                out.persisted += shard.persisted.exchange(0, std::memory_order_relaxed);
                out.removed += shard.removed.exchange(0, std::memory_order_relaxed);
                out.queued += shard.queued.exchange(0, std::memory_order_relaxed);
                const float p = shard.maxPenetration.exchange(0.f, std::memory_order_relaxed);
                if (p > out.maxPenetration)
                    out.maxPenetration = p;
            }
            return out;
        }

        JPH::ValidateResult OnContactValidate(const JPH::Body& a, const JPH::Body& b,
            JPH::RVec3Arg, const JPH::CollideShapeResult& hit) override
        {
            auto& shard = mStatsShards[(a.GetID().GetIndex() ^ b.GetID().GetIndex()) & 15u];
            shard.validated.fetch_add(1, std::memory_order_relaxed);
            // On large one-sided triangles a speculative contact near the
            // GJK tolerance can report an inverted axis. Building a manifold
            // on the opposite face would pull the entire convex part through
            // the surface. Reject just that point, preserving valid neighbours.
            if (!b.IsDynamic())
            {
                const auto& face = hit.mShape2Face;
                if (face.size() == 3)
                {
                    const auto normal = (face[1] - face[0]).Cross(face[2] - face[0]);
                    const auto dot = normal.Dot(hit.mPenetrationAxis);
                    if (dot > 0.f && dot * dot > .25f * normal.LengthSq() * hit.mPenetrationAxis.LengthSq())
                    {
                        JPH::SubShapeID remainder;
                        const auto* leaf = b.GetShape()->GetLeafShape(hit.mSubShapeID2, remainder);
                        if (leaf && leaf->GetSubType() == JPH::EShapeSubType::Mesh)
                        {
                            shard.rejected.fetch_add(1, std::memory_order_relaxed);
                            return JPH::ValidateResult::RejectContact;
                        }
                    }
                }
                return JPH::ValidateResult::AcceptContact;
            }
            // In large corpse piles, prevent a gentle lateral graze from one active
            // ragdoll limb from cascading awake hundreds of sleeping neighbours.
            // Vertical support contacts and genuine impacts remain intact.
            if (mCrowdIsolation && a.IsDynamic() && a.IsActive() != b.IsActive()
                && a.GetObjectLayer() == ObjectLayers::RAGDOLL
                && b.GetObjectLayer() == ObjectLayers::RAGDOLL
                && a.GetCollisionGroup().GetGroupID() != b.GetCollisionGroup().GetGroupID())
            {
                const JPH::Body& active = a.IsActive() ? a : b;
                const JPH::Vec3 axis = hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
                const JPH::Vec3 dirActiveToSleep = a.IsActive() ? axis : -axis;
                const JPH::Vec3 vel = active.GetLinearVelocity();
                const float closing = vel.Dot(dirActiveToSleep);
                if (dirActiveToSleep.GetZ() >= -.45f && hit.mPenetrationDepth < 2.5f
                    && closing < 50.f && vel.LengthSq() < 80.f * 80.f)
                {
                    shard.rejected.fetch_add(1, std::memory_order_relaxed);
                    return JPH::ValidateResult::RejectAllContactsForThisBodyPair;
                }
            }
            return JPH::ValidateResult::AcceptAllContactsForThisBodyPair;
        }

        void OnContactAdded(const JPH::Body& a, const JPH::Body& b,
            const JPH::ContactManifold& manifold, JPH::ContactSettings& settings) override
        {
            auto& shard = mStatsShards[(a.GetID().GetIndex() ^ b.GetID().GetIndex()) & 15u];
            shard.added.fetch_add(1, std::memory_order_relaxed);
            updateMaxPenetration(shard, manifold.mPenetrationDepth);
            collect(a, b, manifold, settings, true);
        }

        void OnContactPersisted(const JPH::Body& a, const JPH::Body& b,
            const JPH::ContactManifold& manifold, JPH::ContactSettings& settings) override
        {
            auto& shard = mStatsShards[(a.GetID().GetIndex() ^ b.GetID().GetIndex()) & 15u];
            shard.persisted.fetch_add(1, std::memory_order_relaxed);
            updateMaxPenetration(shard, manifold.mPenetrationDepth);
            collect(a, b, manifold, settings, false);
        }

        void OnContactRemoved(const JPH::SubShapeIDPair& pair) override
        {
            auto& shard = mStatsShards[(pair.GetBody1ID().GetIndex() ^ pair.GetBody2ID().GetIndex()) & 15u];
            shard.removed.fetch_add(1, std::memory_order_relaxed);
        }

        template <class F>
        void consume(F&& callback)
        {
            std::size_t nonEmptyShards = 0;
            std::size_t total = 0;
            for (const auto& queue : mQueues)
            {
                if (!queue.contacts.empty())
                {
                    ++nonEmptyShards;
                    total += queue.contacts.size();
                }
            }
            if (nonEmptyShards <= 1)
            {
                for (auto& queue : mQueues)
                {
                    for (const auto& contact : queue.contacts)
                        callback(contact);
                    queue.contacts.clear();
                }
                return;
            }
            std::vector<const Contact*> ordered;
            ordered.reserve(total);
            for (const auto& queue : mQueues)
                for (const auto& contact : queue.contacts)
                    ordered.push_back(&contact);
            std::sort(ordered.begin(), ordered.end(),
                [](const Contact* lhs, const Contact* rhs) { return lhs->sequence < rhs->sequence; });
            for (const Contact* contact : ordered)
                callback(*contact);
            for (auto& queue : mQueues)
                queue.contacts.clear();
        }

    private:
        struct Exclusion
        {
            const JPH::Body* a;
            const JPH::Body* b;
            float minimumTime;
            bool checkedWhileAsleep = false;
            JPH::RVec3 checkedPosA = JPH::RVec3::sZero();
            JPH::Quat checkedRotA = JPH::Quat::sIdentity();
            JPH::RVec3 checkedPosB = JPH::RVec3::sZero();
            JPH::Quat checkedRotB = JPH::Quat::sIdentity();
        };

        // Read-only during Update. The simulation filter is installed only
        // while a released object or a separated fragment needs it.
        std::unordered_map<std::uint64_t, Exclusion> mExcluded;
        std::uint64_t mExcludedMask = 0;

        static std::uint64_t bloomBit(JPH::BodyID id)
        {
            return std::uint64_t(1) << (id.GetIndex() & 63u);
        }

        void rebuildExcludedMask()
        {
            std::uint64_t mask = 0;
            for (const auto& [_, pair] : mExcluded)
                mask |= bloomBit(pair.a->GetID()) | bloomBit(pair.b->GetID());
            mExcludedMask = mask;
        }

        bool isFlyingBody(JPH::BodyID id) const
        {
            return std::find(mFlyingBodyIds.begin(), mFlyingBodyIds.end(), id) != mFlyingBodyIds.end();
        }

        bool isSuperKickActorHit(const JPH::Body& link, const JPH::Body& actor) const
        {
            if (mSuperKickGroups.empty())
                return false;
            const auto group = link.GetCollisionGroup().GetGroupID();
            const auto actorId = actor.GetID();
            for (const auto& entry : mSuperKickGroups)
                if (entry.ragdollGroup == group && entry.attackerId != actorId)
                    return true;
            return false;
        }

        static void updateMaxPenetration(ContactStatsShard& shard, float depth)
        {
            float prev = shard.maxPenetration.load(std::memory_order_relaxed);
            while (depth > prev && !shard.maxPenetration.compare_exchange_weak(prev, depth, std::memory_order_relaxed))
            {
            }
        }

        // Partition by body pair so unrelated islands do not serialize on a
        // single queue, and pad each shard to a cache line to prevent false
        // sharing across Jolt worker threads.
        struct alignas(64) Queue
        {
            std::mutex mutex;
            std::vector<Contact> contacts;
        };
        std::array<Queue, 16> mQueues;

        static std::uint64_t key(const JPH::Body& a, const JPH::Body& b)
        {
            const auto first = a.GetID().GetIndexAndSequenceNumber();
            const auto second = b.GetID().GetIndexAndSequenceNumber();
            return (std::uint64_t(std::min(first, second)) << 32) | std::max(first, second);
        }

        static void conditionSupport(const JPH::Body& a, const JPH::Body& b, float normalZ,
            JPH::ContactSettings& settings)
        {
            // A heavy crate, creature limb or dense prop can be 10x-100x heavier
            // than a thin blade, plate or limb trapped against a one-sided floor.
            // Condition any high-mass-ratio or high-inertia-ratio downward contact
            // (including oblique impacts with |normalZ| > 0.2) in Jolt's ContactSettings
            // so position solving cannot crush or torque thin bodies through static meshes.
            if (!a.IsDynamic() || !b.IsDynamic() || std::abs(normalZ) <= .2f)
                return;
            const bool firstBelow = normalZ > 0.f;
            const auto& upper = firstBelow ? b : a;
            const auto& lower = firstBelow ? a : b;
            const auto upperGroup = Layers::group(upper.GetObjectLayer());
            const auto lowerGroup = Layers::group(lower.GetObjectLayer());
            if ((upperGroup != Layers::PROP && upperGroup != Layers::RAGDOLL)
                || (lowerGroup != Layers::PROP && lowerGroup != Layers::RAGDOLL))
                return;
            // Do not distort internal self-contacts of the same ragdoll.
            if (upperGroup == Layers::RAGDOLL && lowerGroup == Layers::RAGDOLL
                && upper.GetCollisionGroup().GetGroupID() == lower.GetCollisionGroup().GetGroupID())
                return;
            const bool thinLower = lower.GetShape()->GetInnerRadius() < 2.5f;
            const float maxRatio = thinLower ? 1.f : 3.f;
            const auto* lowerMp = lower.GetMotionProperties();
            const auto* upperMp = upper.GetMotionProperties();
            const float support = lowerMp->GetInverseMass();
            const float limit = maxRatio * upperMp->GetInverseMass();
            float massScale = support > limit ? (limit / support) : 1.f;
            float inertiaScale = massScale;
            if (thinLower)
            {
                const float lowerInvI = lowerMp->GetInverseInertiaDiagonal().ReduceMax();
                const float upperInvI = upperMp->GetInverseInertiaDiagonal().ReduceMax();
                constexpr float maxInertiaRatio = 6.f;
                if (lowerInvI > maxInertiaRatio * upperInvI && lowerInvI > 0.f)
                    inertiaScale = std::min(inertiaScale, (maxInertiaRatio * upperInvI) / lowerInvI);
            }
            if (massScale >= 1.f && inertiaScale >= 1.f)
                return;
            if (firstBelow)
            {
                settings.mInvMassScale1 = massScale;
                settings.mInvInertiaScale1 = inertiaScale;
            }
            else
            {
                settings.mInvMassScale2 = massScale;
                settings.mInvInertiaScale2 = inertiaScale;
            }
        }

        void collect(const JPH::Body& a, const JPH::Body& b, const JPH::ContactManifold& manifold,
            JPH::ContactSettings& settings, bool added)
        {
            conditionSupport(a, b, manifold.mWorldSpaceNormal.GetZ(), settings);
            // The kinematic hull stops rising links at first contact. Once
            // a step has put it inside a link, leave the downward load to
            // the force-limited feet so it cannot crush a limb into the floor.
            if ((a.GetObjectLayer() == ObjectLayers::ACTOR && b.GetObjectLayer() == ObjectLayers::RAGDOLL)
                || (b.GetObjectLayer() == ObjectLayers::ACTOR && a.GetObjectLayer() == ObjectLayers::RAGDOLL))
            {
                const auto& actor = a.GetObjectLayer() == ObjectLayers::ACTOR ? a : b;
                const auto towardsActor = &actor == &a ? -manifold.mWorldSpaceNormal : manifold.mWorldSpaceNormal;
                const auto point = manifold.GetWorldSpaceContactPointOn1(0);
                const auto& link = &actor == &a ? b : a;
                const bool underfoot = towardsActor.GetZ() > .5f && point.GetZ() < actor.GetCenterOfMassPosition().GetZ();
                const bool deep = manifold.mPenetrationDepth > mSpeculativeContactDistance;
                // Let a SuperKick projectile ragdoll pass through live victim capsules as a sensor
                // during this step so Jolt does not bounce it backward off an infinite-mass kinematic
                // NPC before afterSuperKickStep transfers momentum and knocks the victim down.
                if (isSuperKickActorHit(link, actor))
                    settings.mIsSensor = true;
                else if (underfoot || deep)
                    settings.mIsSensor |= (underfoot && deep)
                        || link.GetPointVelocity(point).Dot(towardsActor) <= 0.f;
            }
            float propNudge = 0.f;
            if ((a.GetObjectLayer() == ObjectLayers::ACTOR && Layers::group(b.GetObjectLayer()) == Layers::PROP)
                || (b.GetObjectLayer() == ObjectLayers::ACTOR && Layers::group(a.GetObjectLayer()) == Layers::PROP))
            {
                const auto& actor = a.GetObjectLayer() == ObjectLayers::ACTOR ? a : b;
                const auto& prop = &actor == &a ? b : a;
                const auto towardsProp = &actor == &a ? manifold.mWorldSpaceNormal : -manifold.mWorldSpaceNormal;
                const auto point = manifold.GetWorldSpaceContactPointOn1(0);
                // A kinematic walker has infinite mass. The movement sweep
                // blocks on heavy furniture and requests a force-limited motor.
                // Light furniture stays solid unless deeply overlapped so slides
                // can still push sleeping crates; loose clutter yields and gets
                // a small horizontal nudge after the step. Keep real thrown,
                // incoming (including fast kicked props that penetrate past the
                // speculative margin in one step), underfoot, and overhead impacts.
                const bool lateralContact = towardsProp.GetZ() >= -0.35f && towardsProp.GetZ() <= 0.35f;
                const bool deepOverlap = manifold.mPenetrationDepth > mSpeculativeContactDistance;
                const float propIntoActor = -prop.GetLinearVelocity().Dot(towardsProp);
                const bool fastIncoming = propIntoActor >= 60.f;
                const bool incoming = fastIncoming || (propIntoActor > 1.f && !deepOverlap);
                const bool isProp = prop.GetObjectLayer() == ObjectLayers::PROP;
                const bool isFurniture = prop.GetObjectLayer() == ObjectLayers::FURNITURE;
                const bool heavyFurniture = isFurniture && prop.IsDynamic()
                    && prop.GetMotionProperties()->GetInverseMass() <= 1.f / 65.f;
                if (lateralContact && !incoming && prop.IsDynamic() && !isFlyingBody(prop.GetID())
                    && (isProp || heavyFurniture || (isFurniture && deepOverlap)))
                {
                    settings.mIsSensor = true;
                    if (isProp)
                    {
                        auto lateral = towardsProp;
                        lateral.SetZ(0.f);
                        lateral = lateral.NormalizedOr(JPH::Vec3::sZero());
                        propNudge = std::clamp(actor.GetLinearVelocity().Dot(lateral) * .25f, 0.f, 110.f);
                    }
                }
                else if (lateralContact && fastIncoming && deepOverlap)
                {
                    // Avoid an exaggerated elastic rebound off an infinite-mass kinematic hull.
                    settings.mCombinedRestitution = std::min(settings.mCombinedRestitution, 0.1f);
                }
                // Keep props from sticking flat on top of an actor's bounding box crown.
                else if (towardsProp.GetZ() > 0.35f || point.GetZ() > actor.GetCenterOfMassPosition().GetZ() + 24.f)
                {
                    settings.mCombinedFriction = 0.f;
                    settings.mCombinedRestitution = std::max(settings.mCombinedRestitution, 0.2f);
                }
            }
            const bool foot = ObjectLayers::isFoot(a.GetObjectLayer()) || ObjectLayers::isFoot(b.GetObjectLayer());
            if (foot
                && (!added
                    || (a.GetObjectLayer() != ObjectLayers::RAGDOLL && b.GetObjectLayer() != ObjectLayers::RAGDOLL)))
                return;
            // Capture the incoming speed before the solver bounces a falling or
            // fast-moving body off the kinematic actor. Do not enqueue ordinary
            // leg or floor contacts from a pile of resting ragdolls.
            const bool actorFirst = a.GetObjectLayer() == ObjectLayers::ACTOR;
            const bool hasActor = actorFirst || b.GetObjectLayer() == ObjectLayers::ACTOR;
            const auto& source = actorFirst ? b : a;
            const auto layer = source.GetObjectLayer();
            const auto normal = manifold.mWorldSpaceNormal;
            const auto towardsActor = actorFirst ? -normal : normal;
            const float sourceIntoActor = hasActor ? source.GetLinearVelocity().Dot(towardsActor) : 0.f;
            const bool dynamicActorCandidate = hasActor && !settings.mIsSensor
                && (layer == ObjectLayers::RAGDOLL || Layers::group(layer) == Layers::PROP)
                && !ObjectLayers::isHeld(layer)
                && source.IsDynamic()
                && (source.GetLinearVelocity().GetZ() <= -FallingImpact::MinimumSpeed
                    || sourceIntoActor >= FallingImpact::MinimumSpeed);
            const bool isFlying = !mFlyingBodyIds.empty() && (isFlyingBody(a.GetID()) || isFlyingBody(b.GetID()));
            const bool ordinary = foot || isFlying || Layers::group(a.GetObjectLayer()) == Layers::PROP
                || Layers::group(b.GetObjectLayer()) == Layers::PROP;
            if (!ordinary && !dynamicActorCandidate)
                return;
            const auto point = manifold.GetWorldSpaceContactPointOn1(0);
            const auto speed = (a.GetPointVelocity(point) - b.GetPointVelocity(point)).Dot(normal);
            if (!foot && !isFlying && speed < 20.f)
                return;
            bool falling = false;
            bool direct = false;
            if (dynamicActorCandidate)
            {
                const auto& bounds = (actorFirst ? a : b).GetWorldSpaceBounds();
                falling = FallingImpact::fromAbove(actorFirst ? normal.GetZ() : -normal.GetZ(),
                    float(point.GetZ() - bounds.GetCenter().GetZ()), bounds.GetExtent().GetZ(),
                    -source.GetLinearVelocity().GetZ(), speed);
                if (!falling)
                    direct = FallingImpact::directImpact(sourceIntoActor, speed);
            }
            if (!ordinary && !falling && !direct)
                return;
            const std::size_t shardIndex = (a.GetID().GetIndex() ^ b.GetID().GetIndex()) % mQueues.size();
            mStatsShards[shardIndex].queued.fetch_add(1, std::memory_order_relaxed);
            const std::uint64_t seq = mSequence.fetch_add(1, std::memory_order_relaxed);
            auto& queue = mQueues[shardIndex];
            std::lock_guard lock(queue.mutex);
            queue.contacts.push_back({ &a, &b, point, normal, a.GetLinearVelocity(),
                b.GetLinearVelocity(), a.GetRotation(), b.GetRotation(), speed, manifold.mPenetrationDepth, falling,
                direct, sourceIntoActor, propNudge, seq });
        }

        std::atomic<std::uint64_t> mSequence{ 0 };
    };

    // O(1) active-body tracking via Jolt's native BodyActivationListener.
    class BodyActivationTracker final : public JPH::BodyActivationListener
    {
    public:
        BodyActivationTracker(const JPH::PhysicsSystem& world, std::size_t maxBodies)
            : mWorld(world)
            , mBucket(maxBodies)
        {
            for (auto& slot : mBucket)
                slot.store(0, std::memory_order_relaxed);
        }

        void OnBodyActivated(const JPH::BodyID& id, JPH::uint64) override
        {
            mActivations.fetch_add(1, std::memory_order_relaxed);
            onActivated(id);
        }
        void OnBodyDeactivated(const JPH::BodyID& id, JPH::uint64) override
        {
            mDeactivations.fetch_add(1, std::memory_order_relaxed);
            onDeactivated(id);
        }

        std::pair<std::uint64_t, std::uint64_t> takeActivationCounts()
        {
            return { mActivations.exchange(0, std::memory_order_relaxed),
                mDeactivations.exchange(0, std::memory_order_relaxed) };
        }

        std::size_t activeRagdolls() const
        {
            const int v = mActiveRagdolls.load(std::memory_order_relaxed);
            return v > 0 ? static_cast<std::size_t>(v) : 0;
        }

        std::size_t activeProps() const
        {
            const int v = mActiveProps.load(std::memory_order_relaxed);
            return v > 0 ? static_cast<std::size_t>(v) : 0;
        }

    private:
        void onActivated(const JPH::BodyID& id);
        void onDeactivated(const JPH::BodyID& id);
        void addBucket(std::uint8_t bucket, int delta)
        {
            if (bucket == 1)
                mActiveRagdolls.fetch_add(delta, std::memory_order_relaxed);
            else if (bucket == 2)
                mActiveProps.fetch_add(delta, std::memory_order_relaxed);
        }

        const JPH::PhysicsSystem& mWorld;
        std::vector<std::atomic<std::uint8_t>> mBucket;
        std::atomic<int> mActiveRagdolls{ 0 };
        std::atomic<int> mActiveProps{ 0 };
        std::atomic<std::uint64_t> mActivations{ 0 };
        std::atomic<std::uint64_t> mDeactivations{ 0 };
    };
}

#endif
