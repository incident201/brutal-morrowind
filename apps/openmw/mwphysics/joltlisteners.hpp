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
            float closingSpeed;
            float depth;
            bool fallingImpact;
        };

        float mSpeculativeContactDistance = 0.f;
        std::vector<JPH::BodyID> mFlyingBodyIds;
        struct SuperKickFilterEntry
        {
            JPH::CollisionGroup::GroupID ragdollGroup;
            JPH::BodyID attackerId;
        };
        std::vector<SuperKickFilterEntry> mSuperKickGroups;
        bool mCrowdIsolation = false;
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

        JPH::ValidateResult OnContactValidate(const JPH::Body& a, const JPH::Body& b,
            JPH::RVec3Arg, const JPH::CollideShapeResult& hit) override
        {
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
                            return JPH::ValidateResult::RejectContact;
                    }
                }
                return JPH::ValidateResult::AcceptContact;
            }
            // In large corpse piles, prevent a gentle foot nudge on one corpse
            // from cascading across hundreds of sleeping lateral neighbours.
            // Keep vertical support contacts and real impacts intact.
            if (mCrowdIsolation && a.IsDynamic() && a.IsActive() != b.IsActive()
                && Layers::group(a.GetObjectLayer()) == Layers::RAGDOLL
                && Layers::group(b.GetObjectLayer()) == Layers::RAGDOLL
                && a.GetCollisionGroup().GetGroupID() != b.GetCollisionGroup().GetGroupID())
            {
                const JPH::Body& active = a.IsActive() ? a : b;
                const JPH::Vec3 axis = hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
                const JPH::Vec3 dirActiveToSleep = a.IsActive() ? axis : -axis;
                const JPH::Vec3 vel = active.GetLinearVelocity();
                const float closing = vel.Dot(dirActiveToSleep);
                if (dirActiveToSleep.GetZ() >= -.5f && hit.mPenetrationDepth < 1.5f
                    && closing < 30.f && vel.LengthSq() < 45.f * 45.f)
                    return JPH::ValidateResult::RejectAllContactsForThisBodyPair;
            }
            return JPH::ValidateResult::AcceptAllContactsForThisBodyPair;
        }

        void OnContactAdded(const JPH::Body& a, const JPH::Body& b,
            const JPH::ContactManifold& manifold, JPH::ContactSettings& settings) override
        {
            collect(a, b, manifold, settings, true);
        }

        void OnContactPersisted(const JPH::Body& a, const JPH::Body& b,
            const JPH::ContactManifold& manifold, JPH::ContactSettings& settings) override
        {
            collect(a, b, manifold, settings, false);
        }

        template <class F>
        void consume(F&& callback)
        {
            for (auto& queue : mQueues)
            {
                for (const auto& contact : queue.contacts)
                    callback(contact);
                queue.contacts.clear();
            }
        }

    private:
        struct Exclusion
        {
            const JPH::Body* a;
            const JPH::Body* b;
            float minimumTime;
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

        // Partition by body pair so unrelated islands do not serialize on a
        // single queue. Most contacts need no event (e.g. a resting pile).
        struct Queue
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
            // A loaded container can be hundreds of times heavier than a
            // cup or a limb trapped against a one-sided floor. Condition this
            // support constraint in Jolt, including its angular response.
            // Leave the bodies' actual masses and lateral impacts intact.
            const bool firstBelow = normalZ > 0.f;
            const auto& upper = firstBelow ? b : a;
            const auto& lower = firstBelow ? a : b;
            if (upper.GetObjectLayer() != Layers::FURNITURE || !upper.IsDynamic() || !lower.IsDynamic()
                || std::abs(normalZ) <= .5f)
                return;
            const auto group = Layers::group(lower.GetObjectLayer());
            if (group != Layers::PROP && group != Layers::RAGDOLL)
                return;
            constexpr float maxRatio = 6.f;
            const float support = lower.GetMotionProperties()->GetInverseMass();
            const float limit = maxRatio * upper.GetMotionProperties()->GetInverseMass();
            if (support <= limit)
                return;
            if (firstBelow)
                settings.mInvMassScale1 = settings.mInvInertiaScale1 = limit / support;
            else
                settings.mInvMassScale2 = settings.mInvInertiaScale2 = limit / support;
        }

        void collect(const JPH::Body& a, const JPH::Body& b, const JPH::ContactManifold& manifold,
            JPH::ContactSettings& settings, bool added)
        {
            conditionSupport(a, b, manifold.mWorldSpaceNormal.GetZ(), settings);
            // The kinematic hull stops rising links at first contact. Once
            // a step has put it inside a link, leave the downward load to
            // the force-limited feet so it cannot crush a limb into the floor.
            if ((a.GetObjectLayer() == Layers::ACTOR && b.GetObjectLayer() == Layers::RAGDOLL)
                || (b.GetObjectLayer() == Layers::ACTOR && a.GetObjectLayer() == Layers::RAGDOLL))
            {
                const auto& actor = a.GetObjectLayer() == Layers::ACTOR ? a : b;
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
            if ((a.GetObjectLayer() == Layers::ACTOR && Layers::group(b.GetObjectLayer()) == Layers::PROP)
                || (b.GetObjectLayer() == Layers::ACTOR && Layers::group(a.GetObjectLayer()) == Layers::PROP))
            {
                const auto& actor = a.GetObjectLayer() == Layers::ACTOR ? a : b;
                const auto towardsProp = &actor == &a ? manifold.mWorldSpaceNormal : -manifold.mWorldSpaceNormal;
                const auto point = manifold.GetWorldSpaceContactPointOn1(0);
                // Keep props from sticking flat on top of an actor's bounding box crown.
                if (towardsProp.GetZ() > 0.35f || point.GetZ() > actor.GetCenterOfMassPosition().GetZ() + 24.f)
                {
                    settings.mCombinedFriction = 0.f;
                    settings.mCombinedRestitution = std::max(settings.mCombinedRestitution, 0.2f);
                }
            }
            const bool foot = ((a.GetObjectLayer() | b.GetObjectLayer()) & Layers::FOOT) != 0;
            if (foot && (!added || (a.GetObjectLayer() != Layers::RAGDOLL && b.GetObjectLayer() != Layers::RAGDOLL)))
                return;
            // Capture the incoming speed before the solver bounces a falling
            // object off the kinematic actor. Do not enqueue ordinary leg or
            // floor contacts from a pile of resting ragdolls.
            const bool actorFirst = a.GetObjectLayer() == Layers::ACTOR;
            const auto& source = actorFirst ? b : a;
            const auto layer = source.GetObjectLayer();
            const bool overhead = (actorFirst || b.GetObjectLayer() == Layers::ACTOR) && !settings.mIsSensor
                && (layer == Layers::RAGDOLL || Layers::group(layer) == Layers::PROP) && !(layer & Layers::HELD)
                && source.IsDynamic() && source.GetLinearVelocity().GetZ() <= -FallingImpact::MinimumSpeed;
            const bool isFlying = !mFlyingBodyIds.empty() && (isFlyingBody(a.GetID()) || isFlyingBody(b.GetID()));
            const bool ordinary = foot || isFlying || Layers::group(a.GetObjectLayer()) == Layers::PROP
                || Layers::group(b.GetObjectLayer()) == Layers::PROP;
            if (!ordinary && !overhead)
                return;
            const auto point = manifold.GetWorldSpaceContactPointOn1(0);
            const auto normal = manifold.mWorldSpaceNormal;
            const auto speed = (a.GetPointVelocity(point) - b.GetPointVelocity(point)).Dot(normal);
            if (!foot && !isFlying && speed < 20.f)
                return;
            bool falling = false;
            if (overhead)
            {
                const auto& bounds = (actorFirst ? a : b).GetWorldSpaceBounds();
                falling = FallingImpact::fromAbove(actorFirst ? normal.GetZ() : -normal.GetZ(),
                    float(point.GetZ() - bounds.GetCenter().GetZ()), bounds.GetExtent().GetZ(),
                    -source.GetLinearVelocity().GetZ(), speed);
            }
            if (!ordinary && !falling)
                return;
            auto& queue = mQueues[(a.GetID().GetIndex() ^ b.GetID().GetIndex()) % mQueues.size()];
            std::lock_guard lock(queue.mutex);
            queue.contacts.push_back({ &a, &b, point, normal, a.GetLinearVelocity(),
                b.GetLinearVelocity(), speed, manifold.mPenetrationDepth, falling });
        }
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

        void OnBodyActivated(const JPH::BodyID& id, JPH::uint64) override { onActivated(id); }
        void OnBodyDeactivated(const JPH::BodyID& id, JPH::uint64) override { onDeactivated(id); }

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
    };
}

#endif
