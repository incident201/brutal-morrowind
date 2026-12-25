#include "superkick.hpp"

#include <components/misc/convert.hpp>

#include "dynamics.hpp"
#include "joltlisteners.hpp"
#include "mtphysics.hpp"

namespace MWPhysics
{
    namespace
    {
        std::pair<JPH::Vec3, JPH::Vec3> superKickCenter(const std::vector<JPH::Body*>& bodies)
        {
            JPH::Vec3 position(0, 0, 0), velocity(0, 0, 0);
            float mass = 0;
            for (const auto* body : bodies)
            {
                if (!body || !body->IsDynamic())
                    continue;
                const float inv = inverseMass(*body);
                if (!(inv > 0.f) || !std::isfinite(inv))
                    continue;
                const float weight = 1.f / inv;
                position += centerOfMass(*body) * weight;
                velocity += body->GetLinearVelocity() * weight;
                mass += weight;
            }
            if (mass <= 0.f)
                return { JPH::Vec3::sZero(), JPH::Vec3::sZero() };
            return { position / mass, velocity / mass };
        }

    }

    bool PhysicsTaskScheduler::hasActiveSuperKicks() const
    {
        return std::any_of(mSuperKicks.begin(), mSuperKicks.end(),
            [](const auto& item) { return !item.second.stopped; });
    }

    void PhysicsTaskScheduler::setSuperKickActors(const std::vector<SuperKickActor>& actors)
    {
        mSuperKickActors.clear();
        mSuperKickActorVelocities.clear();
        mSuperKickActorRefs.clear();
        for (const auto& [actor, velocity, refNum] : actors)
            if (actor && actor->IsInBroadPhase() && actor->GetObjectLayer() == ObjectLayers::ACTOR)
            {
                mSuperKickActors.insert(actor);
                mSuperKickActorVelocities.emplace(actor, Misc::Convert::toJolt<JPH::Vec3>(velocity));
                mSuperKickActorRefs.emplace(actor, refNum);
            }
    }

    void PhysicsTaskScheduler::startSuperKick(std::uint64_t token, std::uint64_t kickId,
        const std::vector<JPH::Body*>& bodies, const osg::Vec3f& velocity, const JPH::Body* attacker)
    {
        std::vector<JPH::Body*> dynamicBodies;
        dynamicBodies.reserve(bodies.size());
        for (auto* body : bodies)
            if (body && body->IsDynamic())
                dynamicBodies.push_back(body);
        if (dynamicBodies.empty())
            return;
        forgetSuperKickObject(dynamicBodies.front());
        auto& projectile = mSuperKicks[token];
        projectile.kickId = kickId;
        projectile.bodies = std::move(dynamicBodies);
        projectile.attacker = attacker;
        projectile.initialCenter = superKickCenter(projectile.bodies).first;
        projectile.direction = JPH::Vec3(velocity.x(), velocity.y(), 0).NormalizedOr(JPH::Vec3::sAxisY());
        projectile.velocity = Misc::Convert::toJolt<JPH::Vec3>(velocity);
        if (attacker) projectile.hitActors.insert(attacker);
        // Launch the connected body with exact total COM momentum, while letting the
        // upper torso lead over distal limbs so arms & legs trail naturally
        // instead of flying as a rigid statue.
        const JPH::Vec3 spin = JPH::Vec3(0, 0, 1).Cross(projectile.direction) * float(3.6);
        const JPH::Vec3 chestCenter = projectile.initialCenter + JPH::Vec3(0, 0, 16);
        float totalMass = 0, weightedMass = 0;
        std::vector<float> shares(projectile.bodies.size(), float(1));
        for (std::size_t i = 0; i < projectile.bodies.size(); ++i)
        {
            const float invM = inverseMass(*projectile.bodies[i]);
            const float m = invM > float(0) ? float(1) / invM : float(0);
            const float dist = (centerOfMass(*projectile.bodies[i]) - chestCenter).Length();
            shares[i] = std::clamp(float(1) - float(0.009) * dist, float(0.50), float(1));
            totalMass += m;
            weightedMass += m * shares[i];
        }
        const float norm = (totalMass > float(0) && weightedMass > float(0))
            ? (totalMass / weightedMass) : float(1);
        const bool spinFinite = SuperKick::finite(spin);
        for (std::size_t i = 0; i < projectile.bodies.size(); ++i)
        {
            auto* body = projectile.bodies[i];
            const auto linear = projectile.velocity * (shares[i] * norm)
                + spin.Cross(centerOfMass(*body) - projectile.initialCenter);
            if (!SuperKick::finite(linear) || !spinFinite)
                continue;
            mWorld.GetBodyInterfaceNoLock().SetLinearAndAngularVelocity(body->GetID(), linear, spin);
        }
    }

    std::map<std::string, double> PhysicsTaskScheduler::readSuperKick(std::uint64_t token) const
    {
        const auto found = mSuperKicks.find(token);
        if (found == mSuperKicks.end()) return {};
        const auto& p = found->second;
        std::map<std::string, double> result{
            { "active", p.stopped == 0 }, { "kickId", double(p.kickId) }, { "age", p.age },
            { "airborne", p.airborne }, { "stopReason", p.stopped },
            { "speed", p.velocity.Length() }, { "forwardSpeed", p.velocity.Dot(p.direction) },
            { "steps", p.steps }, { "sweeps", p.sweeps }, { "collisions", p.contacts },
            { "occluded", p.blocked }, { "rejectedSpeed", p.rejectedSpeed },
            { "lastPart", p.lastPart }, { "lastFraction", p.lastFraction },
            { "lastContactSpeed", p.lastContactSpeed }, { "lastOverlap", p.lastOverlap },
            { "lifetime", SuperKick::Lifetime }, { "momentumShare", SuperKick::MomentumShare }
        };
        for (int axis = 0; axis < 3; ++axis)
        {
            const std::string suffix(1, "XYZ"[axis]);
            result["velocity" + suffix] = p.velocity[axis];
            result["lastPoint" + suffix] = p.lastPoint[axis];
            result["lastNormal" + suffix] = p.lastNormal[axis];
            result["lastTransfer" + suffix] = p.lastTransfer[axis];
        }
        return result;
    }

    std::vector<PhysicsTaskScheduler::SuperKickContact> PhysicsTaskScheduler::takeSuperKickContacts()
    {
        std::vector<SuperKickContact> result;
        result.swap(mSuperKickContacts);
        return result;
    }

    void PhysicsTaskScheduler::cancelSuperKick(std::uint64_t token)
    {
        if (!token) return;
        if (const auto found = mSuperKicks.find(token); found != mSuperKicks.end()) found->second.stopped = 4;
        std::erase_if(mSuperKickContacts, [token](const SuperKickContact& contact) { return contact.token == token; });
    }

    void PhysicsTaskScheduler::guardSuperKickSpawn(const std::vector<JPH::Body*>& bodies)
    {
        JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
        for (auto* body : bodies)
        {
            if (!body || !body->GetShape())
                continue;
            hits.Reset();
            mWorld.GetNarrowPhaseQuery().CollideShape(body->GetShape(), JPH::Vec3::sReplicate(1),
                body->GetCenterOfMassTransform(), {}, body->GetCenterOfMassPosition(), hits,
                JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::MOVING),
                JPH::SpecifiedObjectLayerFilter(ObjectLayers::RAGDOLL), JPH::IgnoreSingleBodyFilter(body->GetID()));
            for (const auto& hit : hits.mHits)
            {
                auto* other = mWorld.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID2);
                if (!other || body->GetCollisionGroup().GetGroupID() == other->GetCollisionGroup().GetGroupID())
                    continue;
                mContacts->exclude(mWorld, *body, *other);
            }
        }
    }

    void PhysicsTaskScheduler::forgetSuperKickObject(const JPH::Body* object)
    {
        mSuperKickActors.erase(object);
        mSuperKickActorVelocities.erase(object);
        mSuperKickActorRefs.erase(object);
        for (auto it = mSuperKicks.begin(); it != mSuperKicks.end();)
            if (std::find(it->second.bodies.begin(), it->second.bodies.end(), object) != it->second.bodies.end())
            {
                const auto token = it->first;
                std::erase_if(mSuperKickContacts, [token](const SuperKickContact& c) { return c.token == token; });
                it = mSuperKicks.erase(it);
            }
            else
            {
                it->second.hitActors.erase(object);
                if (it->second.attacker == object) it->second.attacker = nullptr;
                ++it;
            }
        std::erase_if(mSuperKickContacts, [object](const SuperKickContact& c) { return c.actor == object; });
    }

    void PhysicsTaskScheduler::beforeSuperKickStep()
    {
        mContacts->mSuperKickGroups.clear();
        for (auto& [token, projectile] : mSuperKicks)
        {
            if (projectile.stopped) continue;
            projectile.before.clear(); projectile.linear.clear(); projectile.angular.clear();
            for (const auto* body : projectile.bodies)
            {
                if (!body)
                {
                    projectile.before.push_back(JPH::RMat44::sIdentity());
                    projectile.linear.push_back(JPH::Vec3::sZero());
                    projectile.angular.push_back(JPH::Vec3::sZero());
                    continue;
                }
                projectile.before.push_back(body->GetCenterOfMassTransform());
                projectile.linear.push_back(body->GetLinearVelocity());
                projectile.angular.push_back(body->GetAngularVelocity());
            }
            projectile.velocity = superKickCenter(projectile.bodies).second;
            if (!projectile.bodies.empty() && projectile.bodies.front())
                mContacts->mSuperKickGroups.push_back({
                    projectile.bodies.front()->GetCollisionGroup().GetGroupID(),
                    projectile.attacker ? projectile.attacker->GetID() : JPH::BodyID() });
        }
    }

    void PhysicsTaskScheduler::afterSuperKickStep(float duration)
    {
        for (auto& [token, p] : mSuperKicks)
        {
            if (p.stopped) continue;
            p.age += duration;
            ++p.steps;
            const auto [center, currentVelocity] = superKickCenter(p.bodies);
            if (!SuperKick::finite(center) || !SuperKick::finite(currentVelocity)) { p.stopped = 4; continue; }
            if (p.age > SuperKick::Lifetime) { p.stopped = 1; continue; }
            // A sleeping body resting on another ragdoll is no longer in flight,
            // even when it has no direct floor manifold of its own.
            if (std::all_of(p.bodies.begin(), p.bodies.end(), [](const auto* body) { return !body || !body->IsActive(); }))
            { p.stopped = 2; continue; }
            bool supported = false;
            std::vector<SuperKick::Witness> witnesses;
            for (unsigned part = 0; part < p.bodies.size(); ++part)
            {
                if (!p.bodies[part] || !p.bodies[part]->GetShape())
                    continue;
                auto result = SuperKick::trace(mWorld, *p.bodies[part], p.before[part],
                    p.bodies[part]->GetCenterOfMassTransform(), mSuperKickActors);
                supported |= result.supported;
                ++p.sweeps;
                p.blocked += result.blocked;
                for (auto hit : result.hits)
                {
                    const auto refNum = mSuperKickActorRefs.at(hit.actor);
                    if (p.hitActors.contains(hit.actor) || (refNum.isSet() && p.hitRefs.contains(refNum))) continue;
                    hit.part = part;
                    witnesses.push_back(hit);
                }
            }
            p.unsupported = supported ? 0 : p.unsupported + duration;
            p.airborne = p.airborne || p.unsupported > .025f || center.GetZ() - p.initialCenter.GetZ() > 8;
            std::sort(witnesses.begin(), witnesses.end(), [](const auto& a, const auto& b) {
                if (a.fraction != b.fraction) return a.fraction < b.fraction;
                return a.part < b.part;
            });
            JPH::Vec3 preStepSourceVelocity = p.velocity;
            for (const auto& hit : witnesses)
            {
                const auto refNum = mSuperKickActorRefs.at(hit.actor);
                if (p.hitActors.contains(hit.actor) || (refNum.isSet() && p.hitRefs.contains(refNum))) continue;
                const JPH::Vec3 targetVelocity = mSuperKickActorVelocities.at(hit.actor);
                const auto contactVelocity = p.linear[hit.part]
                    + p.angular[hit.part].Cross(JPH::Vec3(hit.point - p.before[hit.part].GetTranslation()))
                    - targetVelocity;
                const float approach = -contactVelocity.Dot(hit.normal);
                if (approach < SuperKick::MinimumContactSpeed) { ++p.rejectedSpeed; continue; }
                // Use the pre-step COM velocity so solid solver bounces cannot wipe out
                // the bowling momentum transfer before we knock down the struck NPC.
                const auto relative = preStepSourceVelocity - targetVelocity;
                const auto delta = SuperKick::transfer(relative);
                preStepSourceVelocity -= delta;
                for (auto* body : p.bodies)
                    if (body && body->IsDynamic())
                        body->SetLinearVelocityClamped(body->GetLinearVelocity() - delta);
                p.hitActors.insert(hit.actor);
                // A survivor keeps its identity even if a cell unload replaces
                // the capsule. Raw addresses are retired on deletion so an
                // unrelated NPC reusing an allocation remains eligible.
                if (refNum.isSet()) p.hitRefs.insert(refNum);
                ++p.contacts;
                p.lastPart = hit.part; p.lastPoint = JPH::Vec3(hit.point); p.lastNormal = hit.normal;
                p.lastFraction = hit.fraction; p.lastContactSpeed = approach; p.lastOverlap = hit.overlap;
                p.lastTransfer = delta;
                mSuperKickContacts.push_back({ token, hit.actor, Misc::Convert::toOsg(delta) });
            }
            // Initial feet contact is expected during launch. Disarm only once
            // actual flight has occurred, or a failed launch stayed on support.
            if (supported && currentVelocity.GetZ() > -30 && currentVelocity.GetZ() < 30
                && ((p.airborne && p.age > float(.08)) || p.age > float(.25))) p.stopped = 3;
            p.velocity = superKickCenter(p.bodies).second;
        }
    }

}
