#include "mtphysics.hpp"

#include "actor.hpp"
#include "dynamics.hpp"
#include "joltfilters.hpp"
#include "joltlisteners.hpp"
#include "object.hpp"
#include "ragdollenhancement.hpp"

#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>

#include <components/misc/convert.hpp>

#include <cmath>

namespace MWPhysics
{
    namespace
    {
        class GripObstacles final : public JPH::ObjectLayerFilter
        {
            bool mIncludeProps;

        public:
            explicit GripObstacles(bool includeProps = false)
                : mIncludeProps(includeProps)
            {
            }

            bool ShouldCollide(JPH::ObjectLayer layer) const override
            {
                return (mIncludeProps && layer == ObjectLayers::PROP)
                    || layer == ObjectLayers::FURNITURE || layer == ObjectLayers::WORLD
                    || layer == ObjectLayers::RIGID_SURFACE || layer == ObjectLayers::DOOR
                    || layer == ObjectLayers::HEIGHTMAP || layer == ObjectLayers::CAMERA_ONLY;
            }
        };

        JPH::Quat safeNormalizedQuat(const osg::Quat& rotation)
        {
            const JPH::Quat q = Misc::Convert::toJolt(rotation);
            const float lenSq = q.LengthSq();
            if (!std::isfinite(lenSq) || lenSq <= 1e-12f)
                return JPH::Quat::sIdentity();
            return q / std::sqrt(lenSq);
        }

        JPH::RMat44 gripTransform(const osg::Vec3f& center, const osg::Quat& rotation)
        {
            return JPH::RMat44::sRotationTranslation(safeNormalizedQuat(rotation),
                Misc::Convert::toJolt<JPH::RVec3>(center));
        }
    }

    void ContactEvents::exclude(JPH::PhysicsSystem& world, const JPH::Body& a, const JPH::Body& b, float minimumTime)
    {
        if (&a == &b)
            return;
        const bool inserted = mExcluded.insert_or_assign(
            key(a, b), Exclusion{ &a, &b, minimumTime, false, JPH::RVec3::sZero(), JPH::Quat::sIdentity(),
                           JPH::RVec3::sZero(), JPH::Quat::sIdentity() })
                                  .second;
        if (inserted)
        {
            mExcludedMask |= bloomBit(a.GetID()) | bloomBit(b.GetID());
            if (mExcluded.size() == 1)
                world.SetSimShapeFilter(this);
            auto& iface = world.GetBodyInterfaceNoLock();
            iface.InvalidateContactCache(a.GetID());
            iface.InvalidateContactCache(b.GetID());
        }
    }

    void ContactEvents::forget(JPH::PhysicsSystem& world, const JPH::Body& body)
    {
        if (mExcluded.empty())
            return;
        const auto erased = std::erase_if(mExcluded, [&body](const auto& entry) {
            return entry.second.a == &body || entry.second.b == &body;
        });
        if (erased)
        {
            rebuildExcludedMask();
            if (mExcluded.empty())
                world.SetSimShapeFilter(nullptr);
        }
    }

    void ContactEvents::expireExclusions(JPH::PhysicsSystem& world, float dt)
    {
        if (mExcluded.empty())
            return;
        for (auto& [key, pair] : mExcluded)
        {
            pair.minimumTime -= dt;
            if (pair.a->IsActive() || pair.b->IsActive())
                pair.checkedWhileAsleep = false;
        }
        const auto erased = std::erase_if(mExcluded, [&world](auto& entry) {
            auto& pair = entry.second;
            if (pair.minimumTime > 0.f)
                return false;
            const bool bothInactive = !pair.a->IsActive() && !pair.b->IsActive();
            const JPH::RVec3 posA = pair.a->GetPosition();
            const JPH::Quat rotA = pair.a->GetRotation();
            const JPH::RVec3 posB = pair.b->GetPosition();
            const JPH::Quat rotB = pair.b->GetRotation();
            if (bothInactive && pair.checkedWhileAsleep
                && posA == pair.checkedPosA && rotA == pair.checkedRotA
                && posB == pair.checkedPosB && rotB == pair.checkedRotB)
                return false;
            if (bodiesOverlap(*pair.a, *pair.b, .05f))
            {
                if (bothInactive)
                {
                    pair.checkedWhileAsleep = true;
                    pair.checkedPosA = posA;
                    pair.checkedRotA = rotA;
                    pair.checkedPosB = posB;
                    pair.checkedRotB = rotB;
                }
                return false;
            }
            // A filtered pair may have a cached empty manifold on either body.
            auto& iface = world.GetBodyInterfaceNoLock();
            iface.InvalidateContactCache(pair.a->GetID());
            iface.InvalidateContactCache(pair.b->GetID());
            return true;
        });
        if (erased)
        {
            rebuildExcludedMask();
            if (mExcluded.empty())
                world.SetSimShapeFilter(nullptr);
        }
    }

    int ContactEvents::countExclusions(const JPH::Body& body) const
    {
        return static_cast<int>(std::count_if(mExcluded.begin(), mExcluded.end(), [&body](const auto& entry) {
            return entry.second.a == &body || entry.second.b == &body;
        }));
    }

    void PhysicsTaskScheduler::makeKinematic(JPH::Body* body)
    {
        wakePropsAbove(*body);
        const auto id = body->GetID();
        bodies().SetObjectLayer(id, ObjectLayers::withHeld(body->GetObjectLayer()));
        bodies().SetMotionType(id, JPH::EMotionType::Kinematic, JPH::EActivation::DontActivate);
        body->ResetMotion();
        bodies().DeactivateBody(id);
        std::erase_if(mFlyingObjects, [body](const auto& flight) {
            return std::find(flight.parts.begin(), flight.parts.end(), body) != flight.parts.end();
        });
        mContacts->forget(mWorld, *body);
    }

    void PhysicsTaskScheduler::holdObject(const std::shared_ptr<Object>& object,
        const std::vector<osg::Vec3f>& vertices, float mass, const JPH::Body* owner,
        osg::Vec3f* initialLinearVel, osg::Vec3f* initialAngularVel)
    {
        if (initialLinearVel)
            *initialLinearVel = {};
        if (initialAngularVel)
            *initialAngularVel = {};
        if (!object || hasHeldObject())
            return;
        if (auto* prev = object->getCollisionObject(); prev && prev->IsDynamic())
        {
            if (initialLinearVel)
                *initialLinearVel = Misc::Convert::toOsg(prev->GetLinearVelocity());
            if (initialAngularVel)
                *initialAngularVel = Misc::Convert::toOsg(prev->GetAngularVelocity());
        }
        object->commitPositionChange();
        // Both hands support the complete sack. Keep one kinematic hull for
        // the grip, camera and placement sweep until the hands let go.
        if (auto* tip = object->getSackTip())
        {
            wakePropsAbove(*tip);
            object->removeSackJoint(true);
        }
        object->makeGrabbableDynamic(mass, vertices);
        auto* body = object->getCollisionObject();
        makeKinematic(body);
        trackDynamicProp(*object, body);
        mHeldState = { body, owner, {}, {} };
    }

    float PhysicsTaskScheduler::holdDetachedFragment(const std::vector<JPH::Body*>& parts,
        const std::vector<RagdollEnhancement::ConeTwist*>& joints, const JPH::Body* owner,
        osg::Vec3f& minimum, osg::Vec3f& maximum, osg::Matrixf& pickupTransform,
        osg::Vec3f* initialLinearVel, osg::Vec3f* initialAngularVel)
    {
        if (initialLinearVel)
            *initialLinearVel = {};
        if (initialAngularVel)
            *initialAngularVel = {};
        if (hasHeldObject() || parts.empty() || std::any_of(parts.begin(), parts.end(), [&](const auto* body) {
            return !body || !body->IsDynamic() || inverseMass(*body) <= 0.f;
        }))
            return 0.f;
        auto* root = parts.front();
        pickupTransform.makeRotate(Misc::Convert::toOsg(root->GetRotation()));
        pickupTransform.setTrans(Misc::Convert::toOsg(root->GetCenterOfMassPosition()));
        if (initialLinearVel)
            *initialLinearVel = Misc::Convert::toOsg(root->GetLinearVelocity());
        if (initialAngularVel)
            *initialAngularVel = Misc::Convert::toOsg(root->GetAngularVelocity());
        const auto inverse = root->GetInverseCenterOfMassTransform();
        std::vector<HeldState::Part> fragment;
        JPH::AABox bounds;
        float mass = 0.f;
        for (auto* body : parts)
        {
            const auto relative = inverse * body->GetCenterOfMassTransform();
            bounds.Encapsulate(body->GetShape()->GetWorldSpaceBounds(relative, JPH::Vec3::sReplicate(1)));
            fragment.push_back({ body, relative });
            mass += 1.f / inverseMass(*body);
        }
        minimum = Misc::Convert::toOsg(bounds.mMin);
        maximum = Misc::Convert::toOsg(bounds.mMax);
        for (auto* joint : joints)
            joint->constraint()->SetEnabled(false);
        for (auto* body : parts)
            makeKinematic(body);
        mHeldState = { root, owner, std::move(fragment), joints };
        return mass;
    }

    void PhysicsTaskScheduler::setHeldPose(
        const osg::Vec3f& center, const osg::Quat& rotation, const Object* object)
    {
        if (!mHeldState.body)
            return;
        const auto pose = gripTransform(center, rotation);
        const auto place = [&](JPH::Body* part, const JPH::RMat44& target) {
            bodies().SetPositionAndRotation(part->GetID(), target * -part->GetShape()->GetCenterOfMass(),
                target.GetQuaternion(), JPH::EActivation::DontActivate);
        };
        if (object)
        {
            place(mHeldState.body, pose);
            resetDynamicObjectHistory(*object);
        }
        for (const auto& part : mHeldState.fragment)
        {
            const auto target = pose * part.relative;
            place(part.body, target);
            mRagdollTransforms.at(part.body).reset(target);
        }
    }

    float PhysicsTaskScheduler::sweepHeldPose(const osg::Vec3f& from, const osg::Vec3f& to,
        const osg::Quat& rotation, osg::Vec3f* outNormal, bool includeProps) const
    {
        if (outNormal)
            *outNormal = {};
        if (!mHeldState.body || from == to)
            return 1.f;
        const auto pose = gripTransform(from, rotation);
        const auto direction = Misc::Convert::toJolt<JPH::Vec3>(to - from);
        JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> hits;
        JPH::ShapeCastSettings settings;
        settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
        const MaskedBroadPhaseLayerFilter bpObstacles(Layers::SCENERY | Layers::CAMERA_ONLY | Layers::DYNAMIC_WORLD);
        const auto sweep = [&](const JPH::Body* body, const JPH::RMat44& transform) {
            JPH::RShapeCast cast(body->GetShape(), JPH::Vec3::sReplicate(1), transform, direction);
            mWorld.GetNarrowPhaseQuery().CastShape(
                cast, settings, pose.GetTranslation(), hits, bpObstacles, GripObstacles{ includeProps });
        };
        if (mHeldState.fragment.empty())
            sweep(mHeldState.body, pose);
        for (const auto& part : mHeldState.fragment)
            sweep(part.body, pose * part.relative);
        if (hits.HadHit())
        {
            if (outNormal)
                *outNormal = Misc::Convert::toOsg(-hits.mHit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()));
            return hits.mHit.mFraction;
        }
        return 1.f;
    }

    bool PhysicsTaskScheduler::heldPoseClear(const osg::Vec3f& center, const osg::Quat& rotation,
        const osg::Vec3f& eye, osg::Vec3f* separation) const
    {
        if (!mHeldState.body)
            return false;
        JPH::SphereShape cameraShape(6.f);
        cameraShape.SetEmbedded();
        const JPH::TransformedShape camera(Misc::Convert::toJolt<JPH::RVec3>(eye), JPH::Quat::sIdentity(),
            &cameraShape, JPH::BodyID());
        const auto pose = gripTransform(center, rotation);
        const MaskedBroadPhaseLayerFilter bpObstacles(Layers::SCENERY | Layers::CAMERA_ONLY | Layers::DYNAMIC_WORLD);
        const auto clear = [&](const JPH::Body* body, const JPH::RMat44& transform) {
            JPH::ClosestHitCollisionCollector<JPH::CollideShapeCollector> hits;
            JPH::CollideShapeSettings settings;
            settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
            const auto scale = JPH::Vec3::sReplicate(1);
            mWorld.GetNarrowPhaseQuery().CollideShape(body->GetShape(), scale, transform, settings,
                pose.GetTranslation(), hits, bpObstacles, GripObstacles{});
            camera.CollideShape(body->GetShape(), scale, transform, settings, pose.GetTranslation(), hits);
            if (!hits.HadHit() || hits.mHit.mPenetrationDepth <= .1f)
                return true;
            if (separation)
            {
                const auto away = -hits.mHit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero());
                *separation = Misc::Convert::toOsg(away * hits.mHit.mPenetrationDepth);
            }
            return false;
        };
        if (mHeldState.fragment.empty())
            return clear(mHeldState.body, pose);
        return std::all_of(mHeldState.fragment.begin(), mHeldState.fragment.end(),
            [&](const auto& part) { return clear(part.body, pose * part.relative); });
    }

    bool PhysicsTaskScheduler::releaseHeldObject(const JPH::Body* owner, const osg::Vec3f& linearVelocity,
        const osg::Vec3f& angularVelocity, bool thrown, bool adrenaline, float mass,
        const SpearFlightParams& spear, bool leaveInPlace, bool keepActive)
    {
        auto held = std::exchange(mHeldState, {});
        if (!held.body || !held.body->IsInBroadPhase())
            return false;

        auto* object = held.fragment.empty() ? dynamic_cast<Object*>(getUserPointer(held.body)) : nullptr;
        if (leaveInPlace)
        {
            const auto linear = Misc::Convert::toJolt<JPH::Vec3>(linearVelocity);
            const auto angular = Misc::Convert::toJolt<JPH::Vec3>(angularVelocity);
            if (held.fragment.empty())
            {
                const auto id = held.body->GetID();
                const auto activation = keepActive ? JPH::EActivation::Activate : JPH::EActivation::DontActivate;
                bodies().SetMotionType(id, JPH::EMotionType::Dynamic, activation);
                bodies().SetObjectLayer(id, ObjectLayers::withoutHeld(held.body->GetObjectLayer()));
                if (keepActive)
                {
                    bodies().SetLinearAndAngularVelocity(id, linear, angular);
                    bodies().InvalidateContactCache(id);
                }
                else
                {
                    bodies().SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
                    bodies().DeactivateBody(id);
                }
                if (object)
                {
                    if (object->getScenery() && mass > 0.f && mass != object->getDynamicMass())
                        object->restoreDynamicProperties(mass);
                    else
                        object->syncDynamicMassProperties();
                    object->enableSackJoint();
                    if (auto* tip = object->getSackTip(); tip && keepActive)
                    {
                        const auto baseCom = held.body->GetCenterOfMassPosition();
                        const auto tipCom = tip->GetCenterOfMassPosition();
                        bodies().SetLinearAndAngularVelocity(
                            tip->GetID(), linear + angular.Cross(JPH::Vec3(tipCom - baseCom)), angular);
                        bodies().ActivateBody(tip->GetID());
                        trackDynamicProp(*object, held.body);
                    }
                }
                return true;
            }
            const auto root = held.body->GetCenterOfMassPosition();
            const auto activation = keepActive ? JPH::EActivation::Activate : JPH::EActivation::DontActivate;
            for (const auto& part : held.fragment)
            {
                const auto id = part.body->GetID();
                bodies().SetMotionType(id, JPH::EMotionType::Dynamic, activation);
                bodies().SetObjectLayer(id, ObjectLayers::withoutHeld(part.body->GetObjectLayer()));
                if (keepActive)
                {
                    bodies().SetLinearAndAngularVelocity(
                        id, linear + angular.Cross(JPH::Vec3(part.body->GetCenterOfMassPosition() - root)), angular);
                    bodies().InvalidateContactCache(id);
                }
                else
                {
                    bodies().SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
                    bodies().DeactivateBody(id);
                }
            }
            for (auto* joint : held.joints)
            {
                joint->constraint()->ResetWarmStart();
                joint->constraint()->SetEnabled(true);
            }
            return true;
        }

        const auto* actor = held.owner ? held.owner : owner;
        const auto root = held.body->GetCenterOfMassPosition();
        const auto angular = Misc::Convert::toJolt<JPH::Vec3>(angularVelocity);
        const auto velocity = Misc::Convert::toJolt<JPH::Vec3>(linearVelocity);
        if (thrown && spear.spearWeapon && held.fragment.empty() && velocity.LengthSq() > 1e-4f)
        {
            const JPH::Quat curQ = held.body->GetRotation().Normalized();
            const JPH::Vec3 curY = curQ * Misc::Convert::toJolt<JPH::Vec3>(spear.weaponAxis);
            const JPH::Vec3 dir = velocity.Normalized();
            const JPH::Quat aligned = (JPH::Quat::sFromTo(curY, dir) * curQ).Normalized();
            bodies().SetRotation(held.body->GetID(), aligned, JPH::EActivation::DontActivate);
        }
        FlyingObjectState flight{
            held.body, actor, 0.f, mass, adrenaline, thrown, thrown ? spear : SpearFlightParams{}, {}
        };
        const auto launch = [&](JPH::Body* body) {
            const auto id = body->GetID();
            bodies().SetMotionType(id, JPH::EMotionType::Dynamic, JPH::EActivation::Activate);
            bodies().SetObjectLayer(id, ObjectLayers::withoutHeld(body->GetObjectLayer()));
            bodies().SetLinearAndAngularVelocity(id,
                velocity + angular.Cross(JPH::Vec3(body->GetCenterOfMassPosition() - root)), angular);
            bodies().InvalidateContactCache(id);
            if (actor)
                mContacts->exclude(mWorld, *body, *actor, thrown ? 4.2f : .35f);
            if (thrown)
                flight.parts.push_back(body);
        };
        if (held.fragment.empty())
        {
            launch(held.body);
            if (object)
            {
                if (object->getScenery() && mass > 0.f && mass != object->getDynamicMass())
                    object->restoreDynamicProperties(mass);
                else
                    object->syncDynamicMassProperties();
                object->enableSackJoint();
                if (auto* tip = object->getSackTip())
                {
                    bodies().SetLinearAndAngularVelocity(held.body->GetID(),
                        velocity + angular.Cross(JPH::Vec3(held.body->GetCenterOfMassPosition() - root)), angular);
                    launch(tip);
                    trackDynamicProp(*object, held.body);
                }
            }
        }
        for (const auto& part : held.fragment)
            launch(part.body);
        for (auto* joint : held.joints)
        {
            joint->constraint()->ResetWarmStart();
            joint->constraint()->SetEnabled(true);
        }
        if (thrown)
            mFlyingObjects.push_back(std::move(flight));
        return true;
    }

    void PhysicsTaskScheduler::setDynamicBodyVelocity(
        const JPH::Body* body, const osg::Vec3f& linear, const osg::Vec3f& angular)
    {
        if (!body || !body->IsDynamic() || !body->IsInBroadPhase())
            return;
        const auto id = body->GetID();
        bodies().SetLinearAndAngularVelocity(
            id, Misc::Convert::toJolt<JPH::Vec3>(linear), Misc::Convert::toJolt<JPH::Vec3>(angular));
        bodies().ActivateBody(id);
    }

    void PhysicsTaskScheduler::excludeBodyCollision(const JPH::Body& a, const JPH::Body& b, float minimumTime)
    {
        if (mContacts)
            mContacts->exclude(mWorld, a, b, minimumTime);
    }

    void PhysicsTaskScheduler::setObjectKinematicForPin(const Object& object)
    {
        if (auto* body = object.getCollisionObject(); body && body->IsInBroadPhase())
            makeKinematic(body);
    }

    void PhysicsTaskScheduler::setPinnedWeaponPose(
        const Object& object, const osg::Vec3f& origin, const osg::Quat& rotation)
    {
        if (auto* body = object.getCollisionObject(); body && body->IsInBroadPhase())
        {
            bodies().SetPositionAndRotation(body->GetID(), Misc::Convert::toJolt<JPH::RVec3>(origin),
                safeNormalizedQuat(rotation), JPH::EActivation::DontActivate);
            resetDynamicObjectHistory(object);
        }
    }

    void PhysicsTaskScheduler::updateFlyingSpears(float dt)
    {
        if (mFlyingObjects.empty() || dt <= 0.f)
            return;
        const float damp = std::exp(-dt * 18.f);
        for (auto& flight : mFlyingObjects)
        {
            if (!flight.body || !flight.spear.spearWeapon || !flight.body->IsActive())
                continue;
            const JPH::Vec3 velocity = flight.body->GetLinearVelocity();
            if (velocity.LengthSq() < 180.f * 180.f)
                continue;
            const JPH::Vec3 dir = velocity.Normalized();
            const JPH::Quat curQ = flight.body->GetRotation().Normalized();
            const JPH::Vec3 curY = curQ * Misc::Convert::toJolt<JPH::Vec3>(flight.spear.weaponAxis);
            const JPH::Quat targetQ = (JPH::Quat::sFromTo(curY, dir) * curQ).Normalized();
            const float alpha = std::clamp(dt * (flight.spear.sharpWeapon ? 24.f : 12.f), 0.f, 1.f);
            const auto id = flight.body->GetID();
            bodies().SetRotation(id, curQ.SLERP(targetQ, alpha).Normalized(), JPH::EActivation::DontActivate);
            bodies().SetAngularVelocity(id, flight.body->GetAngularVelocity() * damp);
        }
    }

    void PhysicsTaskScheduler::clearHeldState()
    {
        if (mHeldState.body)
            releaseHeldObject(nullptr, {}, {}, false, false, 0.f);
    }

    void PhysicsTaskScheduler::discardHeldState()
    {
        auto held = std::exchange(mHeldState, {});
        for (const auto& part : held.fragment)
        {
            if (!part.body || !part.body->IsInBroadPhase())
                continue;
            const auto id = part.body->GetID();
            bodies().SetMotionType(id, JPH::EMotionType::Dynamic, JPH::EActivation::DontActivate);
            bodies().SetObjectLayer(id, ObjectLayers::withoutHeld(part.body->GetObjectLayer()));
        }
        for (auto* joint : held.joints)
        {
            joint->constraint()->ResetWarmStart();
            joint->constraint()->SetEnabled(true);
        }
    }

    bool PhysicsTaskScheduler::hasHeldObject() const
    {
        return mHeldState.body != nullptr;
    }

    osg::Vec3f PhysicsTaskScheduler::getHeldCenter() const
    {
        return mHeldState.body ? Misc::Convert::toOsg(mHeldState.body->GetCenterOfMassPosition()) : osg::Vec3f();
    }

    osg::Quat PhysicsTaskScheduler::getHeldRotation() const
    {
        return mHeldState.body ? Misc::Convert::toOsg(mHeldState.body->GetRotation()) : osg::Quat();
    }

    void PhysicsTaskScheduler::processContacts(float dt)
    {
        for (auto& [item, cooldown] : mImpactSoundCooldowns)
            cooldown -= dt;
        std::erase_if(mImpactSoundCooldowns, [](const auto& e) { return e.second <= 0.f; });

        mContacts->expireExclusions(mWorld, dt);

        // Use the velocities at first contact, before the solver has dissipated
        // the impact. LinearCast reports contacts on the actual compound hull.
        const auto impact = [&](const ContactEvents::Contact& contact, bool reverse) {
            const auto* item = reverse ? contact.b : contact.a;
            const auto* target = reverse ? contact.a : contact.b;
            const auto normal = reverse ? contact.normal : -contact.normal;
            const auto targetLayer = Layers::group(target->GetObjectLayer());
            const bool isSeveredHandTarget = target->GetObjectLayer() == ObjectLayers::RAGDOLL
                && [&] {
                    const auto* actor = dynamic_cast<const Actor*>(getUserPointer(target));
                    return actor && actor->detachedHandFragment(target) != 0;
                }();
            const bool isActorTarget = (targetLayer == Layers::ACTOR || targetLayer == Layers::RAGDOLL)
                && !isSeveredHandTarget;
            const bool isWorldTarget = targetLayer == Layers::WORLD || targetLayer == Layers::HEIGHTMAP
                || targetLayer == Layers::DOOR || targetLayer == Layers::PROP
                || targetLayer == Layers::CAMERA_ONLY;
            bool handledSpear = false;
            for (auto& flight : mFlyingObjects)
            {
                if (!flight.body || !flight.spear.spearWeapon || target == flight.owner
                    || std::find(flight.parts.begin(), flight.parts.end(), item) == flight.parts.end()
                    || std::find(flight.parts.begin(), flight.parts.end(), target) != flight.parts.end())
                    continue;
                if (!isActorTarget && !isWorldTarget)
                    continue;
                const auto velocity = reverse ? contact.velocityB : contact.velocityA;
                const auto preRot = reverse ? contact.rotB : contact.rotA;
                mFlyingHits.push_back({ flight.body, target, flight.owner, Misc::Convert::toOsg(contact.point),
                    Misc::Convert::toOsg(velocity), Misc::Convert::toOsg(normal), flight.mass, flight.adrenaline,
                    flight.thrown, !isActorTarget, true, flight.spear.sharpWeapon, flight.spear.pinWeapon,
                    flight.spear.weaponWeight, flight.spear.weaponTipY, flight.spear.weaponLength,
                    flight.spear.weaponBladeLength, flight.spear.weaponEdge, flight.spear.weaponAxis,
                    flight.spear.weaponFlat, flight.spear.shaftOffset, flight.spear.pinAim, targetLayer,
                    target->IsDynamic(), Misc::Convert::toOsg(preRot), true });
                if (isActorTarget)
                {
                    // Preserve the forward component on a glancing flesh hit. If the
                    // weapon embeds, its attachment replaces this loose-body motion.
                    const auto drift = velocity * .04f + JPH::Vec3(0, 0, -22.f);
                    for (auto* part : flight.parts)
                    {
                        excludeBodyCollision(*part, *target);
                        bodies().SetLinearAndAngularVelocity(part->GetID(), drift,
                            part->GetAngularVelocity() * .25f + JPH::Vec3(2.2f, -1.5f, 1.2f));
                    }
                }
                mImpactSoundCooldowns[item] = .18f;
                flight.body = nullptr;
                handledSpear = true;
                break;
            }
            if (handledSpear)
                return;
            if (Layers::group(item->GetObjectLayer()) == Layers::PROP && targetLayer != Layers::ACTOR
                && contact.closingSpeed >= 45.f && !mImpactSoundCooldowns.contains(item))
            {
                mDynamicImpacts.push_back({ item, Misc::Convert::toOsg(contact.point),
                    Misc::Convert::toOsg(normal), contact.closingSpeed });
                mImpactSoundCooldowns[item] = .12f;
            }
            if (!isActorTarget)
                return;
            for (auto& flight : mFlyingObjects)
            {
                if (!flight.body || target == flight.owner
                    || std::find(flight.parts.begin(), flight.parts.end(), item) == flight.parts.end()
                    || std::find(flight.parts.begin(), flight.parts.end(), target) != flight.parts.end())
                    continue;
                const auto velocity = reverse ? contact.velocityB : contact.velocityA;
                if (!flight.thrown
                    && !FallingImpact::kickedImpact(velocity.Length(), velocity.Dot(-normal), contact.closingSpeed))
                    continue;
                FlyingObjectHit hit{};
                hit.item = flight.body;
                hit.actor = target;
                hit.owner = flight.owner;
                hit.hitPos = Misc::Convert::toOsg(contact.point);
                hit.velocity = Misc::Convert::toOsg(velocity);
                hit.hitNormal = Misc::Convert::toOsg(normal);
                hit.mass = flight.mass;
                hit.adrenaline = flight.adrenaline;
                hit.thrown = flight.thrown;
                mFlyingHits.push_back(hit);
                // Keep the familiar low-energy bounce after a gameplay hit.
                const auto bounce = velocity * .02f + normal * 28.f + JPH::Vec3(0, 0, 18);
                for (auto* part : flight.parts)
                    bodies().SetLinearAndAngularVelocity(part->GetID(), bounce,
                        part->GetAngularVelocity() * .25f + JPH::Vec3(1.5f, -1.2f, 1));
                flight.body = nullptr;
            }
        };
        mContacts->consume([&](const auto& contact) {
            const auto first = contact.a->GetObjectLayer();
            const auto second = contact.b->GetObjectLayer();
            if (contact.propNudge > 0.f)
            {
                const bool actorFirst = first == ObjectLayers::ACTOR;
                const auto* prop = actorFirst ? contact.b : contact.a;
                auto direction = actorFirst ? contact.normal : -contact.normal;
                direction.SetZ(0.f);
                direction = direction.NormalizedOr(JPH::Vec3::sZero());
                // Target velocity, not additive thrust per contact manifold.
                const float delta = contact.propNudge - prop->GetLinearVelocity().Dot(direction);
                if (delta > 0.f)
                    bodies().AddLinearVelocity(prop->GetID(), direction * std::min(delta, contact.propNudge));
                return;
            }
            if (ObjectLayers::isFoot(first) || ObjectLayers::isFoot(second))
            {
                const auto it = mRagdollTransforms.find(ObjectLayers::isFoot(first) ? contact.b : contact.a);
                if (it != mRagdollTransforms.end())
                {
                    ++it->second.steps;
                    if (first == ObjectLayers::SLIDING_FOOT || second == ObjectLayers::SLIDING_FOOT)
                        ++it->second.slides;
                }
                return;
            }
            if (contact.fallingImpact || contact.directImpact)
            {
                const bool firstActor = first == ObjectLayers::ACTOR;
                const auto* source = firstActor ? contact.b : contact.a;
                const auto* actor = firstActor ? contact.a : contact.b;
                const auto velocity = firstActor ? contact.velocityB : contact.velocityA;
                const auto towardsActor = firstActor ? -contact.normal : contact.normal;
                // A deliberate throw already has a hit, damage and reaction
                // path. Keep ownership even after another link has hit.
                if (std::none_of(mFlyingObjects.begin(), mFlyingObjects.end(), [&](const auto& flight) {
                        return std::find(flight.parts.begin(), flight.parts.end(), source) != flight.parts.end();
                    }))
                {
                    const float impactSpeed = contact.fallingImpact
                        ? std::min(-velocity.GetZ(), contact.closingSpeed)
                        : std::min(contact.sourceIntoActor, contact.closingSpeed);
                    mFallingHits.push_back({ actor->GetID(), source->GetID(), Misc::Convert::toOsg(contact.point),
                        Misc::Convert::toOsg(velocity), Misc::Convert::toOsg(towardsActor), impactSpeed,
                        contact.fallingImpact });
                }
            }
            impact(contact, false);
            impact(contact, true);
        });
        for (auto& flight : mFlyingObjects)
        {
            flight.age += dt;
            bool moving = false;
            for (const auto* part : flight.parts)
            {
                if (part && part->IsActive()
                    && (flight.age <= .18f
                        || part->GetLinearVelocity().LengthSq()
                            >= FallingImpact::KickedMinimumSpeed * FallingImpact::KickedMinimumSpeed))
                {
                    moving = true;
                    break;
                }
            }
            if (flight.body && flight.age <= 4.f && moving)
                continue;
            if (flight.thrown && flight.owner)
                for (auto* part : flight.parts)
                    mContacts->exclude(mWorld, *part, *flight.owner, flight.body ? .1f : .25f);
            flight.body = nullptr;
        }
        std::erase_if(mFlyingObjects, [](const auto& flight) { return !flight.body; });
    }
}
