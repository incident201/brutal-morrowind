#include "physicssystem.hpp"
#include "scenery.hpp"
#include "sceneryshape.hpp"
#include "../mwworld/separatedcorpse.hpp"
#include "../mwmechanics/difficultyscaling.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cctype>
#include <cmath>
#include <optional>
#include <memory>
#include <vector>

#include <osg/Geode>
#include <osg/Geometry>
#include <osg/LOD>
#include <osg/TriangleFunctor>
#include <osg/Group>
#include <osg/Image>
#include <osg/StateSet>
#include <osg/Texture>
#include <osg/Transform>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Body/MassProperties.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadgmst.hpp>
#include <components/esm3/loadligh.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/esm3/loadmgef.hpp>
#include <components/esm3/loadskil.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/convert.hpp>
#include <components/misc/mathutil.hpp>
#include <components/misc/rng.hpp>
#include <components/misc/resourcehelpers.hpp>
#include <components/misc/strings/algorithm.hpp>
#include <components/misc/strings/conversion.hpp>
#include <components/resource/physicsshapemanager.hpp>
#include <components/resource/physicsshape.hpp>
#include <components/esm3/releasedequipmentstate.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/soundmanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwbase/luamanager.hpp"
#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/weapontype.hpp"
#include "../mwmechanics/brutalstamina.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/npcstats.hpp"
#include "../mwmechanics/character.hpp"
#include "../mwmechanics/damagesourcetype.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwmechanics/movement.hpp"

#include "../mwworld/cellstore.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/inventorystore.hpp"
#include "../mwworld/player.hpp"

#include "../mwrender/camera.hpp"
#include "../mwrender/npcanimation.hpp"
#include "../mwrender/vismask.hpp"

#include "../mwworld/class.hpp"

#include "actor.hpp"
#include "creaturerig.hpp"
#include "dynamics.hpp"
#include "fallingimpact.hpp"
#include "ragdoll.hpp"
#include <components/esm3/loadcrea.hpp>
#include "../mwrender/animation.hpp"
#include "joltlayers.hpp"
#include "constants.hpp"

#include "joltfilters.hpp"
#include "walkingfeet.hpp"
#include "water.hpp"
#include "../mwrender/joltdebugdraw.hpp"
#include "heightfield.hpp"
#include "movementsolver.hpp"
#include "mtphysics.hpp"
#include "object.hpp"
#include "projectile.hpp"
#include "trace.h"

namespace
{
    void handleJump(const MWWorld::Ptr& ptr)
    {
        if (!ptr.getClass().isActor())
            return;
        if (ptr.getClass().getMovementSettings(ptr).mPosition[2] == 0)
            return;
        const bool isPlayer = (ptr == MWMechanics::getPlayer());
        // Advance acrobatics and set flag for GetPCJumping
        if (isPlayer)
        {
            ptr.getClass().skillUsageSucceeded(ptr, ESM::Skill::Acrobatics, ESM::Skill::Acrobatics_Jump);
            MWBase::Environment::get().getWorld()->getPlayer().setJumping(true);
        }

        // Decrease fatigue
        const auto& game = Settings::game();
        const bool godMode = isPlayer && MWBase::Environment::get().getWorld()->getGodModeState();
        const int jumpMode = (!isPlayer || !game.mBrutalEnabled || !game.mBrutalStamina)
            ? 2
            : game.mBrutalStaminaJump.get();
        if (!godMode && jumpMode == 1)
        {
            auto& stats = ptr.getClass().getCreatureStats(ptr);
            const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
            // Async physics can still report grounded on the frame immediately after takeoff
            // when jump input is held; charge Dark Messiah jump stamina once per takeoff.
            if (now - stats.mBrutalStamina.mLastJumpAt > 0.08)
            {
                stats.mBrutalStamina.mLastJumpAt = now;
                MWMechanics::DynamicStat<float> fatigue = stats.getFatigue();
                const float normalizedEncumbrance = std::clamp(ptr.getClass().getNormalizedEncumbrance(ptr), 0.f, 1.f);
                const float acrobatics = ptr.getClass().getSkill(ptr, ESM::Skill::Acrobatics);
                const float cost = std::max(0.f, fatigue.getBase())
                    * MWMechanics::BrutalStamina::jumpFraction(acrobatics, normalizedEncumbrance);
                if (fatigue.getCurrent() > 0.f)
                {
                    fatigue.setCurrent(std::max(0.f, fatigue.getCurrent() - cost));
                    stats.setFatigue(fatigue);
                }
            }
            stats.mBrutalStamina.mRecoveryUntil
                = std::max(stats.mBrutalStamina.mRecoveryUntil, now + MWMechanics::BrutalStamina::RecoveryDelay);
        }
        else if (!godMode && jumpMode == 2)
        {
            const MWWorld::Store<ESM::GameSetting>& gmst
                = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
            const float fFatigueJumpBase = gmst.find("fFatigueJumpBase")->mValue.getFloat();
            const float fFatigueJumpMult = gmst.find("fFatigueJumpMult")->mValue.getFloat();
            const float normalizedEncumbrance = std::min(1.f, ptr.getClass().getNormalizedEncumbrance(ptr));
            const float fatigueDecrease = fFatigueJumpBase + normalizedEncumbrance * fFatigueJumpMult;
            MWMechanics::DynamicStat<float> fatigue = ptr.getClass().getCreatureStats(ptr).getFatigue();
            fatigue.setCurrent(fatigue.getCurrent() - fatigueDecrease);
            ptr.getClass().getCreatureStats(ptr).setFatigue(fatigue);
        }
        ptr.getClass().getMovementSettings(ptr).mPosition[2] = 0;
    }

}

namespace MWPhysics
{
    PhysicsSystem::PhysicsSystem(Resource::ResourceSystem* resourceSystem, osg::ref_ptr<osg::Group> parentNode)
        : mPhysicsDt(1.f / 60.f)
        , mShapeManager(std::make_unique<Resource::PhysicsShapeManager>(resourceSystem->getVFS(),
              resourceSystem->getSceneManager(), resourceSystem->getNifFileManager(),
              Settings::cells().mCacheExpiryDelay))
        , mResourceSystem(resourceSystem)
        , mDebugDrawEnabled(false)
        , mTimeAccum(0.0f)
        , mProjectileId(0)
        , mWaterHeight(0)
        , mWaterEnabled(false)
    {
        // Check if a user decided to override a physics system FPS
        if (const char* env = getenv("OPENMW_PHYSICS_FPS"))
        {
            if (const auto physFramerate = Misc::StringUtils::toNumeric<float>(env);
                physFramerate.has_value() && *physFramerate > 0)
            {
                mPhysicsDt = 1.f / *physFramerate;
                Log(Debug::Warning) << "Warning: using custom physics framerate (" << *physFramerate << " FPS).";
            }
        }

        mTaskScheduler = std::make_unique<PhysicsTaskScheduler>(mPhysicsDt);
        mProjectileMedium = std::make_unique<ProjectileMedium>(mTaskScheduler->bodies());
        mDebugDrawer = std::make_unique<MWRender::JoltDebugDrawer>(std::move(parentNode),
            &mTaskScheduler->world(), mDebugDrawEnabled);
        mResourceSystem->addResourceManager(mShapeManager.get());
    }

    void PhysicsSystem::optimize()
    {
        mTaskScheduler->optimize();
    }

    void PhysicsSystem::clear()
    {
        mSceneryShapes.clear();
        mSuperKickIds.clear();
        mSuperKickIdOrder.clear();
        mSuperKickSources.clear();
        mSuperKickVictims.clear();
        mPushRagdolls.clear();
        mKickWatches.clear();
        mDynamicImpactCooldowns.clear();
        if (mTaskScheduler)
            mTaskScheduler->clearContainerMassCache();
    }

    PhysicsSystem::~PhysicsSystem()
    {
        mResourceSystem->removeResourceManager(mShapeManager.get());
        if (mTaskScheduler)
            mTaskScheduler->setSuppressBroadPhaseReclaim(true);

        clear();
        mWater.reset();
        mHeightFields.clear();
        mObjects.clear();
        mStaticSceneryRefs.clear();
        mPushRagdolls.clear();
        mSuperKickSources.clear();
        mSuperKickVictims.clear();
        mKickWatches.clear();
        mDynamicImpactCooldowns.clear();
        mWalkingFeet.clear();
        mRagdolls.clear();
        mActors.clear();
        mProjectiles.clear();
    }

    Resource::PhysicsShapeManager* PhysicsSystem::getShapeManager()
    {
        return mShapeManager.get();
    }

    bool PhysicsSystem::toggleDebugRendering()
    {
        mDebugDrawEnabled = !mDebugDrawEnabled;

        mDebugDrawer->setDebugMode(mDebugDrawEnabled);
        return mDebugDrawEnabled;
    }

    void PhysicsSystem::markAsNonSolid(const MWWorld::ConstPtr& ptr)
    {
        ObjectMap::iterator found = mObjects.find(ptr.mRef);
        if (found == mObjects.end())
            return;

        found->second->setSolid(false);
    }

    bool PhysicsSystem::isOnSolidGround(const MWWorld::Ptr& actor) const
    {
        const Actor* physactor = getActor(actor);
        if (!physactor || !physactor->getOnGround() || !physactor->getCollisionMode())
            return false;

        const auto obj = physactor->getStandingOnPtr();
        if (obj.isEmpty())
            return true; // assume standing on terrain (which is a non-object, so not collision tracked)

        ObjectMap::const_iterator foundObj = mObjects.find(obj.mRef);
        if (foundObj == mObjects.end())
            return false;

        if (!foundObj->second->isSolid())
            return false;

        return true;
    }

    namespace
    {
        class RayFilter final : public JPH::BodyFilter
        {
        public:
            RayFilter(std::span<const MWWorld::ConstPtr> ignore, std::span<const MWWorld::Ptr> targets, int group)
                : mIgnore(ignore), mTargets(targets), mProjectile(group == Layers::PROJECTILE)
                , mPhysical(mProjectile && MWMechanics::physicalProjectiles())
            {
            }

            bool ShouldCollideLocked(const JPH::Body& body) const override
            {
                const auto* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(body.GetUserData());
                if (!holder)
                    return true;
                const auto layer = Layers::group(body.GetObjectLayer());
                if (mProjectile && !mPhysical && layer == Layers::RAGDOLL && !holder->isLivingRagdoll())
                    return false;
                const auto ptr = holder->getPtr();
                if (mPhysical && (layer & (Layers::WORLD | Layers::DYNAMIC_WORLD)) && MWMechanics::isMissileItem(ptr))
                    return false;
                const auto sameRef = [&](const auto& entry) { return entry.mRef && entry.mRef == ptr.mRef; };
                if (std::any_of(mIgnore.begin(), mIgnore.end(), sameRef))
                    return false;
                // Filter actor references, including all links of a downed actor.
                // Walls and loose props must still occlude the selected target.
                return mTargets.empty() || (layer != Layers::ACTOR && layer != Layers::RAGDOLL)
                    || std::any_of(mTargets.begin(), mTargets.end(), sameRef);
            }

        private:
            std::span<const MWWorld::ConstPtr> mIgnore;
            std::span<const MWWorld::Ptr> mTargets;
            bool mProjectile;
            bool mPhysical;
        };

        struct SurfaceHit
        {
            bool hit = false;
            const JPH::Body* body = nullptr;
            JPH::ObjectLayer collisionGroup = 0;
            MWWorld::Ptr hitObject;
            float fraction = 1.f;
            osg::Vec3f position;
            osg::Vec3f normal;
        };

        SurfaceHit traceSurface(const JPH::PhysicsSystem& world, const osg::Vec3f& from, const osg::Vec3f& to,
            int mask, int group, const JPH::BodyFilter& filter)
        {
            if (from == to || mask == 0)
                return {};
            const JPH::RRayCast ray(Misc::Convert::toJolt<JPH::RVec3>(from), Misc::Convert::toJolt<JPH::Vec3>(to - from));
            JPH::RayCastSettings settings;
            settings.mTreatConvexAsSolid = false;
            settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
            JPH::ClosestHitCollisionCollector<JPH::CastRayCollector> collector;
            world.GetNarrowPhaseQuery().CastRay(ray, settings, collector, MaskedBroadPhaseLayerFilter(mask, group),
                MaskedObjectLayerFilter(mask, group), filter);
            if (!collector.HadHit())
                return {};
            const auto& hit = collector.mHit;
            JPH::BodyLockRead lock(world.GetBodyLockInterface(), hit.mBodyID);
            if (!lock.Succeeded())
                return {};
            const auto& body = lock.GetBody();
            const auto position = ray.GetPointOnRay(hit.mFraction);
            auto normal = body.GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, position);
            if (normal.Dot(ray.mDirection) > 0.f)
                normal = -normal;
            MWWorld::Ptr hitObject;
            if (auto* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(body.GetUserData()))
                hitObject = holder->getPtr();
            return { true, &body, Layers::group(body.GetObjectLayer()), hitObject, hit.mFraction,
                Misc::Convert::toOsg(position), Misc::Convert::toOsg(normal) };
        }

        RayCastingResult makeRayResult(const SurfaceHit& hit)
        {
            RayCastingResult result;
            if (hit.hit)
            {
                result.mHit = true;
                result.mHitPos = hit.position;
                result.mHitNormal = hit.normal;
                result.mCollisionGroup = hit.collisionGroup;
                result.mFraction = hit.fraction;
                result.mHitObject = hit.hitObject;
            }
            return result;
        }
    }

    RayCastingResult PhysicsSystem::castRagdollRay(
        const osg::Vec3f& from, const osg::Vec3f& to, bool ignorePlayer,
        std::span<const MWWorld::Ptr> ignoreList, unsigned int requiredNodeMask,
        bool requirePickOnlyHidden) const
    {
        RayCastingResult result;
        if (mRagdolls.empty())
            return result;
        const JPH::RVec3 start = Misc::Convert::toJolt<JPH::RVec3>(from);
        const JPH::Vec3 dir = Misc::Convert::toJolt<JPH::Vec3>(to - from);
        if (dir.LengthSq() < 1e-6f)
            return result;
        struct RagdollLayerFilter final : JPH::ObjectLayerFilter
        {
            bool ShouldCollide(JPH::ObjectLayer layer) const override
            {
                return layer == ObjectLayers::RAGDOLL;
            }
        };
        const MWWorld::ConstPtr player = ignorePlayer ? MWMechanics::getPlayer() : MWWorld::ConstPtr();
        struct IgnoreRagdollFilter final : JPH::BodyFilter
        {
            IgnoreRagdollFilter(const PhysicsTaskScheduler* s, MWWorld::ConstPtr p,
                std::span<const MWWorld::Ptr> ignored, unsigned int nodeMask, bool pickOnlyHidden)
                : scheduler(s)
                , playerPtr(std::move(p))
                , ignoreList(ignored)
                , requiredNodeMask(nodeMask)
                , requirePickOnlyHidden(pickOnlyHidden)
            {
            }
            const PhysicsTaskScheduler* scheduler;
            MWWorld::ConstPtr playerPtr;
            std::span<const MWWorld::Ptr> ignoreList;
            unsigned int requiredNodeMask;
            bool requirePickOnlyHidden;
            bool ShouldCollideLocked(const JPH::Body& body) const override
            {
                const auto* holder = scheduler->getUserPointer(&body);
                if (!holder)
                    return false;
                const MWWorld::Ptr ptr = holder->getPtr();
                if (ptr.isEmpty() || !ptr.isInCell() || ptr.mRef->isDeleted() || !ptr.getRefData().isEnabled())
                    return false;
                if (!playerPtr.isEmpty() && ptr == playerPtr)
                    return false;
                for (const auto& ignored : ignoreList)
                    if (!ignored.isEmpty() && ptr == ignored)
                        return false;
                if (requiredNodeMask != ~0u || requirePickOnlyHidden)
                {
                    const osg::Node* base = ptr.getRefData().getBaseNode();
                    if (!base)
                        return false;
                    if (requirePickOnlyHidden)
                    {
                        if (!MWRender::isActorPickOnlyHidden(base->getNodeMask()))
                            return false;
                    }
                    else if ((base->getNodeMask() & requiredNodeMask) == 0)
                    {
                        return false;
                    }
                }
                return true;
            }
        };
        const JPH::RRayCast ray(start, dir);
        JPH::RayCastResult hit;
        const IgnoreRagdollFilter bodyFilter(
            mTaskScheduler.get(), player, ignoreList, requiredNodeMask, requirePickOnlyHidden);
        if (!mTaskScheduler->world().GetNarrowPhaseQuery().CastRay(ray, hit,
                JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::MOVING), RagdollLayerFilter{}, bodyFilter))
            return result;
        JPH::BodyLockRead lock(mTaskScheduler->world().GetBodyLockInterface(), hit.mBodyID);
        if (!lock.Succeeded())
            return result;
        const JPH::Body& body = lock.GetBody();
        const auto* holder = mTaskScheduler->getUserPointer(&body);
        if (!holder)
            return result;
        const MWWorld::Ptr ptr = holder->getPtr();
        if (ptr.isEmpty() || !ptr.isInCell() || ptr.mRef->isDeleted() || !ptr.getRefData().isEnabled())
            return result;
        const JPH::RVec3 hitPos = ray.GetPointOnRay(hit.mFraction);
        JPH::Vec3 normal = body.GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, hitPos);
        if (normal.Dot(dir) > 0.f)
            normal = -normal;
        result.mHit = true;
        result.mHitObject = ptr;
        result.mHitPos = Misc::Convert::toOsg(hitPos);
        result.mHitNormal = Misc::Convert::toOsg(normal);
        result.mCollisionGroup = Layers::RAGDOLL;
        return result;
    }

    std::span<RayCastingInterface::ActorCandidate> PhysicsSystem::queryActorBounds(
        const osg::Vec3f& min, const osg::Vec3f& max, std::span<ActorCandidate> storage, bool& truncated) const
    {
        truncated = false;
        for (int i = 0; i < 3; ++i)
            if (!std::isfinite(min[i]) || !std::isfinite(max[i]) || min[i] > max[i])
                return {};
        struct Actors final : JPH::ObjectLayerFilter
        {
            bool ShouldCollide(JPH::ObjectLayer layer) const override
            {
                return layer == ObjectLayers::ACTOR || layer == ObjectLayers::RAGDOLL;
            }
        };
        constexpr std::size_t bodyBudget = 1024;
        struct Candidates final : JPH::CollideShapeBodyCollector
        {
            std::array<JPH::BodyID, bodyBudget> ids;
            std::size_t count = 0;
            void AddHit(const JPH::BodyID& id) override
            {
                ids[count++] = id;
                if (count == ids.size())
                    ForceEarlyOut();
            }
        } found;
        const auto& world = mTaskScheduler->world();
        const JPH::AABox box(Misc::Convert::toJolt<JPH::Vec3>(min), Misc::Convert::toJolt<JPH::Vec3>(max));
        world.GetBroadPhaseQuery().CollideAABox(
            box, found, JPH::SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers::MOVING), Actors{});
        // Release the broad-phase tree before acquiring any body locks.
        truncated = found.count == found.ids.size();
        if (storage.empty())
        {
            truncated = found.count != 0;
            return {};
        }
        // Jolt traversal order changes as bodies move. When the search
        // margin contains a crowd, favour hulls near the query centre.
        // The hull is only a priority hint, never a contact surface.
        const bool rank = found.count > storage.size();
        std::array<float, bodyBudget> distances;
        std::size_t count = 0;
        for (std::size_t i = 0; i < found.count; ++i)
        {
            JPH::BodyLockRead lock(world.GetBodyLockInterface(), found.ids[i]);
            if (!lock.Succeeded())
                continue;
            const auto& body = lock.GetBody();
            const auto* holder = mTaskScheduler->getUserPointer(&body);
            if (!holder)
                continue;
            const auto ptr = holder->getPtr();
            if (ptr.isEmpty() || !ptr.isInCell() || ptr.mRef->isDeleted() || !ptr.getRefData().isEnabled())
                continue;
            const bool ragdoll = body.GetObjectLayer() == ObjectLayers::RAGDOLL;
            const auto& joltBounds = body.GetWorldSpaceBounds();
            const osg::BoundingBox bodyBounds(
                Misc::Convert::toOsg(joltBounds.mMin), Misc::Convert::toOsg(joltBounds.mMax));
            const float distance = rank ? joltBounds.GetSqDistanceTo(box.GetCenter()) : 0.f;
            auto filled = storage.first(count);
            auto it = std::ranges::find(filled, ptr, &ActorCandidate::actor);
            if (it != filled.end())
            {
                it->ragdoll |= ragdoll;
                it->bounds.expandBy(bodyBounds);
                auto& nearest = distances[it - filled.begin()];
                nearest = std::min(nearest, distance);
                continue;
            }
            auto slot = count;
            if (count == storage.size())
            {
                truncated = true;
                auto farthest = std::max_element(distances.begin(), distances.begin() + count);
                if (distance >= *farthest)
                    continue;
                slot = farthest - distances.begin();
            }
            else
                ++count;
            distances[slot] = distance;
            storage[slot] = { ptr, ragdoll, bodyBounds };
        }
        return storage.first(count);
    }

    RayCastingResult PhysicsSystem::castRay(const osg::Vec3f& from, const osg::Vec3f& to,
        const std::vector<MWWorld::ConstPtr>& ignore, const std::vector<MWWorld::Ptr>& targets, int mask,
        int group) const
    {
        if (!std::isfinite(from.x()) || !std::isfinite(from.y()) || !std::isfinite(from.z())
            || !std::isfinite(to.x()) || !std::isfinite(to.y()) || !std::isfinite(to.z()))
            return {};
        return makeRayResult(traceSurface(mTaskScheduler->world(), from, to, mask, group,
            RayFilter(ignore, targets, group)));
    }

    bool PhysicsSystem::isActorPathClear(const MWWorld::Ptr& ptr, const osg::Vec3f& from,
        const osg::Vec3f& to) const
    {
        const auto* actor = getActor(ptr);
        if (!actor || !actor->isActive() || actor->isRagdoll())
            return false;
        const auto* body = actor->getCollisionObject();
        auto transform = body->GetWorldTransform();
        // Match MovementSolver's vanilla foot offset and the hull orientation.
        const auto start = Misc::Convert::toJolt<JPH::RVec3>(from + osg::Z_AXIS * actor->getHalfExtents().z());
        transform.SetTranslation(start);
        JPH::RShapeCast cast(body->GetShape(), JPH::Vec3::sReplicate(1.f), transform,
            Misc::Convert::toJolt<JPH::Vec3>(to - from));
        JPH::ShapeCastSettings settings;
        settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
        JPH::AnyHitCollisionCollector<JPH::CastShapeCollector> collector;
        const auto mask = Layers::SCENERY | Layers::DYNAMIC_WORLD | Layers::ACTOR;
        mTaskScheduler->world().GetNarrowPhaseQuery().CastShape(cast, settings, start, collector, {},
            MaskedObjectLayerFilter(mask, 0xff), JPH::IgnoreSingleBodyFilter(body->GetID()));
        return !collector.HadHit();
    }

    std::optional<osg::Vec3f> PhysicsSystem::findActorLanding(const MWWorld::Ptr& ptr,
        const osg::Vec3f& origin, const osg::Vec3f& candidate) const
    {
        const auto* actor = getActor(ptr);
        if (!actor || actor->isRagdoll())
            return std::nullopt;

        // A hull alone could catch the edge of a dock with its centre over water.
        const auto step = osg::Z_AXIS * Constants::sStepSizeUp;
        const auto floor = castRay(candidate + step, candidate - step, {}, {},
            Layers::WORLD | Layers::HEIGHTMAP, Layers::ACTOR);
        if (!floor.mHit || !isWalkableSlope(floor.mHitNormal))
            return std::nullopt;

        const auto& world = mTaskScheduler->world();
        const auto offset = actor->getCollisionObjectPosition() - osg::Vec3f(actor->getPosition());
        ActorTracer ground;
        ground.findGround(actor, candidate + step + offset, candidate - step + offset, &world);
        if (ground.mFraction <= 0.f || ground.mFraction >= 1.f || !isWalkableSlope(ground.mPlaneNormal))
            return std::nullopt;

        // The group starts at the same marker. Sweep through scenery only,
        // then test the final volume against the other actors as well.
        const auto feet = ground.mEndPos - offset + osg::Z_AXIS * sGroundOffset;
        const float above = std::max(origin.z(), feet.z()) + sGroundOffset;
        ActorTracer path;
        path.doTrace(actor->getPhysicsBody(), osg::Vec3f(origin.x(), origin.y(), above) + offset,
            osg::Vec3f(feet.x(), feet.y(), above) + offset, &world, Layers::SCENERY);
        if (path.mFraction < 1.f)
            return std::nullopt;

        const auto* body = actor->getCollisionObject();
        const auto center = Misc::Convert::toJolt<JPH::RVec3>(feet + offset);
        JPH::CollideShapeSettings settings;
        settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
        JPH::AnyHitCollisionCollector<JPH::CollideShapeCollector> hits;
        world.GetNarrowPhaseQuery().CollideShape(body->GetShape(), JPH::Vec3::sReplicate(1),
            JPH::RMat44::sRotationTranslation(body->GetRotation(), center), settings, center, hits, {},
            MaskedObjectLayerFilter(Layers::SCENERY | Layers::ACTOR, Layers::ACTOR),
            JPH::IgnoreSingleBodyFilter(body->GetID()));
        if (hits.HadHit())
            return std::nullopt;
        return feet;
    }

    namespace
    {
        // A temporary support mapping for Jolt's built-in convex casts.
        // Never installed as a body, registered globally or serialized.
        class EllipsoidCast final : public JPH::ConvexShape
        {
            struct PointSupport final : Support
            {
                explicit PointSupport(JPH::Vec3Arg radii)
                    : mRadii(radii)
                {
                }
                JPH::Vec3 GetSupport(JPH::Vec3Arg direction) const override
                {
                    return mRadii * (mRadii * direction).NormalizedOr(JPH::Vec3::sAxisZ());
                }
                float GetConvexRadius() const override { return 0; }
                JPH::Vec3 mRadii;
            };

            JPH::Vec3 mRadii;

        public:
            EllipsoidCast(float radial, float axial)
                : ConvexShape(JPH::EShapeSubType::UserConvex1)
                , mRadii(radial, radial, axial)
            {
                SetEmbedded();
            }
            const Support* GetSupportFunction(ESupportMode, SupportBuffer& buffer, JPH::Vec3Arg scale) const override
            {
                static_assert(sizeof(PointSupport) <= sizeof(SupportBuffer));
                return new (&buffer) PointSupport(mRadii * scale);
            }
            JPH::AABox GetLocalBounds() const override { return { -mRadii, mRadii }; }
            float GetInnerRadius() const override { return std::min(mRadii.GetX(), mRadii.GetZ()); }
            float GetVolume() const override
            {
                return 4.f / 3.f * JPH::JPH_PI * mRadii.GetX() * mRadii.GetY() * mRadii.GetZ();
            }
            JPH::MassProperties GetMassProperties() const override
            {
                JPH::MassProperties p;
                p.mMass = GetVolume() * GetDensity();
                const auto square = mRadii * mRadii;
                p.mInertia = JPH::Mat44::sScale(
                    (JPH::Vec3::sReplicate(square.GetX() * 2 + square.GetZ()) - square) * (.2f * p.mMass));
                return p;
            }
            JPH::Vec3 GetSurfaceNormal(const JPH::SubShapeID&, JPH::Vec3Arg p) const override
            {
                return (p / (mRadii * mRadii)).NormalizedOr(JPH::Vec3::sAxisZ());
            }
            Stats GetStats() const override { return Stats(sizeof(*this), 0); }
            void CollideSoftBodyVertices(
                JPH::Mat44Arg, JPH::Vec3Arg, const JPH::CollideSoftBodyVertexIterator&, JPH::uint, int) const override
            {
                JPH_ASSERT(false);
            }
#ifdef JPH_DEBUG_RENDERER
            void Draw(JPH::DebugRenderer* renderer, JPH::RMat44Arg transform, JPH::Vec3Arg scale, JPH::ColorArg color,
                bool, bool) const override
            {
                DrawGetSupportFunction(renderer, transform, scale, color, false);
            }
#endif
        };

        RayCastingResult sweepShape(const JPH::PhysicsSystem& world, const JPH::Shape& shape, JPH::QuatArg rotation,
            const osg::Vec3f& from, const osg::Vec3f& to, int mask, int group,
            std::span<const MWWorld::ConstPtr> ignore)
        {
            const auto start = Misc::Convert::toJolt<JPH::RVec3>(from);
            JPH::RShapeCast cast(&shape, JPH::Vec3::sReplicate(1.f), JPH::RMat44::sRotationTranslation(rotation, start),
                Misc::Convert::toJolt<JPH::Vec3>(to - from));
            JPH::ShapeCastSettings settings;
            settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
            settings.mReturnDeepestPoint = true;
            JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> collector;
            const auto layers = MaskedObjectLayerFilter(mask, group);
            const auto bpLayers = MaskedBroadPhaseLayerFilter(mask, group);
            if (ignore.empty())
                world.GetNarrowPhaseQuery().CastShape(cast, settings, start, collector, bpLayers, layers);
            else
                world.GetNarrowPhaseQuery().CastShape(
                    cast, settings, start, collector, bpLayers, layers, RayFilter(ignore, {}, group));
            if (!collector.HadHit())
                return {};
            const auto& hit = collector.mHit;
            JPH::BodyLockRead lock(world.GetBodyLockInterface(), hit.mBodyID2);
            if (!lock.Succeeded())
                return {};
            const auto& body = lock.GetBody();
            MWWorld::Ptr hitObject;
            if (auto* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(body.GetUserData()))
                hitObject = holder->getPtr();
            return makeRayResult({ true, &body, Layers::group(body.GetObjectLayer()), hitObject, hit.mFraction,
                from + Misc::Convert::toOsg(hit.mContactPointOn2),
                Misc::Convert::toOsg(-hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero())) });
        }
    }

    RayCastingResult PhysicsSystem::castSphere(const osg::Vec3f& from, const osg::Vec3f& to, float radius, int mask,
        int group, std::span<const MWWorld::ConstPtr> ignore) const
    {
        if (!std::isfinite(from.x()) || !std::isfinite(from.y()) || !std::isfinite(from.z()) || !std::isfinite(to.x())
            || !std::isfinite(to.y()) || !std::isfinite(to.z()) || !std::isfinite(radius))
            return {};
        const auto& world = mTaskScheduler->world();
        if (radius <= 0.f)
            return makeRayResult(traceSurface(world, from, to, mask, group, RayFilter(ignore, {}, group)));
        JPH::SphereShape shape(radius);
        shape.SetEmbedded();
        return sweepShape(world, shape, JPH::Quat::sIdentity(), from, to, mask, group, ignore);
    }

    RayCastingResult PhysicsSystem::castEllipsoid(const osg::Vec3f& from, const osg::Vec3f& to, const osg::Vec3f& axis,
        float radial, float axial, int mask, int group, std::span<const MWWorld::ConstPtr> ignore) const
    {
        if (!(radial > 0 && axial > 0 && axis.length2() > 0) || !std::isfinite(radial + axial)
            || !std::isfinite(from.length2() + to.length2() + axis.length2()))
            return {};
        const EllipsoidCast shape(radial, axial);
        const auto direction = Misc::Convert::toJolt<JPH::Vec3>(axis).Normalized();
        const auto rotation = JPH::Quat::sFromTo(JPH::Vec3::sAxisZ(), direction);
        return sweepShape(mTaskScheduler->world(), shape, rotation, from, to, mask, group, ignore);
    }

    RayCastingResult PhysicsSystem::castSphereIgnoringFloor(const osg::Vec3f& from, const osg::Vec3f& to, float radius,
        int mask, int group, std::span<const MWWorld::ConstPtr> ignore) const
    {
        if (!std::isfinite(from.x()) || !std::isfinite(from.y()) || !std::isfinite(from.z())
            || !std::isfinite(to.x()) || !std::isfinite(to.y()) || !std::isfinite(to.z())
            || !std::isfinite(radius))
            return {};
        const auto& world = mTaskScheduler->world();
        if (radius <= 0.f)
            return makeRayResult(traceSurface(world, from, to, mask, group, RayFilter(ignore, {}, group)));
        JPH::SphereShape shape(radius);
        shape.SetEmbedded();
        const auto start = Misc::Convert::toJolt<JPH::RVec3>(from);
        JPH::RShapeCast cast(&shape, JPH::Vec3::sReplicate(1.f), JPH::RMat44::sTranslation(start),
            Misc::Convert::toJolt<JPH::Vec3>(to - from));
        JPH::ShapeCastSettings settings;
        settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
        settings.mReturnDeepestPoint = true;
        JPH::AllHitCollisionCollector<JPH::CastShapeCollector> collector;
        const auto layers = MaskedObjectLayerFilter(mask, group);
        const auto bpLayers = MaskedBroadPhaseLayerFilter(mask, group);
        if (ignore.empty())
            world.GetNarrowPhaseQuery().CastShape(cast, settings, start, collector, bpLayers, layers);
        else
            world.GetNarrowPhaseQuery().CastShape(
                cast, settings, start, collector, bpLayers, layers, RayFilter(ignore, {}, group));
        if (!collector.HadHit())
            return {};
        collector.Sort();
        for (const auto& hit : collector.mHits)
        {
            JPH::BodyLockRead lock(world.GetBodyLockInterface(), hit.mBodyID2);
            if (!lock.Succeeded())
                continue;
            const auto& body = lock.GetBody();
            const auto colGroup = Layers::group(body.GetObjectLayer());
            MWWorld::Ptr hitObject;
            if (auto* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(body.GetUserData()))
                hitObject = holder->getPtr();
            const osg::Vec3f normal = Misc::Convert::toOsg(-hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()));
            const bool isDynamicOrProp = (colGroup & Layers::DYNAMIC_WORLD) != 0
                || (!hitObject.isEmpty()
                    && (hitObject.getClass().isItem(hitObject) || hitObject.getType() == ESM::REC_LIGH
                        || hitObject.getType() == ESM::REC_DOOR || hitObject.getType() == ESM::REC_CONT
                        || canHoldObject(hitObject)));
            if (!isDynamicOrProp)
            {
                const bool isWalkableTerrain = (colGroup & Layers::HEIGHTMAP) != 0 && normal.z() >= 0.45f;
                if (isWalkableTerrain || normal.z() >= 0.75f)
                    continue;
            }
            return makeRayResult({ true, &body, colGroup, hitObject, hit.mFraction,
                from + Misc::Convert::toOsg(hit.mContactPointOn2), normal });
        }
        return {};
    }

    bool PhysicsSystem::getLineOfSight(const MWWorld::ConstPtr& actor1, const MWWorld::ConstPtr& actor2) const
    {
        if (actor1 == actor2)
            return true;

        const auto it1 = mActors.find(actor1.mRef);
        const auto it2 = mActors.find(actor2.mRef);
        if (it1 == mActors.end() || it2 == mActors.end())
            return false;

        return mTaskScheduler->getLineOfSight(it1->second, it2->second);
    }

    bool PhysicsSystem::isOnGround(const MWWorld::Ptr& actor)
    {
        Actor* physactor = getActor(actor);
        return physactor && physactor->getOnGround() && physactor->getCollisionMode();
    }

    bool PhysicsSystem::canMoveToWaterSurface(const MWWorld::ConstPtr& actor, const float waterlevel)
    {
        const auto* physactor = getActor(actor);
        return physactor && physactor->canMoveToWaterSurface(waterlevel, &mTaskScheduler->world());
    }

    osg::Vec3f PhysicsSystem::getHalfExtents(const MWWorld::ConstPtr& actor) const
    {
        const Actor* physactor = getActor(actor);
        if (physactor)
            return physactor->getHalfExtents();
        else
            return osg::Vec3f();
    }

    osg::Vec3f PhysicsSystem::getOriginalHalfExtents(const MWWorld::ConstPtr& actor) const
    {
        if (const Actor* physactor = getActor(actor))
            return physactor->getOriginalHalfExtents();
        else
            return osg::Vec3f();
    }

    osg::Vec3f PhysicsSystem::getRenderingHalfExtents(const MWWorld::ConstPtr& actor) const
    {
        const Actor* physactor = getActor(actor);
        if (physactor)
            return physactor->getRenderingHalfExtents();
        else
            return osg::Vec3f();
    }

    osg::BoundingBox PhysicsSystem::getBoundingBox(const MWWorld::ConstPtr& object) const
    {
        const Object* physobject = getObject(object);
        if (physobject)
        {
            const auto& box = physobject->getCollisionObject()->GetWorldSpaceBounds();
            return osg::BoundingBox(Misc::Convert::toOsg(box.mMin), Misc::Convert::toOsg(box.mMax));
        }
        if (const auto rag = mRagdolls.find(object.mRef); rag != mRagdolls.end() && rag->second)
        {
            osg::BoundingBox bb;
            for (const JPH::Body* body : rag->second->getCollisionBodies())
            {
                if (!body || !body->IsInBroadPhase() || ObjectLayers::isHeld(body->GetObjectLayer()))
                    continue;
                const auto& box = body->GetWorldSpaceBounds();
                bb.expandBy(Misc::Convert::toOsg(box.mMin));
                bb.expandBy(Misc::Convert::toOsg(box.mMax));
            }
            return bb;
        }
        return osg::BoundingBox();
    }

    osg::Vec3f PhysicsSystem::getCollisionObjectPosition(const MWWorld::ConstPtr& actor) const
    {
        const Actor* physactor = getActor(actor);
        if (physactor)
            return physactor->getCollisionObjectPosition();
        else
            return osg::Vec3f();
    }

    std::vector<ContactPoint> PhysicsSystem::getCollisionsPoints(
        const MWWorld::ConstPtr& ptr, int collisionGroup, int collisionMask) const
    {
        const auto* object = getObject(ptr);
        if (!object)
            return {};
        const auto* body = object->getCollisionObject();
        const auto center = body->GetCenterOfMassPosition();
        const auto& world = mTaskScheduler->world();
        JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
        world.GetNarrowPhaseQuery().CollideShape(body->GetShape(), JPH::Vec3::sReplicate(1),
            body->GetCenterOfMassTransform(), {}, center, hits,
            MaskedBroadPhaseLayerFilter(collisionMask, collisionGroup),
            MaskedObjectLayerFilter(collisionMask, collisionGroup), JPH::IgnoreSingleBodyFilter(body->GetID()));
        std::vector<ContactPoint> result;
        for (const auto& hit : hits.mHits)
        {
            JPH::BodyLockRead lock(world.GetBodyLockInterface(), hit.mBodyID2);
            if (!lock.Succeeded())
                continue;
            if (const auto* holder = mTaskScheduler->getUserPointer(&lock.GetBody()))
                result.push_back({ holder->getPtr(), Misc::Convert::toOsg(center + hit.mContactPointOn2),
                    Misc::Convert::toOsg(-hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero())) });
        }
        return result;
    }

    std::vector<MWWorld::Ptr> PhysicsSystem::getCollisions(
        const MWWorld::ConstPtr& ptr, int collisionGroup, int collisionMask) const
    {
        std::vector<MWWorld::Ptr> actors;
        for (auto& [actor, point, normal] : getCollisionsPoints(ptr, collisionGroup, collisionMask))
            actors.emplace_back(actor);
        return actors;
    }

    osg::Vec3f PhysicsSystem::traceDown(const MWWorld::Ptr& ptr, const osg::Vec3f& position, float maxHeight)
    {
        ActorMap::iterator found = mActors.find(ptr.mRef);
        if (found == mActors.end())
            return ptr.getRefData().getPosition().asVec3();
        return MovementSolver::traceDown(ptr, position, found->second.get(), &mTaskScheduler->world(), maxHeight);
    }

    void PhysicsSystem::addHeightField(const JPH::Shape& shape, int x, int y, int size,
        std::shared_ptr<const ESMTerrain::LandObject> holdObject)
    {
        mHeightFields[std::make_pair(x, y)]
            = std::make_unique<HeightField>(shape, x, y, size, mTaskScheduler.get(), std::move(holdObject));
    }

    void PhysicsSystem::removeHeightField(int x, int y)
    {
        HeightFieldMap::iterator heightfield = mHeightFields.find(std::make_pair(x, y));
        if (heightfield != mHeightFields.end())
            mHeightFields.erase(heightfield);
    }

    const HeightField* PhysicsSystem::getHeightField(int x, int y) const
    {
        const auto heightField = mHeightFields.find(std::make_pair(x, y));
        if (heightField == mHeightFields.end())
            return nullptr;
        return heightField->second.get();
    }

    void PhysicsSystem::addObject(
        const MWWorld::Ptr& ptr, VFS::Path::NormalizedView mesh, osg::Quat rotation, int collisionType)
    {
        if (ptr.mRef->mData.mPhysicsPostponed)
            return;

        const VFS::Path::Normalized animationMesh = ptr.getClass().useAnim()
            ? Misc::ResourceHelpers::correctActorModelPath(mesh, mResourceSystem->getVFS())
            : VFS::Path::Normalized(mesh);
        std::shared_ptr<Resource::PhysicsShapeInstance> shapeInstance = mShapeManager->getInstance(animationMesh);
        if (!shapeInstance || !shapeInstance->mCollisionShape)
            return;

        assert(!getObject(ptr));

        // Override collision type based on shape content.
        switch (shapeInstance->mVisualCollisionType)
        {
            case Resource::VisualCollisionType::None:
                break;
            case Resource::VisualCollisionType::Default:
                collisionType = Layers::VISUAL_ONLY;
                if (ptr.getType() == ESM::REC_STAT)
                {
                    // Bloodmoon fur rugs and practice mats use NCO instead of NCC;
                    // classify them with CameraOnly rugs so dynamic items rest on them
                    // without introducing actor movement snagging.
                    const std::string_view path = animationMesh.value();
                    const std::size_t slash = path.find_last_of("/\\");
                    const std::string_view file = slash == std::string_view::npos ? path : path.substr(slash + 1);
                    bool isFloorMat = false;
                    std::string_view prevToken;
                    std::size_t i = 0;
                    const std::size_t n = file.size();
                    while (i < n)
                    {
                        while (i < n && !std::isalpha(static_cast<unsigned char>(file[i])))
                            ++i;
                        const std::size_t start = i;
                        while (i < n && std::isalpha(static_cast<unsigned char>(file[i])))
                            ++i;
                        if (i > start)
                        {
                            const std::string_view tok = file.substr(start, i - start);
                            if (Misc::StringUtils::ciEqual(tok, "rug") || Misc::StringUtils::ciEqual(tok, "rugs")
                                || Misc::StringUtils::ciEqual(tok, "carpet")
                                || Misc::StringUtils::ciEqual(tok, "carpets")
                                || (Misc::StringUtils::ciEqual(prevToken, "practice")
                                    && Misc::StringUtils::ciEqual(tok, "mat")))
                            {
                                isFloorMat = true;
                                break;
                            }
                            prevToken = tok;
                        }
                    }
                    if (isFloorMat)
                        collisionType = Layers::CAMERA_ONLY;
                }
                break;
            case Resource::VisualCollisionType::Camera:
                collisionType = Layers::CAMERA_ONLY;
                break;
        }

        auto obj = std::make_shared<Object>(ptr, shapeInstance, rotation, collisionType, mTaskScheduler.get());
        mObjects.emplace(ptr.mRef, obj);
        if (collisionType == Layers::WORLD && !obj->isAnimated()
            && (ptr.getType() == ESM::REC_STAT || ptr.getType() == ESM::REC_CONT))
            initScenery(*obj);

        if (obj->isAnimated())
            mAnimatedObjects.emplace(obj.get(), false);
    }

    void PhysicsSystem::remove(const MWWorld::Ptr& ptr)
    {
        stopNpcRagdoll(ptr);
        mWalkingFeet.erase(ptr.mRef);
        if (ptr == mHeldObject)
        {
            if (mTaskScheduler)
                mTaskScheduler->discardHeldState();
            resetHeldTracking();
        }
        for (auto& [ref, source] : mSuperKickSources)
            if (source.attacker == ptr) source.attacker = {};
        for (auto& [ref, watch] : mKickWatches)
            if (watch.attacker == ptr) watch.attacker = {};
        for (auto& [ref, push] : mPushRagdolls)
            if (push.attacker == ptr) push.attacker = {};
        mKickWatches.erase(ptr.mRef);
        mDynamicImpactCooldowns.erase(ptr.mRef);
        mRagdollAnimation.erase(ptr.mRef);
        if (auto foundObject = mObjects.find(ptr.mRef); foundObject != mObjects.end())
        {
            mAnimatedObjects.erase(foundObject->second.get());
            mStaticSceneryRefs.erase(ptr.mRef);

            mObjects.erase(foundObject);
        }
        else if (auto foundActor = mActors.find(ptr.mRef); foundActor != mActors.end())
        {
            mActors.erase(foundActor);
        }
    }

    void PhysicsSystem::removeProjectile(const int projectileId)
    {
        ProjectileMap::iterator foundProjectile = mProjectiles.find(projectileId);
        if (foundProjectile != mProjectiles.end())
            mProjectiles.erase(foundProjectile);
    }

    void PhysicsSystem::updatePtr(const MWWorld::Ptr& old, const MWWorld::Ptr& updated)
    {
        if (old == mHeldObject)
            mHeldObject = updated;
        if (old.mRef != updated.mRef)
        {
            mWalkingFeet.erase(old.mRef);
            if (auto source = mSuperKickSources.extract(old.mRef); !source.empty())
            { source.key() = updated.mRef; mSuperKickSources.insert(std::move(source)); }
            if (auto victim = mSuperKickVictims.extract(old.mRef); !victim.empty())
            { victim.key() = updated.mRef; mSuperKickVictims.insert(std::move(victim)); }
        }
        for (auto& [ref, source] : mSuperKickSources)
            if (source.attacker == old) source.attacker = updated;
        for (auto& [ref, watch] : mKickWatches)
            if (watch.attacker == old) watch.attacker = updated;
        for (auto& [ref, push] : mPushRagdolls)
            if (push.attacker == old) push.attacker = updated;
        if (old.mRef != updated.mRef)
            if (auto sample = mRagdollAnimation.extract(old.mRef); !sample.empty())
            { sample.key() = updated.mRef; mRagdollAnimation.insert(std::move(sample)); }
        if (auto watch=mKickWatches.extract(old.mRef); !watch.empty())
        { watch.key()=updated.mRef; watch.mapped().actor=updated; mKickWatches.insert(std::move(watch)); }
        if (old.mRef != updated.mRef)
            if (auto cd = mDynamicImpactCooldowns.extract(old.mRef); !cd.empty())
            { cd.key() = updated.mRef; mDynamicImpactCooldowns.insert(std::move(cd)); }
        if (auto found = mRagdolls.find(old.mRef); found != mRagdolls.end())
        {
            found->second->updatePtr(updated);
            if (auto push=mPushRagdolls.extract(old.mRef); !push.empty())
            { push.key()=updated.mRef; mPushRagdolls.insert(std::move(push)); }
            if (old.mRef != updated.mRef)
            {
                auto ragdoll = std::move(found->second);
                mRagdolls.erase(found);
                mRagdolls.emplace(updated.mRef, std::move(ragdoll));
            }
        }
        if (old.mRef != updated.mRef)
        {
            if (mStaticSceneryRefs.erase(old.mRef) > 0)
                mStaticSceneryRefs.insert(updated.mRef);
        }
        if (auto foundObject = mObjects.find(old.mRef); foundObject != mObjects.end())
        {
            foundObject->second->updatePtr(updated);
            if (old.mRef != updated.mRef)
            {
                auto node = mObjects.extract(foundObject);
                node.key() = updated.mRef;
                auto res = mObjects.insert(std::move(node));
                if (!res.inserted)
                {
                    mAnimatedObjects.erase(res.position->second.get());
                    res.position->second = std::move(res.node.mapped());
                }
            }
        }
        else if (auto foundActor = mActors.find(old.mRef); foundActor != mActors.end())
        {
            foundActor->second->updatePtr(updated);
            if (old.mRef != updated.mRef)
            {
                auto node = mActors.extract(foundActor);
                node.key() = updated.mRef;
                auto res = mActors.insert(std::move(node));
                if (!res.inserted)
                    res.position->second = std::move(res.node.mapped());
            }
        }

        for (auto& [_, actor] : mActors)
        {
            if (actor->getStandingOnPtr() == old)
                actor->setStandingOnPtr(updated);
        }

        for (auto& [_, projectile] : mProjectiles)
        {
            if (projectile->getCaster() == old)
                projectile->setCaster(updated);
        }
    }

    void PhysicsSystem::adjustActorPosition(const MWWorld::Ptr& ptr, const osg::Vec3f& offset)
    {
        if (offset == osg::Vec3f())
            return;
        if (auto* actor = getActor(ptr))
            actor->adjustPosition(offset);
        if (const auto it = mRagdolls.find(ptr.mRef); it != mRagdolls.end())
            it->second->moveBy(offset);
    }

    Actor* PhysicsSystem::getActor(const MWWorld::Ptr& ptr)
    {
        ActorMap::iterator found = mActors.find(ptr.mRef);
        if (found != mActors.end())
            return found->second.get();
        return nullptr;
    }

    const Actor* PhysicsSystem::getActor(const MWWorld::ConstPtr& ptr) const
    {
        ActorMap::const_iterator found = mActors.find(ptr.mRef);
        if (found != mActors.end())
            return found->second.get();
        return nullptr;
    }

    const Object* PhysicsSystem::getObject(const MWWorld::ConstPtr& ptr) const
    {
        ObjectMap::const_iterator found = mObjects.find(ptr.mRef);
        if (found != mObjects.end())
            return found->second.get();
        return nullptr;
    }

    Projectile* PhysicsSystem::getProjectile(int projectileId) const
    {
        ProjectileMap::const_iterator found = mProjectiles.find(projectileId);
        if (found != mProjectiles.end())
            return found->second.get();
        return nullptr;
    }

    void PhysicsSystem::updateScale(const MWWorld::Ptr& ptr)
    {
        mRagdollAnimation.erase(ptr.mRef);
        stopNpcRagdoll(ptr);
        if (auto foundObject = mObjects.find(ptr.mRef); foundObject != mObjects.end())
        {
            float scale = ptr.getCellRef().getScale();
            foundObject->second->setScale(scale);
            mTaskScheduler->updateSingleAabb(foundObject->second);
        }
        else if (auto foundActor = mActors.find(ptr.mRef); foundActor != mActors.end())
        {
            foundActor->second->updateScale();
            mTaskScheduler->updateSingleAabb(foundActor->second);
        }
    }

    void PhysicsSystem::updateRotation(const MWWorld::Ptr& ptr, osg::Quat rotate)
    {
        stopNpcRagdoll(ptr);
        if (auto foundObject = mObjects.find(ptr.mRef); foundObject != mObjects.end())
        {
            foundObject->second->setRotation(rotate);
            mTaskScheduler->updateSingleAabb(foundObject->second);
        }
        else if (auto foundActor = mActors.find(ptr.mRef); foundActor != mActors.end())
        {
            if (!foundActor->second->isRotationallyInvariant())
            {
                foundActor->second->setRotation(rotate);
                mTaskScheduler->updateSingleAabb(foundActor->second);
            }
        }
    }

    void PhysicsSystem::updatePosition(const MWWorld::Ptr& ptr)
    {
        mRagdollAnimation.erase(ptr.mRef);
        stopNpcRagdoll(ptr);
        if (auto foundObject = mObjects.find(ptr.mRef); foundObject != mObjects.end())
        {
            foundObject->second->updatePosition();
            mTaskScheduler->updateSingleAabb(foundObject->second);
        }
        else if (auto foundActor = mActors.find(ptr.mRef); foundActor != mActors.end())
        {
            foundActor->second->updatePosition();
            mTaskScheduler->updateSingleAabb(foundActor->second);
        }
    }

    void PhysicsSystem::addActor(const MWWorld::Ptr& ptr, VFS::Path::NormalizedView mesh)
    {
        const VFS::Path::Normalized animationMesh
            = Misc::ResourceHelpers::correctActorModelPath(mesh, mResourceSystem->getVFS());
        std::shared_ptr<const Resource::PhysicsShape> shape = mShapeManager->getShape(animationMesh);

        // Try to get shape from basic model as fallback for creatures
        if (!ptr.getClass().isNpc() && shape && shape->mCollisionBox.mExtents.length2() == 0)
        {
            if (animationMesh != mesh)
            {
                shape = mShapeManager->getShape(mesh);
            }
        }

        if (!shape)
            return;

        // check if Actor should spawn above water
        const MWMechanics::MagicEffects& effects = ptr.getClass().getCreatureStats(ptr).getMagicEffects();
        const bool canWaterWalk = effects.getOrDefault(ESM::MagicEffect::WaterWalking).getMagnitude() > 0;

        auto actor = std::make_shared<Actor>(
            ptr, *shape, mTaskScheduler.get(), canWaterWalk, Settings::game().mActorCollisionShapeType);

        mActors.emplace(ptr.mRef, std::move(actor));
    }

    int PhysicsSystem::addProjectile(
        const MWWorld::Ptr& caster, const osg::Vec3f& position, VFS::Path::NormalizedView mesh, bool magic)
    {
        std::shared_ptr<Resource::PhysicsShapeInstance> shapeInstance = mShapeManager->getInstance(mesh);
        float radius = 1.f;
        if (magic && shapeInstance)
        {
            const float halfExt = shapeInstance->mCollisionBox.mExtents.length() / 2.f;
            if (std::isfinite(halfExt) && halfExt > 0.f)
                radius = halfExt;
        }

        mProjectileId++;

        auto projectile = std::make_shared<Projectile>(caster, position, radius, magic, mTaskScheduler.get(), this);
        mProjectiles.emplace(mProjectileId, std::move(projectile));

        return mProjectileId;
    }

    void PhysicsSystem::setCaster(int projectileId, const MWWorld::Ptr& caster)
    {
        const auto foundProjectile = mProjectiles.find(projectileId);
        if (foundProjectile == mProjectiles.end())
            return;
        auto* projectile = foundProjectile->second.get();

        projectile->setCaster(caster);
    }

    bool PhysicsSystem::toggleCollisionMode()
    {
        ActorMap::iterator found = mActors.find(MWMechanics::getPlayer().mRef);
        if (found != mActors.end())
        {
            bool cmode = found->second->getCollisionMode();
            cmode = !cmode;
            found->second->enableCollisionMode(cmode);
            // NB: Collision body isn't disabled for vanilla TCL compatibility
            return cmode;
        }

        return false;
    }

    void PhysicsSystem::queueObjectMovement(const MWWorld::Ptr& ptr, const osg::Vec3f& velocity)
    {
        ActorMap::iterator found = mActors.find(ptr.mRef);
        if (found != mActors.end())
            found->second->setVelocity(velocity);
    }

    void PhysicsSystem::clearQueuedMovement()
    {
        for (const auto& [_, actor] : mActors)
        {
            actor->setVelocity(osg::Vec3f());
            actor->setInertialForce(osg::Vec3f());
            actor->clearExternalVelocity();
        }
    }

    void PhysicsSystem::prepareSimulation(bool willSimulate, std::vector<Simulation>& simulations)
    {
        assert(simulations.empty());
        simulations.reserve(mActors.size() + mProjectiles.size());
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        for (const auto& [ref, physicActor] : mActors)
        {
            auto ptr = physicActor->getPtr();
            if (physicActor->hasDetachedHands() || (ptr.getClass().isNpc()
                    && ptr.getClass().getCreatureStats(ptr).mWristWound.active()))
            {
                physicActor->updateSeveredHands();
                if (physicActor->hasDetachedHands())
                    mSeveredHandOwners.emplace_back(physicActor);
            }
            if (!physicActor->isActive() || physicActor->isRagdoll())
                continue;

            if (!ptr.getClass().isMobile(ptr))
                continue;

            const MWWorld::CellStore& cell = *ptr.getCell();
            auto& stats = ptr.getClass().getCreatureStats(ptr);
            const MWMechanics::MagicEffects& effects = stats.getMagicEffects();

            float waterlevel = -std::numeric_limits<float>::max();
            bool waterCollision = false;
            if (cell.getCell()->hasWater())
            {
                waterlevel = cell.getWaterLevel();
                if (physicActor->getCollisionMode())
                    waterCollision = effects.getOrDefault(ESM::MagicEffect::WaterWalking).getMagnitude();
            }

            physicActor->setCanWaterWalk(waterCollision);

            // Slow fall reduces fall speed by a factor of (effect magnitude / 200)
            const float slowFall
                = 1.f - std::clamp(effects.getOrDefault(ESM::MagicEffect::SlowFall).getMagnitude() * 0.005f, 0.f, 1.f);
            const bool isPlayer = ptr == world->getPlayerConstPtr();
            const bool godmode = isPlayer && world->getGodModeState();
            if (stats.isDead())
            {
                physicActor->clearExternalVelocity();
                // Until the saved pose is installed the standing hull would
                // walk the reference up steps, down slopes or out of a wall
                // once again on every cell visit.
                if (!isPlayer && stats.isDeathAnimationFinished() && Settings::game().mBrutalRagdoll
                    && (ptr.getClass().isNpc() || findCreatureRig(ptr)))
                    continue;
            }
            const bool inert = stats.isDead()
                || (!godmode && stats.getMagicEffects().getOrDefault(ESM::MagicEffect::Paralyze).getModifier() > 0);
            if (isPlayer && (physicActor->isExternalVelocityResetPending() || inert
                    || !Settings::game().mBrutalSlide))
            {
                stats.mBrutalSlideRequested = false;
                stats.mBrutalSliding = false;
                stats.mBrutalSlideLow = false;
                stats.mBrutalSlideDownhill = false;
                stats.mBrutalSlideGroundNormal = osg::Vec3f();
                stats.mBrutalSlideGroundPoint = osg::Vec3f();
            }

            simulations.emplace_back(ActorSimulation{
                physicActor, ActorFrameData{ *physicActor, inert, waterCollision, slowFall, waterlevel, isPlayer } });

            // if the simulation will run, a jump request will be fulfilled. Update mechanics accordingly.
            if (willSimulate && stats.mBrutalSliding)
                ptr.getClass().getMovementSettings(ptr).mPosition[2] = 0;
            else if (willSimulate)
                handleJump(ptr);
        }

        if (!mHeldObject.isEmpty() && !mTaskScheduler->hasHeldObject())
            resetHeldTracking();

        for (const auto& [id, projectile] : mProjectiles)
        {
            simulations.emplace_back(ProjectileSimulation{
                projectile, ProjectileFrameData{ *projectile, projectile->isMagic() ? nullptr : mProjectileShields } });
        }
    }

    void PhysicsSystem::stepSimulation(float dt, bool skipSimulation, Misc::FrameClock::time_point statsEpoch,
        unsigned int frameNumber, Misc::FrameStats& stats)
    {
        const auto tStep0 = Misc::FrameClock::now();
        auto& tel = mTaskScheduler->frameTelemetry();
        tel.stepPrepMs = 0.0;
        for (auto& [animatedObject, changed] : mAnimatedObjects)
        {
            if (animatedObject->animateCollisionShapes())
            {
                auto obj = mObjects.find(animatedObject->getPtr().mRef);
                assert(obj != mObjects.end());
                mTaskScheduler->updateSingleAabb(obj->second);
                changed = true;
            }
            else
            {
                changed = false;
            }
        }
        mTaskScheduler->resetCollidedObjects();

        mTimeAccum += dt;
        mSeveredHandOwners.clear();

        if (skipSimulation)
            mTaskScheduler->resetSimulation(mActors);
        else
        {
            prepareSimulation(mTimeAccum >= mPhysicsDt, mSimulations);
            tel.stepPrepMs += Misc::secondsBetween(tStep0, Misc::FrameClock::now()) * 1000.0;
            // modifies mTimeAccum
            mTaskScheduler->applyQueuedMovements(dt, mTimeAccum, mSimulations, statsEpoch, frameNumber, stats);
        }
        tel.stepSimulationMs = Misc::secondsBetween(tStep0, Misc::FrameClock::now()) * 1000.0;
    }

    namespace
    {
        osg::BoundingBox computeChildLocalBounds(const osg::Node* baseNode);
        std::vector<osg::Vec3f> collectShieldStrapVertices(const osg::Node* baseNode)
        {
            struct StrapVisitor final : osg::NodeVisitor
            {
                osg::Matrixf mMatrix;
                std::vector<osg::Vec3f> mVertices;

                StrapVisitor()
                    : osg::NodeVisitor(TRAVERSE_ACTIVE_CHILDREN)
                {
                }

                static bool hasStrapTexture(const osg::StateSet* stateSet)
                {
                    if (!stateSet)
                        return false;
                    for (unsigned unit = 0; unit < stateSet->getNumTextureAttributeLists(); ++unit)
                    {
                        const auto* tex = dynamic_cast<const osg::Texture*>(
                            stateSet->getTextureAttribute(unit, osg::StateAttribute::TEXTURE));
                        if (!tex)
                            continue;
                        for (unsigned imgIdx = 0; imgIdx < tex->getNumImages(); ++imgIdx)
                        {
                            const osg::Image* img = tex->getImage(imgIdx);
                            if (!img)
                                continue;
                            const auto file = Misc::StringUtils::lowerCase(img->getFileName());
                            if (file.find("shieldgrip") != std::string::npos)
                                return true;
                        }
                    }
                    return false;
                }

                void collectGeometry(const osg::Geometry* geometry)
                {
                    if (!geometry)
                        return;
                    const auto* vertices = dynamic_cast<const osg::Vec3Array*>(geometry->getVertexArray());
                    if (!vertices || vertices->empty())
                        return;
                    for (const auto& v : *vertices)
                        if (mVertices.size() < 4096)
                            mVertices.push_back(v * mMatrix);
                }

                void apply(osg::Node& node) override
                {
                    if (node.getNodeMask() == 0)
                        return;
                    const bool pushed = hasStrapTexture(node.getStateSet());
                    const int prevDepth = mDepth;
                    if (pushed)
                        ++mDepth;
                    traverse(node);
                    mDepth = prevDepth;
                }

                void apply(osg::Transform& transform) override
                {
                    if (transform.getNodeMask() == 0)
                        return;
                    const osg::Matrixf prev = mMatrix;
                    osg::Matrix next(mMatrix);
                    transform.computeLocalToWorldMatrix(next, this);
                    mMatrix = osg::Matrixf(next);
                    const bool pushed = hasStrapTexture(transform.getStateSet());
                    const int prevDepth = mDepth;
                    if (pushed)
                        ++mDepth;
                    traverse(transform);
                    mDepth = prevDepth;
                    mMatrix = prev;
                }

                void apply(osg::Geometry& geometry) override
                {
                    if (geometry.getNodeMask() == 0)
                        return;
                    if (mDepth > 0 || hasStrapTexture(geometry.getStateSet()))
                        collectGeometry(&geometry);
                }

                int mDepth = 0;
            };

            StrapVisitor visitor;
            if (const auto* group = baseNode ? baseNode->asGroup() : nullptr)
                for (unsigned i = 0; i < group->getNumChildren(); ++i)
                    if (auto* child = const_cast<osg::Node*>(group->getChild(i)); child && child->getNodeMask() != 0)
                        child->accept(visitor);
            return std::move(visitor.mVertices);
        }

        std::vector<osg::Vec3f> collectObjectVertices(const osg::Node* baseNode);
    }

    float PhysicsSystem::getDynamicMass(const MWWorld::ConstPtr& ptr) const
    {
        if (const auto found = mObjects.find(ptr.mRef); found != mObjects.end() && found->second->isDynamic())
            return found->second->getDynamicMass();
        return 0.f;
    }

    osg::Vec3f PhysicsSystem::getPropPointVelocity(const MWWorld::ConstPtr& ptr, const osg::Vec3f& point) const
    {
        const auto* object = getObject(ptr);
        if (!object || !object->isDynamic())
            return {};
        const auto* body = object->getCollisionObject();
        if (!body)
            return {};
        JPH::BodyLockRead lock(mTaskScheduler->world().GetBodyLockInterface(), body->GetID());
        if (!lock.SucceededAndIsInBroadPhase())
            return {};
        return Misc::Convert::toOsg(lock.GetBody().GetPointVelocity(Misc::Convert::toJolt<JPH::RVec3>(point)));
    }

    float PhysicsSystem::looseItemMass(const MWWorld::Ptr& ptr)
    {
        const float weight = std::max(0.f, ptr.getClass().getWeight(ptr));
        return Object::isPaperProp(ptr) ? std::clamp(weight * .25f, .04f, .15f)
                                        : std::clamp(weight * .5f, .25f, 50.f);
    }

    osg::Vec3f PhysicsSystem::applyObjectImpulse(const MWWorld::Ptr& ptr, const osg::Vec3f& impulse, float mass,
        const std::optional<osg::Vec3f>& contactOrigin, const MWWorld::Ptr& attacker)
    {
        if (!Settings::game().mBrutalDynamicProps) return {};
        auto found = mObjects.find(ptr.mRef);
        const bool existed = found != mObjects.end();
        const auto* baseNode = ptr.getRefData().getBaseNode();
        const bool holdable = baseNode && canHoldObject(ptr);
        std::vector<osg::Vec3f> vertices;
        if (holdable && (found == mObjects.end() || !found->second->isDynamic()))
            vertices = collectObjectVertices(baseNode);
        if (!existed && baseNode)
        {
            // Stock inventory items are rendered without a physics object.
            // Create their model collision shape only when explicitly promoted.
            addObject(ptr, ptr.getClass().getCorrectedModel(ptr), baseNode->getAttitude());
            found = mObjects.find(ptr.mRef);
        }
        if ((found == mObjects.end() || found->second->isAnimated() || !found->second->isSolid())
            && !existed && holdable)
        {
            if (found != mObjects.end())
                remove(ptr);
            const osg::BoundingBox bb = computeChildLocalBounds(baseNode);
            if (bb.valid())
            {
                auto shape = std::make_shared<Resource::PhysicsShape>();
                const auto half = JPH::Vec3::sMax(Misc::Convert::toJolt<JPH::Vec3>((bb._max - bb._min) * .5f),
                    JPH::Vec3::sReplicate(.1f));
                shape->mCollisionShape = new JPH::RotatedTranslatedShape(Misc::Convert::toJolt<JPH::Vec3>(bb.center()),
                    JPH::Quat::sIdentity(), new JPH::BoxShape(half));
                shape->mVisualCollisionType = Resource::VisualCollisionType::Default;
                auto instance = Resource::makeInstance(shape);
                auto object = std::make_shared<Object>(
                    ptr, instance, baseNode->getAttitude(), Layers::WORLD, mTaskScheduler.get());
                found = mObjects.emplace(ptr.mRef, std::move(object)).first;
            }
        }
        if (found == mObjects.end() || found->second->isAnimated() || !found->second->isSolid())
            throw std::runtime_error("Dynamic prop requires a solid, non-animated collision shape");
        const Actor* attackerActor = (!attacker.isEmpty() && attacker.getClass().isActor()) ? getActor(attacker) : nullptr;
        const JPH::Body* owner = attackerActor ? attackerActor->getCollisionObject() : nullptr;
        return mTaskScheduler->applyObjectImpulse(found->second, impulse, mass, contactOrigin, vertices, owner);
    }

    std::shared_ptr<PendingEquipmentHull> PhysicsSystem::prepareReleasedEquipment(
        const std::shared_ptr<const ESM::ReleasedEquipmentState>& snapshot, float scale)
    {
        return mTaskScheduler->prepareReleasedEquipment(snapshot, scale);
    }

    void PhysicsSystem::addReleasedEquipment(const MWWorld::Ptr& ptr)
    {
        if (!Settings::game().mBrutalEquipmentPhysics) return;
        const auto* release = ptr.getRefData().getReleasedEquipment();
        if (!release || !release->valid())
        {
            Log(Debug::Warning) << "Ignoring invalid released equipment descriptor on " << ptr.getCellRef().getRefId();
            ptr.getRefData().setReleasedEquipment(nullptr);
            return;
        }
        if (mObjects.contains(ptr.mRef))
            return;
        const auto* baseNode = ptr.getRefData().getBaseNode();
        if (!baseNode)
            return;
        auto shape = std::make_shared<Resource::PhysicsShape>();
        // createDynamic builds the physical hull once in the item's local frame.
        shape->mCollisionShape = new JPH::EmptyShape();
        // Like ordinary loose inventory models, this visual-derived dynamic
        // hull is never a static navigation obstacle. The existing scene and
        // world gates then also skip navigator update/removal on pickup/unload.
        // Layers::WORLD below still explicitly owns physical contacts.
        shape->mVisualCollisionType = Resource::VisualCollisionType::Default;
        auto instance = Resource::makeInstance(shape);
        auto object = std::make_shared<Object>(ptr, instance, baseNode->getAttitude(),
            Layers::WORLD, mTaskScheduler.get());
        try
        {
            mTaskScheduler->addReleasedObject(object, *release);
        }
        catch (const std::exception& e)
        {
            Log(Debug::Warning) << "Failed to build released equipment hull for " << ptr.getCellRef().getRefId()
                                << ": " << e.what();
            ptr.getRefData().setReleasedEquipment(nullptr);
            return;
        }
        mObjects.emplace(ptr.mRef, std::move(object));
    }

    void PhysicsSystem::initializeReleasedEquipment(const MWWorld::Ptr& item, const MWWorld::Ptr& actor,
        const osg::Vec3f& linear, const osg::Vec3f& angular)
    {
        const auto object = mObjects.find(item.mRef);
        const auto ragdoll = mRagdolls.find(actor.mRef);
        if (object == mObjects.end() || (ragdoll == mRagdolls.end() && !getActor(actor)))
            throw std::runtime_error("Released equipment or owner body is missing");
        const auto grips = ragdoll == mRagdolls.end() ? std::vector<JPH::Body*>{}
                                                    : ragdoll->second->getEquipmentGripBodies();
        mTaskScheduler->setReleasedObjectMotion(object->second, linear, angular, grips);
    }

    bool PhysicsSystem::getRagdollEquipmentFrame(const MWWorld::Ptr& actor, bool left,
        osg::Matrixf& frame, osg::Vec3f& linear, osg::Vec3f& angular) const
    {
        const auto found = mRagdolls.find(actor.mRef);
        return found != mRagdolls.end() && found->second->getEquipmentFrame(left, frame, linear, angular);
    }

    std::pair<osg::Vec3f, osg::Vec3f> PhysicsSystem::getReleasedEquipmentVelocity(const MWWorld::Ptr& item) const
    {
        const auto found = mObjects.find(item.mRef);
        if (found == mObjects.end() || !found->second->isDynamic())
            return {};
        const auto* body = found->second->getCollisionObject();
        return { Misc::Convert::toOsg(body->GetLinearVelocity()), Misc::Convert::toOsg(body->GetAngularVelocity()) };
    }

    std::vector<osg::Vec3f> PhysicsSystem::getReleasedEquipmentState(const MWWorld::Ptr& item) const
    {
        const auto found = mObjects.find(item.mRef);
        return found == mObjects.end() ? std::vector<osg::Vec3f>() : mTaskScheduler->readReleasedObject(found->second);
    }

    // Derived from sunspotdark/morrowind-modern-physics
    // (https://github.com/sunspotdark/morrowind-modern-physics, commit eb50a40), GPLv3.
    void PhysicsSystem::moveDynamicObjects()
    {
        auto& tel = mTaskScheduler->frameTelemetry();
        tel.dynamicTransformSyncs = 0;
        tel.dynamicAuthoritativeSyncs = 0;
        // Raw bodies, render histories and their residual clock are read under
        // one scheduler lock; cell moves below may replace/remove references.
        const auto updates = mTaskScheduler->readDynamicObjectTransforms();
        auto world = MWBase::Environment::get().getWorld();
        const bool propsDisabled = !(Settings::game().mBrutalDynamicProps || Settings::game().mBrutalObjectGrab);
        for (const auto& update : updates)
        {
            if (!update.ptr.isInCell() || !update.ptr.getRefData().getBaseNode())
                continue;
            // A bounced missile only needs a body during its fall. Let the final
            // transform become a regular inventory item's pickable world pose.
            const bool retire = update.missile && (update.settled || propsDisabled);
            if (retire)
                remove(update.ptr);
            const auto& rendered = retire ? update.authoritative : update.rendered;
            world->syncDynamicObject(update.ptr, Misc::Convert::toOsg(update.authoritative.GetTranslation()),
                Misc::Convert::toOsg(update.authoritative.GetQuaternion()), Misc::Convert::toOsg(rendered.GetTranslation()),
                Misc::Convert::toOsg(rendered.GetQuaternion()), update.authoritativeChanged);
            if (update.sleeping && !retire)
                world->setDynamicObjectSleeping(update.ptr, true);
            ++tel.dynamicTransformSyncs;
            if (update.authoritativeChanged)
                ++tel.dynamicAuthoritativeSyncs;
        }
        mTaskScheduler->disableDynamicObjects(propsDisabled, !Settings::game().mBrutalEquipmentPhysics);
    }

    namespace
    {
        std::optional<float> restoredCreatureBottom(const PhysicsSystem& physics, const MWWorld::Ptr& ptr,
            PhysicsSystem::RagdollSpawn spawn, bool fitSavedPose)
        {
            constexpr auto surfaces = Layers::WORLD | Layers::HEIGHTMAP;
            const auto pos = ptr.getRefData().getPosition().asVec3();
            if (spawn == PhysicsSystem::RagdollSpawn::RejectedPose)
            {
                // A replacement animation may start entirely below a thin floor.
                const osg::Vec3f up(0, 0, 20);
                const auto floor = physics.castRay(pos + up, pos - up, surfaces);
                if (floor.mHit)
                    return floor.mHitPos.z() + sGroundOffset;
            }
            // The initial standing capsule can sit far above the origin
            // of a flying creature. Snapping it to the floor before a
            // preplaced death animation starts can bury the entire mesh.
            // Some 0.5.2 saves already contain that low origin. Check the
            // authored side only at its original XY and preserve a corpse
            // that actually came to rest on a lower floor.
            if (!fitSavedPose && spawn != PhysicsSystem::RagdollSpawn::MissingPose)
                return {};
            if (ptr.getCellRef().hasContentFile() && ptr.get<ESM::Creature>()->mBase->mData.mHealth == 0)
            {
                const auto origin = ptr.getCellRef().getPosition().asVec3();
                const auto delta = pos - origin;
                if (delta.z() < -sGroundOffset && std::hypot(delta.x(), delta.y()) < sCollisionMargin)
                {
                    const osg::Vec3f up(0, 0, sGroundOffset);
                    const auto floor = physics.castRay(origin + up, pos, surfaces);
                    if (floor.mHit && floor.mHitNormal.z() > .5f && !physics.castRay(pos + up, pos - up, surfaces).mHit)
                        return floor.mHitPos.z() + sGroundOffset;
                }
            }
            return fitSavedPose ? std::optional<float>(pos.z()) : std::nullopt;
        }
    }

    void PhysicsSystem::createNpcRagdoll(const MWWorld::Ptr& ptr,
        const std::map<std::string, osg::Matrixf, std::less<>>& bones, const osg::Vec3f& kick,
        const std::optional<osg::Vec3f>& contact, RagdollSpawn spawn, bool fitSavedPose)
    {
        const bool fromSave = spawn != RagdollSpawn::Death;
        const bool skipSanitize = spawn == RagdollSpawn::SavedPose || spawn == RagdollSpawn::LegacyPose
            || spawn == RagdollSpawn::Separated;
        if (mRagdolls.contains(ptr.mRef))
            throw std::runtime_error("NPC already has a ragdoll");
        Actor* actor = getActor(ptr);
        if (!actor && spawn != RagdollSpawn::Separated)
            throw std::runtime_error("NPC has no active physics actor");
        // Publish the new body at a batch boundary, so the previous frame cannot
        // step it before its initial velocity/point impulse has been captured.
        // NPC death hands off to the ragdoll directly, with or without enhanced
        // drives. Keep the actor's translation continuous in both cases.
        osg::Vec3f inherited = fromSave ? osg::Vec3f() : actor->getSimulationVelocity();
        if (!fromSave && kick.length2() > 1.f)
        {
            // If a synchronous boot kick already pushed this actor on the preceding frame,
            // transfer its motion through effectiveKick without doubling horizontal momentum.
            if (const auto watch = mKickWatches.find(ptr.mRef); watch != mKickWatches.end() && watch->second.age < 0.08f)
            {
                inherited.x() = 0.f;
                inherited.y() = 0.f;
                mKickWatches.erase(watch);
            }
        }
        const osg::Vec3f effectiveKick = fromSave ? osg::Vec3f() : kick;
        const auto effectiveContact = fromSave ? std::nullopt : contact;
        const auto* rig = findCreatureRig(ptr);
        const auto sample = mRagdollAnimation.find(ptr.mRef);
        const auto motion = !fromSave && Settings::game().mRagdollEnhancement && sample != mRagdollAnimation.end()
            ? sample->second.motion(rig) : Ragdoll::BoneMotion{};
        const auto* animation = rig ? nullptr : MWBase::Environment::get().getWorld()->getAnimation(ptr);
        Ragdoll::UnsupportedExtremityBones unsupportedBones;
        const auto surfaceVertices = animation
            ? animation->getRagdollExtremityVertices(&unsupportedBones)
            : Ragdoll::ExtremityVertices{};
        const auto* baseNode = ptr.getRefData().getBaseNode();
        const bool startAsleep = fromSave && !(rig && spawn == RagdollSpawn::RejectedPose);
        auto placement = skipSanitize ? RagdollStart::Saved
            : fromSave ? RagdollStart::Placed : RagdollStart::Active;
        if (fitSavedPose)
            placement = rig && spawn == RagdollSpawn::LegacyPose && rig->mRebuildRigidPose
                ? RagdollStart::RebuiltWhole : RagdollStart::RestoredWhole;
        const auto physicalKick = rig && effectiveContact
            ? effectiveKick * rig->kickScale(baseNode ? baseNode->getScale().x() : 1.f) : effectiveKick;
        const auto savedBottom = rig && fromSave && spawn != RagdollSpawn::Separated
            ? restoredCreatureBottom(*this, ptr, spawn, fitSavedPose) : std::nullopt;
        auto ragdoll = rig
            ? std::make_unique<Ragdoll>(ptr, *rig, bones, inherited, physicalKick, mTaskScheduler.get(),
                effectiveContact, motion, Ragdoll::KickProfile::Chest, placement, savedBottom, startAsleep)
            : std::make_unique<Ragdoll>(ptr, bones, inherited, effectiveKick, mTaskScheduler.get(),
                effectiveContact, motion, surfaceVertices, unsupportedBones,
                Ragdoll::KickProfile::Chest, placement, startAsleep);
        ragdoll->setWater(mWaterEnabled, mWaterHeight);
        if (rig && (fitSavedPose || spawn == RagdollSpawn::LegacyPose))
            ragdoll->fitRestoredCreature(*rig, spawn == RagdollSpawn::LegacyPose, fitSavedPose);
        ragdoll->configureEnhancement();
        // An older rig can leave the replacement pose standing above the
        // floor. Let gravity settle it without replaying the lethal impact.
        if (startAsleep)
            ragdoll->sleep(placement);
        mRagdollAnimation.erase(ptr.mRef);
        if (actor)
            actor->setRagdoll(true);
        mRagdolls.emplace(ptr.mRef, std::move(ragdoll));
        if (!fromSave)
            MWBase::Environment::get().getWorld()->releaseNpcRagdollEquipment(ptr);
    }

    bool PhysicsSystem::applyNpcRagdollKick(
        const MWWorld::Ptr& ptr, const osg::Vec3f& velocity, const osg::Vec3f& point)
    {
        const auto found = mRagdolls.find(ptr.mRef);
        if (found == mRagdolls.end())
            return false;
        auto direction = velocity;
        if (direction.normalize() < 1e-3f)
            return false;
        std::size_t part = 0;
        osg::Vec3f contact = point;
        if (found->second->findKickPart(point - direction * 20.f, direction, 100.f, -1.f, part, contact) < 0.f)
            part = 0;
        return found->second->applyKick(part, velocity, point);
    }

    bool PhysicsSystem::captureSeparatedPose(
        const MWWorld::Ptr& owner, MWWorld::SeparatedCorpse& record, std::string headCut) const
    {
        const auto it = mRagdolls.find(owner.mRef);
        if (it == mRagdolls.end())
            return false;
        const auto& rig = *it->second;
        if (rig.isHeadDetached() != !headCut.empty())
            return false;
        const unsigned removed = rig.getSeveredLimbsMask() | (rig.isHeadDetached() ? Ragdoll::HeadFragment : 0u);
        for (const auto& destination : record.destinations)
            if (!(removed & destination.first))
                return false;
        const auto& parts = rig.getCollisionBodies();
        if (!record.bodies.empty() && record.bodies.size() != parts.size())
            return false;
        auto assembly = rig.getAssemblyPose();
        if (assembly.empty())
            return false;
        record.headCut = std::move(headCut);
        record.assemblyPose = std::move(assembly);
        record.limbs = rig.getSeveredLimbsMask();
        record.bodies.resize(parts.size());
        for (std::size_t i = 0; i < parts.size(); ++i)
        {
            const auto& part = *parts[i];
            // Removing a sleeping island from Jolt discards its velocity.
            // Preserve its own snapshot while other rooms keep simulating.
            if (!part.IsInBroadPhase())
                continue;
            const auto p = JPH::Vec3(part.GetCenterOfMassPosition());
            const auto q = part.GetRotation().Normalized();
            auto& body = record.bodies[i];
            body.pose = { p.GetX(), p.GetY(), p.GetZ(), q.GetX(), q.GetY(), q.GetZ(), q.GetW() };
            body.motion.reset();
            if (part.IsDynamic() && part.IsActive())
            {
                const auto v = part.GetLinearVelocity();
                const auto w = part.GetAngularVelocity();
                body.motion = { v.GetX(), v.GetY(), v.GetZ(), w.GetX(), w.GetY(), w.GetZ() };
            }
        }
        return true;
    }

    bool PhysicsSystem::restoreSeparatedPose(const MWWorld::Ptr& owner, const MWWorld::SeparatedCorpse& record)
    {
        const auto it = mRagdolls.find(owner.mRef);
        if (it == mRagdolls.end() || it->second->partCount() != record.bodies.size())
            return false;
        const auto& parts = it->second->getCollisionBodies();
        for (std::size_t i = 0; i < parts.size(); ++i)
        {
            const auto& p = record.bodies[i].pose;
            if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])
                || !std::isfinite(p[3]) || !std::isfinite(p[4]) || !std::isfinite(p[5]) || !std::isfinite(p[6]))
                return false;
            const JPH::Quat rawQuat(p[3], p[4], p[5], p[6]);
            if (rawQuat.LengthSq() <= 1e-12f)
                return false;
            const auto pose = JPH::RMat44::sRotationTranslation(rawQuat.Normalized(), JPH::RVec3(p[0], p[1], p[2]));
            mTaskScheduler->restoreRagdollPart(*parts[i], pose, JPH::Vec3::sZero(), JPH::Vec3::sZero());
        }
        it->second->sleep();
        if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(owner))
            for (const auto& [name, pose] : it->second->getBonePosesRef(1.f))
                animation->setBoneWorldMatrix(name, pose);
        return true;
    }

    void PhysicsSystem::setResidentFragments(const MWWorld::Ptr& owner, bool showOwner, unsigned absent,
        const MWWorld::SeparatedCorpse& record, bool rebuilding)
    {
        const auto it = mRagdolls.find(owner.mRef);
        if (it == mRagdolls.end())
            return;
        const auto& parts = it->second->getCollisionBodies();
        std::vector<std::size_t> resume;
        if (parts.size() == record.bodies.size())
            for (std::size_t i = 0; i < parts.size(); ++i)
                if (record.bodies[i].motion && (rebuilding || !parts[i]->IsInBroadPhase()))
                    resume.push_back(i);
        it->second->setResidentFragments(showOwner, absent);
        // Activate only the newly resident dynamics. An unrelated grid load
        // must never rewind a moving part or wake a resting one.
        for (const auto i : resume)
        {
            auto& part = *parts[i];
            if (!part.IsInBroadPhase() || !part.IsDynamic())
                continue;
            const auto& v = *record.bodies[i].motion;
            auto& system = mTaskScheduler->bodies();
            system.SetLinearAndAngularVelocity(part.GetID(), JPH::Vec3(v[0], v[1], v[2]), JPH::Vec3(v[3], v[4], v[5]));
            system.ActivateBody(part.GetID());
        }
    }

    void PhysicsSystem::forEachResidentFragment(
        const std::function<void(const MWWorld::Ptr&, unsigned, const osg::Vec3f&)>& visit) const
    {
        for (const auto& [_, rig] : mRagdolls)
        {
            if (!rig->isHeadDetached() && !rig->getSeveredLimbsMask())
                continue;
            // Parts are in skeleton order. The root of a severed limb
            // determines which cell owns the whole articulated island.
            unsigned visited = 0;
            const auto& bodies = rig->getCollisionBodies();
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                const auto* part = bodies[i];
                const unsigned bit = rig->detachedFragment(i);
                if (!bit || (visited & bit) || !part->IsInBroadPhase())
                    continue;
                visited |= bit;
                visit(rig->getPtr(), bit, Misc::Convert::toOsg(part->GetCenterOfMassPosition()));
            }
        }
    }

    bool PhysicsSystem::hasResidentFragment(const MWWorld::Ptr& owner, unsigned fragment) const
    {
        if (Actor::isDetachedHandFragment(fragment))
        {
            const Actor* actor = getActor(owner);
            return actor && actor->hasResidentHandFragment(fragment);
        }
        const auto it = mRagdolls.find(owner.mRef);
        return it != mRagdolls.end() && it->second->hasResidentFragment(fragment);
    }

    void PhysicsSystem::stopNpcRagdoll(const MWWorld::Ptr& ptr)
    {
        if (ptr == mHeldObject && ((mHeldFragment != 0 && !Actor::isDetachedHandFragment(mHeldFragment))
                || (mHeldFragment == 0 && mRagdolls.contains(ptr.mRef))))
        {
            if (mTaskScheduler)
                mTaskScheduler->discardHeldState();
            resetHeldTracking();
        }
        mSuperKickSources.erase(ptr.mRef);
        mSuperKickVictims.erase(ptr.mRef);
        mPushRagdolls.erase(ptr.mRef);
        const auto found = mRagdolls.find(ptr.mRef);
        if (found == mRagdolls.end())
            return;
        mRagdolls.erase(found); // remove constraints before bodies, while scheduler is alive
        if (auto* actor = getActor(ptr))
        {
            actor->setRagdoll(false);
            actor->updatePosition();
        }
        const auto world = MWBase::Environment::get().getWorld();
        auto* animation = world->getAnimation(ptr);
        if (animation)
            animation->endRagdollPose();
        if (ptr == MWMechanics::getPlayer() && ptr.getClass().isActor()
            && !ptr.getClass().getCreatureStats(ptr).isDead())
        {
            ptr.getClass().getCreatureStats(ptr).setKnockedDown(false);
            if (auto* camera = world->getCamera())
                camera->endPlayerKnockdownView();
            if (auto* playerAnim = dynamic_cast<MWRender::NpcAnimation*>(animation))
                playerAnim->restorePlayerDeathView();
            if (auto* camera = world->getCamera(); camera && animation)
                camera->processViewChange();
        }
    }

    namespace
    {
        // Dark Messiah's kick reactions (ACT_PUSH_*): the side the kick came from, head or
        // body by where the kicker aims, and a random strength among small/medium/long.
        std::string chooseKickReaction(const MWWorld::Ptr& ptr, const MWWorld::Ptr& attacker,
            const osg::Vec3f& direction, float height, const osg::Vec3f* impactPoint = nullptr)
        {
            const float yaw = ptr.getRefData().getPosition().rot[2];
            const osg::Vec3f forward(std::sin(yaw), std::cos(yaw), 0.f), right(std::cos(yaw), -std::sin(yaw), 0.f);
            const osg::Vec3f toAttacker = -direction; // the kick pushes away from its source
            const float front = toAttacker * forward, side = toAttacker * right;
            const char* from = std::abs(front) >= std::abs(side) ? (front >= 0.f ? "front" : "back")
                                                                  : (side >= 0.f ? "right" : "left");
            auto& prng = MWBase::Environment::get().getWorld()->getPrng();
            const int roll = Misc::Rng::rollDice(100, prng);
            if (roll >= 85)
                return std::string("brutal_push_") + from + "_long";
            if (roll >= 60)
                return std::string("brutal_push_") + from + "_medium";
            bool head = false;
            if (impactPoint)
            {
                const float targetZ = ptr.getRefData().getPosition().pos[2];
                head = impactPoint->z() > targetZ + std::max(height, 110.f) * 0.72f;
            }
            else if (!attacker.isEmpty())
            {
                // DM picks the kick height from the kicker's view pitch. The player's eye is at
                // a Morrowind NPC's head height, so a level view kicks the body; looking up
                // over the target's head lands a high kick.
                const auto& source = attacker.getRefData().getPosition();
                const osg::Vec3f target = ptr.getRefData().getPosition().asVec3();
                const float distance = osg::Vec2f(target.x() - source.pos[0], target.y() - source.pos[1]).length();
                const float eye = source.pos[2] + (attacker == MWMechanics::getPlayer() ? 124.7f : height * .9f);
                head = eye - std::tan(source.rot[0]) * distance > target.z() + std::max(height, 128.f) + 16.f;
            }
            return std::string("brutal_push_") + (head ? "head_" : "body_") + from;
        }
    }

    bool PhysicsSystem::tripObstacleBehind(
        const osg::Vec3f& position, const osg::Vec3f& direction, const osg::Vec3f& half, float units) const
    {
        // Furniture, crates, rocks and steps are world statics or loose props; the
        // terrain, doors and actors are not obstacles. The sweeps start above the
        // stepper's reach so floor seams and ordinary slopes never count.
        for (float height : { .24f, .42f, .6f })
        {
            const osg::Vec3f from = position + osg::Vec3f(0, 0, 2.f * half.z() * height);
            const auto hit = castSphere(from, from + direction * (50.f * units), half.x() * .5f, Layers::WORLD);
            // Step edges and stair ramps count; only a near-level surface (a floor) does not.
            if (hit.mHit && hit.mHitNormal.z() < .95f)
                return true;
        }
        return false;
    }

    bool PhysicsSystem::applyNpcKick(const MWWorld::Ptr& ptr, const osg::Vec3f& kick, const MWWorld::Ptr& attacker, bool continuing,
        bool knockDown, bool slideTrip, const std::optional<osg::Vec3f>& impactPoint)
    {
        return applyNpcKickImpl(
            ptr, kick, attacker, continuing, knockDown, false, slideTrip, {}, impactPoint ? &*impactPoint : nullptr);
    }

    bool PhysicsSystem::applyNpcMeleeLedgePush(
        const MWWorld::Ptr& ptr, const osg::Vec3f& velocity, const MWWorld::Ptr& attacker)
    {
        return applyNpcKickImpl(ptr, velocity, attacker, false, false, false, false, {}, nullptr, true);
    }

    int PhysicsSystem::getNpcKickHazardBehind(const MWWorld::Ptr& ptr, const osg::Vec3f& dirIn) const
    {
        if (!Settings::game().mBrutalRagdoll || ptr.isEmpty() || !ptr.getClass().isActor())
            return 0;
        const auto* actor = getActor(ptr);
        const auto world = MWBase::Environment::get().getWorld();
        if (!actor || !actor->getOnGround() || world->isSwimming(ptr) || world->isFlying(ptr))
            return 0;
        if (ptr.getType() == ESM::REC_CREA)
        {
            const auto* rig = findCreatureRig(ptr);
            const auto* record = ptr.get<ESM::Creature>()->mBase;
            const bool immobile = record && !(record->mFlags
                & (ESM::Creature::Walks | ESM::Creature::Flies | ESM::Creature::Swims | ESM::Creature::Bipedal));
            if (!rig || immobile)
                return 0;
        }
        osg::Vec3f direction(dirIn.x(), dirIn.y(), 0.f);
        if (direction.normalize() < .01f)
            return 0;
        const osg::Vec3f position = ptr.getRefData().getPosition().asVec3();
        const osg::Vec3f half = actor->getRenderingHalfExtents();
        const float units = 2.f * half.z() / 72.f;
        const int mask = Layers::WORLD | Layers::HEIGHTMAP | Layers::DOOR;
        const osg::Vec3f shoulders = position + osg::Vec3f(0.f, 0.f, 1.6f * half.z());
        if (castSphere(shoulders, shoulders + direction * (60.f * units), half.x() * .5f, mask).mHit)
            return 0; // Wall at shoulder height: ordinary push only.
        const osg::Vec3f chest = position + osg::Vec3f(0.f, 0.f, half.z());
        const bool blocked = castSphere(chest, chest + direction * (60.f * units), half.x() * .8f, mask).mHit;
        if (blocked || tripObstacleBehind(position, direction, half, units))
            return 1; // Low obstacle / furniture / step trip behind.
        const osg::Vec3f side(-direction.y(), direction.x(), 0.f);
        bool dropOff = true;
        for (float lateral : { -0.7f, 0.f, 0.7f })
        {
            const osg::Vec3f p = position + direction * (60.f * units) + side * (half.x() * lateral);
            const auto support = castRay(p + osg::Vec3f(0.f, 0.f, 8.f), p - osg::Vec3f(0.f, 0.f, 40.f * units), mask);
            if (support.mHit && support.mHitNormal.z() > .5f)
            {
                dropOff = false;
                break;
            }
        }
        return dropOff ? 2 : 0;
    }

    bool PhysicsSystem::throwPlayer(const MWWorld::Ptr& attacker, const osg::Vec3f& velocity)
    {
        return applyNpcKickImpl(MWMechanics::getPlayer(), velocity, attacker, false, true, false, false, {}, nullptr,
            false, true);
    }

    bool PhysicsSystem::applyNpcKickImpl(const MWWorld::Ptr& ptr, const osg::Vec3f& kick,
        const MWWorld::Ptr& attacker, bool continuing, bool knockDown, bool superKick, bool slideTrip,
        std::string_view reactionOverride, const osg::Vec3f* impactPointOverride, bool ledgeOnly, bool playerThrow)
    {
        auto world=MWBase::Environment::get().getWorld();
        auto* actor=getActor(ptr);
        auto* animation=world->getAnimation(ptr);
        const bool isCreature = ptr.getType()==ESM::REC_CREA;
        const bool isPlayer = ptr==MWMechanics::getPlayer();
        if ((ptr.getType()!=ESM::REC_NPC_ && !isCreature) || !actor || !animation
            || ptr.getClass().getCreatureStats(ptr).isDead() || animation->isRagdollPose()) return false;
        if (isPlayer)
        {
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            if (stats.isHeldByNpc() && !playerThrow)
                return false;
            if (!Settings::game().mBrutalEnabled || !Settings::game().mBrutalRagdoll
                || ptr.getClass().getNpcStats(ptr).isWerewolf()
                || stats.mBrutalClinchActive || !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
            {
                if (!continuing && !superKick && !ledgeOnly && !stats.mBrutalClinchActive
                    && stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty())
                    actor->addExternalVelocity(osg::Vec3f(kick.x(), kick.y(), 0.f));
                return false;
            }
        }
        const auto* rig = findCreatureRig(ptr);
        // A heavy creature answers more slowly; one with no legs, wings or fins cannot be moved at all.
        const auto* record = isCreature ? ptr.get<ESM::Creature>()->mBase : nullptr;
        const bool immobile = record && !(record->mFlags
            & (ESM::Creature::Walks | ESM::Creature::Flies | ESM::Creature::Swims | ESM::Creature::Bipedal));
        // A continuing push has already been scaled when it began.
        const auto* baseNode = ptr.getRefData().getBaseNode();
        const float weight = rig && !continuing ? rig->kickScale(baseNode ? baseNode->getScale().x() : 1.f) : 1.f;
        // The vertical component lifts only a ledge ragdoll: a standing recoil stays grounded.
        const osg::Vec3f push = immobile ? osg::Vec3f() : osg::Vec3f(kick.x(),kick.y(),0.f)*weight;
        osg::Vec3f direction=immobile ? osg::Vec3f(kick.x(),kick.y(),0.f) : push;
        if (direction.normalize()<.01f)
        {
            if (!attacker.isEmpty())
            {
                direction = ptr.getRefData().getPosition().asVec3() - attacker.getRefData().getPosition().asVec3();
                direction.z() = 0.f;
            }
            if (direction.normalize() < .01f)
            {
                if (!superKick) return false;
                direction = osg::Vec3f(0, 1, 0); // A spent projectile can still knock a witnessed victim down.
            }
        }
        const auto position=ptr.getRefData().getPosition().asVec3();
        const auto half=actor->getRenderingHalfExtents();
        // Source human hull is 72 units tall. Scale the authored 60/40 probes
        // to this world NPC, independently of the first-person camera/assets.
        const float units=2.f*half.z()/72.f;
        const int mask=Layers::WORLD|Layers::HEIGHTMAP|Layers::DOOR;
        const osg::Vec3f chest=position+osg::Vec3f(0,0,half.z());
        bool fullKnockdown = superKick || (knockDown && !slideTrip);
        bool ledge=Settings::game().mBrutalRagdoll && (fullKnockdown || ((knockDown || actor->getOnGround() || continuing)
            && !world->isSwimming(ptr) && !world->isFlying(ptr)));
        if (isCreature && (!rig || (immobile && !superKick))) ledge=false;
        // A kick needs the void behind the target, or something below the shoulders
        // to trip over: a table, crate, bed, chair, waist-high rock or a stair flight.
        // Anything reaching the shoulders is a wall and keeps the ordinary push.
        // For the player, kicks only trigger ragdoll on a real cliff/drop-off behind
        // them (not furniture trips or ordinary staircases).
        bool trip=false;
        const bool checkLedgeOnly = ledgeOnly || (isPlayer && !knockDown);
        if (ledge && !knockDown)
        {
            const osg::Vec3f shoulders=position+osg::Vec3f(0,0,1.6f*half.z());
            if (castSphere(shoulders,shoulders+direction*(60.f*units),half.x()*.5f,mask).mHit) ledge=false;
            else
            {
                const bool blocked = castSphere(chest,chest+direction*(60.f*units),half.x()*.8f,mask).mHit;
                if (checkLedgeOnly)
                    ledge = !blocked;
                else
                    trip = blocked || tripObstacleBehind(position,direction,half,units);
            }
        }
        const osg::Vec3f side(-direction.y(),direction.x(),0);
        // A knockdown falls on open ground; only a kick needs the void behind the target.
        if (ledge && !knockDown && !trip)
            for (float lateral : {-0.7f,0.f,0.7f})
            {
                const auto p=position+direction*(60.f*units)+side*(half.x()*lateral);
                const auto support=castRay(p+osg::Vec3f(0,0,8),p-osg::Vec3f(0,0,40.f*units),mask);
                if (support.mHit && support.mHitNormal.z()>.5f) { ledge=false; break; }
            }
        if (ledge && checkLedgeOnly)
            for (float lateral : {-0.7f, 0.f, 0.7f})
            {
                // A lower distant endpoint can be a staircase or a ramp. Follow
                // walkable support down instead of treating its total descent as
                // one drop. A real ledge loses support within a single probe.
                float height = position.z();
                bool followsFloor = true;
                for (int step = 1; step <= 6; ++step)
                {
                    auto p = position + direction * (10.f * step * units) + side * (half.x() * lateral);
                    p.z() = height;
                    const auto support = castRay(p + osg::Vec3f(0, 0, 8), p - osg::Vec3f(0, 0, 40.f * units), mask);
                    if (!support.mHit || support.mHitNormal.z() <= .5f)
                    {
                        followsFloor = false;
                        break;
                    }
                    height = support.mHitPos.z();
                }
                if (followsFloor) { ledge = false; break; }
            }
        auto* playerAnimation = isPlayer ? dynamic_cast<MWRender::NpcAnimation*>(animation) : nullptr;
        const bool hadPlayerView = playerAnimation && playerAnimation->hasPlayerDeathView();
        if (ledge && isPlayer)
        {
            if (!playerAnimation)
                ledge = false;
            else
            {
                MWBase::Environment::get().getMechanicsManager()->cancelPlayerAttackForKick();
                if (!mHeldObject.isEmpty())
                    world->forceDropHeldObject();
                playerAnimation->preparePlayerDeathPose();
            }
        }
        Ragdoll::BoneMatrices bones;
        if (ledge && rig)
        {
            for (const auto& part:rig->mParts)
            { auto bone=animation->getBoneWorldMatrix(part.mBone); if (!bone) {ledge=false;break;} bones.emplace(part.mBone,*bone); }
        }
        else if (ledge) for (const auto& name:Ragdoll::getRequiredBones())
        { auto bone=animation->getBoneWorldMatrix(name); if (!bone) {ledge=false;break;} bones.emplace(name,*bone); }
        if (!ledge && isPlayer && playerAnimation && !hadPlayerView && playerAnimation->hasPlayerDeathView())
            playerAnimation->restorePlayerDeathView();
        if (!ledge)
        {
            // A charged melee ledge probe must not introduce the kick's ordinary
            // ground push, trip tests or continuing kick watch on supported ground.
            if (playerThrow || superKick || ledgeOnly) return false;
            if (!continuing)
            {
                if (!immobile) actor->addExternalVelocity(push);
                // Creatures keep their own hit animations; blows never stagger the player on level ground.
                if (!isPlayer)
                {
                    const std::string reaction = isCreature
                        ? std::string()
                        : (!reactionOverride.empty() ? std::string(reactionOverride)
                                                     : chooseKickReaction(ptr, attacker, direction, 2.f * half.z(), impactPointOverride));
                    MWBase::Environment::get().getMechanicsManager()->staggerActor(ptr, reaction);
                }
                // Source rechecks support throughout a push, not only at contact.
                if ((!isCreature || (rig && !immobile)) && push.length() > 1.f)
                    mKickWatches[ptr.mRef]={ptr,attacker,direction,0.f,kick.z()*weight/push.length()};
            }
            return false;
        }
        // A fresh kick has not entered external velocity. A continuing push
        // already has: transfer its remaining component into a torso impulse,
        // subtracting it from inherited COM motion so momentum is not doubled.
        bool clear=false;
        const auto pending=actor->consumeExternalVelocity(clear);
        // Most of the speed comes from the swing. Reserve the last eighth of
        // the momentum for the collar, enough to lead without flipping the
        // player over. A cancelled hold only separates the two actors.
        const bool collarThrow = playerThrow && kick.z() > 0.f;
        const float throwLead = collarThrow ? .125f : 0.f;
        const bool recentFreshKick = !continuing && knockDown && !superKick && !slideTrip
            && mKickWatches.contains(ptr.mRef) && mKickWatches.at(ptr.mRef).age < 0.08f;
        const auto inherited = playerThrow ? kick * (1.f - throwLead)
            : (clear ? osg::Vec3f() : actor->getSimulationVelocity()) + pending
                - ((continuing || recentFreshKick) ? push : osg::Vec3f());
        const bool lowTrip = slideTrip && knockDown && !superKick && !continuing;
        // The sliding boot removes support at the posed shins. Ordinary kicks
        // and continuing ledge pushes still enter through the chest.
        const osg::Vec3f rootBone = rig ? osg::Vec3f(bones.at(rig->mParts.front().mBone).getTrans()) : osg::Vec3f();
        const osg::Vec3f humanContact = rig ? osg::Vec3f() : osg::Vec3f(lowTrip
            ? (bones.at("Bip01 L Calf").getTrans() + bones.at("Bip01 L Foot").getTrans()
                  + bones.at("Bip01 R Calf").getTrans() + bones.at("Bip01 R Foot").getTrans()) * .25f
                - direction * 5.f // physical calf capsule radius
            : bones.at("Bip01 Spine1").getTrans() - direction * half.x());
        osg::Vec3f creatureContact;
        if (rig)
        {
            if (lowTrip)
            {
                osg::Vec3f calfSum;
                int calfCount = 0;
                if (rig->mArchetype == CreatureArchetype::Biped)
                {
                    for (const auto& part : rig->mParts)
                    {
                        const std::string lb = Misc::StringUtils::lowerCase(part.mBone);
                        if (lb.find("calf") != std::string::npos)
                        {
                            calfSum += bones.at(part.mBone).getTrans();
                            ++calfCount;
                        }
                    }
                }
                creatureContact = calfCount > 0
                    ? (calfSum / static_cast<float>(calfCount) - direction * 5.f)
                    : (position + osg::Vec3f(0.f, 0.f, half.z() * .3f) - direction * half.x());
            }
            else
            {
                // Hit the upper torso/chest above COM so kicks pitch the torso backward
                // with limbs trailing, instead of pushing Pelvis straight through the COM.
                osg::Vec3f chestPos = rootBone + osg::Vec3f(0.f, 0.f, half.z() * .30f);
                std::optional<osg::Vec3f> spinePos, headPos;
                for (const auto& part : rig->mParts)
                {
                    const std::string lb = Misc::StringUtils::lowerCase(part.mBone);
                    if (!spinePos && (lb.find("spine") != std::string::npos || lb.find("spjne") != std::string::npos
                            || lb.find("chest") != std::string::npos || lb.find("thorax") != std::string::npos))
                        spinePos = bones.at(part.mBone).getTrans();
                    if (!headPos && (lb.find("head") != std::string::npos || lb.find("neck") != std::string::npos))
                        headPos = bones.at(part.mBone).getTrans();
                }
                const bool tallUprightGeneric = rig->mArchetype != CreatureArchetype::Biped
                    && half.z() > std::max(half.x(), half.y()) * 1.15f;
                if (spinePos)
                {
                    if ((rig->mArchetype == CreatureArchetype::Biped || tallUprightGeneric)
                        && spinePos->z() - rootBone.z() < half.z() * .20f)
                        chestPos = headPos ? ((*spinePos + *headPos) * .5f)
                                           : (*spinePos + osg::Vec3f(0.f, 0.f, half.z() * .30f));
                    else
                        chestPos = *spinePos;
                }
                if (tallUprightGeneric)
                {
                    // Strike tall upright legless rigs (e.g. Bonelord) on the upper chest above COM
                    // so kicks pitch them backward cleanly instead of pushing below COM.
                    chestPos.z() = std::max(chestPos.z(), position.z() + half.z() * 1.30f);
                    const float contactOffset = std::min(half.x() * .65f, 20.f);
                    creatureContact = chestPos - direction * contactOffset;
                }
                else if (rig->mArchetype != CreatureArchetype::Biped)
                {
                    // On long horizontal quadrupeds (e.g. horkers), Spine is already forward of COM
                    // and half.x() spans the full body length. Keep the boot contact on the upper
                    // front chest instead of projecting 60+ units ahead of the nose below COM.
                    chestPos.z() = std::max(chestPos.z(), rootBone.z() + half.z() * .25f);
                    const float contactOffset = std::min(half.x() * .35f, std::min(half.z() * .75f, 18.f));
                    creatureContact = chestPos - direction * contactOffset;
                }
                else
                    creatureContact = chestPos - direction * half.x();
            }
        }
        const osg::Vec3f contact = impactPointOverride
            ? *impactPointOverride
            : collarThrow ? osg::Vec3f(bones.at("Bip01 Neck").getTrans())
                          : (rig ? creatureContact : humanContact);
        if (!isPlayer)
            MWBase::Environment::get().getMechanicsManager()->staggerActor(ptr);
        animation->beginRagdollPose();
        try {
            const auto sample = mRagdollAnimation.find(ptr.mRef);
            const auto motion = !isPlayer && Settings::game().mRagdollEnhancement && sample != mRagdollAnimation.end()
                ? sample->second.motion(rig) : Ragdoll::BoneMotion{};
            // beginRagdollPose restores the unadjusted pelvis. Put it back
            // at the hand before sampling the hand/foot hulls and the eye.
            if (playerThrow)
                animation->setBoneWorldMatrix("Bip01 Pelvis", bones.at("Bip01 Pelvis"));
            Ragdoll::UnsupportedExtremityBones unsupportedBones;
            const auto surfaceVertices = rig ? Ragdoll::ExtremityVertices{}
                                             : animation->getRagdollExtremityVertices(&unsupportedBones);
            const auto profile = collarThrow ? Ragdoll::KickProfile::CollarThrow
                : lowTrip ? Ragdoll::KickProfile::LowTrip : Ragdoll::KickProfile::Chest;
            auto body = rig
                ? std::make_unique<Ragdoll>(ptr,*rig,bones,inherited,kick*weight,mTaskScheduler.get(),contact,motion,profile)
                : std::make_unique<Ragdoll>(ptr,bones,inherited,playerThrow ? kick * throwLead : kick,mTaskScheduler.get(),contact,motion,
                    surfaceVertices,unsupportedBones,profile);
            if (fullKnockdown) body->guardSuperKickSpawn();
            body->setLivingRagdoll(true);
            mRagdollAnimation.erase(ptr.mRef);
            actor->clearExternalVelocity(); actor->setInertialForce({}); actor->setOnGround(false); actor->setRagdoll(true);
            mRagdolls.emplace(ptr.mRef,std::move(body));
            mKickWatches.erase(ptr.mRef);
            auto& state=mPushRagdolls[ptr.mRef]; state.peakZ=state.previousZ=position.z(); state.attacker=attacker;
            state.knockDown=knockDown;
            state.exhaustOnLanding=isPlayer && playerThrow;
            state.safeOrigin=position; state.hasSafeOrigin=true;
            if (isPlayer)
            {
                auto& playerStats = ptr.getClass().getCreatureStats(ptr);
                playerStats.setKnockedDown(true);
                playerStats.mBrutalBlockRequested = playerStats.mBrutalBlockRaised = playerStats.mBrutalParry = false;
                playerStats.mBrutalSlidePhase = 0;
                playerStats.mBrutalSliding = playerStats.mBrutalSlideLow = false;
                if (auto* camera = world->getCamera())
                    camera->startPlayerKnockdownView(collarThrow);
            }
            else
            {
                // Each surviving NPC fall gets one equipment drop roll per held item;
                // a living player retains held weapons and shield.
                world->releaseNpcRagdollEquipment(ptr);
            }
        } catch (...) {
            animation->endRagdollPose();
            if (isPlayer)
            {
                ptr.getClass().getCreatureStats(ptr).setKnockedDown(false);
                if (auto* camera = world->getCamera())
                    camera->endPlayerKnockdownView();
                if (playerAnimation && !hadPlayerView)
                    playerAnimation->restorePlayerDeathView();
            }
            throw;
        }
        if (!attacker.isEmpty() && !knockDown && !isPlayer)
            MWBase::Environment::get().getLuaManager()->npcKickRagdoll(attacker, ptr);
        return true;
    }

    bool PhysicsSystem::applyNpcSuperKick(const MWWorld::Ptr& ptr, const osg::Vec3f& velocity,
        const MWWorld::Ptr& attacker, std::uint64_t kickId, const std::optional<osg::Vec3f>& impactPoint)
    {
        if (!Settings::game().mBrutalRagdoll || ptr.isEmpty() || (ptr.getType() != ESM::REC_NPC_ && !findCreatureRig(ptr)) || ptr == MWMechanics::getPlayer()
            || !kickId || kickId > 9007199254740991ULL || mSuperKickIds.contains(kickId)
            || mSuperKickSources.contains(ptr.mRef)) return false;
        for (int axis = 0; axis < 3; ++axis) if (!std::isfinite(velocity[axis])) return false;
        if (velocity.length2() > 1000.f * 1000.f
            || osg::Vec2f(velocity.x(), velocity.y()).length() < 100.f) return false;
        auto* actor = getActor(ptr);
        auto world = MWBase::Environment::get().getWorld();
        auto* animation = world->getAnimation(ptr);
        if (!actor || !actor->isActive() || !animation || !ptr.getRefData().isEnabled()) return false;
        if (!mRagdolls.contains(ptr.mRef))
        {
            if (!ptr.getClass().getCreatureStats(ptr).isDead())
            {
                if (!applyNpcKickImpl(ptr, velocity, attacker, false, true, true, false, {},
                        impactPoint ? &*impactPoint : nullptr))
                    return false;
            }
            else
            {
                // Foot damage can kill immediately before the queued super-kick
                // action. Hand that current pose to physics without waiting for
                // an ordinary death-animation frame, then launch the same body.
                Ragdoll::BoneMatrices bones;
                std::vector<std::string> names;
                if (const auto* rig = findCreatureRig(ptr))
                    for (const auto& part : rig->mParts) names.push_back(part.mBone);
                else names = Ragdoll::getRequiredBones();
                for (const auto& name : names)
                {
                    const auto bone = animation->getBoneWorldMatrix(name);
                    if (!bone) return false;
                    bones.emplace(name, *bone);
                }
                animation->beginRagdollPose();
                try { createNpcRagdoll(ptr, bones, osg::Vec3f()); }
                catch (...) { animation->endRagdollPose(); throw; }
                mRagdolls.at(ptr.mRef)->guardSuperKickSpawn();
            }
        }
        auto& body = *mRagdolls.at(ptr.mRef);
        const auto* source = attacker.isEmpty() ? nullptr : getActor(attacker);
        if (!body.startSuperKick(kickId, kickId, velocity, source ? source->getCollisionObject() : nullptr)) return false;
        if (mSuperKickIds.insert(kickId).second)
        {
            mSuperKickIdOrder.push_back(kickId);
            constexpr std::size_t maxTrackedSuperKickIds = 2048;
            while (mSuperKickIdOrder.size() > maxTrackedSuperKickIds)
            {
                mSuperKickIds.erase(mSuperKickIdOrder.front());
                mSuperKickIdOrder.pop_front();
            }
        }
        mSuperKickSources.emplace(ptr.mRef, SuperKickSource{ attacker, kickId });
        mSuperKickVictims.erase(ptr.mRef);
        if (auto push = mPushRagdolls.find(ptr.mRef); push != mPushRagdolls.end())
        {
            const osg::Vec3f savedOrigin = push->second.safeOrigin;
            const bool hadOrigin = push->second.hasSafeOrigin;
            push->second = PushRagdoll{};
            push->second.attacker = attacker;
            push->second.peakZ = push->second.previousZ = body.getDynamics()[0].z();
            push->second.knockDown = true;
            push->second.safeOrigin = savedOrigin;
            push->second.hasSafeOrigin = hadOrigin;
        }
        // Each newly created body has handled its initial equipment release.
        // An existing body keeps any equipment it retained during the fall.
        refreshSuperKickActors();
        return true;
    }

    std::map<std::string, double> PhysicsSystem::getNpcSuperKickState(const MWWorld::Ptr& ptr) const
    {
        const auto body = mRagdolls.find(ptr.mRef);
        if (body == mRagdolls.end()) return {};
        auto result = body->second->getSuperKickState();
        if (const auto source = mSuperKickSources.find(ptr.mRef); source != mSuperKickSources.end())
        {
            result["secondary"] = 0;
            result["knockdowns"] = source->second.knockdowns;
            result["rejectedContacts"] = source->second.rejectedContacts;
        }
        else if (const auto victim = mSuperKickVictims.find(ptr.mRef); victim != mSuperKickVictims.end())
        {
            result["active"] = 0;
            result["secondary"] = 1;
            result["kickId"] = double(victim->second);
            result["receivedHits"] = 1;
        }
        return result;
    }

    void PhysicsSystem::refreshSuperKickActors()
    {
        // Retaining a corpse's diagnostics must not scan every active NPC for
        // the rest of the session. The next accepted kick refreshes candidates.
        if (!mTaskScheduler->hasActiveSuperKicks()) return;
        std::vector<PhysicsTaskScheduler::SuperKickActor> candidates;
        if (!mSuperKickSources.empty())
            for (const auto& [ref, actor] : mActors)
            {
                const auto ptr = actor->getPtr();
                if (!actor->isActive() || actor->isRagdoll() || ptr == MWMechanics::getPlayer()
                    || !ptr.getRefData().isEnabled()
                    || ptr.getClass().getCreatureStats(ptr).isDead()) continue;
                candidates.push_back({ actor->getCollisionObject(), actor->getSimulationVelocity(),
                    ptr.getCellRef().getRefNum() });
            }
        mTaskScheduler->setSuperKickActors(candidates);
    }

    namespace
    {
        float impactMass(const JPH::Body& source, const JPH::Vec3& impactDir, float impactSpeed, const Ragdoll* ragdoll)
        {
            const float inv = inverseMass(source);
            if (!(inv > 0.f) || !(impactSpeed > 0.f))
                return 0.f;
            float mass = 1.f / inv;
            if (!ragdoll)
                return mass;

            // A limb often arrives first. Count the coherent momentum still
            // following it through the joints along the impact direction, never
            // a severed or resting part.
            const auto& links = ragdoll->getCollisionBodies();
            const auto hit = std::find(links.begin(), links.end(), &source);
            if (hit == links.end())
                return 0.f;
            const auto fragment = ragdoll->fragmentIndex(hit - links.begin());
            for (std::size_t i = 0; i < links.size(); ++i)
            {
                const auto* link = links[i];
                if (link == &source || !link->IsActive() || ragdoll->fragmentIndex(i) != fragment)
                    continue;
                if (const float invMass = inverseMass(*link); invMass > 0.f)
                    mass += std::clamp(link->GetLinearVelocity().Dot(impactDir) / impactSpeed, 0.f, 1.f) / invMass;
            }
            return mass;
        }
    }

    void PhysicsSystem::processFallingHits()
    {
        const auto hits = mTaskScheduler->takeFallingHits();
        if (hits.empty() || !Settings::game().mBrutalEnabled)
            return;

        // Deduplicate multiple manifolds against the same target in one physics batch,
        // keeping the strongest reaction (knockdown over stagger, then highest transfer).
        struct ResolvedHit
        {
            MWWorld::Ptr ptr;
            PhysicsTaskScheduler::FallingHit hit;
            FallingImpact::Reaction reaction = FallingImpact::Reaction::None;
            float transferred = 0.f;
        };
        std::unordered_map<const MWWorld::LiveCellRefBase*, ResolvedHit> strongest;

        // Jolt has finished this batch. Moving references or dropping equipment
        // can remove a body between hits, so resolve the generation each time.
        const auto& bodies = mTaskScheduler->world().GetBodyLockInterfaceNoLock();
        for (const auto& hit : hits)
        {
            const auto* target = bodies.TryGetBody(hit.actor);
            const auto* source = bodies.TryGetBody(hit.source);
            if (!target || target->GetObjectLayer() != ObjectLayers::ACTOR || !source)
                continue;
            const auto* holder = mTaskScheduler->getUserPointer(target);
            if (!holder)
                continue;
            const auto ptr = holder->getPtr();
            if (ptr.isEmpty() || (ptr.getType() != ESM::REC_NPC_ && ptr.getType() != ESM::REC_CREA)
                || ptr == MWMechanics::getPlayer() || !ptr.isInCell() || !ptr.getRefData().isEnabled())
                continue;
            const auto* actor = getActor(ptr);
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            if (!actor || !actor->isActive() || actor->isRagdoll() || stats.isDead()
                || stats.mBrutalFullBodyRecovery || stats.mBrutalClinchActive || MWMechanics::isPairedHitProtected(ptr)
                || stats.mBrutalBackstabVictim || stats.mBrutalGroundFinisherVictim
                || stats.mBrutalAdrenalineFinisherVictim)
                continue;

            const Ragdoll* ragdoll = nullptr;
            if (source->GetObjectLayer() == ObjectLayers::RAGDOLL)
            {
                const auto* part = mTaskScheduler->getUserPointer(source);
                if (!part)
                    continue;
                const auto it = mRagdolls.find(part->getPtr().mRef);
                if (it == mRagdolls.end() || it->first == ptr.mRef)
                    continue;
                ragdoll = it->second.get();
            }
            else if (Layers::group(source->GetObjectLayer()) != Layers::PROP)
                continue;

            const JPH::Vec3 impactDir = hit.overhead
                ? JPH::Vec3(0.f, 0.f, -1.f)
                : Misc::Convert::toJolt<JPH::Vec3>(hit.normal).NormalizedOr(JPH::Vec3(0.f, 0.f, -1.f));
            const float mass = impactMass(*source, impactDir, hit.overhead ? -hit.velocity.z() : hit.speed, ragdoll);
            float targetMass = FallingImpact::StandingMass;
            if (ptr.getType() == ESM::REC_CREA)
            {
                if (const auto* rig = findCreatureRig(ptr))
                {
                    const auto* baseNode = ptr.getRefData().getBaseNode();
                    const float kScale = std::clamp(
                        rig->kickScale(baseNode ? baseNode->getScale().x() : 1.f), 0.2f, 2.f);
                    targetMass = FallingImpact::StandingMass / kScale;
                }
            }
            const auto reaction = FallingImpact::evaluate(mass, hit.speed, hit.overhead, targetMass);
            if (reaction == FallingImpact::Reaction::None)
                continue;
            const float transferred = FallingImpact::transfer(mass, hit.speed, targetMass);
            auto [it, inserted] = strongest.try_emplace(ptr.mRef, ResolvedHit{ ptr, hit, reaction, transferred });
            if (!inserted)
            {
                const bool better = static_cast<int>(reaction) > static_cast<int>(it->second.reaction)
                    || (reaction == it->second.reaction && (hit.overhead && !it->second.hit.overhead))
                    || (reaction == it->second.reaction && hit.overhead == it->second.hit.overhead
                        && transferred > it->second.transferred);
                if (better)
                    it->second = ResolvedHit{ ptr, hit, reaction, transferred };
            }
        }

        for (const auto& [ref, entry] : strongest)
        {
            const auto& ptr = entry.ptr;
            const auto& hit = entry.hit;
            const float speed = entry.transferred;
            if (entry.reaction == FallingImpact::Reaction::Stagger && mDynamicImpactCooldowns.contains(ref))
                continue;

            auto away = ptr.getRefData().getPosition().asVec3() - hit.point;
            away.z() = 0.f;
            if (away.normalize() < 1.f)
            {
                const float yaw = ptr.getRefData().getPosition().rot[2];
                away.set(-std::sin(yaw), -std::cos(yaw), 0.f);
            }

            if (hit.overhead)
            {
                // A vertical hit buckles the knees. Give it a small horizontal
                // component away from the contact to start the fall.
                osg::Vec3f sideways(hit.velocity.x(), hit.velocity.y(), 0.f);
                sideways *= speed / std::max(-hit.velocity.z(), sideways.length());
                sideways += away * 38.f;
                if (sideways.length2() < 1.f)
                    sideways = away;
                const osg::Vec3f velocity(sideways.x(), sideways.y(), -speed);
                applyNpcKickImpl(ptr, velocity, {}, false, true, false, false, {}, &hit.point);
                mDynamicImpactCooldowns[ref] = 0.35f;
            }
            else
            {
                osg::Vec3f horiz(hit.velocity.x(), hit.velocity.y(), 0.f);
                if (horiz.normalize() < 1e-3f)
                {
                    horiz.set(hit.normal.x(), hit.normal.y(), 0.f);
                    if (horiz.normalize() < 1e-3f)
                        horiz = away;
                }
                if (entry.reaction == FallingImpact::Reaction::Knockdown)
                {
                    const float knockSpeed = std::clamp(speed * 2.6f, 175.f, 340.f);
                    const osg::Vec3f velocity = horiz * knockSpeed + osg::Vec3f(0.f, 0.f, knockSpeed * 0.16f);
                    applyNpcKickImpl(ptr, velocity, {}, false, true, false, false, {}, &hit.point);
                    mDynamicImpactCooldowns[ref] = 0.35f;
                }
                else
                {
                    const float staggerSpeed = std::clamp(speed * 3.8f, 120.f, 260.f);
                    const osg::Vec3f velocity = horiz * staggerSpeed + osg::Vec3f(0.f, 0.f, staggerSpeed * 0.22f);
                    applyNpcKickImpl(ptr, velocity, {}, false, false, false, false, {}, &hit.point);
                    mDynamicImpactCooldowns[ref] = 0.30f;
                }
            }
        }
    }

    void PhysicsSystem::processSuperKickContacts()
    {
        if (mSuperKickSources.empty()) return;
        const auto contacts = mTaskScheduler->takeSuperKickContacts();
        for (const auto& contact : contacts)
        {
            const auto source = std::find_if(mSuperKickSources.begin(), mSuperKickSources.end(),
                [&](const auto& item) { return item.second.kickId == contact.token; });
            if (source == mSuperKickSources.end()) continue;
            const auto attacker = source->second.attacker;
            MWWorld::Ptr target;
            for (const auto& [ref, actor] : mActors)
                if (actor->getCollisionObject() == contact.actor)
                { target = actor->getPtr(); break; }
            bool applied = false;
            if (!target.isEmpty() && target.getClass().isActor() && target != MWMechanics::getPlayer()
                && target.getRefData().isEnabled() && !target.getClass().getCreatureStats(target).isDead())
                if (const auto* actor = getActor(target); actor && actor->isActive() && !actor->isRagdoll())
                    applied = applyNpcKickImpl(target, contact.transfer, attacker, false, true, true);
            // World equipment release may move references. Resolve the source
            // again instead of holding iterators across a main-thread World call.
            const auto current = std::find_if(mSuperKickSources.begin(), mSuperKickSources.end(),
                [&](const auto& item) { return item.second.kickId == contact.token; });
            if (current != mSuperKickSources.end())
            {
                if (applied) ++current->second.knockdowns;
                else ++current->second.rejectedContacts;
            }
            if (applied) mSuperKickVictims[target.mRef] = contact.token;
        }
        refreshSuperKickActors();
    }

    bool PhysicsSystem::detachNpcRagdollHead(const MWWorld::Ptr& ptr, const osg::Vec3f& cutVelocity,
        const osg::Vec3f& headAngularImpulse, bool corpseCut, bool restoreLegacy)
    {
        if (ptr == MWMechanics::getPlayer() || !ptr.getClass().isActor()
            || !ptr.getClass().getCreatureStats(ptr).isDead())
            return false;
        const auto found = mRagdolls.find(ptr.mRef);
        if (found == mRagdolls.end())
            return false;
        const auto* animation = dynamic_cast<MWRender::NpcAnimation*>(
            MWBase::Environment::get().getWorld()->getAnimation(ptr));
        if (!found->second->detachHead(cutVelocity, headAngularImpulse, corpseCut,
                animation ? animation->getDetachedHeadNode() : nullptr))
            return false;
        if (const auto* actor = dynamic_cast<const MWRender::ActorAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(ptr)))
            found->second->updateDetachedLimbShapes(actor->getDetachedLimbGeometry());
        if (restoreLegacy && found->second->isCreature())
            found->second->fitRestoredFragments();
        return true;
    }

    bool PhysicsSystem::detachNpcRagdollTorso(const MWWorld::Ptr& ptr, const osg::Vec3f& cutVelocity,
        const osg::Vec3f& upperSeparation, const std::string& savedPose, bool corpseCut)
    {
        if (ptr == MWMechanics::getPlayer() || !ptr.getClass().isActor()
            || !ptr.getClass().getCreatureStats(ptr).isDead()) return false;
        const auto found = mRagdolls.find(ptr.mRef);
        if (found == mRagdolls.end() || !found->second->detachTorso(cutVelocity, upperSeparation, savedPose, corpseCut)) return false;
        if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr))
        {
            if (const auto* actor = dynamic_cast<const MWRender::ActorAnimation*>(animation))
                found->second->updateDetachedLimbShapes(actor->getDetachedLimbGeometry());
            if (!savedPose.empty())
                for (const auto& [bone, matrix] : found->second->getBonePosesRef(1.f))
                    animation->setBoneWorldMatrix(bone, matrix);
        }
        return true;
    }

    std::string PhysicsSystem::getNpcRagdollPoseData(const MWWorld::Ptr& ptr) const
    {
        const auto found = mRagdolls.find(ptr.mRef);
        return found == mRagdolls.end() ? std::string{} : found->second->getPoseData();
    }

    std::string PhysicsSystem::getNpcBisectionPoseData(const MWWorld::Ptr& ptr) const
    {
        const auto found = mRagdolls.find(ptr.mRef);
        return found == mRagdolls.end() ? std::string() : found->second->getBisectionPoseData();
    }

    bool PhysicsSystem::detachNpcRagdollLimbs(const MWWorld::Ptr& ptr, unsigned mask,
        const osg::Vec3f& cutVelocity, const std::string& savedPose, std::string_view bonePose)
    {
        if (ptr == MWMechanics::getPlayer() || !ptr.getClass().isActor()
            || !ptr.getClass().getCreatureStats(ptr).isDead()) return false;
        const auto found = mRagdolls.find(ptr.mRef);
        if (found == mRagdolls.end() || !found->second->detachLimbs(mask, cutVelocity, savedPose, bonePose)) return false;
        if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr))
        {
            if (const auto* actor = dynamic_cast<const MWRender::ActorAnimation*>(animation))
                found->second->updateDetachedLimbShapes(actor->getDetachedLimbGeometry());
            if (!savedPose.empty())
            {
                if (!found->second->isCreature() || !savedPose.starts_with("LSP3"))
                    found->second->fitRestoredFragments();
                for (const auto& [bone, matrix] : found->second->getBonePosesRef(1.f))
                    animation->setBoneWorldMatrix(bone, matrix);
            }
        }
        return true;
    }

    std::pair<std::string, std::string> PhysicsSystem::getNpcCutPoses(const MWWorld::Ptr& ptr) const
    {
        const auto found = mRagdolls.find(ptr.mRef);
        if (found == mRagdolls.end())
            return {};
        return { found->second->getAssemblyPose(), found->second->getFragmentPose() };
    }

    bool PhysicsSystem::restoreNpcCutPose(const MWWorld::Ptr& ptr, std::string_view pose)
    {
        const auto found = mRagdolls.find(ptr.mRef);
        if (found == mRagdolls.end() || !found->second->restoreFragmentPose(pose))
            return false;
        if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr))
            for (const auto& [bone, matrix] : found->second->getBonePosesRef(1.f))
                animation->setBoneWorldMatrix(bone, matrix);
        return true;
    }

    std::pair<std::string, std::string> PhysicsSystem::getNpcLimbSeveringPoseData(const MWWorld::Ptr& ptr) const
    {
        const auto found = mRagdolls.find(ptr.mRef);
        if (found == mRagdolls.end())
            return {};
        const auto& rig = *found->second;
        // Only creature constraints are fitted to the animated rest
        // frame. The NPC cut must be built on the joined skin before any
        // physics pose is published (including the old assembly pose).
        return { rig.getLimbSeveringPoseData(), rig.isCreature() ? rig.getAssemblyPose() : std::string{} };
    }

    MWWorld::RagdollStatus PhysicsSystem::getNpcRagdollStatus(const MWWorld::Ptr& ptr) const
    {
        const auto found = mRagdolls.find(ptr.mRef);
        if (found == mRagdolls.end())
            return {};
        const auto& body = *found->second;
        return { true, body.isHeadDetached(), body.isTorsoDetached(), body.getSeveredLimbsMask(), body.partCount() };
    }

    namespace
    {
        constexpr std::size_t sSeveredHandPartBase = 10000;

        bool isSeveredHandPart(std::size_t part)
        {
            return part >= sSeveredHandPartBase && part < sSeveredHandPartBase + 2;
        }

        unsigned severedHandSideFromPart(std::size_t part)
        {
            return static_cast<unsigned>(part - sSeveredHandPartBase);
        }

        template <class Fn>
        void forEachDynamicSeveredHand(const std::vector<std::weak_ptr<Actor>>& owners,
            const MWWorld::Ptr& heldObject, unsigned heldFragment, Fn&& fn)
        {
            for (const auto& weakOwner : owners)
            {
                const auto owner = weakOwner.lock();
                if (!owner)
                    continue;
                const auto ownerPtr = owner->getPtr();
                if (!ownerPtr.isInCell() || !ownerPtr.getRefData().isEnabled())
                    continue;
                for (unsigned side = 0; side < 2; ++side)
                {
                    JPH::Body* body = owner->getDetachedHandBodyBySide(side);
                    if (!body || !body->IsInBroadPhase() || !body->IsDynamic())
                        continue;
                    const unsigned handFrag = side ? Actor::RightHandFragment : Actor::LeftHandFragment;
                    if (ownerPtr == heldObject && heldFragment == handFrag)
                        continue;
                    fn(ownerPtr, *owner, side, handFrag, body);
                }
            }
        }

        JPH::Body* findNearestSeveredHand(const Actor& actor, const MWWorld::Ptr& target,
            const MWWorld::Ptr& heldObject, unsigned heldFragment, const osg::Vec3f& point, float& bestDist2)
        {
            JPH::Body* best = nullptr;
            const JPH::RVec3 jphPt(point.x(), point.y(), point.z());
            for (unsigned side = 0; side < 2; ++side)
            {
                JPH::Body* body = actor.getDetachedHandBodyBySide(side);
                if (!body || !body->IsInBroadPhase() || !body->IsDynamic())
                    continue;
                const unsigned handFrag = side ? Actor::RightHandFragment : Actor::LeftHandFragment;
                if (target == heldObject && heldFragment == handFrag)
                    continue;
                const float d2 = JPH::Vec3(body->GetCenterOfMassPosition() - jphPt).LengthSq();
                if (d2 < bestDist2)
                {
                    bestDist2 = d2;
                    best = body;
                }
            }
            return best;
        }

        bool applySeveredHandVelocity(
            JPH::BodyInterface& bodies, JPH::Body* body, const osg::Vec3f& velocity, const osg::Vec3f& point)
        {
            if (!body || !body->IsInBroadPhase() || !body->IsDynamic())
                return false;
            const auto id = body->GetID();
            const JPH::Vec3 v = Misc::Convert::toJolt<JPH::Vec3>(velocity);
            const JPH::Vec3 r = Misc::Convert::toJolt<JPH::Vec3>(point) - JPH::Vec3(body->GetCenterOfMassPosition());
            JPH::Vec3 ang = r.Cross(v) * 0.08f;
            if (ang.LengthSq() < 16.f)
            {
                JPH::Vec3 spinAxis(-v.GetY(), v.GetX(), 0.f);
                if (spinAxis.LengthSq() > 1e-4f)
                    ang = spinAxis.Normalized() * std::clamp(v.Length() * 0.03f, 5.f, 18.f);
                else
                    ang = JPH::Vec3(6.f, 4.f, 2.f);
            }
            const float angLen = ang.Length();
            if (angLen > 24.f)
                ang *= 24.f / angLen;
            bodies.SetLinearAndAngularVelocity(id, v, ang);
            bodies.ActivateBody(id);
            return true;
        }
    }

    MWWorld::Ptr PhysicsSystem::kickNpcRagdoll(const osg::Vec3f& origin, const osg::Vec3f& forward, float reach,
        float minimumDot, const osg::Vec3f& velocity, bool& headHit, osg::Vec3f& hitPoint, std::size_t& hitPart)
    {
        headHit = false;
        Ragdoll* best = nullptr;
        Actor* bestHandOwner = nullptr;
        JPH::Body* bestHandBody = nullptr;
        std::size_t bestPart = 0;
        float bestDistance = -1.f;
        for (const auto& [ref, ragdoll] : mRagdolls)
        {
            std::size_t part = 0;
            osg::Vec3f point;
            const float distance = ragdoll->findKickPart(origin, forward, reach, minimumDot, part, point);
            if (distance >= 0.f && (!best || distance < bestDistance))
            {
                best = ragdoll.get();
                bestPart = part;
                bestDistance = distance;
                hitPoint = point;
            }
        }
        if (!mSeveredHandOwners.empty())
        {
            const bool holding = hasHeldObject();
            const MWWorld::Ptr heldObject = holding ? mHeldObject : MWWorld::Ptr();
            const unsigned heldFragment = holding ? mHeldFragment : 0u;
            const auto& world = mTaskScheduler->world();
            forEachDynamicSeveredHand(mSeveredHandOwners, heldObject, heldFragment,
                [&](const MWWorld::Ptr&, Actor& owner, unsigned side, unsigned, JPH::Body* body) {
                    osg::Vec3f point;
                    const float distance = findBodyKickHit(world, *body,
                        Misc::Convert::toOsg(body->GetCenterOfMassPosition()), origin, forward, reach, minimumDot,
                        bestDistance, point);
                    if (distance >= 0.f)
                    {
                        best = nullptr;
                        bestHandOwner = &owner;
                        bestHandBody = body;
                        bestPart = sSeveredHandPartBase + side;
                        bestDistance = distance;
                        hitPoint = point;
                    }
                });
        }
        if (bestHandOwner && bestHandBody)
        {
            if (!applySeveredHandVelocity(mTaskScheduler->bodies(), bestHandBody, velocity, hitPoint))
                return {};
            hitPart = bestPart;
            return bestHandOwner->getPtr();
        }
        if (!best)
            return {};
        headHit = best->isDetachedHeadPart(bestPart);
        if (!best->applyKick(bestPart, velocity, hitPoint)) return {};
        hitPart = bestPart;
        return best->getPtr();
    }

    float PhysicsSystem::sweepKickRagdoll(const osg::Vec3f& hip, const osg::Vec3f& from, const osg::Vec3f& to,
        float radius, MWWorld::Ptr& outCorpse, std::size_t& outPart, osg::Vec3f& outPoint, bool& outHeadHit) const
    {
        float bestFraction = -1.f;
        const Ragdoll* best = nullptr;
        MWWorld::Ptr bestHandPtr;
        std::size_t bestPart = 0;
        osg::Vec3f bestPoint;
        for (const auto& [ref, ragdoll] : mRagdolls)
        {
            if (!ragdoll)
                continue;
            std::size_t part = 0;
            osg::Vec3f point;
            const float frac = ragdoll->sweepKickBoot(hip, from, to, radius, part, point);
            if (frac >= 0.f && (bestFraction < 0.f || frac < bestFraction))
            {
                bestFraction = frac;
                best = ragdoll.get();
                bestPart = part;
                bestPoint = point;
            }
        }
        if (!mSeveredHandOwners.empty())
        {
            const auto jFrom = Misc::Convert::toJolt<JPH::RVec3>(from);
            const auto jTo = Misc::Convert::toJolt<JPH::RVec3>(to);
            const JPH::Vec3 disp(jTo - jFrom);
            const float r = std::max(radius, 0.5f);
            JPH::SphereShape sphere(r);
            sphere.SetEmbedded();
            JPH::ShapeCastSettings castSettings;
            castSettings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
            castSettings.mBackFaceModeConvex = JPH::EBackFaceMode::CollideWithBackFaces;
            castSettings.mReturnDeepestPoint = true;
            const JPH::RShapeCast shapeCast(&sphere, JPH::Vec3::sReplicate(1.f), JPH::RMat44::sTranslation(jFrom), disp);
            const bool holding = hasHeldObject();
            const MWWorld::Ptr heldObject = holding ? mHeldObject : MWWorld::Ptr();
            const unsigned heldFragment = holding ? mHeldFragment : 0u;
            const auto& world = mTaskScheduler->world();
            forEachDynamicSeveredHand(mSeveredHandOwners, heldObject, heldFragment,
                [&](const MWWorld::Ptr& ownerPtr, Actor&, unsigned side, unsigned, JPH::Body* body) {
                    osg::Vec3f point;
                    const float frac = sweepBodyKickBoot(
                        world, *body, shapeCast, castSettings, from, hip, bestFraction, point);
                    if (frac >= 0.f)
                    {
                        bestFraction = frac;
                        best = nullptr;
                        bestHandPtr = ownerPtr;
                        bestPart = sSeveredHandPartBase + side;
                        bestPoint = point;
                    }
                });
        }
        if (!bestHandPtr.isEmpty())
        {
            outCorpse = bestHandPtr;
            outPart = bestPart;
            outPoint = bestPoint;
            outHeadHit = false;
            return bestFraction;
        }
        if (!best)
            return -1.f;
        outCorpse = best->getPtr();
        outPart = bestPart;
        outPoint = bestPoint;
        outHeadHit = best->isDetachedHeadPart(bestPart);
        return bestFraction;
    }

    bool PhysicsSystem::applyNpcRagdollKickPart(const MWWorld::Ptr& ptr, std::size_t part,
        const osg::Vec3f& velocity, const osg::Vec3f& point)
    {
        if (isSeveredHandPart(part))
        {
            Actor* actor = getActor(ptr);
            JPH::Body* body = actor ? actor->getDetachedHandBodyBySide(severedHandSideFromPart(part)) : nullptr;
            return applySeveredHandVelocity(mTaskScheduler->bodies(), body, velocity, point);
        }
        const auto found = mRagdolls.find(ptr.mRef);
        if (found == mRagdolls.end() || !found->second)
            return false;
        return found->second->applyKick(part, velocity, point);
    }

    std::vector<osg::Vec3f> PhysicsSystem::getNpcRagdollDynamics(const MWWorld::Ptr& ptr) const
    {
        auto it=mRagdolls.find(ptr.mRef); if (it==mRagdolls.end()) return {};
        auto out=it->second->getDynamics();
        auto push=mPushRagdolls.find(ptr.mRef);
        out.emplace_back(push!=mPushRagdolls.end(),push==mPushRagdolls.end()?0.f:push->second.age,it->second->initialRotationError());
        out.emplace_back(it->second->initialMatrixError(),0,0);
        out.push_back(it->second->getLandingState());
        out.emplace_back(push==mPushRagdolls.end()?0.f:push->second.settled,
            push==mPushRagdolls.end()?0.f:push->second.unsupported,
            push!=mPushRagdolls.end() && push->second.supported);
        const auto head = it->second->getHeadState();
        out.insert(out.end(), head.begin(), head.end());
        return out;
    }

    bool PhysicsSystem::isNpcGroundedRagdoll(const MWWorld::Ptr& ptr) const
    {
        const auto found = mPushRagdolls.find(ptr.mRef);
        return found != mPushRagdolls.end() && found->second.supported;
    }

    std::map<std::string, double> PhysicsSystem::getNpcRagdollEnhancementState(const MWWorld::Ptr& ptr) const
    {
        const auto found = mRagdolls.find(ptr.mRef);
        if (found == mRagdolls.end())
            return {};
        auto state = found->second->getEnhancementState();
        state["standingActors"] = std::count_if(mActors.begin(), mActors.end(),
            [&ptr](const auto& entry) { return entry.second->getStandingOnPtr() == ptr; });
        return state;
    }

    bool PhysicsSystem::applyNpcRagdollImpact(const MWWorld::Ptr& ptr, std::size_t part,
        const osg::Vec3f& point, const osg::Vec3f& impulse, std::uint64_t id)
    {
        const auto found = mRagdolls.find(ptr.mRef);
        return found != mRagdolls.end() && found->second->applyImpact(part, point, impulse, id);
    }

    bool PhysicsSystem::applyNpcRagdollGroundFinisherImpulse(const MWWorld::Ptr& ptr,
        const osg::Vec3f& point, float strength, bool pullOut)
    {
        if (!Settings::game().mBrutalRagdoll || ptr.isEmpty() || !point.valid())
            return false;
        const auto found = mRagdolls.find(ptr.mRef);
        if (found == mRagdolls.end() || !found->second)
            return false;
        return found->second->applyGroundFinisherImpulse(point, strength, pullOut);
    }

    bool PhysicsSystem::applyMeleeRagdollHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& weapon,
        int attackType, float attackStrength, bool charged, bool weak, bool slashRight,
        const osg::Vec3f& origin, const osg::Vec3f& forward, float reach)
    {
        if (!Settings::game().mBrutalRagdoll || (mRagdolls.empty() && mSeveredHandOwners.empty())
            || attacker.isEmpty() || !attacker.isInCell() || !origin.valid() || !forward.valid() || reach <= 1.f)
            return false;

        // Avoid firing the 7-ray ragdoll fan on empty-air missed swings when all
        // active ragdolls in the world are far outside melee range.
        bool anyRagdollNearby = !mSeveredHandOwners.empty();
        if (!anyRagdollNearby)
        {
            const float maxRagDist2 = (reach + 220.f) * (reach + 220.f);
            for (const auto& [_, ragdoll] : mRagdolls)
            {
                if (!ragdoll)
                    continue;
                if (ragdoll->isHeadDetached() || ragdoll->getSeveredLimbsMask())
                {
                    anyRagdollNearby = true;
                    break;
                }
                const MWWorld::Ptr p = ragdoll->getPtr();
                if (!p.isEmpty() && p.isInCell()
                    && (p.getRefData().getPosition().asVec3() - origin).length2() <= maxRagDist2)
                {
                    anyRagdollNearby = true;
                    break;
                }
            }
        }
        if (!anyRagdollNearby)
            return false;

        osg::Vec3f dir = forward;
        if (dir.normalize() < 1e-3f)
            return false;
        osg::Vec3f right = dir ^ osg::Vec3f(0.f, 0.f, 1.f);
        if (right.normalize() < 1e-3f)
        {
            const float yaw = attacker.getRefData().getPosition().rot[2];
            right.set(std::cos(yaw), -std::sin(yaw), 0.f);
        }
        const osg::Vec3f up = right ^ dir;

        const Actor* attackerActor = getActor(attacker);
        const JPH::Body* ignoredAttacker = attackerActor ? attackerActor->getCollisionObject() : nullptr;

        // Build a compact attack-shaped 3D ray fan so looking down and swinging
        // at a lying corpse connects cleanly without hitting corpses while swinging in air.
        std::vector<osg::Vec3f> rays;
        rays.reserve(7);
        rays.push_back(dir);
        if (attackType == ESM::Weapon::AT_Slash)
        {
            for (const float angle : { -0.22f, -0.11f, 0.11f, 0.22f })
            {
                osg::Vec3f r = dir + right * angle;
                r.normalize();
                rays.push_back(r);
            }
            for (const float angle : { -0.10f, 0.10f })
            {
                osg::Vec3f r = dir + up * angle;
                r.normalize();
                rays.push_back(r);
            }
        }
        else if (attackType == ESM::Weapon::AT_Chop)
        {
            for (const float angle : { -0.22f, -0.11f, 0.11f, 0.22f })
            {
                osg::Vec3f r = dir + up * angle;
                r.normalize();
                rays.push_back(r);
            }
            for (const float angle : { -0.09f, 0.09f })
            {
                osg::Vec3f r = dir + right * angle;
                r.normalize();
                rays.push_back(r);
            }
        }
        else
        {
            for (const float angle : { -0.09f, 0.09f })
            {
                osg::Vec3f rx = dir + right * angle; rx.normalize(); rays.push_back(rx);
                osg::Vec3f ry = dir + up * angle; ry.normalize(); rays.push_back(ry);
            }
        }

        const ESM::RefId attackerSpace = attacker.getCell()->getCell()->getWorldSpace();
        bool hasBest = false;
        MWWorld::Ptr bestPtr;
        osg::Vec3f bestPoint, bestNormal(0.f, 0.f, 1.f);
        float bestFraction = 2.f;
        std::optional<std::size_t> bestHitPart;

        const bool holding = hasHeldObject();
        const MWWorld::Ptr heldObject = holding ? mHeldObject : MWWorld::Ptr();
        const unsigned heldFragment = holding ? mHeldFragment : 0u;

        for (std::size_t i = 0; i < rays.size(); ++i)
        {
            const auto ray = traceSurface(mTaskScheduler->world(), origin, origin + rays[i] * reach,
                Layers::SCENERY | Layers::DYNAMIC_WORLD, Layers::ACTOR | Layers::DYNAMIC_WORLD,
                JPH::IgnoreSingleBodyFilter(ignoredAttacker ? ignoredAttacker->GetID() : JPH::BodyID()));
            if (ray.fraction >= bestFraction)
                continue;
            const auto* hitObj = ray.body;
            if (!ray.hit || !hitObj || ray.hitObject.isEmpty())
                continue;
            if (const Actor* hitActor = getActor(ray.hitObject))
            {
                if (const unsigned handFrag = hitActor->detachedHandFragment(hitObj))
                {
                    const auto handPtr = hitActor->getPtr();
                    if (handPtr.isInCell() && handPtr.getRefData().isEnabled()
                        && handPtr.getCell()->getCell()->getWorldSpace() == attackerSpace
                        && !(handPtr == heldObject && heldFragment == handFrag))
                    {
                        hasBest = true;
                        bestPtr = handPtr;
                        bestPoint = ray.position;
                        bestNormal = ray.normal;
                        bestFraction = float(ray.fraction);
                        bestHitPart = sSeveredHandPartBase + Actor::detachedHandSide(handFrag);
                        if (i == 0)
                            break;
                        continue;
                    }
                }
            }
            const auto ragIt = mRagdolls.find(ray.hitObject.mRef);
            if (ragIt == mRagdolls.end() || !ragIt->second || mPushRagdolls.contains(ragIt->first))
                continue;
            const auto& ragdoll = ragIt->second;
            const auto& bodies = ragdoll->getCollisionBodies();
            const auto foundBody = std::find(bodies.begin(), bodies.end(), hitObj);
            if (foundBody == bodies.end())
                continue;
            const auto ragPtr = ragdoll->getPtr();
                if (!ragPtr.isInCell() || !ragPtr.getRefData().isEnabled()
                    || ragPtr.getCell()->getCell()->getWorldSpace() != attackerSpace)
                    continue;
                const auto& stats = ragPtr.getClass().getCreatureStats(ragPtr);
                if (!stats.isDead() || stats.mBrutalGroundFinisherVictim)
                    continue;
                if (ragPtr == heldObject && heldFragment != 0
                    && ragdoll->detachedFragment(hitObj) == heldFragment)
                    continue;
                hasBest = true;
                bestPtr = ragPtr;
                bestPoint = ray.position;
                bestNormal = ray.normal;
                bestFraction = float(ray.fraction);
                bestHitPart = static_cast<std::size_t>(std::distance(bodies.begin(), foundBody));
            // The fan fills in missed swings. A shoulder closer to a peripheral
            // ray must not steal a direct hit on the head under the crosshair.
            if (i == 0 && hasBest)
                break;
        }

        if (!hasBest)
            return false;

        return applySingleMeleeRagdollHit(attacker, weapon, bestPtr, bestPoint, bestNormal, dir, attackType,
            attackStrength, charged, weak, slashRight, -1, nullptr, bestHitPart);
    }

    bool PhysicsSystem::applySingleMeleeRagdollHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& weapon,
        const MWWorld::Ptr& target, const osg::Vec3f& contactPoint, const osg::Vec3f& contactNormal,
        const osg::Vec3f& forward, int attackType, float attackStrength, bool charged, bool weak, bool slashRight,
        int contactPart, const MWMechanics::MeleeSweepHitInfo* sweepInfo, std::optional<std::size_t> knownPart)
    {
        if (!Settings::game().mBrutalRagdoll || (mRagdolls.empty() && mSeveredHandOwners.empty())
            || attacker.isEmpty() || !attacker.isInCell()
            || target.isEmpty() || !target.isInCell() || !target.getRefData().isEnabled() || !contactPoint.valid()
            || !forward.valid())
            return false;
        const auto ragIt = mRagdolls.find(target.mRef);
        Ragdoll* bestRagdoll = (ragIt != mRagdolls.end() && ragIt->second && !mPushRagdolls.contains(ragIt->first))
            ? ragIt->second.get() : nullptr;
        const auto& stats = target.getClass().getCreatureStats(target);
        if (bestRagdoll && (!stats.isDead() || stats.mBrutalGroundFinisherVictim))
            bestRagdoll = nullptr;

        const bool holding = hasHeldObject();
        const MWWorld::Ptr heldObject = holding ? mHeldObject : MWWorld::Ptr();
        const unsigned heldFragment = holding ? mHeldFragment : 0u;

        Actor* handActor = getActor(target);
        JPH::Body* handBody = nullptr;
        if (knownPart && isSeveredHandPart(*knownPart))
        {
            handBody = handActor ? handActor->getDetachedHandBodyBySide(severedHandSideFromPart(*knownPart)) : nullptr;
            if (!handBody || !handBody->IsInBroadPhase() || !handBody->IsDynamic())
                return false;
        }
        else if (handActor && handActor->hasDetachedHands())
        {
            if (sweepInfo && sweepInfo->mHasSweepSegment
                && (sweepInfo->mSweepTo - sweepInfo->mSweepFrom).length2() > 1e-6f)
            {
                const std::array<MWWorld::Ptr, 1> onlyTarget{ target };
                const auto segHit = traceSurface(mTaskScheduler->world(), sweepInfo->mSweepFrom, sweepInfo->mSweepTo,
                    Layers::DYNAMIC_WORLD, Layers::ACTOR | Layers::DYNAMIC_WORLD,
                    RayFilter({}, onlyTarget, Layers::ACTOR | Layers::DYNAMIC_WORLD));
                if (segHit.hit && segHit.body)
                {
                    if (const unsigned handFrag = handActor->detachedHandFragment(segHit.body))
                    {
                        if (!(target == heldObject && heldFragment == handFrag))
                            handBody = handActor->getDetachedHandBody(handFrag);
                    }
                }
            }
            if (!handBody && !bestRagdoll)
            {
                float bestHandDist2 = 24.f * 24.f;
                handBody = findNearestSeveredHand(*handActor, target, heldObject, heldFragment, contactPoint, bestHandDist2);
            }
        }
        if (!handBody && !bestRagdoll)
            return false;

        std::size_t bestPart = 0;
        if (!handBody)
        {
            const auto& bodies = bestRagdoll->getCollisionBodies();
            if (bodies.empty())
                return false;
            float bestDist2 = std::numeric_limits<float>::infinity();
            if (knownPart && *knownPart < bodies.size() && bodies[*knownPart]
                && !(target == heldObject && heldFragment != 0
                    && bestRagdoll->detachedFragment(bodies[*knownPart]) == heldFragment))
            {
                bestPart = *knownPart;
                bestDist2 = 0.f;
            }
            else if (sweepInfo && sweepInfo->mHasSweepSegment
                && (sweepInfo->mSweepTo - sweepInfo->mSweepFrom).length2() > 1e-6f)
            {
                // Resolve the exact struck Jolt body directly from the winning sweep segment so
                // hitting a detached head/limb lying beside the body never steals the hit to the torso.
                const std::array<MWWorld::Ptr, 1> onlyTarget{ target };
                const auto segHit = traceSurface(mTaskScheduler->world(), sweepInfo->mSweepFrom, sweepInfo->mSweepTo,
                    Layers::DYNAMIC_WORLD, Layers::ACTOR | Layers::DYNAMIC_WORLD,
                    RayFilter({}, onlyTarget, Layers::ACTOR | Layers::DYNAMIC_WORLD));
                if (segHit.hit && segHit.body)
                {
                    const auto found = std::find(bodies.begin(), bodies.end(), segHit.body);
                    if (found != bodies.end()
                        && !(target == heldObject && heldFragment != 0
                            && bestRagdoll->detachedFragment(*found) == heldFragment))
                    {
                        bestPart = static_cast<std::size_t>(std::distance(bodies.begin(), found));
                        bestDist2 = 0.f;
                    }
                }
            }
            if (!std::isfinite(bestDist2))
            {
                const JPH::RVec3 jphPt(contactPoint.x(), contactPoint.y(), contactPoint.z());
                for (std::size_t i = 0; i < bodies.size(); ++i)
                {
                    const JPH::Body* body = bodies[i];
                    if (!body)
                        continue;
                    if (target == heldObject && heldFragment != 0 && bestRagdoll->detachedFragment(body) == heldFragment)
                        continue;
                    const JPH::Vec3 diff = JPH::Vec3(body->GetCenterOfMassPosition() - jphPt);
                    const float d2 = diff.LengthSq();
                    if (d2 < bestDist2)
                    {
                        bestDist2 = d2;
                        bestPart = i;
                    }
                }
                if (handActor && handActor->hasDetachedHands())
                    if (JPH::Body* closer = findNearestSeveredHand(
                            *handActor, target, heldObject, heldFragment, contactPoint, bestDist2))
                        handBody = closer;
            }
            if (!std::isfinite(bestDist2))
                return false;
        }

        osg::Vec3f dir = forward;
        if (dir.normalize() < 1e-3f)
            return false;
        osg::Vec3f right = dir ^ osg::Vec3f(0.f, 0.f, 1.f);
        if (right.normalize() < 1e-3f)
        {
            const float yaw = attacker.getRefData().getPosition().rot[2];
            right.set(std::cos(yaw), -std::sin(yaw), 0.f);
        }
        const MWWorld::Ptr bestPtr = target;
        const osg::Vec3f bestPoint = contactPoint;
        osg::Vec3f bestNormal = contactNormal;
        if (bestNormal.normalize() < 1e-4f)
            bestNormal.set(0.f, 0.f, 1.f);

        osg::Vec3f horizForward(dir.x(), dir.y(), 0.f);
        if (horizForward.normalize() < 1e-3f)
        {
            const float yaw = attacker.getRefData().getPosition().rot[2];
            horizForward.set(std::sin(yaw), std::cos(yaw), 0.f);
        }
        osg::Vec3f pushDir;
        if (attackType == ESM::Weapon::AT_Slash)
        {
            const float sideSign = slashRight ? -1.f : 1.f;
            pushDir = right * (sideSign * 0.80f) + horizForward * 0.45f;
        }
        else if (attackType == ESM::Weapon::AT_Chop)
            pushDir = horizForward * 0.85f;
        else
            pushDir = horizForward;
        if (pushDir.normalize() < 1e-3f)
            pushDir = horizForward;

        float weight = 2.f;
        if (!weapon.isEmpty() && weapon.getType() == ESM::REC_WEAP)
            weight = std::clamp(weapon.get<ESM::Weapon>()->mBase->mData.mWeight, 1.f, 45.f);
        const float weightScale = std::clamp(0.75f + std::sqrt(weight) * 0.14f, 0.85f, 1.65f);
        const float chargeScale = weak ? 0.50f
            : (charged ? 1.35f : (0.70f + 0.40f * std::clamp(attackStrength, 0.f, 1.f)));
        const float localSpeed = std::clamp(190.f * weightScale * chargeScale, 100.f, 420.f);
        const float carrySpeed = std::clamp(65.f * weightScale * chargeScale, 30.f, 190.f);
        const float localLift = std::clamp(localSpeed * 0.22f, 18.f, 80.f);
        const float carryLift = std::clamp(carrySpeed * 0.24f, 12.f, 45.f);

        const osg::Vec3f localDeltaV = pushDir * localSpeed + osg::Vec3f(0.f, 0.f, localLift);
        const osg::Vec3f carryDeltaV = pushDir * carrySpeed + osg::Vec3f(0.f, 0.f, carryLift);
        if (handBody)
        {
            if (!applySeveredHandVelocity(mTaskScheduler->bodies(), handBody, localDeltaV, bestPoint))
                return false;
        }
        else if (!bestRagdoll->applyCorpseImpulse(bestPart, bestPoint, localDeltaV, carryDeltaV, true))
            return false;

        const bool werewolfAttacker = !attacker.isEmpty() && attacker.getClass().isNpc()
            && attacker.getClass().getNpcStats(attacker).isWerewolf();
        const bool meleeWeaponCut = !weapon.isEmpty() && weapon.getType() == ESM::REC_WEAP
            && (attackType == ESM::Weapon::AT_Slash || attackType == ESM::Weapon::AT_Chop);
        if (!handBody && Settings::game().mBrutalEnabled && Settings::game().mBrutalDismemberment
            && (meleeWeaponCut || werewolfAttacker))
        {
            const unsigned allowedMask = bestRagdoll->corpseFragmentZoneMask(bestPart);
            if (allowedMask != 0u)
            {
                const unsigned fallbackZone = bestRagdoll->classifyCorpseHitZone(bestPart, bestPoint);
                const std::string_view kind = attackType == ESM::Weapon::AT_Slash ? "slash"
                    : attackType == ESM::Weapon::AT_Chop                          ? "chop"
                                                                                  : "thrust";
                MWBase::Environment::get().getLuaManager()->corpseMeleeHit(
                    attacker, bestPtr, weapon, kind, charged, weak, bestPoint, pushDir,
                    contactPart, sweepInfo, allowedMask, fallbackZone);
            }
        }

        // Play at the actual hit point rather than bestPtr: detached heads and severed limbs
        // can lie far from the corpse reference, where attaching to bestPtr attenuates the hit.
        MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();
        const float hitPitch = charged ? 0.92f : 1.02f;
        const bool redBlood = (bestPtr.getType() == ESM::NPC::sRecordId && bestPtr.get<ESM::NPC>()->mBase->mBloodType == 0)
            || (bestPtr.getType() == ESM::Creature::sRecordId && bestPtr.get<ESM::Creature>()->mBase->mBloodType == 0);
        const bool metallicCorpse = bestPtr.getType() == ESM::Creature::sRecordId
            && bestPtr.get<ESM::Creature>()->mBase->mBloodType == 2;
        if (metallicCorpse)
        {
            if (!sndMgr->playSound3D(bestPoint, ESM::RefId::stringRefId("Brutal Sword Stone"), 0.75f, hitPitch))
                sndMgr->playSound3D(bestPoint, ESM::RefId::stringRefId("Heavy Armor Hit"), 0.85f, hitPitch);
        }
        else if (!redBlood
            || !sndMgr->playSound3D(bestPoint, ESM::RefId::stringRefId("Brutal Flesh Hit"), 0.85f, hitPitch))
            sndMgr->playSound3D(bestPoint, ESM::RefId::stringRefId("Health Damage"), 0.85f, hitPitch);
        if (Settings::game().mBrutalEnabled && redBlood)
        {
            const auto world = MWBase::Environment::get().getWorld();
            const std::string_view kind = attackType == ESM::Weapon::AT_Slash ? "slash"
                : attackType == ESM::Weapon::AT_Chop ? "chop" : "thrust";
            if (Settings::game().mNpcBloodDecals)
                if (auto* anim = dynamic_cast<MWRender::ActorAnimation*>(world->getAnimation(bestPtr)))
                    if (anim->addBloodDecal(bestPoint, bestNormal, kind, charged, -1))
                        MWBase::Environment::get().getLuaManager()->storeNpcBloodDecals(bestPtr, anim->getBloodDecalData());
            if (Settings::game().mBrutalWeaponBlood && !weapon.isEmpty() && attacker.getClass().isNpc())
                if (auto* attackerNpc = dynamic_cast<MWRender::NpcAnimation*>(world->getAnimation(attacker)))
                {
                    bool left = false;
                    if (attacker.getClass().hasInventoryStore(attacker))
                    {
                        auto& inv = attacker.getClass().getInventoryStore(attacker);
                        const auto it = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                        left = it != inv.end() && *it == weapon;
                    }
                    attackerNpc->addWeaponBlood(bestPoint, kind, charged, left);
                }
        }
        return true;
    }

    namespace
    {
        unsigned heldFragmentBitMask(unsigned heldFragment)
        {
            if (heldFragment == Ragdoll::HeadFragment) return 1u << 6;
            if (heldFragment == 1u) return 1u << 1;
            if (heldFragment == 2u) return 1u << 2;
            if (heldFragment == 4u) return 1u << 3;
            if (heldFragment == 8u) return 1u << 4;
            return 0u;
        }
    }

    bool PhysicsSystem::applyProjectileRagdollHit(const MWWorld::Ptr& target, const osg::Vec3f& hitPosition,
        const osg::Vec3f& velocity, const MWWorld::Ptr& projectile)
    {
        if (!Settings::game().mBrutalRagdoll || target.isEmpty() || !hitPosition.valid() || !velocity.valid())
            return false;
        const auto ragIt = mRagdolls.find(target.mRef);
        Ragdoll* ragdoll = (ragIt != mRagdolls.end() && ragIt->second && !mPushRagdolls.contains(target.mRef))
            ? ragIt->second.get() : nullptr;
        const auto& stats = target.getClass().getCreatureStats(target);
        if (ragdoll && (!stats.isDead() || stats.mBrutalGroundFinisherVictim))
            ragdoll = nullptr;
        const bool holding = hasHeldObject();
        const MWWorld::Ptr heldObject = holding ? mHeldObject : MWWorld::Ptr();
        const unsigned heldFragment = holding ? mHeldFragment : 0u;
        Actor* handActor = getActor(target);
        JPH::Body* hitHand = nullptr;
        if (handActor && handActor->hasDetachedHands())
        {
            float bestDist2 = 20.f * 20.f;
            if (ragdoll)
            {
                // Only route a projectile hit on a corpse to a detached hand when the hand
                // is actually closer to the impact point than every resident corpse body.
                const JPH::RVec3 jphHit(hitPosition.x(), hitPosition.y(), hitPosition.z());
                for (const JPH::Body* body : ragdoll->getCollisionBodies())
                {
                    if (!body || !body->IsInBroadPhase())
                        continue;
                    if (target == heldObject && heldFragment != 0 && ragdoll->detachedFragment(body) == heldFragment)
                        continue;
                    const float d2 = JPH::Vec3(body->GetCenterOfMassPosition() - jphHit).LengthSq();
                    if (d2 < bestDist2)
                        bestDist2 = d2;
                }
            }
            hitHand = findNearestSeveredHand(*handActor, target, heldObject, heldFragment, hitPosition, bestDist2);
        }
        if (!hitHand && !ragdoll)
            return false;

        osg::Vec3f dir = velocity;
        const float speed = dir.normalize();
        if (speed < 1.f)
            return false;

        const unsigned heldMask = (target == heldObject && heldFragment != 0)
            ? heldFragmentBitMask(heldFragment) : 0u;

        float weight = 0.2f;
        if (!projectile.isEmpty())
            weight = std::clamp(projectile.getClass().getWeight(projectile), 0.1f, 5.f);
        const float massScale = std::clamp(0.85f + std::sqrt(weight) * 0.25f, 0.90f, 1.35f);
        const float speedScale = std::clamp(speed / 2400.f, 0.35f, 1.40f);
        const float localSpeed = std::clamp(85.f * massScale * speedScale, 35.f, 135.f);
        const float carrySpeed = std::clamp(18.f * massScale * speedScale, 8.f, 32.f);

        osg::Vec3f pushDir = dir;
        if (pushDir.z() < -0.5f)
        {
            pushDir.z() *= 0.35f;
            if (pushDir.normalize() < 1e-3f)
                pushDir = dir;
        }
        const osg::Vec3f localDeltaV = pushDir * localSpeed + osg::Vec3f(0.f, 0.f, 14.f);
        const osg::Vec3f carryDeltaV = pushDir * carrySpeed + osg::Vec3f(0.f, 0.f, 6.f);
        if (hitHand)
            return applySeveredHandVelocity(mTaskScheduler->bodies(), hitHand, localDeltaV, hitPosition);
        return ragdoll->applyCorpseImpulseAtPoint(hitPosition, localDeltaV, carryDeltaV, true, heldMask);
    }

    void RagdollAnimationSample::commitPose(const osg::Vec3f& rootPosition, const CreatureRig* rig)
    {
        if (mRig != rig)
            bones.clear();
        mRig = rig;
        bones.swap(previousBones);
        mRootDelta = rootPosition - mRootPosition;
        mRootPosition = rootPosition;
        // A passive actor may skip frames after this pair was captured.
        mPoseInterval = elapsed;
        elapsed = 0.f;
    }

    Ragdoll::BoneMotion RagdollAnimationSample::motion(const CreatureRig* rig) const
    {
        if (previousBones.empty() || bones.empty() || mRig != rig)
            return {};
        return rig ? Ragdoll::sampleCreatureAnimationMotion(*rig, previousBones, bones, mRootDelta, mPoseInterval)
                   : Ragdoll::sampleAnimationMotion(previousBones, bones, mRootDelta, mPoseInterval);
    }

    void PhysicsSystem::sampleNpcRagdollAnimation(float duration)
    {
        if (!Settings::game().mRagdollEnhancement)
        { mRagdollAnimation.clear(); return; }
        if (!std::isfinite(duration) || duration <= 0.f)
        { mRagdollAnimation.clear(); return; }
        auto world = MWBase::Environment::get().getWorld();
        const MWWorld::Ptr playerPtr = MWMechanics::getPlayer();
        const bool hasPlayer = !playerPtr.isEmpty() && playerPtr.isInCell();
        const osg::Vec3f playerPos = hasPlayer ? playerPtr.getRefData().getPosition().asVec3() : osg::Vec3f();
        constexpr float maxPassiveSampleDistSq = 900.f * 900.f;
        bool rigBuildBudget = true; // Spread first-encounter rig work across sampling frames.
        for (const auto& [ref, actor] : mActors)
        {
            const auto ptr = actor->getPtr();
            const bool isNpc = ptr.getType() == ESM::REC_NPC_;
            const bool isCreature = ptr.getType() == ESM::REC_CREA;
            if ((!isNpc && !isCreature) || ptr == playerPtr
                || actor->isRagdoll() || !actor->isActive())
            { mRagdollAnimation.erase(ref); continue; }
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            if (stats.isDead())
            {
                // Scripted death observation can queue activation on a later
                // frame. Retain the last live velocity briefly, without sampling
                // a canned death animation or reviving stale loaded-corpse motion.
                if (const auto found = mRagdollAnimation.find(ref); found != mRagdollAnimation.end())
                {
                    found->second.deadAge += duration;
                    if (found->second.deadAge > .25f) mRagdollAnimation.erase(found);
                }
                // Warm uncached dead creature rigs on the main thread (at most one per frame)
                // so read-only Lua dismemberment queries succeed on corpses loaded from saves
                // or killed outside melee combat.
                if (isCreature && rigBuildBudget
                    && (!hasPlayer || (actor->getPosition() - playerPos).length2() <= maxPassiveSampleDistSq)
                    && tryFindCachedCreatureRig(ptr).mStatus == CachedCreatureRigStatus::Uncached)
                    findCreatureRig(ptr, &rigBuildBudget);
                continue;
            }
            auto& sample = mRagdollAnimation[ref];
            if (sample.deadAge > 0.f)
            {
                sample.bones.clear(); // resurrection starts a fresh sample pair
                sample.elapsed = 0.f;
                sample.deadAge = 0.f;
            }
            sample.elapsed += duration;
            // Keep the first pose and every nearby/combat pose. Stagger only the
            // subsequent 10 Hz samples of distant bystanders. The phase clock
            // must never replace the actual time between poses used for velocity.
            const bool passive = hasPlayer && !stats.getAiSequence().isInCombat()
                && (actor->getPosition() - playerPos).length2() > maxPassiveSampleDistSq;
            if (passive)
            {
                constexpr float period = .1f;
                if (sample.bones.empty() || sample.passiveDelay <= 0.f || duration >= period)
                {
                    // A coprime stride spreads even a small group loaded together.
                    mPassiveSampleSlot = (mPassiveSampleSlot + 13) % 32;
                    sample.passiveDelay = period * (mPassiveSampleSlot + .5f) / 32.f;
                }
                else
                {
                    sample.passiveDelay -= duration;
                    if (sample.passiveDelay > 0.f)
                        continue;
                    sample.passiveDelay += period;
                }
            }
            else
                sample.passiveDelay = 0.f;
            auto* animation = world->getAnimation(ptr);
            if (!animation) { mRagdollAnimation.erase(ref); continue; }
            const CreatureRig* rig = isCreature ? findCreatureRig(ptr, &rigBuildBudget) : nullptr;
            if (isCreature && !rig) { mRagdollAnimation.erase(ref); continue; }
            // Read the scene root through the same live world-path convention
            // as getBoneWorldMatrix, rather than mixing record/physics coordinates
            // with the evaluated rendered bones.
            const auto* root = ptr.getRefData().getBaseNode();
            if (!root) { mRagdollAnimation.erase(ref); continue; }
            const auto paths = root->getParentalNodePaths();
            if (paths.empty()) { mRagdollAnimation.erase(ref); continue; }
            const osg::Matrix rootWorld = SceneUtil::computeLocalToWorldUnmasked(paths.front());
            bool finiteRoot = true;
            for (int i = 0; i < 16; ++i)
                finiteRoot = finiteRoot && std::isfinite(static_cast<float>(rootWorld.ptr()[i]));
            if (!finiteRoot) { mRagdollAnimation.erase(ref); continue; }
            const osg::Vec3f renderedRootPosition = rootWorld.getTrans();

            // Reuse the common prefix of all bone paths within this pose only.
            // Apply transforms in the same order and precision as the unmasked
            // visitor. Unusual subgraphs retain OSG's original path selection.
            const auto boneWorld = [&](std::string_view name) -> std::optional<osg::Matrixf> {
                const auto* node = animation->getNode(name);
                if (!node)
                    return std::nullopt;
                std::array<const osg::Transform*, 32> chain;
                std::size_t count = 0;
                for (; node != root; node = node->getParent(0))
                {
                    if (node->getNumParents() != 1 || node->asCamera() || count == chain.size())
                        return animation->getBoneWorldMatrix(name);
                    if (const auto* transform = node->asTransform())
                        chain[count++] = transform;
                }
                auto matrix = rootWorld;
                while (count)
                    chain[--count]->computeLocalToWorldMatrix(matrix, nullptr);
                return osg::Matrixf(matrix);
            };
            // Overwrite the older pose, then rotate the pair only on success.
            auto& bones = sample.previousBones;
            // NPCs always overwrite the same required bones. Creature rigs can change.
            if (rig)
                bones.clear();
            bool missingBone = false;
            if (rig)
            {
                for (const auto& part : rig->mParts)
                {
                    const auto bone = boneWorld(part.mBone);
                    if (!bone) { missingBone = true; break; }
                    bones[part.mBone] = *bone;
                }
            }
            else
            {
                for (const auto& name : Ragdoll::getRequiredBones())
                {
                    const auto bone = boneWorld(name);
                    if (!bone) { missingBone = true; break; }
                    bones[name] = *bone;
                }
            }
            if (missingBone) { mRagdollAnimation.erase(ref); continue; }
            sample.commitPose(renderedRootPosition, rig);
        }
    }

    void PhysicsSystem::moveNpcRagdolls(float duration)
    {
        if (!Settings::game().mBrutalRagdoll)
        {
            mTaskScheduler->takeFallingHits();
            std::vector<MWWorld::Ptr> actors;
            for (const auto& [_, body] : mRagdolls) actors.push_back(body->getPtr());
            for (const auto& actor : actors)
            {
                stopNpcRagdoll(actor);
                MWBase::Environment::get().getMechanicsManager()->forceStateUpdate(actor);
            }
            mKickWatches.clear();
            mDynamicImpactCooldowns.clear();
            mWalkingFeet.clear();
            return;
        }

        auto world = MWBase::Environment::get().getWorld();
        if (!Settings::game().mBrutalDismemberment)
        {
            std::vector<MWWorld::Ptr> cuts;
            for (const auto& [_, body] : mRagdolls)
                if (body->isTorsoDetached() || body->getSeveredLimbsMask()
                    || (!body->getHeadState().empty() && body->getHeadState().front().x() != 0.f))
                    cuts.push_back(body->getPtr());
            for (const auto& actor : cuts)
            {
                stopNpcRagdoll(actor);
                MWBase::Environment::get().getMechanicsManager()->forceStateUpdate(actor);
            }
        }
        std::vector<KickWatch> watches;
        for (auto it=mKickWatches.begin();it!=mKickWatches.end();)
        {
            auto& watch=it->second; watch.age+=duration;
            auto* actor=getActor(watch.actor);
            if (!actor || watch.age>1.f || actor->isExternalVelocityResetPending()
                || watch.actor.getClass().getCreatureStats(watch.actor).isDead()
                || actor->getExternalVelocity()*watch.direction<20.f)
                it=mKickWatches.erase(it);
            else { watches.push_back(watch); ++it; }
        }
        for (const auto& watch:watches)
            if (auto* actor=getActor(watch.actor))
            {
                auto remaining=watch.direction*std::max(0.f,actor->getExternalVelocity()*watch.direction);
                remaining.z()=remaining.length()*watch.lift;
                applyNpcKick(watch.actor,remaining,watch.attacker,true);
            }
        // Otherwise the same frame may select either the old completed pose
        // (alpha=1) or a newly completed batch (residual alpha), depending on
        // worker timing. Include bodies just created by a ledge watch, wait once
        // for the whole group, then select one deterministic residual clock.
        for (auto it = mDynamicImpactCooldowns.begin(); it != mDynamicImpactCooldowns.end();)
        {
            it->second -= duration;
            if (it->second <= 0.f)
                it = mDynamicImpactCooldowns.erase(it);
            else
                ++it;
        }
        processSuperKickContacts();
        processFallingHits();
        updateFootContacts();
        struct Update
        {
            MWWorld::Ptr ptr;
            std::optional<osg::Vec3f> position;
            bool diedWhileDown;
        };
        struct PendingLandingHit
        {
            MWWorld::SafePtr target;
            MWWorld::SafePtr attacker;
            float damage = 0.f;
        };
        std::vector<Update> updates;
        std::vector<MWWorld::Ptr> cancel;
        std::vector<MWWorld::SafePtr> recover;
        std::vector<PendingLandingHit> pendingHits;
        auto& tel = mTaskScheduler->frameTelemetry();
        tel.ragdollPoseSyncs = 0;
        tel.ragdollBoneWrites = 0;
        tel.ragdollMoveObjectCalls = 0;
        for (const auto& [_, ragdoll] : mRagdolls)
        {
            ragdoll->setWater(mWaterEnabled, mWaterHeight);
            ragdoll->configureEnhancement();
            const auto ptr = ragdoll->getPtr();
            auto* animation = world->getAnimation(ptr);
            if ((!ptr.getClass().getCreatureStats(ptr).isDead() && !mPushRagdolls.contains(ptr.mRef)) || !animation || !animation->isRagdollPose())
            {
                cancel.push_back(ptr);
                continue;
            }
            // Looting armor rebuilds the visible cut even on a sleeping
            // corpse. The new shape may no longer be supported by the floor.
            if (ragdoll->hasDetachedFragments())
                if (const auto* actor = dynamic_cast<const MWRender::ActorAnimation*>(animation))
                {
                    if (ragdoll->isHeadDetached() && !ragdoll->isCreature())
                        ragdoll->updateDetachedHeadShape(actor->getDetachedHeadNode());
                    ragdoll->updateDetachedLimbShapes(actor->getDetachedLimbGeometry());
                }
            const auto& poses = ragdoll->getBonePosesRef(std::nullopt, true);
            const bool isPushed = mPushRagdolls.contains(ptr.mRef);
            // The sleeping pose was already published. Avoid computing every
            // hull's support point and moving an unchanged reference each frame.
            const bool atRest = ragdoll->speed() == 0.f && ragdoll->angularSpeed() == 0.f && !isPushed;
            if (poses.empty() && atRest)
            {
                if (ragdoll->isPublishedSleep())
                    animation->setRagdollSleeping(true);
                continue;
            }
            auto position = ragdoll->getActorPosition();
            if (position && !isPushed && ptr.getClass().getCreatureStats(ptr).isDead())
            {
                const auto curPos = ptr.getRefData().getPosition().asVec3();
                const float dx = position->x() - curPos.x();
                const float dy = position->y() - curPos.y();
                const float dz = position->z() - curPos.z();
                // While actively simulating in a pile or falling, skip expensive 11-hull GJK
                // support queries and world->moveObject() until the corpse drifts meaningfully
                // from its reference or comes to rest. World bone poses are still applied
                // relative to the current reference, so rendered limbs remain exact every frame.
                if (!atRest && dx * dx + dy * dy < 24.f * 24.f && std::abs(dz) < 64.f && !poses.empty())
                    position.reset();
                else if (atRest)
                    // A corpse's standing pelvis offset places its reference below
                    // the floor. That offset cannot be reused with the ordinary
                    // completed death pose reconstructed by a saved-game load.
                    // Reanchor only the scene reference; the same world bone poses
                    // are reapplied below, leaving every rendered limb unchanged.
                    position->z() = ragdoll->retainedBottom();
            }
            bool diedWhileDown = false;
            if (auto it=mPushRagdolls.find(ptr.mRef); it!=mPushRagdolls.end())
            {
                auto& push=it->second; push.age+=duration;
                auto& stats=ptr.getClass().getCreatureStats(ptr);
                const auto dynamics=ragdoll->getDynamics();
                const float z=dynamics[0].z();
                const int mask=Layers::WORLD|Layers::HEIGHTMAP|Layers::DOOR|Layers::CAMERA_ONLY;
                const auto floor=castRay(dynamics[0],osg::Vec3f(dynamics[0].x(),dynamics[0].y(),ragdoll->bottom()-12.f),mask);
                const bool supported=floor.mHit && floor.mHitNormal.z()>.5f && ragdoll->bottom()-floor.mHitPos.z()<12.f;
                push.supported=supported;
                if (supported && push.landed)
                {
                    // A later departure starts at its actual last supported
                    // height, not the peak of an earlier completed fall.
                    push.peakZ=z; push.downSpeed=0.f;
                }
                else
                {
                    push.peakZ=std::max(push.peakZ,z);
                    push.downSpeed=std::max(push.downSpeed,-dynamics[1].z());
                }
                push.unsupported=supported?0.f:push.unsupported+duration;
                // Rearm only after real unsupported flight. Rest contact jitter
                // cannot consume or repeatedly charge the same landing.
                if (push.unsupported>.05f) push.landed=false;
                const bool bodySupported = floor.mHit && floor.mHitNormal.z() > .5f
                    && (z - floor.mHitPos.z()) <= 30.f;
                const auto applyThrowLandingExhaustion = [&]() {
                    if (!push.exhaustOnLanding || ptr != MWMechanics::getPlayer() || stats.isDead()
                        || MWBase::Environment::get().getWorld()->getGodModeState())
                        return;
                    push.exhaustOnLanding = false;
                    auto fatigue = stats.getFatigue();
                    const float baseFatigue = std::max(0.f, fatigue.getBase());
                    const float loss = baseFatigue > 0.f ? baseFatigue * 0.30f : 30.f;
                    const float nextFatigue = std::max(0.f, fatigue.getCurrent() - loss);
                    if (nextFatigue < fatigue.getCurrent())
                    {
                        fatigue.setCurrent(nextFatigue);
                        stats.setFatigue(fatigue);
                    }
                    const double now
                        = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
                    stats.mBrutalStamina.mRecoveryUntil = std::max(
                        stats.mBrutalStamina.mRecoveryUntil, now + (nextFatigue <= 0.f ? 1.25 : 0.75));
                    MWMechanics::BrutalStamina::updateExhaustion(stats.mBrutalStamina, nextFatigue, fatigue.getBase());
                    stats.mBrutalStamina.mGrabAttempted = true;
                };
                if (!push.landed && push.downSpeed>80.f && dynamics[1].z()>-30.f && supported)
                {
                    push.landed=true;
                    if (bodySupported)
                        applyThrowLandingExhaustion();
                    const float height=std::max(0.f,push.peakZ-z);
                    float damage=MWMechanics::calculateRagdollFallDamage(ptr,height);
                    if (Settings::game().mBrutalEnabled)
                        damage=MWMechanics::BrutalTtk::scaleHealthDamage(damage,ptr,true);
                    ragdoll->recordLanding(height,damage);
                    if (damage > 0.f && !stats.isDead())
                        pendingHits.push_back({ MWWorld::SafePtr(ptr),
                            push.attacker.isEmpty() ? MWWorld::SafePtr() : MWWorld::SafePtr(push.attacker), damage });
                }
                else if (push.exhaustOnLanding && bodySupported && push.age >= 0.45f)
                {
                    applyThrowLandingExhaustion();
                }
                if (position) { position->x()=dynamics[0].x();position->y()=dynamics[0].y();position->z()=ragdoll->bottom(); }
                const bool creatureSettled = ragdoll->isCreature()
                    && supported && dynamics[1].length() < 30.f
                    && (ragdoll->angularSpeed() < 3.0f || push.age >= 3.0f);
                // A sleeping body can bridge railings or rest on a steep slope
                // without support beneath its pelvis. Safe recovery searches for a floor.
                const bool restingWithoutSupport = push.age >= 4.f && ragdoll->speed() < 15.f
                    && ragdoll->angularSpeed() < .8f;
                if (creatureSettled || restingWithoutSupport
                    || (!ragdoll->isCreature() && supported && ragdoll->speed() < 35.f
                        && (ragdoll->angularSpeed() < 1.5f || push.age >= 4.0f)))
                    push.settled += duration;
                else
                    push.settled = 0.f;
                if (stats.isDead())
                {
                    ragdoll->setLivingRagdoll(false);
                    mPushRagdolls.erase(it); // Retain the same body and momentum as a corpse.
                    diedWhileDown = true;
                }
                // In water there is nothing to come to rest on: the actor swims again.
                // An exhausted (knocked out) actor stays down until its fatigue recovers.
                else if (!stats.mBrutalGroundFinisherVictim
                    && push.age >= 2.f && (push.settled >= .35f || (mWaterEnabled && z < mWaterHeight))
                    && stats.getFatigue().getCurrent() >= 0.f && stats.getFatigue().getBase() > 0.f)
                {
                    // Give wounded NPCs a little more time on the ground for a
                    // follow-up. Swimming, player and creature recovery are unchanged.
                    const auto& health = stats.getHealth();
                    const bool wounded = Settings::game().mBrutalGroundFinisher && ptr.getClass().isNpc()
                        && ptr != MWMechanics::getPlayer() && !(mWaterEnabled && z < mWaterHeight)
                        && health.getCurrent() * 100.f < health.getModified() * Settings::game().mBrutalGroundFinisherHealth.get();
                    if (!wounded || push.age >= 2.75f)
                        recover.emplace_back(ptr);
                }
            }
            // Actor origin and articulated pose are independent: a settled pelvis
            // can still have a moving arm, while a fully sleeping corpse needs neither.
            // Rebuilding a sleeping pose can change a fingertip's support
            // height. Keep the saved origin within Jolt's contact envelope.
            const float tolerance = atRest ? mTaskScheduler->world().GetPhysicsSettings().mSpeculativeContactDistance
                                           : 1.e-4f;
            if (position && (*position - ptr.getRefData().getPosition().asVec3()).length2() <= tolerance * tolerance)
                position.reset();
            // Fast path: when the cell reference does not move, apply bone poses
            // directly without copying the vector<pair<string, Matrixf>> per frame.
            if (!position && !diedWhileDown)
            {
                if (!poses.empty())
                {
                    ++tel.ragdollPoseSyncs;
                    animation->setRagdollBoneWorldMatrices(poses);
                    tel.ragdollBoneWrites += static_cast<std::uint32_t>(poses.size());
                }
                continue;
            }
            // Reanchoring the scene root still needs the cached world-space
            // skeleton even when the physical parts themselves did not move.
            updates.push_back({ ptr, position, diedWhileDown });
        }
        for (const auto& ptr : cancel)
            stopNpcRagdoll(ptr);
        for (const auto& update : updates)
        {
            // Cell moves can replace references or unload a corpse; never keep map iterators across World calls.
            if (update.position)
                ++tel.ragdollMoveObjectCalls;
            const auto ptr = update.position ? world->moveObject(update.ptr, *update.position, false, false) : update.ptr;
            const auto found = mRagdolls.find(ptr.mRef);
            if (found == mRagdolls.end())
                continue;
            if (auto* animation = world->getAnimation(ptr); animation && animation->isRagdollPose())
            {
                const auto& cachedPoses = found->second->getLastBonePosesRef();
                if (!cachedPoses.empty())
                {
                    ++tel.ragdollPoseSyncs;
                    animation->setRagdollBoneWorldMatrices(cachedPoses);
                    tel.ragdollBoneWrites += static_cast<std::uint32_t>(cachedPoses.size());
                }
            }
            if (update.diedWhileDown)
                world->releaseNpcRagdollEquipment(ptr, true);
        }
        for (const auto& hit : pendingHits)
        {
            const MWWorld::Ptr ptr = hit.target.ptrOrEmpty();
            if (ptr.isEmpty() || !ptr.isInCell() || ptr.mRef->isDeleted() || !ptr.getRefData().isEnabled())
                continue;
            auto& stats = ptr.getClass().getCreatureStats(ptr);
            if (stats.isDead())
                continue;
            const MWWorld::Ptr attacker = hit.attacker.ptrOrEmpty();
            const bool attackerIsPlayer = !attacker.isEmpty() && attacker == MWMechanics::getPlayer();
            ptr.getClass().onHit(ptr, { { "health", hit.damage } }, ESM::RefId(), attacker, true,
                MWMechanics::DamageSourceType::Unspecified);
            const MWWorld::Ptr refreshed = hit.target.ptrOrEmpty();
            if (refreshed.isEmpty() || !refreshed.isInCell() || refreshed.mRef->isDeleted())
                continue;
            const MWWorld::Ptr refreshedAttacker = hit.attacker.ptrOrEmpty();
            if (attackerIsPlayer && refreshed != MWMechanics::getPlayer()
                && (refreshedAttacker.isEmpty() || refreshed != refreshedAttacker))
                MWBase::Environment::get().getWindowManager()->setEnemy(refreshed);
            if (refreshed.getClass().getCreatureStats(refreshed).isDead())
            {
                if (const auto found = mRagdolls.find(refreshed.mRef); found != mRagdolls.end())
                    found->second->setLivingRagdoll(false);
                mPushRagdolls.erase(refreshed.mRef);
                std::erase_if(recover, [&](const MWWorld::SafePtr& candidate) {
                    const MWWorld::Ptr p = candidate.ptrOrEmpty();
                    return p.isEmpty() || p == refreshed;
                });
                if (refreshed.getRefData().isEnabled())
                    world->releaseNpcRagdollEquipment(refreshed, true);
            }
        }
        for (const auto& safeRecover : recover)
        {
            const MWWorld::Ptr recoverPtr = safeRecover.ptrOrEmpty();
            if (recoverPtr.isEmpty() || !recoverPtr.isInCell() || recoverPtr.mRef->isDeleted()
                || !recoverPtr.getRefData().isEnabled())
                continue;
            const auto found = mRagdolls.find(recoverPtr.mRef);
            if (found == mRagdolls.end())
                continue;
            MWWorld::Ptr ptr = found->second->getPtr();
            const bool isPlayer = ptr == MWMechanics::getPlayer();
            auto* animation = world->getAnimation(ptr);
            std::vector<std::pair<std::string, osg::Matrixf>> poses;
            std::optional<osg::Vec3f> safePos;
            bool recoveredOnGround = false;
            std::string_view standUp;
            std::optional<float> standUpYaw;
            {
                // Copy poses before relocating/rotating the actor, which can resample the ragdoll's pose list.
                poses = found->second->getLastBonePoses();
                const auto dynamics = found->second->getDynamics();
                const bool inWater = mWaterEnabled && !dynamics.empty() && dynamics[0].z() < mWaterHeight;
                std::optional<osg::Vec3f> fallbackOrigin;
                if (const auto pushIt = mPushRagdolls.find(ptr.mRef);
                    pushIt != mPushRagdolls.end() && pushIt->second.hasSafeOrigin)
                    fallbackOrigin = pushIt->second.safeOrigin;
                if (animation && Settings::game().mDarkMessiahStandUp && !Settings::game().mBrutalClassicNpcAnimations
                    && (!isPlayer || !inWater))
                {
                    // SCHED_MM_STAND_UP_FRONT/BACK. Both clips start lying with the head behind the
                    // actor's final facing, face down (front) or face up (back). Turn the actor to
                    // face the ragdoll's feet, then reapply the same world bone poses so the short
                    // recovery blend starts from exactly what is on screen.
                    const auto at = [&](std::string_view name) -> std::optional<osg::Vec3f> {
                        for (const auto& [bone, matrix] : poses)
                            if (bone == name)
                                return matrix.getTrans();
                        return std::nullopt;
                    };
                    const auto pelvis = at("Bip01 Pelvis"), head = at("Bip01 Head");
                    const auto left = at("Bip01 L UpperArm"), right = at("Bip01 R UpperArm");
                    if (pelvis && head && left && right)
                    {
                        const osg::Vec3f up = *head - *pelvis;
                        osg::Vec3f feet(-up.x(), -up.y(), 0.f);
                        const osg::Vec3f front = (*left - *right) ^ up;
                        const std::string_view group = front.z() < 0.f ? "brutal_standup_front" : "brutal_standup_back";
                        if (feet.normalize() > 1e-3f && animation->hasAnimation(group))
                        {
                            standUpYaw = std::atan2(feet.x(), feet.y());
                            standUp = group;
                        }
                    }
                }
                if (animation && (ptr.getType() == ESM::REC_CREA || isPlayer) && standUp.empty() && poses.size() >= 2)
                {
                    // Creatures (and player fallback/water recovery) have no DM stand-up clip and
                    // recover via animation blend. Align yaw to the lying spine (pelvis->head if
                    // prone, head->pelvis if supine) so the blend pitches cleanly upright without
                    // a 180-deg twist.
                    const auto at = [&](std::string_view name) -> std::optional<osg::Vec3f> {
                        for (const auto& [bone, matrix] : poses)
                            if (bone == name)
                                return matrix.getTrans();
                        return std::nullopt;
                    };
                    const auto pelvis = at("Bip01 Pelvis"), head = at("Bip01 Head");
                    const auto left = at("Bip01 L UpperArm"), right = at("Bip01 R UpperArm");
                    if (pelvis && head && left && right)
                    {
                        const osg::Vec3f up = *head - *pelvis;
                        const osg::Vec3f front = (*left - *right) ^ up;
                        osg::Vec3f riseDir = front.z() < 0.f
                            ? osg::Vec3f(up.x(), up.y(), 0.f)
                            : osg::Vec3f(-up.x(), -up.y(), 0.f);
                        if (riseDir.normalize() > 1e-3f)
                            standUpYaw = std::atan2(riseDir.x(), riseDir.y());
                    }
                }
                if (auto* actor = getActor(ptr); actor && !dynamics.empty())
                    safePos = findSafeRecoveryPosition(
                        actor, dynamics[0], found->second->bottom(), fallbackOrigin, standUpYaw,
                        isPlayer && standUp == "brutal_standup_front", recoveredOnGround);

                // Tear down physical ragdoll bodies before moveObject/rotateObject:
                // PhysicsSystem::updateRotation calls stopNpcRagdoll(), which would otherwise
                // call animation->endRagdollPose(0.f) prematurely and wipe mRagdollPose before
                // our world-pose reapplication and recovery blend.
                mKickWatches.erase(ptr.mRef);
                mSuperKickVictims.erase(ptr.mRef);
                mPushRagdolls.erase(ptr.mRef);
                mRagdolls.erase(found);
                if (auto* actor = getActor(ptr))
                    actor->setRagdoll(false);
            }
            const float relocateDist = safePos ? (*safePos - ptr.getRefData().getPosition().asVec3()).length() : 0.f;
            const bool relocated = relocateDist > 1e-2f;
            if (relocated)
                ptr = world->moveObject(ptr, *safePos, false, false);
            if (standUpYaw)
                world->rotateObject(ptr, osg::Vec3f(0.f, 0.f, *standUpYaw));
            animation = world->getAnimation(ptr);
            if (animation && (relocated || standUpYaw) && !poses.empty())
                for (const auto& [bone, matrix] : poses)
                    animation->setBoneWorldMatrix(bone, matrix);
            float blendDuration = 0.6f;
            if (animation)
            {
                const float baseBlend = !standUp.empty() ? .25f
                    : (ptr.getType() == ESM::REC_CREA ? .85f : .65f);
                blendDuration = baseBlend + std::min(.2f, relocateDist / 200.f);
                // Join the prone roll at the elbow plant. Reaching the flat starting
                // pose earlier pulls a head resting on a step back into the floor.
                if (isPlayer && standUp == "brutal_standup_front")
                    blendDuration = .55f;
                animation->endRagdollPose(blendDuration);
            }
            stopNpcRagdoll(ptr);
            if (auto* actor = getActor(ptr))
            {
                actor->setOnGround(recoveredOnGround);
                actor->setOnSlope(false);
                actor->setInertialForce({});
                actor->setStuckFrames(0);
                actor->setLastStuckPosition({});
                actor->updatePosition();
                mTaskScheduler->updateSingleAabb(mActors.at(ptr.mRef));
            }
            MWBase::Environment::get().getMechanicsManager()->forceStateUpdate(ptr);
            if (!standUp.empty())
                MWBase::Environment::get().getMechanicsManager()->staggerActor(ptr, standUp);
            else if (ptr.getType() == ESM::REC_CREA)
                MWBase::Environment::get().getMechanicsManager()->staggerActor(ptr);
            if (isPlayer)
            {
                ptr.getClass().getCreatureStats(ptr).setKnockedDown(true);
                float recoveryTotal = blendDuration;
                if (!standUp.empty() && animation)
                {
                    const float start = animation->getTextKeyTime(std::string(standUp) + ": start");
                    const float stop = animation->getTextKeyTime(std::string(standUp) + ": stop");
                    if (stop > start)
                        recoveryTotal = stop - start;
                }
                if (auto* camera = world->getCamera())
                    camera->beginPlayerKnockdownRecovery(
                        standUpYaw.value_or(ptr.getRefData().getPosition().rot[2]), recoveryTotal, standUp);
            }
        }

        // Hand nodes are local to the NPC. Convert from world space only after
        // both living actors and ragdolls have moved, including cell changes.
        for (const auto& owner : mSeveredHandOwners)
            if (const auto actor = owner.lock())
                actor->syncSeveredHands();
    }

    void PhysicsSystem::updateFootContacts()
    {
        if (mRagdolls.empty() && mSeveredHandOwners.empty())
        {
            mWalkingFeet.clear();
            return;
        }
        // Only sample animation for movers actually near a ragdoll. The
        // broad phase contains the real parts, including detached limbs.
        for (auto& [_, pair] : mWalkingFeet)
            pair->updated = false;
        for (const auto& [ref, actor] : mActors)
        {
            if (!actor || !actor->isActive() || actor->isRagdoll()
                || actor->getCollisionObject()->GetObjectLayer() != ObjectLayers::ACTOR)
                continue;
            const auto velocity = actor->getSimulationVelocity();
            const osg::Vec3f forward(velocity.x(), velocity.y(), 0.f);
            if (!forward.valid() || forward.length2() < 1.f)
                continue;
            const auto pos = actor->getPosition();
            const auto half = actor->getHalfExtents();
            const float width = std::max(half.x(), half.y());
            const float reach = width + std::min(forward.length() * .15f, 100.f);
            const auto origin = Misc::Convert::toJolt<JPH::Vec3>(pos);
            if (!pos.valid() || !half.valid() || width <= 0.f
                || !mTaskScheduler->hasRagdollInBox({ origin - JPH::Vec3(reach, reach, width),
                    origin + JPH::Vec3(reach, reach, half.z()) }))
                continue;
            const auto ptr = actor->getPtr();
            if (!ptr.isInCell() || !ptr.getRefData().isEnabled())
                continue;
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            if (stats.isDead())
                continue;
            // Idle root motion and ground correction can move the simulation
            // origin without a step. Keep real strides, momentum and slides,
            // but do not plant a boot in a sleeping corpse on cell entry.
            if (ptr.getClass().getMovementSettings(ptr).mSpeedFactor <= 0.f
                && !stats.mBrutalSliding && !stats.mBrutalRushing
                && actor->getLocomotionVelocity().length2() < 1.f && actor->getExternalVelocity().length2() < 1.f)
                continue;
            const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr);
            if (const auto* npc = dynamic_cast<const MWRender::NpcAnimation*>(animation))
                if (const auto* body = npc->getBodyAwarenessAnimation())
                    animation = body;
            const bool sliding = stats.mBrutalSliding;
            const float radius = std::clamp(.39f * std::min(half.x(), half.y()), 2.f, 16.f);
            auto& feet = mWalkingFeet[ref];
            if (!feet)
                feet = std::make_unique<WalkingFeet>();
            feet->updated = true;
            const auto direction = forward / forward.length();
            constexpr std::array<std::string_view, 2> ankles{ "Bip01 L Foot", "Bip01 R Foot" };
            constexpr std::array<std::string_view, 2> toes{ "Bip01 L Toe0", "Bip01 R Toe0" };
            for (std::size_t i = 0; i < ankles.size(); ++i)
            {
                // In first person the active skeleton may have only arms.
                // Keep a finite stride width in that case, also for creatures
                // without the biped's bone names.
                const osg::Vec3f side(direction.y(), -direction.x(), 0);
                auto target = pos + side * (i == 0 ? -radius : radius)
                    + direction * (sliding ? 1.5f * width : .5f * radius) + osg::Vec3f(0, 0, radius);
                if (animation)
                {
                    if (const auto foot = animation->getBoneWorldMatrix(ankles[i]))
                    {
                        auto boot = foot->getTrans();
                        if (const auto toe = animation->getBoneWorldMatrix(toes[i]))
                            boot = (boot + toe->getTrans()) * .5f;
                        if (boot.valid() && (boot - pos).length2() < half.length2() * 4.f)
                            target = boot;
                    }
                }
                feet->track(*mTaskScheduler, i, Misc::Convert::toJolt<JPH::RVec3>(target),
                    Misc::Convert::toJolt<JPH::Vec3>(forward), radius, sliding);
            }
        }
        std::erase_if(mWalkingFeet, [](const auto& entry) { return !entry.second->updated; });
    }

    osg::Vec3f PhysicsSystem::findSafeRecoveryPosition(Actor* actor, const osg::Vec3f& com, float bottomZ,
        const std::optional<osg::Vec3f>& fallbackOrigin, const std::optional<float>& targetYaw, bool proneRoll,
        bool& outOnGround)
    {
        outOnGround = false;
        const int staticMask = Layers::WORLD | Layers::HEIGHTMAP | Layers::DOOR;
        const osg::Vec3f half = actor->getHalfExtents();
        const osg::Quat curQuat = Misc::Convert::toOsg(actor->getCollisionObject()->GetRotation());
        const osg::Vec3f curOffset = actor->getCollisionObjectPosition() - osg::Vec3f(actor->getPosition());
        const osg::Vec3f localOffset = curQuat.inverse() * curOffset;
        const osg::Quat targetQuat = (!actor->isRotationallyInvariant() && targetYaw)
            ? osg::Quat(*targetYaw, osg::Vec3f(0.f, 0.f, -1.f))
            : curQuat;
        const JPH::Quat rotation = Misc::Convert::toJolt(targetQuat);
        const osg::Vec3f centerOffset = targetQuat * localOffset;
        const auto* shape = actor->getCollisionObject()->GetShape();

        // Find true floor height at a candidate (x, y) near refZ without climbing onto high walls/ledges.
        const auto findFloor = [&](float x, float y, float startZ, float minZ, float& floorZ) -> bool {
            const auto hit = castRay(osg::Vec3f(x, y, startZ), osg::Vec3f(x, y, minZ), {}, {}, staticMask, Layers::ACTOR);
            if (!hit.mHit || hit.mHitNormal.z() <= .5f)
                return false;
            // A centre ray finds the level, but on a ramp the uphill rim of
            // the actor's collider touches first. Sweep the actual standing
            // shape so the clearance search doesn't mistake the slope for a
            // wall and relocate the actor to the far end of the ramp.
            const float rise = Constants::sStepSizeUp;
            const auto start = Misc::Convert::toJolt<JPH::RVec3>(hit.mHitPos + centerOffset)
                + JPH::Vec3(0, 0, rise);
            const JPH::RShapeCast cast(shape, JPH::Vec3::sReplicate(1),
                JPH::RMat44::sRotationTranslation(rotation, start), JPH::Vec3(0, 0, -rise));
            JPH::AllHitCollisionCollector<JPH::CastShapeCollector> contacts;
            mTaskScheduler->world().GetNarrowPhaseQuery().CastShape(cast, {}, start, contacts, {},
                MaskedObjectLayerFilter(staticMask, Layers::ACTOR));
            float fraction = 1.f;
            for (const auto& contact : contacts.mHits)
                if (contact.mFraction > 0.f && contact.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()).GetZ() < -.5f)
                    fraction = std::min(fraction, contact.mFraction);
            floorZ = hit.mHitPos.z() + sGroundOffset + rise * (1.f - fraction);
            return true;
        };

        struct RecoveryClearanceCallback final : JPH::CollideShapeCollector
        {
            JPH::Vec3 sum = JPH::Vec3::sZero();
            JPH::Vec3 maximum = JPH::Vec3::sZero();
            float minDistance = 0.f;
            void AddHit(const JPH::CollideShapeResult& hit) override
            {
                if (hit.mPenetrationDepth <= 0.f)
                    return;
                const auto delta = -hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()) * hit.mPenetrationDepth;
                sum += delta;
                maximum = JPH::Vec3::sMax(maximum, delta.Abs());
                minDistance = std::min(minDistance, -hit.mPenetrationDepth);
            }
        };
        struct StaticOnly final : JPH::ObjectLayerFilter
        {
            bool ShouldCollide(JPH::ObjectLayer layer) const override
            {
                return layer == ObjectLayers::WORLD || layer == ObjectLayers::MOVEMENT_HULL
                    || layer == ObjectLayers::HEIGHTMAP || layer == ObjectLayers::DOOR
                    || layer == ObjectLayers::FURNITURE;
            }
        };

        const auto testClearance = [&](const osg::Vec3f& footPos, JPH::Vec3& pushDelta, float& minDist) {
            const auto center = Misc::Convert::toJolt<JPH::RVec3>(footPos + centerOffset);
            RecoveryClearanceCallback cb;
            JPH::CollideShapeSettings settings;
            settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
            mTaskScheduler->world().GetNarrowPhaseQuery().CollideShape(shape, JPH::Vec3::sReplicate(1),
                JPH::RMat44::sRotationTranslation(rotation, center), settings, center, cb, {}, StaticOnly{});
            minDist = cb.minDistance;
            pushDelta = cb.sum;
            for (unsigned i = 0; i < 3; ++i)
                if (std::abs(pushDelta[i]) > cb.maximum[i] && cb.maximum[i] > 0)
                    pushDelta *= cb.maximum[i] / std::abs(pushDelta[i]);
            return minDist >= -0.05f;
        };

        // 1. Start at (com.x, com.y) snapped to true floor (or water / bottomZ).
        float baseZ = bottomZ;
        bool baseGrounded = findFloor(com.x(), com.y(), std::max(com.z(), bottomZ + 24.f), bottomZ - 32.f, baseZ);
        const bool inWater = mWaterEnabled && com.z() < mWaterHeight;
        if (!baseGrounded && inWater)
            baseZ = bottomZ;

        const osg::Vec3f baseCandidate(com.x(), com.y(), baseZ);
        JPH::Vec3 pushDelta(0, 0, 0);
        float baseMinDist = 0.f;
        const bool baseClear = testClearance(baseCandidate, pushDelta, baseMinDist);
        if (baseClear)
        {
            outOnGround = baseGrounded;
            if (!proneRoll)
                return baseCandidate;
        }

        // Line-of-sight anchor on the ragdoll's own side of every wall.
        // Allow stepping clear of low floor clutter/crates/beds at waist height if headroom is clear,
        // while strictly rejecting any path that crosses a wall, pillar, door, or overhanging root.
        const osg::Vec3f losAnchor(com.x(), com.y(), std::max(com.z(), baseZ + 28.f));
        const osg::Vec3f losHigh(com.x(), com.y(), std::max(losAnchor.z(), baseZ + 56.f));
        const bool canUseHighLos = !castRay(losAnchor, losHigh, staticMask).mHit;
        const auto unobstructedFromCom = [&](const osg::Vec3f& footPos) -> bool {
            const osg::Vec3f chest(footPos.x(), footPos.y(), footPos.z() + std::min(half.z(), 48.f));
            const osg::Vec3f flat(footPos.x(), footPos.y(), losAnchor.z());
            const bool lowClear = ((flat - losAnchor).length2() <= 1.f || !castRay(losAnchor, flat, staticMask).mHit)
                && ((chest - losAnchor).length2() <= 1.f || !castRay(losAnchor, chest, staticMask).mHit);
            if (lowClear)
                return true;
            if (!canUseHighLos)
                return false;
            const osg::Vec3f flatHigh(footPos.x(), footPos.y(), losHigh.z());
            const osg::Vec3f headCand(footPos.x(), footPos.y(), footPos.z() + std::min(half.z() * 1.5f, 96.f));
            return ((flatHigh - losHigh).length2() <= 1.f || !castRay(losHigh, flatHigh, staticMask).mHit)
                && ((chest - losHigh).length2() <= 1.f || !castRay(losHigh, chest, staticMask).mHit)
                && !castRay(flatHigh, headCand, staticMask).mHit;
        };

        // A standing capsule can fit while the side roll goes into the next
        // step. Probe the low shoulder sweep of the prone get-up, in units of
        // the actor's half height. Keep the original facing and floor.
        const auto withRollSpace = [&](const osg::Vec3f& feet) {
            if (!proneRoll || !targetYaw || !outOnGround || half.z() <= 0.f)
                return feet;
            const osg::Quat facing(-*targetYaw, osg::Z_AXIS);
            const osg::Vec3f start = feet + osg::Vec3f(0, 0, .35f * half.z());
            const osg::Vec3f shoulder = facing * osg::Vec3f(.46f, -.75f, 0.f) * half.z();
            const float radius = .16f * half.z();
            const auto hit = castSphere(start, start + shoulder, radius, staticMask, Layers::ACTOR);
            if (!hit.mHit)
                return feet;
            const osg::Vec3f contact = hit.mHitPos + hit.mHitNormal * radius;
            const float blocked = std::clamp(((start + shoulder - contact) * shoulder) / shoulder.length2(), 0.f, .5f);
            osg::Vec3f candidate = feet - shoulder * blocked;
            JPH::Vec3 push;
            float depth;
            if (findFloor(candidate.x(), candidate.y(), feet.z() + 8.f, feet.z() - 8.f, candidate.z())
                && std::abs(candidate.z() - feet.z()) < 8.f && unobstructedFromCom(candidate)
                && testClearance(candidate, push, depth))
                return candidate;
            return feet;
        };
        if (baseClear)
            return withRollSpace(baseCandidate);

        // 2. Iterative outward push-out along Jolt's contact normals, strictly on the ragdoll's side of walls.
        osg::Vec3f current = baseCandidate;
        bool currentGrounded = baseGrounded;
        float currentDist = baseMinDist;
        JPH::Vec3 curPush = pushDelta;
        for (int iter = 0; iter < 6; ++iter)
        {
            JPH::Vec3 step(curPush.GetX(), curPush.GetY(), 0);
            const float horizLen = step.Length();
            if (horizLen > float(1e-3))
                step += (step / horizLen) * float(sCollisionMargin + 0.5f);
            else if (curPush.GetZ() > float(1e-3) && curPush.GetZ() <= float(Constants::sStepSizeUp))
                step = JPH::Vec3(0, 0, curPush.GetZ() + sCollisionMargin);
            else
                break;

            osg::Vec3f next = current + Misc::Convert::toOsg(step);
            float nextFloor = next.z();
            const bool nextGrounded = findFloor(next.x(), next.y(), std::max(losAnchor.z(), next.z() + 24.f),
                baseZ - 48.f, nextFloor);
            if (nextGrounded && std::abs(nextFloor - baseZ) <= 48.f)
                next.z() = nextFloor;
            else if (!inWater && !nextGrounded)
                break;

            if (!unobstructedFromCom(next))
                break;

            JPH::Vec3 nextPush(0, 0, 0);
            float nextDist = 0.f;
            const bool clear = testClearance(next, nextPush, nextDist);
            if (clear)
            {
                outOnGround = nextGrounded;
                return withRollSpace(next);
            }
            if (nextDist > currentDist + 0.05f)
            {
                current = next;
                currentGrounded = nextGrounded;
                currentDist = nextDist;
                curPush = nextPush;
            }
            else
                break;
        }

        // 3. Concentric ring search around (com.x, com.y) for the nearest unobstructed standing space
        // (handles overhangs like Telvanni roots, beds, tables, rocks, and concave wall corners).
        osg::Vec2f preferDir(0.f, 0.f);
        if (fallbackOrigin)
            preferDir = osg::Vec2f(fallbackOrigin->x() - com.x(), fallbackOrigin->y() - com.y());
        if (preferDir.length2() < 1.f)
            preferDir = osg::Vec2f(float(pushDelta.GetX()), float(pushDelta.GetY()));
        if (preferDir.length2() > 1e-4f)
            preferDir.normalize();

        osg::Vec3f bestFallback = current;
        bool bestFallbackGrounded = currentGrounded;
        float bestFallbackDist = currentDist;

        constexpr int kAngles = 16;
        constexpr float kPi = 3.14159265358979323846f;
        std::array<osg::Vec2f, kAngles> dirs;
        for (int a = 0; a < kAngles; ++a)
        {
            const float angle = (2.f * kPi * a) / kAngles;
            dirs[a] = osg::Vec2f(std::sin(angle), std::cos(angle));
        }
        if (preferDir.length2() > 0.5f)
        {
            std::sort(dirs.begin(), dirs.end(), [&](const osg::Vec2f& lhs, const osg::Vec2f& rhs) {
                return (lhs * preferDir) > (rhs * preferDir);
            });
        }

        for (float radius : { 10.f, 20.f, 32.f, 44.f, 58.f, 76.f, 96.f })
        {
            for (const osg::Vec2f& dir : dirs)
            {
                const float cx = com.x() + dir.x() * radius;
                const float cy = com.y() + dir.y() * radius;
                float cz = baseZ;
                const bool grounded = findFloor(cx, cy, std::max(losAnchor.z(), baseZ + 32.f), baseZ - 64.f, cz);
                if (!grounded && !inWater)
                    continue;
                if (grounded && std::abs(cz - baseZ) > 56.f)
                    continue;
                const osg::Vec3f candidate(cx, cy, cz);
                if (!unobstructedFromCom(candidate))
                    continue;
                JPH::Vec3 candPush(0, 0, 0);
                float candDist = 0.f;
                if (testClearance(candidate, candPush, candDist))
                {
                    outOnGround = grounded;
                    return withRollSpace(candidate);
                }
                if (candDist > bestFallbackDist + 0.5f)
                {
                    bestFallback = candidate;
                    bestFallbackGrounded = grounded;
                    bestFallbackDist = candDist;
                }
            }
        }

        // 4. Last-resort fallback: only return to the standing origin if it is reasonably nearby
        // (never teleport across a room over obstacles) and clear.
        if (fallbackOrigin && (*fallbackOrigin - baseCandidate).length2() <= 96.f * 96.f)
        {
            float fz = fallbackOrigin->z();
            const bool fGrounded = findFloor(fallbackOrigin->x(), fallbackOrigin->y(),
                fallbackOrigin->z() + 32.f, fallbackOrigin->z() - 48.f, fz);
            const osg::Vec3f fCandidate(fallbackOrigin->x(), fallbackOrigin->y(), fGrounded ? fz : fallbackOrigin->z());
            JPH::Vec3 fPush(0, 0, 0);
            float fDist = 0.f;
            if (unobstructedFromCom(fCandidate) && testClearance(fCandidate, fPush, fDist))
            {
                outOnGround = fGrounded;
                return fCandidate;
            }
        }

        outOnGround = bestFallbackGrounded;
        return bestFallback;
    }

    MWWorld::RagdollState PhysicsSystem::getNpcRagdollState(const MWWorld::Ptr& ptr) const
    {
        const auto found = mRagdolls.find(ptr.mRef);
        if (found == mRagdolls.end())
            return {};
        const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr);
        if (!animation)
            return {};
        const auto& poses = found->second->getLastPartPoses();
        MWWorld::RagdollState state;
        state.mParts = found->second->partCount();
        state.mJointError = found->second->maxJointError();
        state.mRetainedBodyBottom = found->second->retainedBottom();
        state.mWallPinned = found->second->isWallPinned();
        state.mWallPinCarrying = found->second->isWallPinCarrying();
        state.mWallPinPart = found->second->wallPinPart();
        state.mWallPinPos = found->second->wallPinPos();
        state.mBones.reserve(poses.size());
        for (const auto& [bone, matrix] : poses)
        {
            const auto rendered = animation->tryGetBoneWorldMatrixReadOnly(bone);
            state.mBones.push_back(
                { bone, matrix.getTrans(), rendered ? osg::Vec3f(rendered->getTrans()) : osg::Vec3f() });
        }
        return state;
    }

    void PhysicsSystem::moveActors()
    {
        auto* player = getActor(MWMechanics::getPlayer());
        const auto world = MWBase::Environment::get().getWorld();

        // copy new ptr position in temporary vector. player is handled separately as its movement might change active
        // cell.
        mActorsPositions.clear();
        if (!mActors.empty())
            mActorsPositions.reserve(mActors.size() - 1);
        for (const auto& [ptr, physicActor] : mActors)
        {
            if (physicActor.get() == player || physicActor->isRagdoll())
                continue;
            mActorsPositions.emplace_back(physicActor->getPtr(), physicActor->getSimulationPosition());
        }

        for (const auto& [ptr, pos] : mActorsPositions)
            world->moveObject(ptr, pos, false, false);

        if (player != nullptr && !player->isRagdoll())
            world->moveObject(player->getPtr(), player->getSimulationPosition(), false, false);
    }

    void PhysicsSystem::updateAnimatedCollisionShape(const MWWorld::Ptr& object)
    {
        ObjectMap::iterator found = mObjects.find(object.mRef);
        if (found != mObjects.end())
            if (found->second->animateCollisionShapes())
                mTaskScheduler->updateSingleAabb(found->second);
    }

    void PhysicsSystem::debugDraw()
    {
        if (mDebugDrawEnabled)
            mDebugDrawer->step();
    }

    bool PhysicsSystem::isActorStandingOn(const MWWorld::Ptr& actor, const MWWorld::ConstPtr& object) const
    {
        const auto physActor = mActors.find(actor.mRef);
        if (physActor != mActors.end())
            return physActor->second->getStandingOnPtr() == object;
        return false;
    }

    void PhysicsSystem::getActorsStandingOn(const MWWorld::ConstPtr& object, std::vector<MWWorld::Ptr>& out) const
    {
        for (const auto& [_, actor] : mActors)
        {
            if (actor->getStandingOnPtr() == object)
                out.emplace_back(actor->getPtr());
        }
    }

    bool PhysicsSystem::isObjectCollidingWith(const MWWorld::ConstPtr& object, ScriptedCollisionType type) const
    {
        auto found = mObjects.find(object.mRef);
        if (found != mObjects.end())
            return found->second->collidedWith(type);
        return false;
    }

    void PhysicsSystem::getActorsCollidingWith(const MWWorld::ConstPtr& object, std::vector<MWWorld::Ptr>& out) const
    {
        std::vector<MWWorld::Ptr> collisions = getCollisions(object, Layers::WORLD, Layers::ACTOR);
        out.insert(out.end(), collisions.begin(), collisions.end());
    }

    void PhysicsSystem::disableWater()
    {
        if (mWaterEnabled)
        {
            mWaterEnabled = false;
            updateWater();
        }
    }

    void PhysicsSystem::enableWater(float height)
    {
        if (!mWaterEnabled || mWaterHeight != height)
        {
            mWaterEnabled = true;
            mWaterHeight = height;
            updateWater();
        }
    }

    void PhysicsSystem::setWaterHeight(float height)
    {
        if (mWaterHeight != height)
        {
            mWaterHeight = height;
            updateWater();
        }
    }

    void PhysicsSystem::updateWater()
    {
        mTaskScheduler->setWater(mWaterEnabled, mWaterHeight);

        mWater.reset();
        if (mWaterEnabled)
            mWater = std::make_unique<MWWater>(mTaskScheduler.get(), mWaterHeight);
    }

    bool PhysicsSystem::isAreaOccupiedByOtherActor(
        const MWWorld::LiveCellRefBase* actor, const osg::Vec3f& position, const float radius) const
    {
        const auto it = mActors.find(actor);
        const auto ignored = it != mActors.end() ? it->second->getPhysicsBody() : JPH::BodyID();
        struct Occupants final : JPH::CollideShapeBodyCollector
        {
            JPH::BodyID ignored;
            void AddHit(const JPH::BodyID& id) override
            {
                if (id != ignored)
                    ForceEarlyOut();
            }
        } hits;
        hits.ignored = ignored;
        mTaskScheduler->world().GetBroadPhaseQuery().CollideSphere(
            Misc::Convert::toJolt<JPH::Vec3>(position), radius, hits, {}, MaskedObjectLayerFilter(Layers::ACTOR));
        return hits.ShouldEarlyOut();
    }

    void PhysicsSystem::reportStats(unsigned int frameNumber, Misc::FrameStats& stats) const
    {
        stats.setAttribute(frameNumber, "Physics Actors", static_cast<double>(mActors.size()));
        stats.setAttribute(frameNumber, "Physics Objects", static_cast<double>(mObjects.size()));
        stats.setAttribute(frameNumber, "Physics Projectiles", static_cast<double>(mProjectiles.size()));
        stats.setAttribute(frameNumber, "Physics HeightFields", static_cast<double>(mHeightFields.size()));
    }

    PhysicsTelemetry PhysicsSystem::getPhysicsTelemetry() const
    {
        return mTaskScheduler->collectTelemetry();
    }

    std::vector<ActiveBodyDiagnostic> PhysicsSystem::getActivePhysicsBodies(std::size_t maxCount) const
    {
        return mTaskScheduler->diagnoseActiveBodies(maxCount);
    }

    PhysicsTelemetry& PhysicsSystem::frameTelemetry()
    {
        return mTaskScheduler->frameTelemetry();
    }

    namespace
    {
        struct CollectUnscaledVerticesVisitor final : osg::NodeVisitor
        {
            osg::Matrixf mMatrix = osg::Matrixf::identity();
            std::vector<osg::Vec3f> mVertices;

            CollectUnscaledVerticesVisitor()
                : osg::NodeVisitor(TRAVERSE_ACTIVE_CHILDREN)
            {
            }

            void collectGeometry(const osg::Geometry* geometry)
            {
                if (!geometry)
                    return;
                const auto* vertices = dynamic_cast<const osg::Vec3Array*>(geometry->getVertexArray());
                if (!vertices || vertices->empty())
                    return;
                const std::size_t step = vertices->size() > 8192 ? (vertices->size() / 8192) + 1 : 1;
                for (std::size_t v = 0; v < vertices->size() && mVertices.size() < 65536; v += step)
                    mVertices.push_back((*vertices)[v] * mMatrix);
            }

            void apply(osg::Node& node) override
            {
                if (node.getNodeMask() == 0)
                    return;
                traverse(node);
            }

            void apply(osg::Transform& transform) override
            {
                if (transform.getNodeMask() == 0)
                    return;
                const osg::Matrixf prev = mMatrix;
                osg::Matrix next(mMatrix);
                transform.computeLocalToWorldMatrix(next, this);
                mMatrix = osg::Matrixf(next);
                traverse(transform);
                mMatrix = prev;
            }

            void apply(osg::Drawable& drawable) override
            {
                if (drawable.getNodeMask() == 0)
                    return;
                if (const auto* morph = dynamic_cast<const SceneUtil::MorphGeometry*>(&drawable))
                    collectGeometry(morph->getSourceGeometry().get());
                else if (const auto* rig = dynamic_cast<const SceneUtil::RigGeometry*>(&drawable))
                    collectGeometry(rig->getSourceGeometry().get());
            }

            void apply(osg::Geometry& geometry) override
            {
                if (geometry.getNodeMask() == 0)
                    return;
                collectGeometry(&geometry);
            }
        };

        struct ReadOnlyBoundsVisitor final : osg::NodeVisitor
        {
            osg::BoundingBox mBounds;
            std::vector<osg::Matrix> mMatrixStack;

            ReadOnlyBoundsVisitor()
                : osg::NodeVisitor(TRAVERSE_ACTIVE_CHILDREN)
            {
            }

            void expandByBox(const osg::BoundingBox& box)
            {
                if (!box.valid())
                    return;
                if (mMatrixStack.empty())
                {
                    mBounds.expandBy(box);
                    return;
                }
                const osg::Matrix& mat = mMatrixStack.back();
                for (unsigned i = 0; i < 8; ++i)
                    mBounds.expandBy(box.corner(i) * mat);
            }

            void expandByGeometry(const osg::Geometry* geometry)
            {
                if (!geometry)
                    return;
                osg::BoundingBox localBox;
                if (const osg::BoundingBox& initial = geometry->getInitialBound(); initial.valid())
                    localBox.expandBy(initial);
                if (const auto* vertices = dynamic_cast<const osg::Vec3Array*>(geometry->getVertexArray()))
                    for (const osg::Vec3f& v : *vertices)
                        localBox.expandBy(v);
                if (localBox.valid())
                    expandByBox(localBox);
            }

            void apply(osg::Node& node) override
            {
                if (node.getNodeMask() == 0)
                    return;
                traverse(node);
            }

            void apply(osg::LOD& lod) override
            {
                if (lod.getNodeMask() == 0)
                    return;
                for (unsigned i = 0; i < lod.getNumChildren(); ++i)
                    if (osg::Node* child = lod.getChild(i); child && child->getNodeMask() != 0)
                        child->accept(*this);
            }

            void apply(osg::Transform& transform) override
            {
                if (transform.getNodeMask() == 0)
                    return;
                osg::Matrix matrix;
                if (!mMatrixStack.empty())
                    matrix = mMatrixStack.back();
                transform.computeLocalToWorldMatrix(matrix, nullptr);
                mMatrixStack.push_back(matrix);
                traverse(transform);
                mMatrixStack.pop_back();
            }

            void apply(osg::Drawable& drawable) override
            {
                if (drawable.getNodeMask() == 0)
                    return;
                if (const osg::BoundingBox& initial = drawable.getInitialBound(); initial.valid())
                {
                    expandByBox(initial);
                    return;
                }
                if (const auto* morph = dynamic_cast<const SceneUtil::MorphGeometry*>(&drawable))
                    expandByGeometry(morph->getSourceGeometry().get());
                else if (const auto* rig = dynamic_cast<const SceneUtil::RigGeometry*>(&drawable))
                    expandByGeometry(rig->getSourceGeometry().get());
            }

            void apply(osg::Geometry& geometry) override
            {
                if (geometry.getNodeMask() == 0)
                    return;
                expandByGeometry(&geometry);
            }
        };

        osg::BoundingBox computeChildLocalBounds(const osg::Node* baseNode)
        {
            ReadOnlyBoundsVisitor visitor;
            if (const auto* group = baseNode ? baseNode->asGroup() : nullptr)
                for (unsigned i = 0; i < group->getNumChildren(); ++i)
                    if (auto* child = const_cast<osg::Node*>(group->getChild(i)); child && child->getNodeMask() != 0)
                        child->accept(visitor);
            return visitor.mBounds;
        }

        using WeaponTriangle = SurfaceTriangle;

        struct CollectTrianglesVisitor final : osg::NodeVisitor
        {
            osg::Matrixf mMatrix;
            std::vector<WeaponTriangle> mTriangles;
            bool mMissingUVs = false;

            CollectTrianglesVisitor()
                : osg::NodeVisitor(TRAVERSE_ACTIVE_CHILDREN)
            {
            }

            struct Recorder
            {
                std::vector<WeaponTriangle>* out = nullptr;
                const osg::Matrixf* matrix = nullptr;

                void operator()(const osg::Vec3& v0, const osg::Vec3& v1, const osg::Vec3& v2) const
                {
                    if (!out || !matrix || out->size() >= 16384)
                        return;
                    out->push_back({ v0 * (*matrix), v1 * (*matrix), v2 * (*matrix) });
                }
            };

            void collectGeometry(const osg::Geometry* geometry)
            {
                if (!geometry || mTriangles.size() >= 16384)
                    return;
                if (!geometry->getTexCoordArray(0))
                    mMissingUVs = true;
                osg::TriangleFunctor<Recorder> functor;
                functor.out = &mTriangles;
                functor.matrix = &mMatrix;
                geometry->accept(functor);
            }

            void apply(osg::Node& node) override
            {
                if (node.getNodeMask() == 0)
                    return;
                traverse(node);
            }

            void apply(osg::Transform& transform) override
            {
                if (transform.getNodeMask() == 0)
                    return;
                const osg::Matrixf prev = mMatrix;
                osg::Matrix next(mMatrix);
                transform.computeLocalToWorldMatrix(next, this);
                mMatrix = osg::Matrixf(next);
                traverse(transform);
                mMatrix = prev;
            }

            void apply(osg::Drawable& drawable) override
            {
                if (drawable.getNodeMask() == 0)
                    return;
                if (const auto* morph = dynamic_cast<const SceneUtil::MorphGeometry*>(&drawable))
                    collectGeometry(morph->getSourceGeometry().get());
                else if (const auto* rig = dynamic_cast<const SceneUtil::RigGeometry*>(&drawable))
                    collectGeometry(rig->getSourceGeometry().get());
            }

            void apply(osg::Geometry& geometry) override
            {
                if (geometry.getNodeMask() == 0)
                    return;
                collectGeometry(&geometry);
            }
        };

        std::vector<WeaponTriangle> collectObjectTriangles(const osg::Node* baseNode, bool requireUVs = false)
        {
            CollectTrianglesVisitor visitor;
            if (const auto* group = baseNode ? baseNode->asGroup() : nullptr)
                for (unsigned i = 0; i < group->getNumChildren(); ++i)
                    if (auto* child = const_cast<osg::Node*>(group->getChild(i)); child && child->getNodeMask() != 0)
                        child->accept(visitor);
            if (requireUVs && visitor.mMissingUVs)
                return {};
            return std::move(visitor.mTriangles);
        }

        std::vector<osg::Vec3f> collectObjectVertices(const osg::Node* baseNode)
        {
            CollectUnscaledVerticesVisitor visitor;
            if (const auto* group = baseNode ? baseNode->asGroup() : nullptr)
                for (unsigned i = 0; i < group->getNumChildren(); ++i)
                    if (auto* child = const_cast<osg::Node*>(group->getChild(i)); child && child->getNodeMask() != 0)
                        child->accept(visitor);
            if (visitor.mVertices.size() < 4 && baseNode)
            {
                const osg::BoundingBox bb = computeChildLocalBounds(baseNode);
                if (bb.valid())
                {
                    visitor.mVertices.clear();
                    for (unsigned c = 0; c < 8; ++c)
                        visitor.mVertices.push_back(bb.corner(c));
                }
            }
            return visitor.mVertices;
        }
    }

    namespace
    {
        // Use the same scaled hull that will be created on the first impulse.
        // Querying it must not activate items that the boot passes beside.
        JPH::ShapeRefC inventoryHull(
            PhysicsTaskScheduler& scheduler, const MWWorld::Ptr& item, const std::vector<osg::Vec3f>& vertices)
        {
            JPH::AABox bounds;
            JPH::ShapeRefC hull;
            try
            {
                hull = scheduler.getItemHull(vertices, item.getCellRef().getScale(), false, bounds);
            }
            catch (const std::exception&)
            {
                return {};
            }
            if (!hull)
            {
                if (!bounds.IsValid())
                    return {};
                const auto extent = JPH::Vec3::sClamp(bounds.GetExtent(), JPH::Vec3::sReplicate(0.5f),
                    JPH::Vec3::sReplicate(256.f));
                hull = new JPH::RotatedTranslatedShape(bounds.GetCenter(), JPH::Quat::sIdentity(),
                    new JPH::BoxShape(extent, 0.05f));
            }
            return hull;
        }

        JPH::TransformedShape inventoryPose(const MWWorld::Ptr& item, const JPH::Shape* hull)
        {
            const auto origin = Misc::Convert::toJolt<JPH::RVec3>(item.getRefData().getPosition().asVec3());
            const auto rawRot = item.getRefData().getBaseNode()
                ? Misc::Convert::toJolt(item.getRefData().getBaseNode()->getAttitude())
                : JPH::Quat::sIdentity();
            const auto rotation = (std::isfinite(rawRot.LengthSq()) && rawRot.LengthSq() > 1e-12f)
                ? rawRot.Normalized()
                : JPH::Quat::sIdentity();
            return JPH::TransformedShape(origin + rotation * hull->GetCenterOfMass(), rotation, hull, {});
        }
    }

    float PhysicsSystem::sweepKickItem(const MWWorld::Ptr& item, const osg::Vec3f& from,
        const osg::Vec3f& to, float radius, osg::Vec3f& point) const
    {
        const auto* node = item.getRefData().getBaseNode();
        if (!node)
            return -1.f;
        const auto vertices = collectObjectVertices(node);
        if (vertices.size() < 4 || vertices.size() > 262144)
            return -1.f;
        const auto hull = inventoryHull(*mTaskScheduler, item, vertices);
        if (!hull)
            return -1.f;
        JPH::SphereShape boot(radius);
        boot.SetEmbedded();
        const auto start = Misc::Convert::toJolt<JPH::RVec3>(from);
        const JPH::RShapeCast cast(&boot, JPH::Vec3::sReplicate(1.f), JPH::RMat44::sTranslation(start),
            Misc::Convert::toJolt<JPH::Vec3>(to - from));
        JPH::ShapeCastSettings settings;
        settings.mReturnDeepestPoint = true;
        JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> hits;
        inventoryPose(item, hull).CastShape(cast, settings, start, hits);
        if (!hits.HadHit())
            return -1.f;
        point = from + Misc::Convert::toOsg(hits.mHit.mContactPointOn2);
        return hits.mHit.mFraction;
    }

    std::optional<float> PhysicsSystem::sceneryCargoLift(const Object& support, const MWWorld::Ptr& item) const
    {
        // Inventory items can be drawn without any collision body. Check
        // their prospective hull before either side of the stack moves.
        // A heavy helmet embedded in a thin cushion can push it through
        // the altar underneath in a single position correction.
        const auto* node = item.getRefData().getBaseNode();
        const auto* existing = getObject(item);
        JPH::TransformedShape cargo;
        if (existing && existing->isDynamic())
            cargo = existing->getCollisionObject()->GetTransformedShape();
        else
        {
            if (!node)
                return std::nullopt;
            const auto vertices = collectObjectVertices(node);
            if (vertices.size() < 4 || vertices.size() > 262144)
                return std::nullopt;
            const auto hull = inventoryHull(*mTaskScheduler, item, vertices);
            if (!hull)
                return std::nullopt;
            cargo = inventoryPose(item, hull);
        }
        const auto shape = support.sceneryShape();
        const auto transform = support.getCollisionObject()->GetWorldTransform()
            * JPH::Mat44::sTranslation(shape->GetCenterOfMass());
        JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
        cargo.CollideShape(shape, JPH::Vec3::sReplicate(1.f), transform, {}, transform.GetTranslation(), hits);
        // The support is shape 1. Lift along world Z, never along a sloping
        // normal into adjacent plates. Thin utensils are often authored a
        // couple of units below the surface, even deeper than their thickness.
        const float limit = std::clamp(.45f * cargo.GetWorldSpaceBounds().GetSize().GetZ(), 3.f, 6.f);
        float lift = 0.f;
        for (const auto& hit : hits.mHits)
        {
            if (hit.mPenetrationDepth <= .85f)
                continue;
            const float up = hit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()).GetZ();
            if (up <= .55f || hit.mPenetrationDepth > up * limit)
                return std::nullopt;
            lift = std::max(lift, hit.mPenetrationDepth / up + .05f);
        }
        return lift;
    }

    void PhysicsSystem::initScenery(Object& object)
    {
        const auto ptr = object.getPtr();
        if (ptr.isEmpty())
            return;
        const auto modelView = ptr.getClass().getModel(ptr);
        if (modelView.empty())
            return;
        const auto model = modelView.value();
        const auto type = furnishingType(model);
        const auto* node = ptr.getRefData().getBaseNode();
        if (type == Furnishing::Fixed || !node || !node->getNumChildren() || !ptr.getClass().getScript(ptr).empty())
            return;
        auto found = mSceneryShapes.find(model);
        if (found == mSceneryShapes.end())
        {
            const auto shape = buildSceneryShape(type, model, collectObjectTriangles(node, true));
            found = mSceneryShapes.emplace(model, shape).first;
        }
        object.setScenery(found->second);
        if (ptr.getRefData().getReleasedMotion())
        {
            if (const float mass = getSceneryMass(ptr); mass > 0.f)
            {
                mStaticSceneryRefs.erase(ptr.mRef);
                mTaskScheduler->addSleepingProp(mObjects.at(ptr.mRef), {}, mass);
                return;
            }
        }
        if (!object.isDynamic())
            mStaticSceneryRefs.insert(ptr.mRef);
    }

    float PhysicsSystem::getSceneryMass(const MWWorld::ConstPtr& ptr) const
    {
        if (ptr.isEmpty() || !ptr.isInCell() || !Settings::game().mBrutalDynamicProps
            || !Settings::game().mBrutalEnabled || !ptr.getRefData().isEnabled())
            return 0.f;
        const auto* object = getObject(ptr);
        return object && object->getScenery() ? object->sceneryLoad().mass : 0.f;
    }

    bool PhysicsSystem::canHoldObject(const MWWorld::ConstPtr& ptr) const
    {
        if (ptr.isEmpty() || !ptr.isInCell() || !ptr.getRefData().isEnabled() || ptr.getClass().isActor())
            return false;
        const unsigned int type = ptr.getType();
        if (type == ESM::REC_STAT || type == ESM::REC_CONT)
        {
            if (!Settings::game().mBrutalDynamicProps || !Settings::game().mBrutalEnabled)
                return false;
            const auto* object = getObject(ptr);
            return object && object->getScenery() && object->sceneryLoad().liftable
                && object->hasScenerySupport(getWaterHeight());
        }
        bool validType = (type == ESM::REC_MISC || type == ESM::REC_ALCH || type == ESM::REC_INGR
            || type == ESM::REC_BOOK || type == ESM::REC_APPA || type == ESM::REC_CLOT
            || type == ESM::REC_ARMO || type == ESM::REC_WEAP || type == ESM::REC_LOCK
            || type == ESM::REC_PROB || type == ESM::REC_REPA);
        if (type == ESM::REC_LIGH)
        {
            validType = (ptr.get<ESM::Light>()->mBase->mData.mFlags & ESM::Light::Carry) != 0;
            if (!validType && Settings::game().mBrutalEnabled && Settings::game().mBrutalDynamicProps
                && ptr.getClass().getScript(ptr).empty())
            {
                // Carry controls taking a light into inventory. Loose candle
                // stands still have a physical base, unlike wall fixtures,
                // suspended lanterns, fires and meshless point lights.
                const auto model = ptr.getClass().getModel(ptr);
                std::string_view path = model.empty() ? std::string_view{} : model.value();
                if (path.starts_with("meshes/"))
                    path.remove_prefix(7);
                validType = path.starts_with("l/light_com_candle_") || path.starts_with("l/light_de_candle_")
                    || path.starts_with("l/light_6th_candle_") || path.starts_with("l/light_com_lamp_")
                    || path.starts_with("l/light_de_lamp_") || path == "l/light_redware_lamp.nif";
            }
        }
        if (!validType)
            return false;
        const float weight = ptr.getClass().getWeight(ptr);
        if (!std::isfinite(weight) || weight > 150.f)
            return false;
        float radius = 0.f;
        if (const Object* obj = getObject(ptr))
            radius = obj->getDynamicHalfExtents().length();
        else
        {
            const osg::BoundingBox bb = computeChildLocalBounds(ptr.getRefData().getBaseNode());
            if (!bb.valid())
                return false;
            radius = bb.radius() * std::max(0.1f, ptr.getCellRef().getScale());
        }
        return std::isfinite(radius) && radius <= 110.f;
    }

    std::vector<std::pair<osg::Vec3f, osg::Vec3f>> PhysicsSystem::getDynamicPropPromotionBoxes(float dt) const
    {
        return mTaskScheduler->getActiveDynamicPropBoxes(dt);
    }

    bool PhysicsSystem::promoteSleepingProp(const MWWorld::Ptr& ptr)
    {
        if (!(Settings::game().mBrutalDynamicProps || Settings::game().mBrutalObjectGrab))
            return false;
        if (ptr.getType() == ESM::REC_STAT || ptr.getType() == ESM::REC_CONT || !canHoldObject(ptr))
            return false;
        std::shared_ptr<Object> object;
        if (auto found = mObjects.find(ptr.mRef); found != mObjects.end())
        {
            if (found->second->isDynamic())
                return false;
            object = found->second;
        }
        const auto* baseNode = ptr.getRefData().getBaseNode();
        if (!baseNode)
            return false;
        const auto vertices = collectObjectVertices(baseNode);
        if (!object)
        {
            auto shape = std::make_shared<Resource::PhysicsShape>();
            shape->mCollisionShape = new JPH::BoxShape(JPH::Vec3::sReplicate(1.f));
            shape->mVisualCollisionType = Resource::VisualCollisionType::Default;
            auto instance = Resource::makeInstance(shape);
            object = std::make_shared<Object>(
                ptr, instance, baseNode->getAttitude(), Layers::WORLD, mTaskScheduler.get());
            mObjects.emplace(ptr.mRef, object);
        }
        const float mass = looseItemMass(ptr);
        std::optional<osg::Vec3f> roomHint;
        const MWWorld::Ptr player = MWMechanics::getPlayer();
        if (!player.isEmpty() && player.isInCell() && ptr.isInCell()
            && player.getCell()->getCell()->getWorldSpace() == ptr.getCell()->getCell()->getWorldSpace())
            roomHint = player.getRefData().getPosition().asVec3() + osg::Vec3f(0.f, 0.f, 80.f);
        mTaskScheduler->addSleepingProp(object, vertices, mass, roomHint);
        return true;
    }

    bool PhysicsSystem::wakeDynamicProp(const MWWorld::Ptr& ptr)
    {
        if (!(Settings::game().mBrutalDynamicProps || Settings::game().mBrutalObjectGrab))
            return false;
        if (ptr.getType() == ESM::REC_STAT || ptr.getType() == ESM::REC_CONT)
        {
            if (getSceneryMass(ptr) <= 0.f)
                return false;
        }
        else
        {
            if (!canHoldObject(ptr))
                return false;
            promoteSleepingProp(ptr);
        }
        const auto found = mObjects.find(ptr.mRef);
        if (found == mObjects.end())
            return false;
        mTaskScheduler->wakeDynamicProp(found->second);
        return true;
    }

    std::pair<MWWorld::Ptr, unsigned> PhysicsSystem::findDetachedGrabFragment(
        const MWWorld::Ptr& player, const osg::Vec3f& from, const osg::Vec3f& to) const
    {
        if (!Settings::game().mBrutalObjectGrab || !player.isInCell()
            || (mRagdolls.empty() && mSeveredHandOwners.empty()))
            return {};
        const auto* actor = getActor(player);
        const auto cast = [&](const osg::Vec3f& end) {
            return traceSurface(mTaskScheduler->world(), from, end, Layers::SCENERY | Layers::DYNAMIC_WORLD,
                Layers::ACTOR | Layers::DYNAMIC_WORLD,
                JPH::IgnoreSingleBodyFilter(actor ? actor->getPhysicsBody() : JPH::BodyID()));
        };
        const auto fragmentAt = [&](const SurfaceHit& ray) -> std::pair<MWWorld::Ptr, unsigned> {
            if (!ray.hit || !ray.body || ray.hitObject.isEmpty())
                return {};
            if (const auto found = mRagdolls.find(ray.hitObject.mRef); found != mRagdolls.end() && found->second)
            {
                if (const unsigned fragment = found->second->detachedFragment(ray.body))
                {
                    if (!found->second->canGrabDetachedFragment(fragment))
                        return {};
                    const auto ptr = found->second->getPtr();
                    if (ptr.isInCell() && ptr.getRefData().isEnabled())
                        return { ptr, fragment };
                }
            }
            if (const Actor* owner = getActor(ray.hitObject))
            {
                if (const unsigned handFrag = owner->detachedHandFragment(ray.body))
                {
                    const auto ptr = owner->getPtr();
                    if (ptr.isInCell() && ptr.getRefData().isEnabled())
                        return { ptr, handFrag };
                }
            }
            return {};
        };
        const auto central = cast(to);
        if (auto hit = fragmentAt(central); hit.second)
            return hit;

        // A small crosshair tolerance covers the edges of irregular skin and
        // tiny movements of a fragment that has not quite stopped rolling.
        auto forward = to - from;
        const float reach = forward.normalize();
        if (reach < 1.f)
            return {};
        auto right = forward ^ osg::Vec3f(0, 0, 1);
        if (right.normalize() < .001f)
            right.set(1, 0, 0);
        const auto up = right ^ forward;
        std::pair<MWWorld::Ptr, unsigned> best;
        float fraction = std::min(1.f, float(central.fraction) + .045f);
        for (const auto& lateral : { right, -right, up, -up })
        {
            auto direction = forward + lateral * .036f;
            direction.normalize();
            const auto ray = cast(from + direction * reach);
            if (ray.fraction < fraction)
                if (auto hit = fragmentAt(ray); hit.second)
                {
                    best = std::move(hit);
                    fraction = ray.fraction;
                }
        }
        return best;
    }

    bool PhysicsSystem::holdObject(const MWWorld::Ptr& ptr, const MWWorld::Ptr& holder, HeldObjectInfo* info,
        unsigned fragment, bool pocketTake)
    {
        if (!Settings::game().mBrutalObjectGrab || hasHeldObject())
            return false;
        const Actor* holderActor = getActor(holder);
        const JPH::Body* owner = holderActor ? holderActor->getCollisionObject() : nullptr;
        if (fragment)
        {
            const bool severedHand = Actor::isDetachedHandFragment(fragment);
            const Ragdoll* ragdoll = nullptr;
            float fragMass = 0.f, fragMaxExtent = 0.f;
            std::vector<JPH::Body*> bodies;
            std::vector<RagdollEnhancement::ConeTwist*> joints;
            if (severedHand)
            {
                const Actor* handOwner = getActor(ptr);
                JPH::Body* handBody = handOwner ? handOwner->getDetachedHandBody(fragment) : nullptr;
                if (!handBody || !handBody->IsInBroadPhase() || !handBody->IsDynamic())
                    return false;
                bodies.push_back(handBody);
            }
            else
            {
                const auto found = mRagdolls.find(ptr.mRef);
                if (found == mRagdolls.end())
                    return false;
                ragdoll = found->second.get();
                if (!ragdoll->canGrabDetachedFragment(fragment, &fragMass, &fragMaxExtent))
                    return false;
                bodies = ragdoll->detachedBodies(fragment);
                if (JPH::Body* pinBody = found->second->wallPinBody();
                    pinBody && std::find(bodies.begin(), bodies.end(), pinBody) != bodies.end())
                    found->second->releaseWallPin(true);
                const bool arm = fragment == 4u || fragment == 8u;
                // Grip the forearm, retaining the elbow's relative pose. The upper-arm
                // capsule can end at a broad clothing/cut surface that is not a handle.
                if (arm && bodies.size() == 2)
                    std::swap(bodies[0], bodies[1]);
                joints = ragdoll->detachedJoints(fragment);
            }
            osg::Vec3f lo, hi, initLin, initAng;
            const float mass = mTaskScheduler->holdDetachedFragment(
                bodies, joints, owner, lo, hi, mHeldPickupTransform, &initLin, &initAng);
            if (mass <= 0.f)
                return false;
            mHeldObject = ptr;
            mHeldFragment = fragment;
            mHeldMass = mass;
            mHeldPoseReady = false;
            mHeldVelocity = {};
            mHeldPickupCoastDist = 0.f;
            mHeldPickupContacted = false;
            auto clampVel = [](osg::Vec3f v, float limit) {
                if (!v.valid() || !std::isfinite(v.x()) || !std::isfinite(v.y()) || !std::isfinite(v.z()))
                    return osg::Vec3f();
                const float len = v.length();
                return len > limit ? v * (limit / len) : v;
            };
            mHeldPickupLinearVel = clampVel(initLin, 200.f);
            mHeldPickupAngularVel = clampVel(initAng, 12.f);
            mHeldGrip = {};
            auto& grip = mHeldGrip;
            grip.center = grip.contact = (lo + hi) * .5f;
            grip.half = (hi - lo) * .5f;
            if (severedHand)
            {
                // Bip01 L/R Hand: +X points from wrist cut toward fingertips; the
                // thinner transverse axis (Y on stock/modded biped rigs) is palm normal.
                grip.lengthAxis = 0;
                grip.depthAxis = grip.half.y() <= grip.half.z() ? 1 : 2;
                const int widthAxis = 3 - grip.lengthAxis - grip.depthAxis;
                // Grip around the narrow wrist just above the cut so the player's fingers
                // and thumb wrap visibly around the wrist while the severed palm and
                // fingers extend upward above the fist.
                const float gripAlong = grip.center[grip.lengthAxis] - grip.half[grip.lengthAxis] * .42f;
                osg::BoundingBoxf slice;
                if (const auto* hull = dynamic_cast<const JPH::ConvexHullShape*>(bodies.front()->GetShape()))
                {
                    const JPH::Vec3 com = hull->GetCenterOfMass();
                    const float band = std::max(1.2f, grip.half[grip.lengthAxis] * .22f);
                    for (JPH::uint i = 0; i < hull->GetNumPoints(); ++i)
                    {
                        const osg::Vec3f pt = Misc::Convert::toOsg(hull->GetPoint(i) - com);
                        if (std::abs(pt[grip.lengthAxis] - gripAlong) <= band)
                            slice.expandBy(pt);
                    }
                }
                grip.contact = slice.valid() ? slice.center() : grip.center;
                grip.contact[grip.lengthAxis] = gripAlong;
                const float sliceDepth = slice.valid()
                    ? (slice._max[grip.depthAxis] - slice._min[grip.depthAxis]) * .5f
                    : grip.half[grip.depthAxis];
                const float sliceWidth = slice.valid()
                    ? (slice._max[widthAxis] - slice._min[widthAxis]) * .5f
                    : grip.half[widthAxis];
                grip.narrowEnd = true;
                grip.firmGrip = true;
                grip.endUpSign = 1;
                grip.thickness = std::clamp(std::max(sliceDepth * 1.15f, sliceWidth * .72f), 1.85f, 3.4f);
            }
            else if (fragment == Ragdoll::HeadFragment)
            {
                // Use the rendered bone to orient the face and crown in the body's frame.
                const auto& bone = ragdoll->getHeadBoneFromBody();
                grip.head = true;
                grip.headUp = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), bone);
                grip.headUp.normalize();
                grip.headForward = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), bone);
                grip.headForward -= grip.headUp * (grip.headForward * grip.headUp);
                grip.headForward.normalize();
                if (ragdoll->isCreature())
                {
                    grip.contact -= grip.headUp * grip.half.y();
                    grip.thickness = std::clamp(grip.half[2], 3.f, 14.f);
                }
                else
                {
                    // Rest the skull on the palm. Helmets change the clearance
                    // around this anchor while the hand stays under the jaw.
                    grip.center = {};
                    grip.contact = -grip.headUp * Ragdoll::NpcHeadRadius;
                    grip.thickness = Ragdoll::NpcHeadRadius;
                    for (int i = 0; i < 3; ++i)
                        grip.half[i] = std::max(std::abs(lo[i]), std::abs(hi[i]));
                }
                if (ragdoll->isCreature() && (fragMass > 11.f || fragMaxExtent > 34.f))
                    grip.dual = true;
            }
            else
            {
                const bool arm = fragment == 4u || fragment == 8u;
                // The grip collider's Y axis follows the forearm or calf. A limb
                // needs a closed cylindrical grip rather than the open prop-support pose.
                grip.lengthAxis = 1;
                grip.depthAxis = 2;
                grip.contact = arm ? osg::Vec3f() : osg::Vec3f(0.f, -2.f, 0.f);
                grip.narrowEnd = true;
                grip.shaft = arm;
                grip.thickness = ragdoll->isCreature()
                    ? std::clamp(grip.half[2], arm ? 4.f : 5.f, 10.f)
                    : (arm ? 4.f : 5.f);
                if (ragdoll->isCreature() && (fragMass > 11.f || fragMaxExtent > 34.f))
                    grip.dual = true;
            }
            if (info)
                *info = { grip.half, mass, grip.half.length(), grip.dual };
            return true;
        }
        if (!canHoldObject(ptr))
            return false;
        const auto* baseNode = ptr.getRefData().getBaseNode();
        if (!baseNode)
            return false;
        const auto vertices = collectObjectVertices(baseNode);
        std::shared_ptr<Object> object;
        PickupBody pickupBody = PickupBody::Missing;
        if (auto found = mObjects.find(ptr.mRef); found != mObjects.end())
        {
            object = found->second;
            pickupBody = object->isDynamic() ? PickupBody::Dynamic : PickupBody::Static;
        }
        else
        {
            auto shape = std::make_shared<Resource::PhysicsShape>();
            shape->mCollisionShape = new JPH::BoxShape(JPH::Vec3::sReplicate(1.f));
            shape->mVisualCollisionType = Resource::VisualCollisionType::Default;
            auto instance = Resource::makeInstance(shape);
            object = std::make_shared<Object>(ptr, instance, baseNode->getAttitude(),
                Layers::WORLD, mTaskScheduler.get());
            mObjects.emplace(ptr.mRef, object);
        }
        const bool scenery = object->getScenery() != nullptr;
        if (scenery && (pocketTake || !object->isDynamic()))
            return false;
        const float weight = scenery ? object->getDynamicMass() : std::max(0.f, ptr.getClass().getWeight(ptr));
        const float mass = scenery ? weight : looseItemMass(ptr);
        mHeldPickupTransform.makeRotate(baseNode->getAttitude());
        mHeldPickupTransform.setTrans(baseNode->getPosition());
        osg::Vec3f initLin, initAng;
        mTaskScheduler->holdObject(object, vertices, mass, owner, &initLin, &initAng);
        mHeldObject = ptr;
        mHeldPickupBody = pickupBody;
        mHeldFragment = 0;
        mHeldMass = mass;
        mHeldPickupCoastDist = 0.f;
        mHeldPickupContacted = false;
        if (pocketTake)
        {
            mHeldPickupLinearVel = {};
            mHeldPickupAngularVel = {};
        }
        else
        {
            auto clampVel = [](osg::Vec3f v, float limit) {
                if (!v.valid() || !std::isfinite(v.x()) || !std::isfinite(v.y()) || !std::isfinite(v.z()))
                    return osg::Vec3f();
                const float len = v.length();
                return len > limit ? v * (limit / len) : v;
            };
            mHeldPickupLinearVel = clampVel(initLin, 200.f);
            mHeldPickupAngularVel = clampVel(initAng, 12.f);
        }
        const osg::Vec3f half = object->getDynamicHalfExtents();
        const float radius = half.length();
        bool isMeleeWeapon = false;
        bool isSharpWeapon = false;
        bool isPinWeapon = false;
        if (ptr.getType() == ESM::REC_WEAP)
        {
            const auto& type = ptr.get<ESM::Weapon>()->mBase->mData.mType;
            isPinWeapon = type == ESM::WeaponType::ShortBladeOneHand
                || type == ESM::WeaponType::LongBladeOneHand
                || type == ESM::WeaponType::LongBladeTwoHand
                || type == ESM::WeaponType::SpearTwoWide;
            isSharpWeapon = isPinWeapon
                || type == ESM::WeaponType::AxeOneHand
                || type == ESM::WeaponType::AxeTwoHand;
            const bool isBluntWeapon = type == ESM::WeaponType::BluntOneHand
                || type == ESM::WeaponType::BluntTwoClose
                || type == ESM::WeaponType::BluntTwoWide;
            isMeleeWeapon = isSharpWeapon || isBluntWeapon;
        }
        bool isLightOneHand = false;
        bool isRangedSmall = false;
        bool isBow = false;
        bool isCrossbow = false;
        bool isSmallArmor = false;
        bool isPainting = false;
        bool isLute = false;
        bool isSpipe = false;
        bool isWelkynd = false;
        bool isPaperSheet = false;
        bool isHookah = false;
        bool isBellows = false;
        bool isBasketProp = false;
        bool isAshStatue = false;
        bool isDwrvArtifact50 = false;
        if (ptr.getType() == ESM::REC_ARMO && weight < 15.f)
        {
            const auto armorType = ptr.get<ESM::Armor>()->mBase->mData.mType;
            isSmallArmor = armorType == ESM::Armor::LGauntlet || armorType == ESM::Armor::RGauntlet
                || armorType == ESM::Armor::LBracer || armorType == ESM::Armor::RBracer;
        }
        if (ptr.getType() == ESM::REC_APPA && !scenery)
        {
            const auto idTmp = Misc::StringUtils::lowerCase(ptr.getCellRef().getRefId().toString());
            const auto modelTmp = ptr.getClass().getModel(ptr);
            const std::string_view mView = modelTmp.empty() ? std::string_view{} : modelTmp.value();
            isSpipe = idTmp.find("spipe") != std::string::npos;
            isHookah = idTmp.find("hookah") != std::string::npos || mView.find("hooka") != std::string_view::npos;
        }
        if (ptr.getType() == ESM::REC_BOOK && !scenery && weight < 3.f)
        {
            const auto modelTmp = ptr.getClass().getModel(ptr);
            const std::string_view mView = modelTmp.empty() ? std::string_view{} : modelTmp.value();
            if (Object::isPaperProp(ptr) && half.z() < 1.8f && mView.find("scroll") == std::string_view::npos)
                isPaperSheet = true;
        }
        if (ptr.getType() == ESM::REC_WEAP && !isMeleeWeapon)
        {
            const auto type = ptr.get<ESM::Weapon>()->mBase->mData.mType;
            isRangedSmall = type == ESM::WeaponType::Arrow || type == ESM::WeaponType::Bolt
                || type == ESM::WeaponType::MarksmanThrown;
            isBow = type == ESM::WeaponType::MarksmanBow;
            isCrossbow = type == ESM::WeaponType::MarksmanCrossbow;
        }
        if ((ptr.getType() == ESM::REC_LIGH || ptr.getType() == ESM::REC_MISC) && !scenery)
        {
            const auto modelView = ptr.getClass().getModel(ptr);
            const std::string_view model = modelView.empty() ? std::string_view{} : modelView.value();
            if (ptr.getType() == ESM::REC_MISC)
            {
                isPainting = model.find("painting") != std::string_view::npos && half.z() < 4.f;
                isLute = model.find("lute") != std::string_view::npos;
                isBellows = model.find("bellow") != std::string_view::npos;
                isBasketProp = model.find("basket") != std::string_view::npos;
                isAshStatue = model.find("ash_statue") != std::string_view::npos;
                isDwrvArtifact50 = model.find("dwrv_artifact50") != std::string_view::npos;
                if (weight < 2.f && half.z() < 1.8f
                    && (model.find("paper") != std::string_view::npos
                        || model.find("parchment") != std::string_view::npos))
                    isPaperSheet = true;
            }
            if (weight < 6.f && ptr.getType() == ESM::REC_LIGH)
            {
                const bool isLantern = model.find("lantern") != std::string_view::npos;
                isWelkynd = model.find("welkynd") != std::string_view::npos || model.find("welkyd") != std::string_view::npos;
                if (!isLantern && half.z() < 26.f && std::max(half.x(), half.y()) < 10.f)
                    isLightOneHand = true;
            }
        }
        // Arrows, bolts, thrown weapons, un-drawn bows, small gauntlets/bracers, skooma pipe,
        // loose paper sheets, and compact non-lantern lights are carried in one hand.
        const bool dualGrip = scenery || isMeleeWeapon
            || (!isBow && !isCrossbow && !isSmallArmor && !isSpipe && !isPaperSheet && weight >= 6.f)
            || (radius >= 18.f && !isRangedSmall && !isBow && !isCrossbow && !isLightOneHand
                && !isSmallArmor && !isSpipe && !isPaperSheet);
        mHeldPoseReady = false;
        mHeldVelocity = {};
        mHeldGrip = {};
        auto& grip = mHeldGrip;
        grip.dual = dualGrip;
        grip.scenery = scenery;
        grip.isBasket = isBasketProp || (scenery && object->getScenery()->type == Furnishing::Basket);
        grip.meleeWeapon = isMeleeWeapon;
        grip.sharpWeapon = isSharpWeapon;
        grip.pinWeapon = isPinWeapon;
        grip.pocketTake = pocketTake;
        grip.weaponWeight = weight;
        grip.shield = dualGrip && !isMeleeWeapon && ptr.getType() == ESM::REC_ARMO
            && ptr.get<ESM::Armor>()->mBase->mData.mType == ESM::Armor::Shield;
        const float scale = ptr.getCellRef().getScale();
        osg::BoundingBox bounds;
        for (const auto& vertex : vertices)
            bounds.expandBy(vertex * scale);
        grip.center = bounds.valid() ? bounds.center() : osg::Vec3f();
        grip.half = bounds.valid() ? (bounds._max - bounds._min) * .5f : half;
        grip.contact = grip.center;
        const auto largest = [&](int a, int b) { return grip.half[a] >= grip.half[b] ? a : b; };
        const auto section = [&](int axis, float fraction, float band) {
            const float along = grip.center[axis] + fraction * grip.half[axis];
            osg::BoundingBox slice;
            for (const auto& vertex : vertices)
            {
                const auto point = vertex * scale;
                if (std::abs(point[axis] - along) <= grip.half[axis] * band)
                    slice.expandBy(point);
            }
            return slice;
        };
        grip.lengthAxis = largest(largest(0, 1), 2);
        if (isMeleeWeapon)
        {
            // Most Morrowind melee weapon meshes keep the handle near origin (0,0,0) and
            // extend the blade/shaft along +Y toward the tip (+X edge/guard, +Z flat),
            // but some vanilla/Bloodmoon and modded meshes (e.g. reverse-grip daggers or
            // +Z ice blades) orient their blade along -Y or another principal axis.
            // Detect the canonical right-handed frame (weaponEdge, weaponAxis, weaponFlat)
            // so gripping, aiming, aerodynamic flight, and sticking always orient handle->tip.
            const auto triangles = collectObjectTriangles(baseNode);
            const auto weaponType = ptr.get<ESM::Weapon>()->mBase->mData.mType;
            const bool isShortBlade = weaponType == ESM::WeaponType::ShortBladeOneHand;
            const bool isBladedSword = isShortBlade
                || weaponType == ESM::WeaponType::LongBladeOneHand
                || weaponType == ESM::WeaponType::LongBladeTwoHand;
            const bool isPolearm = weaponType == ESM::WeaponType::SpearTwoWide
                || weaponType == ESM::WeaponType::BluntTwoWide;

            const osg::Vec3f bMin = bounds.valid() ? bounds._min : -half;
            const osg::Vec3f bMax = bounds.valid() ? bounds._max : half;
            const osg::Vec3f ext = bMax - bMin;
            int mainAxis = 1;
            if (ext.z() > ext.y() * 1.35f && ext.z() >= ext.x())
                mainAxis = 2;
            else if (ext.x() > ext.y() * 1.35f && ext.x() > ext.z())
                mainAxis = 0;

            const float rawMin = bMin[mainAxis];
            const float rawMax = bMax[mainAxis];
            const float weaponLen = std::max(8.f, rawMax - rawMin);
            float bladeSign = 1.f;
            if (!isPolearm)
            {
                if ((rawMax <= 0.f && rawMin < 0.f)
                    || (rawMin < 0.f && rawMax > 0.f && std::abs(rawMin) > rawMax * 1.15f))
                {
                    bladeSign = -1.f;
                }
                else if (isBladedSword && std::abs(std::abs(rawMin) - rawMax) <= weaponLen * 0.15f)
                {
                    // Centered blade/dagger mesh: the sharp blade tip tapers much narrower than the pommel.
                    const float endBand = weaponLen * 0.12f;
                    osg::BoundingBox negBox, posBox;
                    for (const auto& vertex : vertices)
                    {
                        const osg::Vec3f p = vertex * scale;
                        if (p[mainAxis] <= rawMin + endBand)
                            negBox.expandBy(p);
                        if (p[mainAxis] >= rawMax - endBand)
                            posBox.expandBy(p);
                    }
                    if (negBox.valid() && posBox.valid())
                    {
                        const int t0 = (mainAxis + 1) % 3;
                        const int t1 = (mainAxis + 2) % 3;
                        const float negW = std::max(negBox._max[t0] - negBox._min[t0], negBox._max[t1] - negBox._min[t1]);
                        const float posW = std::max(posBox._max[t0] - posBox._min[t0], posBox._max[t1] - posBox._min[t1]);
                        if (negW < posW * 0.65f && posW > 1.5f)
                            bladeSign = -1.f;
                    }
                }
            }
            else if (rawMax <= 2.f && rawMin < -10.f)
            {
                bladeSign = -1.f;
            }

            osg::Vec3f weaponAxis;
            weaponAxis[mainAxis] = bladeSign;
            int flatAxis = 2;
            if (mainAxis == 1)
                flatAxis = 2;
            else
            {
                const int t0 = (mainAxis + 1) % 3;
                const int t1 = (mainAxis + 2) % 3;
                flatAxis = ext[t0] <= ext[t1] ? t0 : t1;
            }
            osg::Vec3f weaponFlat;
            weaponFlat[flatAxis] = 1.f;
            const osg::Vec3f weaponEdge = weaponAxis ^ weaponFlat;
            grip.lengthAxis = mainAxis;
            grip.depthAxis = flatAxis;
            grip.weaponEdge = weaponEdge;
            grip.weaponAxis = weaponAxis;
            grip.weaponFlat = weaponFlat;

            const auto toCanon = [&](const osg::Vec3f& p) {
                return osg::Vec3f(p * weaponEdge, p * weaponAxis, p * weaponFlat);
            };
            const auto fromCanon = [&](const osg::Vec3f& c) {
                return weaponEdge * c.x() + weaponAxis * c.y() + weaponFlat * c.z();
            };

            const float yMin = bladeSign > 0.f ? rawMin : -rawMax;
            const float yMax = bladeSign > 0.f ? rawMax : -rawMin;

            const auto measureSlice = [&](float yCenter, float halfBand) {
                osg::BoundingBox slice;
                const auto addEdgeCross = [&](const osg::Vec3f& p0, const osg::Vec3f& p1) {
                    const float d0 = p0.y() - yCenter;
                    const float d1 = p1.y() - yCenter;
                    if ((d0 <= 0.f && d1 >= 0.f) || (d0 >= 0.f && d1 <= 0.f))
                    {
                        const float denom = d1 - d0;
                        if (std::abs(denom) > 1e-5f)
                        {
                            const float t = std::clamp(-d0 / denom, 0.f, 1.f);
                            slice.expandBy(p0 + (p1 - p0) * t);
                        }
                    }
                };
                for (const auto& tri : triangles)
                {
                    const osg::Vec3f a = toCanon(tri.a * scale);
                    const osg::Vec3f b = toCanon(tri.b * scale);
                    const osg::Vec3f c = toCanon(tri.c * scale);
                    if (std::abs(a.y() - yCenter) <= halfBand)
                        slice.expandBy(a);
                    if (std::abs(b.y() - yCenter) <= halfBand)
                        slice.expandBy(b);
                    if (std::abs(c.y() - yCenter) <= halfBand)
                        slice.expandBy(c);
                    addEdgeCross(a, b);
                    addEdgeCross(b, c);
                    addEdgeCross(c, a);
                }
                if (!slice.valid())
                {
                    for (const auto& vertex : vertices)
                    {
                        const auto point = toCanon(vertex * scale);
                        if (std::abs(point.y() - yCenter) <= halfBand)
                            slice.expandBy(point);
                    }
                }
                return slice;
            };

            // 1. Detect crossguard on bladed swords/daggers so the right fist sits cleanly on
            // the leather grip below the guard and blade length measures from guard to tip.
            float guardLowY = isShortBlade ? 2.5f : 4.f;
            float guardHighY = isShortBlade ? 4.5f : 6.5f;
            bool foundGuard = false;
            if (isBladedSword)
            {
                const float gMin = std::max(yMin + 2.5f, -3.f);
                const float gMax = std::min(yMax - 4.f, std::max(14.f, yMin + weaponLen * 0.42f));
                if (gMax > gMin)
                {
                    // Baseline grip half-width in the handle zone below y=0.
                    float baseHalfX = 1.3f;
                    if (const auto baseSlice = measureSlice(std::clamp((yMin + gMin) * 0.5f, yMin + 1.5f, gMin), 1.2f);
                        baseSlice.valid())
                        baseHalfX = std::clamp((baseSlice._max.x() - baseSlice._min.x()) * 0.5f, 0.65f, 2.6f);

                    constexpr int guardSamples = 32;
                    std::array<float, guardSamples + 1> sampleY{};
                    std::array<float, guardSamples + 1> sampleHalfX{};
                    float widestX = 0.f;
                    int widestIdx = -1;
                    for (int s = 0; s <= guardSamples; ++s)
                    {
                        const float y = gMin + (gMax - gMin) * (static_cast<float>(s) / static_cast<float>(guardSamples));
                        sampleY[s] = y;
                        const auto slice = measureSlice(y, 0.9f);
                        const float hx = slice.valid() ? (slice._max.x() - slice._min.x()) * 0.5f : 0.f;
                        sampleHalfX[s] = hx;
                        if (hx > widestX)
                        {
                            widestX = hx;
                            widestIdx = s;
                        }
                    }
                    if (widestIdx >= 0 && widestX > std::max(2.7f, baseHalfX * 1.85f))
                    {
                        foundGuard = true;
                        const float guardThresh = std::max(baseHalfX * 1.45f, widestX * 0.52f);
                        int lowIdx = widestIdx;
                        while (lowIdx > 0 && sampleHalfX[lowIdx - 1] >= guardThresh)
                            --lowIdx;
                        int highIdx = widestIdx;
                        while (highIdx < guardSamples && sampleHalfX[highIdx + 1] >= guardThresh)
                            ++highIdx;
                        guardLowY = sampleY[lowIdx];
                        guardHighY = std::min(yMax - 2.f, sampleY[highIdx] + 1.0f);
                    }
                }
            }

            // 2. Place right-hand handle anchor cleanly on the real grip/shaft clear of the guard & pommel.
            float handleY = isShortBlade ? -2.f : 0.f;
            if (foundGuard)
            {
                const float gripSpan = guardLowY - yMin;
                const float pommelClear = std::min(3.5f, gripSpan * 0.25f);
                const float guardClear = gripSpan >= 14.f ? 6.2f : (gripSpan >= 11.f ? 4.4f : std::min(3.4f, gripSpan * 0.32f));
                const float gripMinY = yMin + pommelClear;
                const float gripMaxY = guardLowY - guardClear;
                if (gripMaxY >= gripMinY)
                    handleY = gripSpan >= 14.f ? std::clamp(gripMaxY - 1.2f, gripMinY, gripMaxY)
                                               : (gripMinY + gripMaxY) * 0.5f;
                else
                    handleY = std::clamp((yMin + guardLowY) * 0.5f, yMin + 1.5f, guardLowY - 1.2f);
            }
            else if (weaponType == ESM::WeaponType::SpearTwoWide)
            {
                handleY = std::clamp(0.f, yMin + std::min(12.f, weaponLen * 0.20f),
                    yMax - std::min(36.f, weaponLen * 0.40f));
            }
            else
            {
                handleY = std::clamp(handleY, yMin + std::min(3.5f, weaponLen * .18f),
                    yMax - std::min(6.f, weaponLen * .35f));
            }

            const auto handleSlice = measureSlice(handleY, 2.2f);
            osg::Vec3f handleCanon;
            if (handleSlice.valid())
            {
                const auto hs = (handleSlice._max - handleSlice._min) * .5f;
                handleCanon = osg::Vec3f(handleSlice.center().x(), handleY, handleSlice.center().z());
                grip.weaponHandleRadius = std::clamp(std::max(hs.x(), hs.z()), .65f, 2.2f);
            }
            else
            {
                const osg::Vec3f centerCanon = toCanon(grip.center);
                handleCanon = osg::Vec3f(centerCanon.x(), handleY, centerCanon.z());
                grip.weaponHandleRadius = 1.2f;
            }
            grip.weaponHandle = fromCanon(handleCanon);
            grip.thickness = grip.weaponHandleRadius;
            grip.contact = grip.weaponHandle;
            grip.weaponTipY = yMax;
            grip.weaponLength = weaponLen;

            // Measure actual blade length from crossguard (or rear shaft clearance on spears) to tip
            // so wall-pinning only triggers when the blade can physically pierce through the body.
            const float pinGuardY = weaponType == ESM::WeaponType::SpearTwoWide
                ? std::min(handleY, yMin + weaponLen * 0.25f)
                : (foundGuard ? guardHighY : (handleY + 6.f));
            grip.weaponBladeLength = std::max(0.f, yMax - pinGuardY);

            // 3. Scan along the blade/shaft ahead of the crossguard/handle using triangle slices
            // to pick a clean left-hand palm support section (~28-32u spread, avoiding guards/heads).
            const float minSupY = foundGuard
                ? std::min(yMax - 3.f, std::max(handleY + 11.f, guardHighY + 4.f))
                : (handleY + std::min(9.f, weaponLen * .42f));
            const float maxSupY = std::max(minSupY, yMax - std::min(5.f, weaponLen * .15f));
            const float idealSupY = std::clamp(handleY + 30.f, minSupY, maxSupY);
            float bestScore = std::numeric_limits<float>::infinity();
            float bestY = idealSupY;
            osg::Vec3f bestCenter(handleCanon.x(), idealSupY, handleCanon.z());
            float bestThickZ = .75f;
            for (int step = 0; step <= 24; ++step)
            {
                const float frac = static_cast<float>(step) / 24.f;
                const float candY = minSupY + (maxSupY - minSupY) * frac;
                const auto slice = measureSlice(candY, 1.8f);
                if (!slice.valid())
                    continue;
                const auto sz = (slice._max - slice._min) * .5f;
                // Penalize bulky weapon heads (hammer/axe heads, broad crossguards) so the
                // open left palm rests on the clean shaft or flat blade instead of clipping a head.
                const float headPenalty = std::max(0.f, sz.x() - 3.4f) * 12.f + std::max(0.f, sz.z() - 2.4f) * 16.f;
                const float distPenalty = std::abs(candY - idealSupY) * .45f;
                const float score = distPenalty + headPenalty;
                if (score < bestScore)
                {
                    bestScore = score;
                    bestY = candY;
                    bestCenter = osg::Vec3f(slice.center().x(), candY, slice.center().z());
                    bestThickZ = std::clamp(sz.z(), .35f, 2.8f);
                }
            }
            grip.weaponSupport = fromCanon(bestCenter);
            grip.weaponSupportY = bestY;
            grip.weaponSupportThickness = bestThickZ;
            grip.span = std::max(6.f, (bestY - handleY) * .5f);
        }
        else if (dualGrip)
        {
            grip.depthAxis = grip.half[0] < grip.half[1] ? 0 : 1;
            if (grip.half[2] < grip.half[grip.depthAxis])
                grip.depthAxis = 2;
            // A flat prop spans its broad horizontal axis; a long prop spans its shaft.
            grip.lengthAxis = grip.depthAxis == 0 ? 1 : 0;
            const int other = 3 - grip.depthAxis - grip.lengthAxis;
            if (!grip.shield && grip.half[other] > grip.half[grip.lengthAxis] * 1.4f)
                grip.lengthAxis = other;
            const int length = grip.lengthAxis, width = 3 - length - grip.depthAxis;
            grip.span = grip.half[length];
            if (grip.shield)
            {
                float nearRim = grip.center[grip.depthAxis];
                for (const auto& vertex : vertices)
                {
                    const auto point = vertex * scale;
                    if (std::abs(point[length] - grip.center[length]) >= grip.span * .86f)
                        nearRim = std::min(nearRim, point[grip.depthAxis]);
                }
                grip.shieldDepth = grip.center[grip.depthAxis] - nearRim;
                grip.span *= .90f;
                // The vanilla rings and straps are reused by several shield meshes.
                // Only fit their grips when both pieces of hardware are present.
                const auto containsVertex = [&](const osg::Vec3f& sample) {
                    return std::any_of(vertices.begin(), vertices.end(),
                        [&](const auto& vertex) { return (vertex - sample).length2() < .04f; });
                };
                if (grip.depthAxis == 2 && grip.lengthAxis == 0
                    && containsVertex({ 3.02f, -.21f, -5.36f })
                    && containsVertex({ -11.84f, -.05f, -3.03f }))
                {
                    grip.shieldStraps = true;
                    grip.shieldGrips = { osg::Vec3f(4.26f, -.21f, -4.32f) * scale,
                        osg::Vec3f(-11.38f, .40f, -2.25f) * scale };
                    grip.shieldGripRadii = { 1.18f * scale, 1.8f * scale };
                }
                else
                {
                    // Detect reused/re-transformed shieldgrip strap hardware (e.g. Tamriel Data shields)
                    // directly from the sub-geometry textured with *shieldgrip*.
                    bool matchedStrapShape = false;
                    if (grip.depthAxis == 2 && grip.lengthAxis == 0)
                    {
                        const auto strapVerts = collectShieldStrapVertices(baseNode);
                        if (strapVerts.size() >= 12)
                        {
                            osg::BoundingBox sBounds;
                            for (const auto& v : strapVerts)
                                sBounds.expandBy(v * scale);
                            const float midX = sBounds.center().x();
                            osg::BoundingBox rightBox, leftBox;
                            for (const auto& v : strapVerts)
                            {
                                const osg::Vec3f p = v * scale;
                                if (p.x() >= midX)
                                    rightBox.expandBy(p);
                                else
                                    leftBox.expandBy(p);
                            }
                            if (rightBox.valid() && leftBox.valid())
                            {
                                const auto fitGrip = [&](const osg::BoundingBox& box, float minR, float maxR) {
                                    // Find the protruding strap vertices closest to the wearer (lowest Z / rear side)
                                    const float rearCut = box._min.z() + (box._max.z() - box._min.z()) * .42f;
                                    osg::BoundingBox rear;
                                    for (const auto& v : strapVerts)
                                    {
                                        const osg::Vec3f p = v * scale;
                                        if (p.z() <= rearCut && ((&box == &rightBox) ? (p.x() >= midX) : (p.x() < midX)))
                                            rear.expandBy(p);
                                    }
                                    const osg::BoundingBox& chosen = rear.valid() ? rear : box;
                                    const float r = std::clamp((chosen._max.x() - chosen._min.x()) * .32f, minR, maxR);
                                    return std::pair{ chosen.center(), r };
                                };
                                const auto [rCenter, rRad] = fitGrip(rightBox, 1.0f * scale, 1.8f * scale);
                                const auto [lCenter, lRad] = fitGrip(leftBox, 1.2f * scale, 2.0f * scale);
                                if ((rCenter - lCenter).length() >= 8.f * scale)
                                {
                                    grip.shieldStraps = true;
                                    grip.shieldGrips = { rCenter, lCenter };
                                    grip.shieldGripRadii = { rRad, lRad };
                                    matchedStrapShape = true;
                                }
                            }
                        }
                    }
                    // On tapered/teardrop/winged shields, clamp rim-grip span to the
                    // actual shield width at hand height so fists never clench empty air.
                    if (!matchedStrapShape)
                    {
                        const auto midSlice = section(width, 0.f, .18f);
                        if (midSlice.valid())
                        {
                            const float sliceHalfLen = (midSlice._max[length] - midSlice._min[length]) * .5f;
                            if (sliceHalfLen >= 5.f)
                            {
                                grip.span = std::min(grip.span, sliceHalfLen * .88f);
                                grip.contact[length] = midSlice.center()[length];
                            }
                        }
                    }
                }
            }
            if (ptr.getType() == ESM::REC_LIGH && !scenery && !grip.shield)
            {
                const auto lm = ptr.getClass().getModel(ptr);
                const std::string_view lmv = lm.empty() ? std::string_view{} : lm.value();
                if (grip.half.z() > std::max(grip.half.x(), grip.half.y()) * 1.15f
                    || lmv.find("candle") != std::string_view::npos)
                    grip.uprightLight = true;
            }
            // On a long prop, prefer the visibly narrower portion of its axis
            // rather than placing one hand on the heavy head.
            if (!scenery && !grip.shield && grip.span > grip.half[width] * 1.9f
                && (grip.half[width] < 9.f || grip.span > grip.half[width] * 3.f || ptr.getType() == ESM::REC_WEAP
                    || (grip.uprightLight && grip.half.z() > std::max(grip.half.x(), grip.half.y()) * 1.15f)))
            {
                float bestWidth = grip.half[width];
                for (const float end : { -.48f, .48f })
                {
                    const auto slice = section(length, end, .50f);
                    if (!slice.valid())
                        continue;
                    const auto size = slice._max - slice._min;
                    const float sectionWidth = std::max(size[width], size[grip.depthAxis]) * .5f;
                    if (sectionWidth < .65f || sectionWidth >= bestWidth)
                        continue;
                    bestWidth = sectionWidth;
                    grip.shaft = true;
                    grip.contact = slice.center();
                    grip.contact[length] = grip.center[length] + end * .56f * grip.half[length];
                    grip.span = std::min(grip.half[length] * .38f, 15.f);
                    grip.thickness = sectionWidth;
                }
                // Uniform shafts (e.g. staves, brooms, fishing poles) have equal
                // width on both halves, so hold near the center within arm span.
                if (!grip.shaft && grip.half[length] > 18.f)
                {
                    grip.shaft = true;
                    grip.contact = grip.center;
                    grip.span = std::min(grip.half[length] * .38f, 15.f);
                    grip.thickness = std::max(.65f, std::min(grip.half[width], grip.half[grip.depthAxis]));
                }
            }
            if (grip.uprightLight && grip.half.z() >= 20.f
                && grip.half.z() > std::max(grip.half.x(), grip.half.y()) * 1.15f)
            {
                // Tall floor candelabra and lamp stands have wide tripod bases or top candle trays
                // around a central vertical pole. Always route them to the upright pole fitter.
                grip.lengthAxis = 2;
                grip.depthAxis = 1;
                grip.shaft = true;
                grip.uprightShaft = true;
                grip.contact = grip.center;
                grip.span = std::min(grip.half.z() * .32f, 14.f);
                grip.thickness = std::min(grip.half.x(), grip.half.y());
            }
            else if (isHookah)
            {
                // Cradle the heavy red glass bulb directly near the bottom center (0,0),
                // strictly ignoring the high-poly dangling mouthpiece hose off to the side.
                float minZ = std::numeric_limits<float>::max();
                for (const auto& v : vertices)
                    minZ = std::min(minZ, (v * scale).z());
                osg::BoundingBox baseBox;
                for (const auto& v : vertices)
                {
                    const auto p = v * scale;
                    if (p.z() <= minZ + 12.f * scale && std::hypot(p.x(), p.y()) <= 14.f * scale)
                        baseBox.expandBy(p);
                }
                if (!baseBox.valid())
                    for (const auto& v : vertices)
                    {
                        const auto p = v * scale;
                        if (std::hypot(p.x(), p.y()) <= 14.f * scale)
                            baseBox.expandBy(p);
                    }
                grip.lengthAxis = 0;
                grip.depthAxis = 1;
                grip.shaft = false;
                grip.uprightShaft = false;
                grip.contact = baseBox.valid() ? baseBox.center() : osg::Vec3f(0.f, 0.f, minZ + 6.f * scale);
                grip.contact.z() = minZ + 5.f * scale;
                grip.span = baseBox.valid() ? std::clamp((baseBox._max.x() - baseBox._min.x()) * .46f, 5.f, 9.5f)
                                            : 7.5f;
                grip.thickness = 1.4f;
            }
            else if (isBellows)
            {
                // Hold the bellows by its two opposite wooden handle boards (Z separation)
                // rather than clutching the central pleated leather bag.
                grip.lengthAxis = 2;
                grip.depthAxis = 0;
                grip.shaft = false;
                grip.uprightShaft = false;
                grip.contact = grip.center;
                grip.contact.x() = grip.center.x() + grip.half.x() * .35f;
                grip.span = std::clamp(grip.half.z() * .82f, 6.f, 14.f);
                grip.thickness = 1.45f;
                grip.firmGrip = true;
            }
            else if (isDwrvArtifact50)
            {
                // Cradle the heavy 40 lb Dwemer artifact flat under its solid stone base
                // rather than clutching the slender angled outer pipes.
                grip.lengthAxis = 0;
                grip.depthAxis = 2;
                grip.shaft = false;
                grip.uprightShaft = false;
                grip.contact = grip.center;
                grip.contact.z() = grip.center.z() - grip.half.z();
                grip.span = std::clamp(grip.half.x() * .65f, 6.f, 12.f);
                grip.thickness = 1.5f;
            }
            else if (isLute)
            {
                // Place left hand solidly at the upper-body/neck heel and right hand mid-neck
                // so the lute does not cantilever off one end or cramp against the tuning pegs.
                const int neckAxis = grip.half.y() >= grip.half.x() ? 1 : 0;
                grip.lengthAxis = neckAxis;
                grip.depthAxis = 2;
                grip.shaft = true;
                grip.uprightShaft = false;
                const auto neckSlice = section(neckAxis, .24f, .18f);
                grip.contact = neckSlice.valid() ? neckSlice.center() : grip.center;
                grip.contact[neckAxis] = grip.center[neckAxis] + grip.half[neckAxis] * .24f;
                grip.span = std::clamp(grip.half[neckAxis] * .24f, 6.8f, 8.2f);
                grip.thickness = 1.55f;
            }
            else if (isPainting)
            {
                // Keep framed paintings horizontally flat below the crosshair (vertical close-up blinded 85% of FOV).
                grip.lengthAxis = grip.half.x() >= grip.half.y() ? 0 : 1;
                grip.depthAxis = 2;
                grip.shaft = false;
                grip.contact = grip.center;
                grip.span = std::clamp(grip.half[grip.lengthAxis] * .85f, 8.f, 18.f);
                grip.thickness = std::max(.8f, grip.half.z());
            }
            if (grip.shaft && ptr.getType() == ESM::REC_WEAP)
            {
                const auto type = ptr.get<ESM::Weapon>()->mBase->mData.mType;
                grip.uprightShaft = type == ESM::WeaponType::BluntTwoClose || type == ESM::WeaponType::BluntTwoWide;
            }
            else if (grip.shaft && !scenery && !grip.shield && grip.half[grip.lengthAxis] >= 35.f)
            {
                // Carry tall non-weapon poles (brooms, shovels) vertically like a staff/candelabrum
                // instead of horizontally across the center of the screen.
                grip.uprightShaft = true;
            }
        }
        else
        {
            if (ptr.getType() == ESM::REC_LIGH && !scenery && !grip.shield
                && grip.half.z() > std::max(grip.half.x(), grip.half.y()) * 1.15f)
                grip.uprightLight = true;
            const int axis = grip.lengthAxis;
            const int a = (axis + 1) % 3, b = (axis + 2) % 3;
            const float halfLength = grip.half[axis];
            grip.thickness = std::max(grip.half[a], grip.half[b]);
            if (isLightOneHand)
                grip.firmGrip = true;
            if (isPaperSheet)
            {
                // Hold a loose sheet of paper/parchment cleanly by its outer right edge
                // sandwiched between flat supporting fingers behind and the thumb in front.
                const int longAx = grip.half.y() >= grip.half.x() ? 1 : 0;
                const int wideAx = 1 - longAx;
                grip.lengthAxis = longAx;
                grip.depthAxis = 2;
                grip.contact = grip.center;
                grip.contact[longAx] = grip.center[longAx] - grip.half[longAx] * .90f;
                grip.contact[wideAx] = grip.center[wideAx] + grip.half[wideAx] * .55f;
                grip.contact.z() = grip.center.z() - grip.half.z();
                grip.thickness = .25f;
                grip.narrowEnd = false;
                grip.firmGrip = false;
                grip.pinchGrip = true;
                grip.paperSheet = true;
            }
            else if (isCrossbow)
            {
                // Hold crossbows one-handed by the narrow wooden rear stock behind the trigger
                // lever (same clean closed-fist pattern as bows/daggers; bow limbs stay clear).
                const int stockAxis = grip.half.y() >= grip.half.x() ? 1 : 0;
                const int altA = (stockAxis + 1) % 3, altB = (stockAxis + 2) % 3;
                grip.lengthAxis = stockAxis;
                grip.depthAxis = grip.half[altA] >= grip.half[altB] ? altA : altB;
                grip.isCrossbow = true;
                // Keep crossbows on the main upper wooden stock (ignoring any lower trigger lever).
                const auto xbModel = ptr.getClass().getModel(ptr);
                const bool isHuntsman = !xbModel.empty() && xbModel.value().find("huntsman") != std::string_view::npos;
                if (isHuntsman)
                {
                    // Huntsman crossbow has a vertex gap along its wooden rear stock where only
                    // the hanging cocking lever exists. Interpolate between the butt end and the
                    // center-plane front stock rail (ignoring outer bow limbs and lower lever).
                    osg::BoundingBox buttBox, railBox;
                    for (const auto& v : vertices)
                    {
                        const auto p = v * scale;
                        if (std::abs(p.z() - grip.center.z()) > 2.5f)
                            continue;
                        const float t = (p[stockAxis] - grip.center[stockAxis]) / std::max(1.f, grip.half[stockAxis]);
                        if (t <= -.78f)
                            buttBox.expandBy(p);
                        else if (t >= -.15f && t <= .20f)
                            railBox.expandBy(p);
                    }
                    if (buttBox.valid() && railBox.valid())
                    {
                        grip.contact = buttBox.center() * .63f + railBox.center() * .37f;
                        grip.thickness = 1.15f;
                    }
                    else
                    {
                        grip.contact = grip.center;
                        grip.contact[stockAxis] = grip.center[stockAxis] - grip.half[stockAxis] * .45f;
                        grip.thickness = 1.15f;
                    }
                }
                else
                {
                    const float zFloor = grip.center.z() - grip.half.z() * .25f;
                    osg::BoundingBox stockBox;
                    const float targetAlong = grip.center[stockAxis] - grip.half[stockAxis] * .54f;
                    for (const auto& v : vertices)
                    {
                        const auto p = v * scale;
                        if (p.z() >= zFloor && std::abs(p[stockAxis] - targetAlong) <= grip.half[stockAxis] * .16f)
                            stockBox.expandBy(p);
                    }
                    const auto stockSlice = stockBox.valid() ? stockBox : section(stockAxis, -.38f, .16f);
                    grip.contact = stockSlice.valid() ? stockSlice.center() : grip.center;
                    grip.contact[stockAxis] = targetAlong;
                    const auto sz = stockSlice.valid() ? (stockSlice._max - stockSlice._min) : grip.half * .5f;
                    grip.thickness = std::clamp(std::max(sz[altA], sz[altB]) * .5f, 1.0f, 1.6f);
                }
                grip.narrowEnd = true;
                grip.firmGrip = true;
                grip.endUpSign = 1;
            }
            else if (isAshStatue)
            {
                // Wrap fingers and thumb firmly around the slender waist of the 6th House figurine.
                const auto waist = section(2, -.12f, .18f);
                grip.lengthAxis = 2;
                grip.contact = waist.valid() ? waist.center() : grip.center;
                grip.contact.z() = grip.center.z() - grip.half.z() * .12f;
                const auto sz = waist.valid() ? (waist._max - waist._min) : grip.half * 2.f;
                grip.thickness = std::clamp(std::max(sz.x(), sz.y()) * .5f, 1.6f, 2.8f);
                grip.narrowEnd = true;
                grip.firmGrip = true;
                grip.endUpSign = 1;
            }
            else if (isWelkynd)
            {
                // Support Welkynd stones upright from underneath in a clean cupped palm cradle
                // so fingers remain clearly visible around the metal base cage.
                grip.lengthAxis = largest(0, 1);
                grip.depthAxis = 2;
                grip.contact.set(grip.center.x(), grip.center.y(), grip.center.z() - grip.half.z());
                grip.thickness = std::max(grip.half.x(), grip.half.y());
                grip.narrowEnd = false;
                grip.firmGrip = false;
            }
            else if (isSpipe)
            {
                // Cradle the skooma pipe upright from underneath its round wooden bowl.
                grip.lengthAxis = largest(0, 1);
                grip.depthAxis = 2;
                grip.contact.set(grip.center.x(), grip.center.y(), grip.center.z() - grip.half.z());
                grip.thickness = std::max(grip.half.x(), grip.half.y());
                grip.narrowEnd = false;
                grip.firmGrip = false;
            }
            else if (isBow)
            {
                // Carry an un-drawn bow by its central wooden riser/handle, NOT halfway to the bowstring.
                // Within the central slice, find the densest vertex cluster along the wider transverse
                // axis (the thick wooden grip has far more vertices than the thin bowstring).
                const int ba = (grip.lengthAxis + 1) % 3, bb = (grip.lengthAxis + 2) % 3;
                const float sliceHalf = grip.half[grip.lengthAxis] * .16f;
                const float sliceCenter = grip.center[grip.lengthAxis];
                std::vector<osg::Vec3f> slicePts;
                osg::BoundingBox midSlice;
                for (const auto& vertex : vertices)
                {
                    const auto p = vertex * scale;
                    if (std::abs(p[grip.lengthAxis] - sliceCenter) <= sliceHalf)
                    {
                        slicePts.push_back(p);
                        midSlice.expandBy(p);
                    }
                }
                if (slicePts.size() >= 4 && midSlice.valid())
                {
                    const auto size = midSlice._max - midSlice._min;
                    const int depthAx = size[ba] >= size[bb] ? ba : bb;
                    const int widthAx = depthAx == ba ? bb : ba;
                    float bestCenter = midSlice.center()[depthAx];
                    std::size_t bestCount = 0;
                    for (const auto& p : slicePts)
                    {
                        std::size_t cnt = 0;
                        for (const auto& q : slicePts)
                            if (std::abs(q[depthAx] - p[depthAx]) <= 2.4f * scale)
                                ++cnt;
                        if (cnt > bestCount)
                        {
                            bestCount = cnt;
                            bestCenter = p[depthAx];
                        }
                    }
                    osg::BoundingBox riserBox;
                    osg::Vec3f riserSum;
                    unsigned riserN = 0;
                    for (const auto& p : slicePts)
                    {
                        if (std::abs(p[depthAx] - bestCenter) <= 2.8f * scale)
                        {
                            riserBox.expandBy(p);
                            riserSum += p;
                            ++riserN;
                        }
                    }
                    if (riserN > 0 && riserBox.valid())
                    {
                        grip.contact = riserSum / static_cast<float>(riserN);
                        grip.contact[grip.lengthAxis] = sliceCenter;
                        const auto rsz = riserBox._max - riserBox._min;
                        grip.thickness = std::clamp(std::max(rsz[widthAx], rsz[depthAx]) * .5f, .85f, 1.25f);
                    }
                    else
                    {
                        grip.contact = midSlice.center();
                        grip.thickness = std::clamp(std::min(size[ba], size[bb]) * .5f, .85f, 1.25f);
                    }
                    grip.depthAxis = depthAx;
                }
                else
                {
                    grip.contact = grip.center;
                    grip.thickness = 1.2f;
                    grip.depthAxis = a;
                }
                grip.narrowEnd = true;
                grip.firmGrip = true;
            }
            else if (isSmallArmor)
            {
                // Wrap gauntlets and bracers around their cylindrical wrist/cuff section
                // rather than balancing them loosely on an open flat palm.
                const auto midSlice = section(grip.lengthAxis, 0.f, .28f);
                if (midSlice.valid())
                {
                    const auto size = midSlice._max - midSlice._min;
                    grip.contact = midSlice.center();
                    grip.thickness = std::clamp(std::max(size[a], size[b]) * .5f, 1.8f, 4.5f);
                }
                else
                {
                    grip.contact = grip.center;
                    grip.thickness = std::clamp(grip.thickness, 1.8f, 4.5f);
                }
                grip.narrowEnd = true;
            }
            else if (isRangedSmall && (ptr.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::Arrow
                                          || ptr.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::Bolt))
            {
                // Hold arrows and bolts firmly around the middle of the wooden shaft —
                // clear of both the arrowhead and the fletching feathers.
                // Orient arrowhead upward: the fletching flares much wider than the tapered tip.
                const float loLim = grip.center[axis] - grip.half[axis] * .80f;
                const float hiLim = grip.center[axis] + grip.half[axis] * .80f;
                float loMaxR = 0.f, hiMaxR = 0.f;
                unsigned loCount = 0, hiCount = 0;
                for (const auto& v : vertices)
                {
                    const osg::Vec3f p = v * scale;
                    const float c = p[axis];
                    const float r = std::hypot(p[a] - grip.center[a], p[b] - grip.center[b]);
                    if (c <= loLim)
                    {
                        loMaxR = std::max(loMaxR, r);
                        ++loCount;
                    }
                    else if (c >= hiLim)
                    {
                        hiMaxR = std::max(hiMaxR, r);
                        ++hiCount;
                    }
                }
                const auto midSlice = section(grip.lengthAxis, 0.f, .18f);
                if (midSlice.valid())
                {
                    const auto size = midSlice._max - midSlice._min;
                    grip.contact = midSlice.center();
                    grip.thickness = std::clamp(std::max(size[a], size[b]) * .5f, .45f, .95f);
                }
                else
                {
                    grip.contact = grip.center;
                    grip.thickness = .55f;
                }
                grip.narrowEnd = true;
                grip.firmGrip = true;
                grip.pinchGrip = true;
                // Fletched arrows/bolts flare wider at the tail; unfletched bolts (maxR < .55, e.g.
                // bm_huntsmanbolt barbed head maxR=0.493) have far more vertices at the barbed tip.
                if (std::max(loMaxR, hiMaxR) < .55f)
                    grip.endUpSign = (hiCount >= loCount) ? 1 : -1;
                else
                    grip.endUpSign = (hiMaxR <= loMaxR) ? 1 : -1;
            }
            else if (halfLength > std::max(4.f, grip.thickness * 1.35f)
                || (ptr.getType() == ESM::REC_WEAP
                    && ptr.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::MarksmanThrown))
            {
                const bool isHandTool = ptr.getType() == ESM::REC_LOCK || ptr.getType() == ESM::REC_PROB
                    || ptr.getType() == ESM::REC_REPA;
                const auto idLower = Misc::StringUtils::lowerCase(ptr.getCellRef().getRefId().toString());
                const auto modelViewTmp = ptr.getClass().getModel(ptr);
                const std::string_view modelLower = modelViewTmp.empty() ? std::string_view{} : modelViewTmp.value();
                const bool isKey = ptr.getType() == ESM::REC_MISC && idLower.find("key_") != std::string::npos;
                const bool isQuill = ptr.getType() == ESM::REC_MISC && (idLower.find("quill") != std::string::npos || modelLower.find("quill") != std::string_view::npos);
                const bool isRepairProngs = ptr.getType() == ESM::REC_REPA && modelLower.find("prong") != std::string_view::npos;
                const bool isThrown = isRangedSmall
                    && ptr.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::MarksmanThrown;
                if (isQuill)
                {
                    // Hold a quill by its bare lower writing stem, never the wide feather vane.
                    const float loLim = grip.center[axis] - halfLength * .95f;
                    const float hiLim = grip.center[axis] + halfLength * .95f;
                    const float band = halfLength * .35f;
                    float loMaxR = 0.f, hiMaxR = 0.f;
                    for (const auto& v : vertices)
                    {
                        const osg::Vec3f p = v * scale;
                        const float c = p[axis];
                        const float r = std::hypot(p[a] - grip.center[a], p[b] - grip.center[b]);
                        if (c <= loLim + band)
                            loMaxR = std::max(loMaxR, r);
                        else if (c >= hiLim - band)
                            hiMaxR = std::max(hiMaxR, r);
                    }
                    const bool stemNeg = loMaxR <= hiMaxR;
                    const auto stemSlice = section(axis, stemNeg ? -.55f : .55f, .16f);
                    grip.contact = stemSlice.valid() ? stemSlice.center() : grip.center;
                    grip.contact[axis] = grip.center[axis] + (stemNeg ? -.55f : .55f) * halfLength;
                    grip.thickness = .40f;
                    grip.narrowEnd = true;
                    grip.firmGrip = true;
                    grip.pinchGrip = true;
                    grip.endUpSign = stemNeg ? 1 : -1;
                }
                else if (isThrown && halfLength <= grip.thickness * 1.4f)
                {
                    // Throwing stars: flat fingertip edge-pinch clear of the palm crease
                    // so no sharp blade point slices across the wrist/thumb base.
                    grip.contact = grip.center;
                    grip.contact[axis] = grip.center[axis] - halfLength * .98f;
                    grip.contact.z() = grip.center.z() - grip.half.z();
                    grip.thickness = .25f;
                    grip.narrowEnd = false;
                    grip.firmGrip = false;
                    grip.pinchGrip = true;
                    grip.throwingStar = true;
                    grip.depthAxis = 2;
                }
                else if (isKey)
                {
                    // Hold keys by their wider ring/bow end rather than the narrow teeth.
                    const float midC = grip.center[axis];
                    osg::BoundingBox negBox, posBox;
                    std::size_t negN = 0, posN = 0;
                    for (const auto& v : vertices)
                    {
                        const osg::Vec3f p = v * scale;
                        if (p[axis] < midC)
                        {
                            negBox.expandBy(p);
                            ++negN;
                        }
                        else
                        {
                            posBox.expandBy(p);
                            ++posN;
                        }
                    }
                    const bool usePos = posN >= negN;
                    const osg::BoundingBox& box = usePos ? posBox : negBox;
                    if (box.valid())
                    {
                        const auto sz = box._max - box._min;
                        grip.contact = box.center();
                        grip.contact[axis] = midC + (usePos ? .50f : -.50f) * halfLength;
                        grip.thickness = std::clamp(std::max(sz[a], sz[b]) * .5f, .5f, 1.5f);
                        grip.narrowEnd = true;
                        grip.firmGrip = true;
                    }
                }
                else if (isHandTool)
                {
                    // On lockpicks & probes, choose the thicker/more uniform handle half rather than
                    // the razor-thin working hook/teeth end; place the fist clear of the very end.
                    const bool isPickOrProbe = ptr.getType() == ESM::REC_LOCK || ptr.getType() == ESM::REC_PROB;
                    if (isPickOrProbe)
                    {
                        const float midC = grip.center[axis];
                        osg::BoundingBox negBox, posBox;
                        std::size_t negN = 0, posN = 0;
                        for (const auto& v : vertices)
                        {
                            const osg::Vec3f p = v * scale;
                            if (p[axis] <= midC - halfLength * .2f)
                            {
                                ++negN;
                                negBox.expandBy(p);
                            }
                            else if (p[axis] >= midC + halfLength * .2f)
                            {
                                ++posN;
                                posBox.expandBy(p);
                            }
                        }
                        float negW = 0.f, posW = 0.f;
                        const bool isSkelKey = idLower.find("skeleton") != std::string::npos;
                        if (negBox.valid())
                            negW = isSkelKey
                                ? std::max(negBox._max[a] - negBox._min[a], negBox._max[b] - negBox._min[b])
                                : std::min(negBox._max[a] - negBox._min[a], negBox._max[b] - negBox._min[b]);
                        if (posBox.valid())
                            posW = isSkelKey
                                ? std::max(posBox._max[a] - posBox._min[a], posBox._max[b] - posBox._min[b])
                                : std::min(posBox._max[a] - posBox._min[a], posBox._max[b] - posBox._min[b]);
                        const bool useNeg = (std::abs(negW - posW) > .18f) ? (negW > posW) : (negN <= posN);
                        const osg::BoundingBox& box = useNeg ? negBox : posBox;
                        if (box.valid())
                        {
                            const auto sz = box._max - box._min;
                            grip.contact = box.center();
                            grip.contact[axis] = midC + (useNeg ? -.28f : .28f) * halfLength;
                            grip.thickness = std::clamp(std::max(sz[a], sz[b]) * .5f, .45f, 1.2f);
                            grip.narrowEnd = true;
                            grip.firmGrip = true;
                            // Orient working tip upward above the fist.
                            grip.endUpSign = useNeg ? 1 : -1;
                        }
                    }
                    else if (isRepairProngs)
                    {
                        // Grip the joined hinge/neck between the splayed V handles and jaws
                        // rather than stuffing the fist between the two wooden handles.
                        const auto neckSlice = section(axis, 0.f, .18f);
                        if (neckSlice.valid())
                        {
                            const auto sz = neckSlice._max - neckSlice._min;
                            grip.contact = neckSlice.center();
                            grip.thickness = std::clamp(std::min(sz[a], sz[b]) * .5f, .7f, 1.8f);
                        }
                        else
                        {
                            grip.contact = grip.center;
                            grip.thickness = 1.1f;
                        }
                        grip.narrowEnd = true;
                        grip.firmGrip = true;
                        grip.endUpSign = -1;
                    }
                    else
                    {
                        // Repair tongs/tools: pick the smoother handle side rather than the flared jaw/hinge.
                        const auto measureHalf = [&](float startFrac, float endFrac) {
                            osg::BoundingBox box;
                            std::size_t cnt = 0;
                            const float lo = grip.center[axis] + startFrac * halfLength;
                            const float hi = grip.center[axis] + endFrac * halfLength;
                            for (const auto& v : vertices)
                            {
                                const osg::Vec3f p = v * scale;
                                if (p[axis] >= lo && p[axis] <= hi)
                                {
                                    box.expandBy(p);
                                    ++cnt;
                                }
                            }
                            if (!box.valid() || cnt < 4)
                                return std::tuple{ false, osg::Vec3f(), 0.f, 999.f };
                            const auto sz = box._max - box._min;
                            const float w = std::max(sz[a], sz[b]) * .5f;
                            auto c = box.center();
                            c[axis] = (lo + hi) * .5f;
                            return std::tuple{ true, c, std::clamp(w, .5f, 1.8f), static_cast<float>(cnt) };
                        };
                        const auto [negOk, negC, negW, negScore] = measureHalf(-.85f, -.25f);
                        const auto [posOk, posC, posW, posScore] = measureHalf(.25f, .85f);
                        if (negOk && (!posOk || negScore <= posScore))
                        {
                            grip.contact = negC;
                            grip.thickness = negW;
                            grip.narrowEnd = true;
                            grip.firmGrip = true;
                        }
                        else if (posOk)
                        {
                            grip.contact = posC;
                            grip.thickness = posW;
                            grip.narrowEnd = true;
                            grip.firmGrip = true;
                        }
                    }
                }
                else if (isThrown)
                {
                    // Thrown knives/darts: scan narrow slices avoiding wide crossguards/dragon wings
                    // and feather fletching. Prefer handle ends for knives/centurion darts, mid-shaft for feathered darts.
                    const bool isCenturionDart = idLower.find("centurion") != std::string::npos
                        || modelLower.find("dwarvensphere") != std::string_view::npos;
                    const bool isDart = (idLower.find("dart") != std::string::npos || modelLower.find("dart") != std::string_view::npos)
                        && !isCenturionDart;
                    if (isCenturionDart)
                    {
                        // Centurion dart has a wide ribbed emerald-pommel handle at one end and a tapered blade at the other.
                        const float midC = grip.center[axis];
                        osg::BoundingBox negBox, posBox;
                        std::size_t negN = 0, posN = 0;
                        for (const auto& v : vertices)
                        {
                            const osg::Vec3f p = v * scale;
                            if (p[axis] <= midC - halfLength * .35f)
                            {
                                negBox.expandBy(p);
                                ++negN;
                            }
                            else if (p[axis] >= midC + halfLength * .35f)
                            {
                                posBox.expandBy(p);
                                ++posN;
                            }
                        }
                        const bool useNeg = negN >= posN;
                        const osg::BoundingBox& box = useNeg ? negBox : posBox;
                        if (box.valid())
                        {
                            const auto sz = box._max - box._min;
                            grip.contact = box.center();
                            grip.contact[axis] = midC + (useNeg ? -.62f : .62f) * halfLength;
                            grip.thickness = std::clamp(std::max(sz[a], sz[b]) * .5f, .55f, 1.35f);
                            grip.narrowEnd = true;
                            grip.firmGrip = true;
                            grip.endUpSign = useNeg ? 1 : -1;
                        }
                    }
                    else if (isDart)
                    {
                        // Keep feathered darts tip-upward by comparing end radii and hold the balance shaft.
                        const float loLim = grip.center[axis] - halfLength * .75f;
                        const float hiLim = grip.center[axis] + halfLength * .75f;
                        float loMaxR = 0.f, hiMaxR = 0.f;
                        for (const auto& v : vertices)
                        {
                            const osg::Vec3f p = v * scale;
                            const float r = std::hypot(p[a] - grip.center[a], p[b] - grip.center[b]);
                            if (p[axis] <= loLim)
                                loMaxR = std::max(loMaxR, r);
                            else if (p[axis] >= hiLim)
                                hiMaxR = std::max(hiMaxR, r);
                        }
                        const auto midSlice = section(axis, 0.f, .16f);
                        grip.contact = midSlice.valid() ? midSlice.center() : grip.center;
                        grip.thickness = .50f;
                        grip.narrowEnd = true;
                        grip.firmGrip = true;
                        grip.pinchGrip = true;
                        grip.endUpSign = (hiMaxR <= loMaxR) ? 1 : -1;
                    }
                    else
                    {
                    const std::array<float, 5> fractions{ -.78f, -.65f, .65f, .78f, 0.f };
                    float bestScore = std::numeric_limits<float>::max();
                    for (const float fraction : fractions)
                    {
                        const float along = grip.center[axis] + fraction * halfLength;
                        const auto slice = section(axis, fraction, .14f);
                        if (!slice.valid())
                            continue;
                        const auto size = slice._max - slice._min;
                        const float width = std::max(size[a], size[b]) * .5f;
                        if (width < .30f || width > 2.2f)
                            continue;
                        const float score = width + (isDart ? std::abs(fraction) * .8f : 0.f);
                        if (score < bestScore)
                        {
                            bestScore = score;
                            grip.contact = slice.center();
                            grip.contact[axis] = std::clamp(along, slice._min[axis], slice._max[axis]);
                            grip.thickness = std::clamp(width, .45f, 1.4f);
                            grip.narrowEnd = true;
                            grip.firmGrip = true;
                            if (isDart)
                                grip.pinchGrip = true;
                            // Orient blade/point upward when holding by the handle end.
                            if (std::abs(fraction) >= .5f)
                                grip.endUpSign = fraction < 0.f ? 1 : -1;
                        }
                    }
                    }
                }
                else
                {
                    const bool lowLightStem = grip.uprightLight && axis == 2;
                    const bool isCandleModel = lowLightStem && modelLower.find("candle") != std::string_view::npos;
                    float bestFit = grip.thickness * (lowLightStem ? .95f : .84f);
                    const std::array<float, 5> candleFracs{ -.72f, -.60f, -.48f, -.34f, -.22f };
                    const std::array<float, 5> torchFracs{ -.65f, -.50f, -.35f, -.20f, -.05f };
                    const std::array<float, 4> stdFracs{ -.85f, -.60f, .60f, .85f };
                    const float band = isCandleModel ? .03f : (lowLightStem ? .05f : .25f);
                    const auto testFraction = [&](float fraction) {
                        const float along = grip.center[axis] + fraction * halfLength;
                        const auto slice = section(axis, fraction, band);
                        if (!slice.valid())
                            return;
                        const auto size = slice._max - slice._min;
                        const float width = std::max(size[a], size[b]) * .5f;
                        const float minWidth = .65f;
                        if (isCandleModel && width >= 1.95f)
                            return; // skip wide base/drip saucer/ornate mid-stem knop
                        if (lowLightStem && !isCandleModel && width >= 3.0f)
                            return;
                        // Leave room on either side of the palm instead of grabbing
                        // the very end of a bottle, base bevel, or decorative cap.
                        const float fit = width
                            + (isCandleModel ? std::abs(fraction + .58f) * 1.4f
                                             : (!lowLightStem && std::abs(fraction) > .8f ? .65f : 0.f));
                        if (width >= minWidth && fit < bestFit)
                        {
                            bestFit = fit;
                            grip.contact = slice.center();
                            grip.contact[axis] = std::clamp(along, slice._min[axis], slice._max[axis]);
                            // Measure stem radius tightly so decorative mid-stem collars never bloat finger clearance.
                            if (lowLightStem)
                            {
                                const auto tight = section(axis, fraction, isCandleModel ? .03f : .05f);
                                if (tight.valid())
                                {
                                    const auto ts = tight._max - tight._min;
                                    grip.thickness = std::clamp(std::max(ts[a], ts[b]) * .5f, .75f, 1.55f);
                                }
                                else
                                    grip.thickness = std::clamp(width, .75f, 1.55f);
                            }
                            else
                                grip.thickness = width;
                            grip.narrowEnd = true;
                        }
                    };
                    // Short flat-saucer pillar candlesticks (candle_01/05) have sparse single-segment stems;
                    // always anchor cleanly on the bare lower stem below the drip saucer.
                    if (isCandleModel && grip.half.z() >= 10.f && grip.half.z() <= 18.f)
                    {
                        grip.contact.set(grip.center.x(), grip.center.y(),
                            grip.center.z() - grip.half.z() * .68f);
                        grip.thickness = 1.05f;
                        grip.narrowEnd = true;
                        grip.firmGrip = true;
                    }
                    else if (isCandleModel)
                        for (const float f : candleFracs) testFraction(f);
                    else if (lowLightStem)
                        for (const float f : torchFracs) testFraction(f);
                    else
                        for (const float f : stdFracs) testFraction(f);
                    // Tall ornate candlesticks with protruding mid-stem knops (candle_03/08):
                    // anchor squarely on the smooth lower stem below the knop.
                    if (isCandleModel && !grip.narrowEnd && grip.half.z() > 18.f && grip.half.z() <= 30.f)
                    {
                        grip.contact.set(grip.center.x(), grip.center.y(),
                            grip.center.z() - grip.half.z() * .64f);
                        grip.thickness = 1.05f;
                        grip.narrowEnd = true;
                        grip.firmGrip = true;
                    }
                }
                // If a narrow tool/thrown item has nearly uniform cross-section along its length,
                // keep it firmly gripped near the handle instead of dropping onto an open palm.
                if (!grip.narrowEnd && !grip.throwingStar && (isHandTool || isThrown))
                {
                    const auto midSlice = section(axis, -.25f, .25f);
                    if (midSlice.valid())
                    {
                        const auto size = midSlice._max - midSlice._min;
                        grip.contact = midSlice.center();
                        grip.thickness = std::clamp(std::max(size[a], size[b]) * .5f, .45f, 1.5f);
                        grip.narrowEnd = true;
                        grip.firmGrip = true;
                    }
                }
            }
            if (grip.narrowEnd && !isBow)
                grip.depthAxis = a;
            else if (!isBow && !isPaperSheet && !grip.throwingStar)
            {
                grip.depthAxis = 2;
                grip.lengthAxis = largest(0, 1);
                const auto base = section(2, -.9f, .30f);
                if (base.valid())
                    grip.contact = base.center();
                grip.contact.z() = grip.center.z();
                grip.contact.z() -= grip.half.z();
                grip.thickness = std::max(grip.half.x(), grip.half.y());
            }
        }
        if (!isMeleeWeapon && !grip.shield && !grip.pocketTake && ptr.getType() != ESM::REC_WEAP)
        {
            // A vase can have the same silhouette as a bottle. Only
            // consider bottle assets for an inverted neck grip. Use
            // stable asset and record identifiers, never localised names.
            auto bottle = BottleHint::None;
            if (weight < 6.f && (ptr.getType() == ESM::REC_MISC || ptr.getType() == ESM::REC_ALCH))
            {
                const auto modelView = ptr.getClass().getModel(ptr);
                const std::string_view model = modelView.empty() ? std::string_view{} : modelView.value();
                const auto id = Misc::StringUtils::lowerCase(ptr.getCellRef().getRefId().toString());
                const auto has = [&](std::string_view word) {
                    return model.find(word) != std::string_view::npos || id.find(word) != std::string::npos;
                };
                if (!has("vase") && !has("pitcher") && !has("broken") && !has("cork") && !has("goblet") && !has("_jug")
                    && !has("_cup") && !has("_pot_") && !has("_jar"))
                {
                    if (ptr.getType() == ESM::REC_ALCH)
                        bottle = BottleHint::Consumable;
                    else if (has("bottle") || has("flask") || has("vial") || has("potion") || has("_bott_"))
                        bottle = BottleHint::NamedBottle;
                }
            }
            const auto modelViewB = ptr.getClass().getModel(ptr);
            const std::string_view modelB = modelViewB.empty() ? std::string_view{} : modelViewB.value();
            const Furnishing resolvedFurnishing = scenery ? object->getScenery()->type
                : (modelB.find("basket") != std::string_view::npos ? Furnishing::Basket : Furnishing::Fixed);
            if (!isLute && !isWelkynd && !isSpipe && !isPaperSheet && !isHookah && !isBellows && !isDwrvArtifact50 && !isAshStatue && !isCrossbow && !grip.throwingStar)
                measureGripSurface(grip, collectObjectTriangles(baseNode), scale, resolvedFurnishing, bottle);
        }
        if (info)
        {
            info->halfExtents = half;
            info->mass = mass;
            info->radius = radius;
            info->dualGrip = grip.dual;
            info->meleeWeapon = isMeleeWeapon;
            info->pocketTake = pocketTake;
        }
        return true;
    }

    bool PhysicsSystem::advanceHeldPickupCoast(float simDuration)
    {
        if (!hasHeldObject() || mHeldPickupContacted || mHeldGrip.pocketTake || simDuration <= 0.f)
            return false;
        if (mHeldPickupLinearVel.length2() < 1e-4f && mHeldPickupAngularVel.length2() < 1e-4f)
            return false;
        const float remaining = std::max(0.f, 28.f - mHeldPickupCoastDist);
        if (remaining <= 1e-4f)
        {
            mHeldPickupLinearVel = {};
            mHeldPickupAngularVel = {};
            return false;
        }
        const osg::Vec3f pos = mHeldPickupTransform.getTrans();
        const osg::Quat prevRot = mHeldPickupTransform.getRotate();
        osg::Quat rot = prevRot;
        osg::Vec3f floorNormal;
        const bool grounded = sweepHeldObject(pos, pos - osg::Vec3f(0.f, 0.f, 1.5f), prevRot, &floorNormal) < 1.f
            && floorNormal.z() > 0.5f;
        if (grounded)
        {
            const float intoFloor = mHeldPickupLinearVel * floorNormal;
            if (intoFloor < 0.f)
                mHeldPickupLinearVel -= floorNormal * intoFloor;
            const float damp = std::exp(-simDuration * 4.f);
            mHeldPickupLinearVel *= damp;
            mHeldPickupAngularVel *= damp;
        }
        else
        {
            mHeldPickupLinearVel.z() -= Constants::GravityUnits * simDuration;
        }
        osg::Vec3f step = mHeldPickupLinearVel * simDuration;
        const float stepLen = step.length();
        if (stepLen > remaining)
            step *= remaining / stepLen;
        const float omega = mHeldPickupAngularVel.length();
        if (omega > 1e-4f)
        {
            rot = osg::Quat(omega * simDuration, mHeldPickupAngularVel / omega) * prevRot;
            const float norm = rot.length();
            if (norm > 1e-5f)
                rot /= norm;
        }
        osg::Vec3f hitNormal;
        const float fraction = step.length2() > 1e-6f ? sweepHeldObject(pos, pos + step, rot, &hitNormal) : 1.f;
        const osg::Vec3f moved = step * std::max(0.f, fraction - (fraction < 1.f ? 0.02f : 0.f));
        if (fraction < 1.f)
        {
            // Never commit a new rotation when the sweep hit an obstacle; otherwise a
            // blocked or resting prop rotates into the floor/wall across coast frames.
            rot = prevRot;
            mHeldPickupAngularVel = {};
            if (hitNormal.length2() > 0.5f)
            {
                const float intoHit = mHeldPickupLinearVel * hitNormal;
                if (intoHit < 0.f)
                    mHeldPickupLinearVel -= hitNormal * intoHit;
                mHeldPickupLinearVel *= 0.6f;
                if (mHeldPickupLinearVel.length2() < 100.f && (hitNormal.z() <= 0.5f || fraction < 0.02f))
                    mHeldPickupLinearVel = {};
            }
            else
            {
                mHeldPickupLinearVel = {};
            }
        }
        mHeldPickupTransform.makeRotate(rot);
        mHeldPickupTransform.setTrans(pos + moved);
        mHeldPickupCoastDist += moved.length();
        return true;
    }

    void PhysicsSystem::teleportHeldObject(const osg::Vec3f& origin, const osg::Quat& rotation)
    {
        // Never feed the inter-cell displacement into the release velocity or
        // interpolate a pickup from the old world space.
        mHeldVelocity = {};
        mHeldPoseReady = false;
        mHeldPickupLinearVel = {};
        mHeldPickupAngularVel = {};
        mHeldPickupCoastDist = 0.f;
        mHeldPickupContacted = true;
        mHeldPickupTransform.makeRotate(rotation);
        mHeldPickupTransform.setTrans(origin);
        placeHeldObject(origin, rotation, 0.f);
    }

    void PhysicsSystem::placeHeldObject(const osg::Vec3f& origin, const osg::Quat& rotation, float duration)
    {
        const auto* object = mHeldFragment ? nullptr : getObject(mHeldObject);
        const auto center = object ? origin + Misc::Convert::toOsg(object->getDynamicCenterWorldOffset(rotation)) : origin;
        if (mHeldPoseReady && duration > 0.f)
        {
            auto velocity = (center - mHeldLastCenter) / duration;
            const float speed = velocity.length();
            if (speed > 650.f)
                velocity *= 650.f / speed;
            const float blend = 1.f - std::exp(-duration * 40.f);
            mHeldVelocity += (velocity - mHeldVelocity) * blend;
        }
        mHeldLastCenter = center;
        mHeldPoseReady = true;
        mTaskScheduler->setHeldPose(center, rotation, object);
    }

    void PhysicsSystem::poseHeldFragment(MWRender::Animation& animation) const
    {
        if (Actor::isDetachedHandFragment(mHeldFragment))
        {
            if (auto* actor = const_cast<Actor*>(getActor(mHeldObject)))
                actor->syncSeveredHand(Actor::detachedHandSide(mHeldFragment));
            return;
        }
        if (const auto found = mRagdolls.find(mHeldObject.mRef); found != mRagdolls.end())
            for (const auto& [bone, pose] : found->second->detachedBonePoses(mHeldFragment))
                animation.setBoneWorldMatrix(bone, pose);
    }

    float PhysicsSystem::sweepHeldObject(
        const osg::Vec3f& from, const osg::Vec3f& to, const osg::Quat& rotation, osg::Vec3f* outNormal) const
    {
        osg::Vec3f offset;
        if (!mHeldFragment)
            if (const auto* object = getObject(mHeldObject))
                offset = Misc::Convert::toOsg(object->getDynamicCenterWorldOffset(rotation));
        return mTaskScheduler->sweepHeldPose(from + offset, to + offset, rotation, outNormal);
    }

    bool PhysicsSystem::heldObjectPoseClear(const osg::Vec3f& origin, const osg::Quat& rotation,
        const osg::Vec3f& eye, osg::Vec3f* separation) const
    {
        osg::Vec3f offset;
        if (!mHeldFragment)
            if (const auto* object = getObject(mHeldObject))
                offset = Misc::Convert::toOsg(object->getDynamicCenterWorldOffset(rotation));
        return mTaskScheduler->heldPoseClear(origin + offset, rotation, eye, separation);
    }

    bool PhysicsSystem::releaseHeldObject(const MWWorld::Ptr& holder, const osg::Vec3f& eyePos,
        const osg::Vec3f& throwDir, float throwSpeed, bool adrenaline, bool leaveInPlace)
    {
        if (!hasHeldObject())
        {
            resetHeldTracking();
            return false;
        }
        if (leaveInPlace)
        {
            const bool beforeLift = !mHeldFragment && !mHeldPickupContacted;
            if (beforeLift && mHeldPickupBody != PickupBody::Dynamic)
            {
                // A cancelled reach must restore authored collision, even on a
                // slanted shelf where the temporary item hull misses the floor.
                if (mHeldPickupBody == PickupBody::Missing)
                {
                    mTaskScheduler->discardHeldState();
                    mObjects.erase(mHeldObject.mRef);
                    resetHeldTracking();
                    return true;
                }
                const auto found = mObjects.find(mHeldObject.mRef);
                if (found == mObjects.end() || found->second->makeStatic())
                {
                    mTaskScheduler->discardHeldState();
                    resetHeldTracking();
                    return true;
                }
                // Static restoration failed and rolled back to the dynamic body;
                // fall through to the normal leave-in-place release so the body
                // leaves kinematic/held state cleanly.
            }
            float leaveMass = mHeldFragment ? 0.f : mHeldMass;
            if (mHeldGrip.scenery)
            {
                const auto* object = getObject(mHeldObject);
                const auto load = object ? object->sceneryLoad() : Object::SceneryLoad{};
                if (load.mass > 0.f)
                    leaveMass = load.mass;
            }
            const osg::Vec3f coastLinear = beforeLift ? mHeldPickupLinearVel : osg::Vec3f();
            const osg::Vec3f coastAngular = beforeLift ? mHeldPickupAngularVel : osg::Vec3f();
            if (beforeLift)
                teleportHeldObject(mHeldPickupTransform.getTrans(), mHeldPickupTransform.getRotate());
            // A loose stationary prop can support the released item without obstructing the hand during a grab.
            // Ignore active (moving/falling/sliding) props so the released body is not frozen in mid-air.
            class GroundedSupportFilter final : public JPH::ObjectLayerFilter
            {
            public:
                bool ShouldCollide(JPH::ObjectLayer layer) const override
                {
                    return layer == ObjectLayers::PROP || layer == ObjectLayers::FURNITURE
                        || layer == ObjectLayers::WORLD || layer == ObjectLayers::RIGID_SURFACE
                        || layer == ObjectLayers::DOOR || layer == ObjectLayers::HEIGHTMAP
                        || layer == ObjectLayers::CAMERA_ONLY;
                }
            };
            class StationaryPropBodyFilter final : public JPH::BodyFilter
            {
            public:
                bool ShouldCollideLocked(const JPH::Body& body) const override
                {
                    return body.GetObjectLayer() != ObjectLayers::PROP || !body.IsActive();
                }
            };
            const auto [com, rot] = getHeldBodyPose();
            const JPH::Quat rawHeldRot = Misc::Convert::toJolt(rot);
            const JPH::Quat heldRot = (std::isfinite(rawHeldRot.LengthSq()) && rawHeldRot.LengthSq() > 1e-12f)
                ? rawHeldRot.Normalized()
                : JPH::Quat::sIdentity();
            const JPH::RMat44 pose = JPH::RMat44::sRotationTranslation(heldRot, Misc::Convert::toJolt<JPH::RVec3>(com));
            JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> hits;
            JPH::ShapeCastSettings castSettings;
            castSettings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
            const MaskedBroadPhaseLayerFilter bpObstacles(Layers::SCENERY | Layers::CAMERA_ONLY | Layers::DYNAMIC_WORLD);
            const GroundedSupportFilter layerFilter;
            const StationaryPropBodyFilter bodyFilter;
            const auto sweepBody = [&](const JPH::Body* part, const JPH::RMat44& transform) {
                if (!part || !part->IsInBroadPhase())
                    return;
                const JPH::RShapeCast cast(
                    part->GetShape(), JPH::Vec3::sReplicate(1.f), transform, JPH::Vec3(0.f, 0.f, -2.f));
                mTaskScheduler->world().GetNarrowPhaseQuery().CastShape(
                    cast, castSettings, pose.GetTranslation(), hits, bpObstacles, layerFilter, bodyFilter);
            };
            if (mHeldFragment != 0)
            {
                if (Actor::isDetachedHandFragment(mHeldFragment))
                {
                    if (const Actor* actor = getActor(mHeldObject))
                        if (const JPH::Body* handBody = actor->getDetachedHandBody(mHeldFragment))
                            sweepBody(handBody, handBody->GetCenterOfMassTransform());
                }
                else if (const auto rag = mRagdolls.find(mHeldObject.mRef); rag != mRagdolls.end())
                    for (const auto* part : rag->second->detachedBodies(mHeldFragment))
                        if (part)
                            sweepBody(part, part->GetCenterOfMassTransform());
            }
            else if (const auto* object = getObject(mHeldObject))
            {
                sweepBody(object->getCollisionObject(), pose);
            }
            const osg::Vec3f floorNormal = hits.HadHit()
                ? Misc::Convert::toOsg(-hits.mHit.mPenetrationAxis.NormalizedOr(JPH::Vec3::sZero()))
                : osg::Vec3f();
            const bool grounded = hits.HadHit() && hits.mHit.mFraction < 1.f && floorNormal.z() > 0.5f;
            const bool keepActive = !grounded || coastLinear.length2() > 1.f || coastAngular.length2() > 0.04f;
            const bool released = mTaskScheduler->releaseHeldObject(nullptr,
                keepActive ? coastLinear : osg::Vec3f(), keepActive ? coastAngular : osg::Vec3f(),
                false, false, leaveMass, true, keepActive);
            resetHeldTracking();
            return released;
        }
        const HeldObjectGrip grip = mHeldGrip;
        float mass = mHeldMass;
        if (grip.scenery)
        {
            // A script may put items in the container after pickup, including
            // on the release frame. Never launch it with its old empty mass.
            const auto* object = getObject(mHeldObject);
            const auto load = object ? object->sceneryLoad() : Object::SceneryLoad{};
            if (load.mass > 0.f)
                mass = load.mass;
            if (!load.liftable)
                throwSpeed = 0.f;
        }
        const Actor* holderActor = holder.isEmpty() ? nullptr : getActor(holder);
        const JPH::Body* owner = holderActor ? holderActor->getCollisionObject() : nullptr;
        osg::Vec3f carrierVel = holderActor ? holderActor->getSimulationVelocity() : osg::Vec3f();
        if (const float carrierSpeed = carrierVel.length(); !std::isfinite(carrierSpeed))
            carrierVel = {};
        else if (carrierSpeed > 1200.f)
            carrierVel *= 1200.f / carrierSpeed;

        osg::Vec3f aim = throwDir;
        if (aim.normalize() < 1e-4f)
            aim = osg::Vec3f(0, 1, 0);
        osg::Vec3f vel, ang;
        bool thrown = false;
        PhysicsTaskScheduler::SpearFlightParams spear{};
        if (throwSpeed <= 0.f)
        {
            vel = carrierVel + aim * 30.f + osg::Vec3f(0, 0, -15.f);
            ang = osg::Vec3f(.8f, -.6f, .3f);
        }
        else if (grip.meleeWeapon)
        {
            const int aimMask = Layers::WORLD | Layers::ACTOR | Layers::DOOR
                | Layers::HEIGHTMAP | Layers::DYNAMIC_WORLD | Layers::CAMERA_ONLY;
            const auto aimHit = castRay(eyePos, eyePos + aim * 2400.f, { holder, mHeldObject }, {}, aimMask, Layers::ACTOR);
            const osg::Vec3f aimPoint = aimHit.mHit ? aimHit.mHitPos : (eyePos + aim * 1600.f);
            const osg::Vec3f curCenter = mTaskScheduler->getHeldCenter();
            osg::Vec3f launchDir = aimPoint - curCenter;
            if ((aimPoint - eyePos).length() < 35.f || launchDir.normalize() < 1e-3f)
                launchDir = aim;
            // Weight- and strength-scaled spear launch: lighter blades travel faster and farther,
            // heavy hammers fly shorter/heavier, and Strength raises launch velocity like other throws.
            const float effort = holderActor ? propStrengthScale(holder) : 1.f;
            const float w = std::clamp(grip.weaponWeight, 1.f, 90.f);
            float speed = std::clamp(1620.f * effort / std::pow(1.f + w / 14.f, .50f), 420.f, 1700.f);
            if (adrenaline)
                speed = std::clamp(speed * 1.32f, 950.f, 1900.f);
            vel = launchDir * speed + osg::Vec3f(0, 0, adrenaline ? 14.f : 36.f) + carrierVel;
            // Preserve fine release-frame wrist motion relative to the carrier without
            // letting carrier speed be double-counted or windup kill forward throws.
            const osg::Vec3f handRel = mHeldVelocity - carrierVel;
            const float relAlong = handRel * launchDir;
            vel += launchDir * std::clamp(relAlong * .25f, -80.f, 120.f)
                + (handRel - launchDir * relAlong) * .06f;
            // Zero tumble spin on release; aerodynamic alignment keeps tip (+Y) on velocity.
            ang = {};
            thrown = true;
            spear = { true, grip.sharpWeapon, grip.pinWeapon, grip.weaponWeight, grip.weaponTipY,
                grip.weaponLength, grip.weaponBladeLength, grip.weaponEdge, grip.weaponAxis, grip.weaponFlat,
                grip.weaponHandle - grip.weaponAxis * (grip.weaponAxis * grip.weaponHandle),
                !aimHit.mHitObject.isEmpty() && aimHit.mHitObject.getClass().isActor() ? aim : osg::Vec3f() };
        }
        else
        {
            const int aimMask = Layers::WORLD | Layers::ACTOR | Layers::DOOR
                | Layers::HEIGHTMAP | Layers::DYNAMIC_WORLD | Layers::CAMERA_ONLY;
            const auto aimHit = castRay(eyePos, eyePos + aim * 2000.f, { holder, mHeldObject }, {}, aimMask, Layers::ACTOR);
            const osg::Vec3f aimPoint = aimHit.mHit ? aimHit.mHitPos : (eyePos + aim * 1200.f);
            const osg::Vec3f curCenter = mTaskScheduler->getHeldCenter();
            osg::Vec3f launchDir = aimPoint - curCenter;
            if ((aimPoint - eyePos).length() < 35.f || launchDir.normalize() < 1e-3f)
                launchDir = aim;
            const float effort = holderActor ? propStrengthScale(holder) : 1.f;
            if (grip.scenery)
            {
                // A fixed effort imparts less speed to a bulky loaded container.
                const float bulk = grip.half.length() / 55.f;
                const float speed = std::clamp(throwSpeed * effort / std::sqrt(1.f + mass / 10.f + .35f * bulk * bulk),
                    145.f, 920.f);
                vel = launchDir * (speed * (adrenaline ? 1.35f : 1.f)) + osg::Vec3f(0, 0, 100.f);
            }
            else if (adrenaline)
            {
                const float massFactor = std::clamp(1.18f - std::log10(std::max(1.f, mass)) * .12f, .88f, 1.15f);
                const float speed = std::clamp(throwSpeed * effort * 1.45f * massFactor, 1250.f, 1850.f);
                vel = launchDir * speed + osg::Vec3f(0, 0, 18.f);
            }
            else
            {
                const float massFactor = std::clamp(1.15f - std::log10(std::max(1.f, mass)) * .25f, .68f, 1.12f);
                const float speed = std::clamp(throwSpeed * effort * massFactor, 450.f, 1450.f);
                vel = launchDir * speed + osg::Vec3f(0, 0, 55.f);
            }
            // Galilean velocity composition: add the holder's real world velocity
            // rather than the windup-contaminated hand offset delta.
            vel += carrierVel;
            osg::Vec3f right = launchDir ^ osg::Vec3f(0, 0, 1);
            if (right.normalize() < 1e-4f)
                right = osg::Vec3f(1, 0, 0);
            ang = right * 8.f + launchDir * 3.f + osg::Vec3f(0, 0, -2.f);
            if (grip.scenery)
                ang *= std::clamp(8.f / std::max(1.f, grip.half.length()), .12f, .55f);
            thrown = true;
        }
        if (const float totalSpeed = vel.length(); totalSpeed > 1900.f)
            vel *= 1900.f / totalSpeed;
        const bool released = mTaskScheduler->releaseHeldObject(owner, vel, ang, thrown, adrenaline, mass, spear);
        if (mHeldFragment != 0)
        {
            if (Actor::isDetachedHandFragment(mHeldFragment))
            {
                if (Actor* actor = getActor(mHeldObject))
                    actor->syncSeveredHand(Actor::detachedHandSide(mHeldFragment));
            }
            else if (const auto found = mRagdolls.find(mHeldObject.mRef); found != mRagdolls.end())
                found->second->syncDetachedFragmentTransforms(mHeldFragment);
        }
        resetHeldTracking();
        return released;
    }

    bool PhysicsSystem::stickDynamicObject(const MWWorld::Ptr& ptr, const osg::Vec3f& position,
        const osg::Quat& rotation)
    {
        if (ptr.isEmpty())
            return false;
        const auto found = mObjects.find(ptr.mRef);
        if (found == mObjects.end())
            return false;
        auto& object = *found->second;
        object.setPosition(position);
        object.setRotation(rotation);
        object.commitPositionChange();
        return object.makeStatic();
    }

    void PhysicsSystem::setDynamicObjectVelocity(const MWWorld::Ptr& ptr, const osg::Vec3f& linear,
        const osg::Vec3f& angular)
    {
        if (ptr.isEmpty())
            return;
        const auto found = mObjects.find(ptr.mRef);
        if (found == mObjects.end())
            return;
        mTaskScheduler->setDynamicBodyVelocity(found->second->getCollisionObject(), linear, angular);
    }

    bool PhysicsSystem::setDynamicObjectKinematicForPin(const MWWorld::Ptr& ptr)
    {
        if (ptr.isEmpty())
            return false;
        const auto found = mObjects.find(ptr.mRef);
        if (found == mObjects.end())
            return false;
        mTaskScheduler->setObjectKinematicForPin(*found->second);
        return true;
    }

    void PhysicsSystem::setPinnedWeaponPose(const MWWorld::Ptr& ptr, const osg::Vec3f& origin, const osg::Quat& rotation)
    {
        if (ptr.isEmpty())
            return;
        const auto found = mObjects.find(ptr.mRef);
        if (found == mObjects.end())
            return;
        mTaskScheduler->setPinnedWeaponPose(*found->second, origin, rotation);
    }

    void PhysicsSystem::excludeMissileFromActor(const MWWorld::Ptr& missile, const MWWorld::Ptr& victim)
    {
        const auto* object = getObject(missile);
        if (!object || victim.isEmpty())
            return;
        const auto* body = object->getCollisionObject();
        if (!body)
            return;
        if (const auto* actor = getActor(victim))
            if (const auto* capsule = actor->getCollisionObject())
                mTaskScheduler->excludeBodyCollision(*body, *capsule, 0.35f);
        if (const auto rag = mRagdolls.find(victim.mRef); rag != mRagdolls.end())
            for (const auto* part : rag->second->getCollisionBodies())
                if (part)
                    mTaskScheduler->excludeBodyCollision(*body, *part, 0.35f);
    }

    void PhysicsSystem::excludeObjectCollision(const MWWorld::Ptr& a, const MWWorld::Ptr& b, float minimumTime)
    {
        const auto* objA = getObject(a);
        const auto* objB = getObject(b);
        if (!objA || !objB)
            return;
        const auto* bodyA = objA->getCollisionObject();
        const auto* bodyB = objB->getCollisionObject();
        if (bodyA && bodyB)
            mTaskScheduler->excludeBodyCollision(*bodyA, *bodyB, minimumTime);
    }

    bool PhysicsSystem::willStepDynamics(float dt) const
    {
        return mTaskScheduler && mTaskScheduler->willStepDynamics(dt);
    }

    void PhysicsSystem::excludeWeaponFromRagdoll(const MWWorld::Ptr& weapon, const MWWorld::Ptr& victim)
    {
        const auto* object = getObject(weapon);
        const auto rag = mRagdolls.find(victim.mRef);
        if (object && object->getCollisionObject() && rag != mRagdolls.end())
            rag->second->excludeWallPinWeapon(*object->getCollisionObject());
    }

    bool PhysicsSystem::isDynamicObject(const MWWorld::ConstPtr& ptr) const
    {
        if (ptr.isEmpty())
            return false;
        const auto found = mObjects.find(ptr.mRef);
        return found != mObjects.end() && found->second->isDynamic();
    }

    std::optional<osg::Matrixd> PhysicsSystem::getObjectTransform(const MWWorld::ConstPtr& ptr) const
    {
        if (ptr.isEmpty())
            return std::nullopt;
        const auto found = mObjects.find(ptr.mRef);
        if (found == mObjects.end())
            return std::nullopt;
        return found->second->getTransform();
    }

    MWWorld::Ptr PhysicsSystem::findObjectByBodyId(JPH::BodyID id) const
    {
        if (id.IsInvalid())
            return MWWorld::Ptr();
        JPH::BodyLockRead lock(mTaskScheduler->world().GetBodyLockInterface(), id);
        if (!lock.Succeeded())
            return MWWorld::Ptr();
        if (auto* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(lock.GetBody().GetUserData()))
        {
            const auto ptr = holder->getPtr();
            if (!ptr.isEmpty() && mObjects.contains(ptr.mRef))
                return ptr;
        }
        return MWWorld::Ptr();
    }

    WallPinProbeResult PhysicsSystem::probeWallPinSurface(const osg::Vec3f& hitPos, const osg::Vec3f& flightDir,
        float maxRange, const std::vector<MWWorld::ConstPtr>& ignore) const
    {
        WallPinProbeResult out;
        osg::Vec3f dir = flightDir;
        if (dir.normalize() < 1e-4f || maxRange <= 0.f)
            return out;

        const int mask = Layers::SCENERY;
        const auto tryProbe = [&](const osg::Vec3f& origin, const osg::Vec3f& probeDir, float range,
                                  bool allowHorizontalFloor) -> bool {
            const osg::Vec3f start = origin - probeDir * 8.f;
            const osg::Vec3f end = origin + probeDir * range;
            const auto res = castRay(start, end, ignore, {}, mask, Layers::PROJECTILE);
            if (!res.mHit)
                return false;
            if (!res.mHitObject.isEmpty())
            {
                if (res.mHitObject.getClass().isActor())
                    return false;
                // Skip small pickable clutter (cups, forks, loose weapons, movable candles/lamps);
                // allow all statics, crates/containers, barrels, furniture, doors, activators, and terrain.
                if ((res.mHitObject.getClass().isItem(res.mHitObject)
                        || res.mHitObject.getType() == ESM::REC_LIGH)
                    && canHoldObject(res.mHitObject))
                    return false;
            }
            const float dist = std::max(0.f, (res.mHitPos - origin) * probeDir);
            if (dist > range)
                return false;
            osg::Vec3f normal = res.mHitNormal;
            if (normal.normalize() < 1e-4f)
                normal = -probeDir;
            if (normal * probeDir > 0.f)
                normal = -normal;
            const float incidence = -(probeDir * normal);
            const bool horizontalFloor = normal.z() > 0.70f;
            if (horizontalFloor)
            {
                if (!allowHorizontalFloor || incidence < 0.45f || dist > 140.f)
                    return false;
            }
            else if (incidence < 0.28f)
            {
                return false;
            }
            out.found = true;
            out.wallPos = res.mHitPos;
            out.wallNormal = normal;
            osg::Vec3f actualDir = res.mHitPos - hitPos;
            if (actualDir.normalize() < 1e-4f || actualDir * dir < 0.5f)
                actualDir = probeDir;
            out.pinDir = actualDir;
            out.surface = res.mHitObject;
            out.distance = (res.mHitPos - hitPos).length();
            return true;
        };

        // 1. Direct flight line behind victim (walls, crates, doors, pillars, steep downward floors).
        // For ordinary eye-to-chest throws (slightly downward because player eye is above NPC chest),
        // level the horizontal carry probe slightly so enemies get nailed at dramatic chest/shoulder height
        // rather than sliding down near the floor across a 2-4m carry.
        osg::Vec3f leveledDir = dir;
        if (dir.z() > -0.35f && dir.z() < 0.20f)
        {
            leveledDir.z() = std::max(dir.z(), -0.04f);
            leveledDir.normalize();
        }
        if (tryProbe(hitPos, leveledDir, maxRange, true))
            return out;
        if (leveledDir != dir && tryProbe(hitPos, dir, maxRange, true))
            return out;

        // 2. Slight downward arc fallback (gravity drop / waist-high crates or low walls).
        osg::Vec3f downArc = dir + osg::Vec3f(0.f, 0.f, -0.18f);
        if (downArc.normalize() >= 1e-4f && tryProbe(hitPos, downArc, maxRange * 0.85f, false))
            return out;

        // 3. Lower torso probe (catches crates, barrels, tables directly behind a standing enemy).
        if (tryProbe(hitPos - osg::Vec3f(0.f, 0.f, 20.f), leveledDir, maxRange * 0.75f, false))
            return out;

        return out;
    }

    bool PhysicsSystem::canPinVictim(const MWWorld::Ptr& ptr) const
    {
        if (!Settings::game().mBrutalRagdoll || ptr.isEmpty() || !ptr.isInCell() || !ptr.getRefData().isEnabled()
            || !ptr.getClass().isActor() || ptr == MWMechanics::getPlayer())
            return false;
        if (ptr.getType() == ESM::REC_NPC_)
            return true;
        if (ptr.getType() == ESM::REC_CREA)
        {
            const auto* record = ptr.get<ESM::Creature>()->mBase;
            const bool immobile = record && !(record->mFlags
                & (ESM::Creature::Walks | ESM::Creature::Flies | ESM::Creature::Swims | ESM::Creature::Bipedal));
            return !immobile && findCreatureRig(ptr) != nullptr;
        }
        return false;
    }

    bool PhysicsSystem::promoteRagdollToCorpse(const MWWorld::Ptr& ptr)
    {
        const auto found = mRagdolls.find(ptr.mRef);
        if (found == mRagdolls.end())
            return false;
        found->second->setLivingRagdoll(false);
        const bool wasPush = mPushRagdolls.erase(ptr.mRef) > 0;
        mKickWatches.erase(ptr.mRef);
        return wasPush;
    }

    bool PhysicsSystem::chooseRagdollWallPinPart(const MWWorld::Ptr& victim, const osg::Vec3f& hitPos,
        bool headHit, std::size_t& outPart, float& outClearance) const
    {
        const auto found = mRagdolls.find(victim.mRef);
        if (found == mRagdolls.end())
            return false;
        outPart = found->second->chooseWallPinPart(hitPos, headHit, outClearance);
        return true;
    }

    osg::Vec3f PhysicsSystem::getRagdollPartCenter(
        const MWWorld::Ptr& victim, std::size_t part, osg::Vec3f* rendered) const
    {
        const auto found = mRagdolls.find(victim.mRef);
        return found != mRagdolls.end() ? found->second->getPartCenter(part, rendered) : osg::Vec3f();
    }

    bool PhysicsSystem::startRagdollWallPinCarry(const MWWorld::Ptr& victim, std::size_t part,
        const osg::Vec3f& wallPos, const osg::Vec3f& wallNormal, const osg::Vec3f& pinDir,
        float carrySpeed, float maxTime, float partClearance)
    {
        const auto found = mRagdolls.find(victim.mRef);
        if (found == mRagdolls.end())
            return false;
        return found->second->startWallPinCarry(part, wallPos, wallNormal, pinDir, carrySpeed, maxTime, partClearance);
    }

    WallPinCarryStatus PhysicsSystem::pollRagdollWallPinCarry(const MWWorld::Ptr& victim,
        osg::Vec3f& outWallPos, osg::Vec3f& outWallNormal, JPH::BodyID& outSurfaceId) const
    {
        const auto found = mRagdolls.find(victim.mRef);
        if (found == mRagdolls.end())
            return WallPinCarryStatus::None;
        return found->second->pollWallPinCarry(outWallPos, outWallNormal, outSurfaceId);
    }

    void PhysicsSystem::cancelRagdollWallPinCarry(const MWWorld::Ptr& victim)
    {
        if (const auto found = mRagdolls.find(victim.mRef); found != mRagdolls.end())
            found->second->cancelWallPinCarry();
    }

    bool PhysicsSystem::lockRagdollWallPin(const MWWorld::Ptr& victim, std::size_t part,
        const osg::Vec3f& pinWorldPos, const osg::Vec3f& pinDir, const osg::Vec3f& wallNormal, bool freshImpact)
    {
        const auto found = mRagdolls.find(victim.mRef);
        if (found == mRagdolls.end())
            return false;
        return found->second->lockWallPin(part, pinWorldPos, pinDir, wallNormal, freshImpact);
    }

    bool PhysicsSystem::updateRagdollWallPinAnchor(const MWWorld::Ptr& victim,
        const osg::Vec3f& newPinWorldPos, const osg::Vec3f& newPinDir, const osg::Vec3f& newWallNormal)
    {
        const auto found = mRagdolls.find(victim.mRef);
        if (found == mRagdolls.end())
            return false;
        return found->second->updateWallPinAnchor(newPinWorldPos, newPinDir, newWallNormal);
    }

    bool PhysicsSystem::releaseRagdollWallPin(const MWWorld::Ptr& victim, bool wakeAndNudge)
    {
        const auto found = mRagdolls.find(victim.mRef);
        if (found == mRagdolls.end())
            return false;
        return found->second->releaseWallPin(wakeAndNudge);
    }

    bool PhysicsSystem::isRagdollWallPinned(const MWWorld::Ptr& victim) const
    {
        const auto found = mRagdolls.find(victim.mRef);
        return found != mRagdolls.end() && found->second->isWallPinned();
    }

    std::pair<osg::Vec3f, osg::Quat> PhysicsSystem::getHeldBodyPose() const
    {
        return { mTaskScheduler->getHeldCenter(), mTaskScheduler->getHeldRotation() };
    }

    void PhysicsSystem::resetHeldTracking()
    {
        mHeldObject = MWWorld::Ptr();
        mHeldFragment = 0;
        mHeldMass = 0.f;
        mHeldGrip = {};
        mHeldPickupBody = PickupBody::Missing;
        mHeldPickupTransform.makeIdentity();
        mHeldPickupLinearVel = {};
        mHeldPickupAngularVel = {};
        mHeldPickupCoastDist = 0.f;
        mHeldPickupContacted = false;
        mHeldLastCenter = {};
        mHeldVelocity = {};
        mHeldPoseReady = false;
    }

    void PhysicsSystem::clearHeldObject()
    {
        if (mTaskScheduler)
            mTaskScheduler->clearHeldState();
        resetHeldTracking();
    }

    float PhysicsSystem::getMinDetachedFragmentDistance(const MWWorld::Ptr& ptr, const osg::Vec3f& from) const
    {
        if (mHeldFragment != 0 && ptr == mHeldObject && hasHeldObject())
            return 0.f;
        float best = std::numeric_limits<float>::infinity();
        if (const auto found = mRagdolls.find(ptr.mRef); found != mRagdolls.end())
            best = std::min(best, found->second->minDetachedFragmentDistance(from));
        if (const Actor* actor = getActor(ptr); actor && actor->hasDetachedHands())
        {
            for (unsigned side = 0; side < 2; ++side)
            {
                const JPH::Body* body = actor->getDetachedHandBodyBySide(side);
                if (body && body->IsInBroadPhase())
                    best = std::min(best, (Misc::Convert::toOsg(body->GetCenterOfMassPosition()) - from).length());
            }
        }
        return best;
    }

    MWWorld::DetachedFragmentValues PhysicsSystem::getDetachedFragmentDistances(
        const MWWorld::Ptr& ptr, const osg::Vec3f& from) const
    {
        MWWorld::DetachedFragmentValues distances;
        if (const auto found = mRagdolls.find(ptr.mRef); found != mRagdolls.end())
            distances = found->second->detachedFragmentDistances(from);
        if (const Actor* actor = getActor(ptr); actor && actor->hasDetachedHands())
        {
            for (unsigned side = 0; side < 2; ++side)
            {
                const JPH::Body* body = actor->getDetachedHandBodyBySide(side);
                if (!body || !body->IsInBroadPhase())
                    continue;
                const unsigned frag = side ? Actor::RightHandFragment : Actor::LeftHandFragment;
                const float dist = (Misc::Convert::toOsg(body->GetCenterOfMassPosition()) - from).length();
                distances.push_back({ frag, dist });
            }
        }
        if (mHeldFragment != 0 && ptr == mHeldObject && hasHeldObject())
        {
            bool updated = false;
            for (auto& [frag, dist] : distances)
            {
                if (frag == mHeldFragment)
                {
                    dist = 0.f;
                    updated = true;
                    break;
                }
            }
            if (!updated)
                distances.push_back({ mHeldFragment, 0.f });
        }
        return distances;
    }

    void PhysicsSystem::appendSeveredHandBounds(
        const osg::BoundingBoxf& queryBox, std::vector<osg::BoundingBoxf>& out) const
    {
        const bool holding = hasHeldObject();
        const MWWorld::Ptr heldObject = holding ? mHeldObject : MWWorld::Ptr();
        const unsigned heldFragment = holding ? mHeldFragment : 0u;
        forEachDynamicSeveredHand(mSeveredHandOwners, heldObject, heldFragment,
            [&](const MWWorld::Ptr&, Actor&, unsigned, unsigned, JPH::Body* body) {
                const JPH::AABox bounds = body->GetWorldSpaceBounds();
                osg::BoundingBoxf box(
                    osg::Vec3f(bounds.mMin.GetX() - 8.f, bounds.mMin.GetY() - 8.f, bounds.mMin.GetZ() - 8.f),
                    osg::Vec3f(bounds.mMax.GetX() + 8.f, bounds.mMax.GetY() + 8.f, bounds.mMax.GetZ() + 8.f));
                if (box.intersects(queryBox))
                    out.push_back(box);
            });
    }

    bool PhysicsSystem::hasHeldObject() const
    {
        return !mHeldObject.isEmpty() && mTaskScheduler->hasHeldObject();
    }

    MWWorld::Ptr PhysicsSystem::getHeldObject() const
    {
        return hasHeldObject() ? mHeldObject : MWWorld::Ptr();
    }

    MWWorld::Ptr PhysicsSystem::takeAdrenalineThrowTarget(const MWWorld::Ptr& player, float lead)
    {
        return mTaskScheduler->takeAdrenalineThrowTarget(
            [&](const JPH::Body& item, const JPH::Body& owner) -> MWWorld::Ptr {
                const auto* actor = getActor(player);
                const auto* prop = Misc::Convert::toPointerFromUserData<PtrHolder>(item.GetUserData());
                if (!actor || actor->getCollisionObject() != &owner || !prop)
                    return {};

                // Follow the actual flight, including inherited velocity and drop. A wall
                // or another prop in front of the NPC must win the same ray as the target.
                const osg::Vec3f start = Misc::Convert::toOsg(item.GetCenterOfMassPosition());
                osg::Vec3f travel = Misc::Convert::toOsg(item.GetLinearVelocity()) * lead;
                travel.z() -= .5f * Constants::GravityUnits * lead * lead;
                const auto hit = castRay(start, start + travel, { player, prop->getPtr() }, {},
                    Layers::WORLD | Layers::ACTOR | Layers::DOOR | Layers::HEIGHTMAP | Layers::DYNAMIC_WORLD
                        | Layers::CAMERA_ONLY);
                const auto& target = hit.mHitObject;
                if (!hit.mHit || target.isEmpty() || target == player || !target.getClass().isActor()
                    || target.getClass().getCreatureStats(target).isDead())
                    return {};
                return target;
            });
    }

    std::vector<ThrownObjectHit> PhysicsSystem::takeThrownObjectHits()
    {
        const auto raw = mTaskScheduler->takeFlyingObjectHits();
        if (raw.empty())
            return {};
        std::vector<ThrownObjectHit> out;
        out.reserve(raw.size());
        for (const auto& entry : raw)
        {
            ThrownObjectHit hit;
            const auto resolveBody = [](const JPH::Body* body) -> MWWorld::Ptr {
                if (!body)
                    return MWWorld::Ptr();
                if (auto* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(body->GetUserData()))
                    return holder->getPtr();
                return MWWorld::Ptr();
            };
            if (const auto itemPtr = resolveBody(entry.item); !itemPtr.isEmpty())
            {
                if (const auto found = mObjects.find(itemPtr.mRef);
                    found != mObjects.end() && found->second->getCollisionObject() == entry.item)
                    hit.item = found->second->getPtr();
                else if (const auto foundRag = mRagdolls.find(itemPtr.mRef);
                    foundRag != mRagdolls.end() && foundRag->second->detachedFragment(entry.item))
                    hit.item = foundRag->second->getPtr();
                else if (const auto foundAct = mActors.find(itemPtr.mRef);
                    foundAct != mActors.end() && foundAct->second->detachedHandFragment(entry.item) != 0)
                    hit.item = foundAct->second->getPtr();
            }
            if (const auto ownerPtr = resolveBody(entry.owner); !ownerPtr.isEmpty())
                if (const auto found = mActors.find(ownerPtr.mRef);
                    found != mActors.end() && found->second->getCollisionObject() == entry.owner)
                    hit.attacker = found->second->getPtr();
            if (const auto victimPtr = resolveBody(entry.actor); !victimPtr.isEmpty())
            {
                if (const auto found = mActors.find(victimPtr.mRef);
                    found != mActors.end() && found->second->getCollisionObject() == entry.actor)
                    hit.victim = found->second->getPtr();
                else if (const auto foundRag = mRagdolls.find(victimPtr.mRef); foundRag != mRagdolls.end())
                {
                    const auto& bodies = foundRag->second->getCollisionBodies();
                    if (const auto foundBody = std::find(bodies.begin(), bodies.end(), entry.actor);
                        foundBody != bodies.end())
                    {
                        hit.victim = foundRag->second->getPtr();
                        hit.ragdollPart = static_cast<int>(std::distance(bodies.begin(), foundBody));
                    }
                }
                else if (entry.worldHit)
                {
                    if (const auto foundObj = mObjects.find(victimPtr.mRef);
                        foundObj != mObjects.end()
                        && (foundObj->second->getCollisionObject() == entry.actor
                            || foundObj->second->getSackTip() == entry.actor))
                        hit.worldTarget = foundObj->second->getPtr();
                }
            }
            if (hit.victim.isEmpty() && !(entry.worldHit && !hit.item.isEmpty()))
                continue;
            hit.hitPos = entry.hitPos;
            hit.velocity = entry.velocity;
            hit.hitNormal = entry.hitNormal;
            hit.mass = entry.mass;
            hit.adrenaline = entry.adrenaline;
            hit.thrown = entry.thrown;
            hit.worldHit = entry.worldHit;
            hit.spearWeapon = entry.spearWeapon;
            hit.sharpWeapon = entry.sharpWeapon;
            hit.pinWeapon = entry.pinWeapon;
            hit.targetLayer = entry.targetLayer;
            hit.targetDynamic = entry.targetDynamic;
            hit.preImpactRot = entry.preImpactRot;
            hit.hasPreImpactRot = entry.hasPreImpactRot;
            hit.weaponWeight = entry.weaponWeight;
            hit.weaponTipY = entry.weaponTipY;
            hit.weaponLength = entry.weaponLength;
            hit.weaponBladeLength = entry.weaponBladeLength;
            hit.shaftOffset = entry.shaftOffset;
            hit.pinAim = entry.pinAim;
            hit.weaponEdge = entry.weaponEdge;
            hit.weaponAxis = entry.weaponAxis;
            hit.weaponFlat = entry.weaponFlat;
            out.push_back(std::move(hit));
        }
        return out;
    }

    std::vector<DynamicObjectImpact> PhysicsSystem::takeDynamicImpacts()
    {
        const auto raw = mTaskScheduler->takeDynamicImpacts();
        if (raw.empty())
            return {};
        std::vector<DynamicObjectImpact> out;
        out.reserve(raw.size());
        for (const auto& entry : raw)
        {
            if (!entry.item)
                continue;
            if (auto* holder = Misc::Convert::toPointerFromUserData<PtrHolder>(entry.item->GetUserData()))
            {
                const auto ptr = holder->getPtr();
                if (const auto found = mObjects.find(ptr.mRef);
                    found != mObjects.end() && (found->second->getCollisionObject() == entry.item
                        || found->second->getSackTip() == entry.item))
                    out.push_back(DynamicObjectImpact{ found->second->getPtr(), entry.position, entry.normal, entry.speed });
            }
        }
        return out;
    }

    std::string PhysicsSystem::chooseThrownReaction(const MWWorld::Ptr& ptr, const MWWorld::Ptr& attacker,
        const osg::Vec3f& hitPos, const osg::Vec3f& direction, float) const
    {
        osg::Vec3f fromDir(-direction.x(), -direction.y(), 0.f);
        if (fromDir.normalize() < 1e-4f && !attacker.isEmpty())
        {
            fromDir = attacker.getRefData().getPosition().asVec3() - ptr.getRefData().getPosition().asVec3();
            fromDir.z() = 0.f;
            if (fromDir.normalize() < 1e-4f)
                fromDir = osg::Vec3f(0, 1, 0);
        }
        else if (fromDir.length2() < 1e-4f)
            fromDir = osg::Vec3f(0, 1, 0);

        const float rotZ = ptr.getRefData().getPosition().rot[2];
        const osg::Vec3f npcForward(std::sin(rotZ), std::cos(rotZ), 0.f);
        const osg::Vec3f npcRight(std::cos(rotZ), -std::sin(rotZ), 0.f);
        const float frontDot = npcForward * fromDir;
        const float rightDot = npcRight * fromDir;
        const char* side = std::abs(frontDot) >= std::abs(rightDot)
            ? (frontDot >= 0.f ? "front" : "back")
            : (rightDot >= 0.f ? "right" : "left");

        bool head = false;
        auto world = MWBase::Environment::get().getWorld();
        if (const auto* animation = world->getAnimation(ptr))
        {
            if (const auto headMat = animation->getBoneWorldMatrix("Bip01 Head"))
                head = hitPos.z() >= headMat->getTrans().z() - 6.f;
        }
        if (!head)
        {
            const auto* actor = getActor(ptr);
            const float height = actor ? 2.f * actor->getRenderingHalfExtents().z() : 128.f;
            if (!world->getAnimation(ptr) || !world->getAnimation(ptr)->getBoneWorldMatrix("Bip01 Head"))
                head = hitPos.z() >= ptr.getRefData().getPosition().asVec3().z() + height * .72f;
        }
        return std::string("brutal_push_") + (head ? "head_" : "body_") + side;
    }

    namespace
    {
        // Keep in sync with weaponSkillDamageMultiplier in files/data-brutal/scripts/brutal_morrowind/combat_effects.lua
        float thrownWeaponSkillMultiplier(float skill)
        {
            skill = std::clamp(skill, 0.f, 100.f);
            if (skill <= 50.f)
            {
                const float t = skill / 50.f;
                return 0.30f + 0.30f * t + 0.40f * t * t;
            }
            const float t = (skill - 50.f) / 50.f;
            return 1.f + 0.20f * (2.f * t - t * t);
        }

        void computeThrownHitDamages(const ThrownObjectHit& hit, float impactMass, float speed,
            bool headHit, float& damage, float& fatigueDamage, bool& resisted)
        {
            resisted = false;
            if (hit.spearWeapon)
            {
                damage = FallingImpact::weaponHitDamage(hit.weaponWeight, speed, headHit, hit.adrenaline);
                fatigueDamage = (hit.sharpWeapon ? 24.f : 42.f) * (headHit ? 1.4f : 1.f)
                    * (hit.adrenaline ? 1.4f : 1.f);
            }
            else
            {
                damage = FallingImpact::objectHitDamage(impactMass, speed, headHit, hit.adrenaline);
                fatigueDamage = FallingImpact::objectHitFatigueDamage(impactMass, speed, headHit, hit.adrenaline);

                // Improvised G-grabbed tosses of throwing weapons (knives, stars, darts, javelins)
                // must never out-damage throwing the same weapon properly while equipped.
                if (!hit.adrenaline && !hit.item.isEmpty() && hit.item.getType() == ESM::REC_WEAP)
                {
                    const auto* weapon = hit.item.get<ESM::Weapon>()->mBase;
                    const auto* weaponType = MWMechanics::getWeaponType(weapon->mData.mType);
                    if (weaponType != nullptr && weaponType->mWeaponClass == ESM::WeaponType::Thrown)
                    {
                        float equippedMin = 2.f * static_cast<float>(weapon->mData.mChop[0]);
                        float equippedMax = 2.f * static_cast<float>(weapon->mData.mChop[1]);
                        if (!hit.attacker.isEmpty() && hit.attacker.getClass().isActor())
                        {
                            MWMechanics::adjustWeaponDamage(equippedMin, hit.item, hit.attacker);
                            MWMechanics::adjustWeaponDamage(equippedMax, hit.item, hit.attacker);
                            if (hit.attacker == MWMechanics::getPlayer() && Settings::game().mBrutalEnabled
                                && MWMechanics::physicalProjectiles())
                            {
                                const float skill
                                    = hit.attacker.getClass().getSkill(hit.attacker, ESM::Skill::Marksman);
                                const float skillMult = thrownWeaponSkillMultiplier(skill);
                                equippedMin *= skillMult;
                                equippedMax *= skillMult;
                            }
                        }
                        const float maxCap = equippedMax * (headHit ? 0.80f : 0.40f);
                        const float quickCap = std::max(1.f, equippedMin) * (headHit ? 1.50f : 0.85f);
                        const float improvisedCap = std::max(0.1f, std::min(maxCap, quickCap));
                        damage = std::min(damage, improvisedCap);
                    }
                }
            }

            const float rawDamage = damage;
            if (damage > 0.f)
            {
                if (!hit.item.isEmpty() && hit.item.getType() == ESM::REC_WEAP)
                {
                    MWMechanics::resistNormalWeapon(hit.victim, hit.attacker, hit.item, damage);
                    MWMechanics::applyWerewolfDamageMult(hit.victim, hit.item, damage);
                }
                else
                {
                    const bool enchanted = !hit.item.isEmpty() && !hit.item.getClass().getEnchantment(hit.item).empty();
                    if (!enchanted || !Settings::game().mEnchantedWeaponsAreMagical)
                    {
                        const auto& effects = hit.victim.getClass().getCreatureStats(hit.victim).getMagicEffects();
                        const float resistance
                            = effects.getOrDefault(ESM::MagicEffect::ResistNormalWeapons).getMagnitude() / 100.f;
                        const float weakness
                            = effects.getOrDefault(ESM::MagicEffect::WeaknessToNormalWeapons).getMagnitude() / 100.f;
                        damage *= 1.f - std::min(1.f, resistance - weakness);
                        if (resistance - weakness >= 1.f && hit.attacker == MWMechanics::getPlayer())
                            MWBase::Environment::get().getWindowManager()->messageBox("#{sMagicTargetResistsWeapons}");
                    }
                }
                if (rawDamage > 0.f && damage <= 0.f)
                {
                    damage = 0.f;
                    fatigueDamage = 0.f;
                    resisted = true;
                    return;
                }
            }

            if (damage > 0.f)
            {
                const auto& gmst = MWBase::Environment::get().getESMStore()->get<ESM::GameSetting>();
                const float armor = std::max(0.f, hit.victim.getClass().getArmorRating(hit.victim, false));
                const float minMult = gmst.find("fCombatArmorMinMult")->mValue.getFloat();
                const float armorMult = std::max(damage / (damage + armor), minMult);
                damage *= armorMult;
                damage = scaleDamage(damage, hit.attacker, hit.victim);
            }
        }
    }

    ThrownObjectHitResult PhysicsSystem::applyNpcThrownHit(const ThrownObjectHit& hit)
    {
        ThrownObjectHitResult result;
        if (hit.victim.isEmpty() || !hit.victim.isInCell() || !hit.victim.getRefData().isEnabled()
            || !hit.victim.getClass().isActor() || hit.victim == hit.attacker)
            return result;
        auto& stats = hit.victim.getClass().getCreatureStats(hit.victim);
        if (MWMechanics::isPairedHitProtected(hit.victim))
            return result;

        // looseItemMass() clamps Jolt body mass up to 0.25 for solver stability; use the
        // actual item weight when scoring impact damage/momentum on featherweight loose items.
        // Detached ragdoll/hand fragments pass an actor Ptr in hit.item, which does not support getWeight().
        float impactMass = std::isfinite(hit.mass) ? hit.mass : 0.f;
        if (!hit.item.isEmpty()
            && (hit.item.getClass().isItem(hit.item) || hit.item.getType() == ESM::REC_LIGH))
        {
            const auto* obj = getObject(hit.item);
            if (!obj || !obj->getScenery())
            {
                const float itemWeight = std::max(0.f, hit.item.getClass().getWeight(hit.item));
                impactMass = std::min(impactMass, std::max(0.04f, itemWeight * 0.5f));
            }
        }

        if (const auto ragIt = mRagdolls.find(hit.victim.mRef); ragIt != mRagdolls.end())
        {
            osg::Vec3f dir = hit.velocity;
            const float speed = dir.normalize();
            if (speed < 1e-3f)
                dir = osg::Vec3f(0, 1, 0);
            std::size_t part = 0;
            if (hit.ragdollPart >= 0 && static_cast<std::size_t>(hit.ragdollPart) < ragIt->second->partCount())
                part = static_cast<std::size_t>(hit.ragdollPart);
            else
            {
                osg::Vec3f pt = hit.hitPos;
                if (ragIt->second->findKickPart(hit.hitPos - dir * 20.f, dir, 70.f, -1.f, part, pt) < 0.f)
                    part = 0;
            }
            if (stats.isDead())
            {
                osg::Vec3f horiz(dir.x(), dir.y(), 0.f);
                if (horiz.normalize() < 1e-3f)
                    horiz = osg::Vec3f(0.f, 1.f, 0.f);
                const float massScale = std::clamp(0.45f + std::sqrt(std::max(0.25f, hit.mass)) * 0.22f, 0.55f, 1.45f);
                const float adrScale = hit.adrenaline ? 1.35f : 1.f;
                const float localSpeed = std::clamp(speed * 0.34f * massScale * adrScale, 90.f, 400.f);
                const float carrySpeed = std::clamp(speed * 0.14f * massScale * adrScale, 35.f, 200.f);
                const osg::Vec3f localDeltaV = horiz * localSpeed + osg::Vec3f(0.f, 0.f, std::clamp(localSpeed * 0.22f, 16.f, 75.f));
                const osg::Vec3f carryDeltaV = horiz * carrySpeed + osg::Vec3f(0.f, 0.f, std::clamp(carrySpeed * 0.24f, 12.f, 45.f));
                result.applied = ragIt->second->applyCorpseImpulse(part, hit.hitPos, localDeltaV, carryDeltaV, false);
                result.headHit = ragIt->second->isDetachedHeadPart(part);
                return result;
            }
            const ESM::RefId objId = hit.item.isEmpty() ? ESM::RefId() : hit.item.getCellRef().getRefId();
            float damage = 0.f;
            float fatigueDamage = 0.f;
            bool resisted = false;
            computeThrownHitDamages(hit, impactMass, speed, false, damage, fatigueDamage, resisted);
            if (!resisted)
                ragIt->second->applyKick(part, hit.velocity * std::clamp(hit.mass * .12f, .2f, .5f), hit.hitPos);
            if (hit.adrenaline)
            {
                const bool previousPowered = std::exchange(stats.mBrutalKillFromPowered, true);
                struct RestorePowered
                {
                    bool& value;
                    bool previous;
                    ~RestorePowered() { value = previous; }
                } restore{ stats.mBrutalKillFromPowered, previousPowered };
                hit.victim.getClass().onHit(hit.victim, { { "health", damage }, { "fatigue", fatigueDamage } },
                    objId, hit.attacker, true, MWMechanics::DamageSourceType::Ranged);
            }
            else
            {
                hit.victim.getClass().onHit(hit.victim, { { "health", damage }, { "fatigue", fatigueDamage } },
                    objId, hit.attacker, true, MWMechanics::DamageSourceType::Ranged);
            }
            if (hit.attacker == MWMechanics::getPlayer())
                MWBase::Environment::get().getWindowManager()->setEnemy(hit.victim);
            result.damage = damage;
            result.applied = true;
            result.knockedDown = true;
            return result;
        }
        if (stats.isDead())
            return result;

        osg::Vec3f horiz(hit.velocity.x(), hit.velocity.y(), 0.f);
        if (horiz.normalize() < 1e-3f && !hit.attacker.isEmpty())
        {
            horiz = hit.victim.getRefData().getPosition().asVec3() - hit.attacker.getRefData().getPosition().asVec3();
            horiz.z() = 0.f;
            if (horiz.normalize() < 1e-3f)
                horiz = osg::Vec3f(0, 1, 0);
        }
        else if (horiz.length2() < 1e-3f)
            horiz = osg::Vec3f(0, 1, 0);

        const float speed = hit.velocity.length();
        const ESM::RefId objId = hit.item.isEmpty() ? ESM::RefId() : hit.item.getCellRef().getRefId();

        result.reaction = chooseThrownReaction(hit.victim, hit.attacker, hit.hitPos, horiz, impactMass);
        result.headHit = result.reaction.find("head_") != std::string::npos;
        // Damage scales with object mass and impact speed (and indirectly with Strength via
        // throw/kick launch speed); head hits deal additional damage.
        float damage = 0.f;
        float fatigueDamage = 0.f;
        bool resisted = false;
        computeThrownHitDamages(hit, impactMass, speed, result.headHit, damage, fatigueDamage, resisted);
        result.damage = damage;
        result.applied = true;
        if (resisted)
        {
            hit.victim.getClass().onHit(hit.victim, { { "health", 0.f }, { "fatigue", 0.f } },
                objId, hit.attacker, true, MWMechanics::DamageSourceType::Ranged);
            if (hit.attacker == MWMechanics::getPlayer())
                MWBase::Environment::get().getWindowManager()->setEnemy(hit.victim);
            return result;
        }
        float targetMass = FallingImpact::StandingMass;
        if (hit.victim.getType() == ESM::REC_CREA)
        {
            if (const auto* rig = findCreatureRig(hit.victim))
            {
                const auto* baseNode = hit.victim.getRefData().getBaseNode();
                const float kScale = std::clamp(
                    rig->kickScale(baseNode ? baseNode->getScale().x() : 1.f), 0.2f, 2.f);
                targetMass = FallingImpact::StandingMass / kScale;
            }
        }
        // A head hit usually fells the victim; heavy blunt melee weapons or heavy high-momentum
        // props (e.g. a kicked or thrown crate/barrel) can also knock down on body hits.
        const bool bluntHeavyKnockdown = !hit.adrenaline && hit.spearWeapon && !hit.sharpWeapon
            && hit.weaponWeight >= 18.f && speed >= 650.f
            && Misc::Rng::rollProbability(MWBase::Environment::get().getWorld()->getPrng())
                < std::clamp(.35f + (hit.weaponWeight - 18.f) * .012f, .35f, .80f);
        const bool overhead = hit.hitNormal.z() >= 0.4f && -hit.velocity.z() >= FallingImpact::MinimumSpeed;
        const bool heavyObjectKnockdown = !hit.adrenaline
            && FallingImpact::evaluate(impactMass, speed, overhead, targetMass) == FallingImpact::Reaction::Knockdown;
        // A body hit with enough momentum can interrupt a committed leap.
        // Use the ordinary falling-object threshold to exclude light clutter.
        const bool interruptLeap = stats.mBrutalNpcLeapDrop && !isOnGround(hit.victim)
            && FallingImpact::transfer(impactMass, speed, targetMass) > 0.f;
        const bool headKnockdown = (!hit.adrenaline && result.headHit && impactMass * speed >= 200.f
            && Misc::Rng::rollProbability(MWBase::Environment::get().getWorld()->getPrng())
                < std::clamp(.6f + impactMass * .1f, .6f, .9f)) || bluntHeavyKnockdown;

        if (hit.adrenaline)
        {
            const float pushSpeed = std::clamp(440.f + std::min(hit.mass, 16.f) * 3.5f, 440.f, 496.f);
            const osg::Vec3f push = horiz * pushSpeed + osg::Vec3f(0, 0, pushSpeed * .24f);
            result.knockedDown = applyNpcKickImpl(
                hit.victim, push, hit.attacker, false, true, false, false, {}, &hit.hitPos);
            const bool previousPowered = std::exchange(stats.mBrutalKillFromPowered, true);
            struct RestorePowered
            {
                bool& value;
                bool previous;
                ~RestorePowered() { value = previous; }
            } restore{ stats.mBrutalKillFromPowered, previousPowered };
            hit.victim.getClass().onHit(hit.victim, { { "health", damage }, { "fatigue", fatigueDamage } },
                objId, hit.attacker, true, MWMechanics::DamageSourceType::Ranged);
        }
        else if ((headKnockdown || interruptLeap || heavyObjectKnockdown)
            && (result.knockedDown = applyNpcKickImpl(hit.victim,
                    horiz * std::clamp(240.f + hit.mass * 10.f, 240.f, 440.f) + osg::Vec3f(0, 0, 70.f), hit.attacker,
                    false, true, false, false, {}, &hit.hitPos)))
        {
            hit.victim.getClass().onHit(hit.victim, { { "health", damage }, { "fatigue", fatigueDamage } },
                objId, hit.attacker, true, MWMechanics::DamageSourceType::Ranged);
        }
        else
        {
            hit.victim.getClass().onHit(hit.victim, { { "health", damage }, { "fatigue", fatigueDamage } },
                objId, hit.attacker, true, MWMechanics::DamageSourceType::Ranged);
            if (!stats.isDead())
            {
                const float pushSpeed = std::clamp(220.f + hit.mass * 12.f, 240.f, 440.f);
                const osg::Vec3f push = horiz * pushSpeed + osg::Vec3f(0, 0, pushSpeed * .35f);
                result.knockedDown = applyNpcKickImpl(
                    hit.victim, push, hit.attacker, false, false, false, true, result.reaction, &hit.hitPos);
            }
        }
        if (hit.attacker == MWMechanics::getPlayer())
            MWBase::Environment::get().getWindowManager()->setEnemy(hit.victim);
        return result;
    }

    void PhysicsSystem::reportCollision(const osg::Vec3f& position, const osg::Vec3f& normal)
    {
        if (mDebugDrawEnabled)
            mDebugDrawer->addCollision(position, normal);
    }

    ActorFrameData::ActorFrameData(
        Actor& actor, bool inert, bool waterCollision, float slowFall, float waterlevel, bool isPlayer)
        : mPosition()
        , mKineticMovement(isPlayer && Settings::game().mBrutalEnabled
              && (Settings::game().mKineticPlayerMovement
                  || (Settings::game().mBrutalSlide
                      && actor.getPtr().getClass().getCreatureStats(actor.getPtr()).mBrutalSlideLow))
              && !actor.getPtr().getClass().getCreatureStats(actor.getPtr()).inPairedAnimation())
        , mBrutalRushing(isPlayer && actor.getPtr().getClass().getCreatureStats(actor.getPtr()).mBrutalRushing)
        , mHasMovementInput(actor.getPtr().getClass().getMovementSettings(actor.getPtr()).mSpeedFactor > 0.f)
        , mFurniturePushScale(isPlayer ? propStrengthScale(actor.getPtr()) : 1.f)
        , mBrutalSliding(mKineticMovement && actor.getPtr().getClass().getCreatureStats(actor.getPtr()).mBrutalSliding)
        , mBrutalSlideLow(isPlayer && actor.getPtr().getClass().getCreatureStats(actor.getPtr()).mBrutalSlideLow)
        , mBrutalSlideFrictionBlend(mBrutalSliding ? 1.f
              : mKineticMovement && mBrutalSlideLow
                    && actor.getPtr().getClass().getCreatureStats(actor.getPtr()).mBrutalSlidePhase == 3
              ? std::clamp(actor.getPtr().getClass().getCreatureStats(actor.getPtr()).mBrutalSlideBlend, 0.f, 1.f)
              : 0.f)
        , mStandingOn()
        , mIsOnGround(actor.getOnGround())
        , mIsOnSlope(actor.getOnSlope())
        , mWalkingOnWater(false)
        , mInert(inert)
        , mCollisionObject(actor.getCollisionObject())
        , mCollisionMask(actor.getCollisionMask())
        , mSwimLevel(waterlevel
              - (actor.getRenderingHalfExtents().z() * 2
                  * MWBase::Environment::get()
                        .getESMStore()
                        ->get<ESM::GameSetting>()
                        .find("fSwimHeightScale")
                        ->mValue.getFloat()))
        , mSlowFall(slowFall)
        , mRotation()
        , mMovement(actor.velocity())
        , mWaterlevel(waterlevel)
        , mHalfExtentsZ(actor.getHalfExtents().z())
        , mOldHeight(0)
        , mStuckFrames(0)
        , mFlying(MWBase::Environment::get().getWorld()->isFlying(actor.getPtr()))
        , mWasOnGround(actor.getOnGround())
        , mIsAquatic(actor.getPtr().getClass().isPureWaterCreature(actor.getPtr()))
        , mWaterCollision(waterCollision)
        , mSkipCollisionDetection(!actor.getCollisionMode())
        , mIsPlayer(isPlayer)
    {
        if (mBrutalSliding)
            mMovement.z() = 0.f;
    }

    ProjectileFrameData::ProjectileFrameData(
        Projectile& projectile, std::shared_ptr<const std::vector<ProjectileShield>> shields)
        : mPosition(projectile.getPosition())
        , mMovement(projectile.velocity())
        , mCaster(projectile.getCasterBodyId())
        , mCollisionObject(projectile.getCollisionObject())
        , mProjectile(&projectile)
        , mShields(std::move(shields))
    {
    }

    WorldFrameData::WorldFrameData()
        : mIsInStorm(MWBase::Environment::get().getWorld()->isInStorm())
        , mStormDirection(MWBase::Environment::get().getWorld()->getStormDirection())
        , mStormWalkMult(1.f)
    {
        if (mIsInStorm)
        {
            if (const MWWorld::ESMStore* store = MWBase::Environment::get().getESMStore())
                if (const ESM::GameSetting* gmst = store->get<ESM::GameSetting>().search("fStromWalkMult"))
                    if (const float value = gmst->mValue.getFloat(); std::isfinite(value))
                        mStormWalkMult = value;
        }
    }
}
