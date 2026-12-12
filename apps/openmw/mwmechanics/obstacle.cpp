#include "obstacle.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <span>

#include <components/detournavigator/agentbounds.hpp>
#include <components/esm3/loaddoor.hpp>
#include <components/misc/constants.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"

#include "movement.hpp"

namespace MWMechanics
{
    namespace
    {
        // NOTE: determined empirically but probably need further tweaking
        constexpr float distanceSameSpot = 0.5f;
        constexpr float durationSameSpot = 1.5f;
        constexpr float durationToEvade = 1;

        struct EvadeDirection
        {
            float mMovementX;
            float mMovementY;
            MWWorld::MovementDirectionFlag mRequiredAnimation;
        };

        constexpr EvadeDirection evadeDirections[] = {
            { 1.0f, 1.0f, MWWorld::MovementDirectionFlag_Forward }, // move to right and forward
            { 1.0f, 0.0f, MWWorld::MovementDirectionFlag_Right }, // move to right
            { 1.0f, -1.0f, MWWorld::MovementDirectionFlag_Back }, // move to right and backwards
            { 0.0f, -1.0f, MWWorld::MovementDirectionFlag_Back }, // move backwards
            { -1.0f, -1.0f, MWWorld::MovementDirectionFlag_Back }, // move to left and backwards
            { -1.0f, 0.0f, MWWorld::MovementDirectionFlag_Left }, // move to left
            { -1.0f, 1.0f, MWWorld::MovementDirectionFlag_Forward }, // move to left and forward
        };

        // A fallen creature is not a permanent obstacle in the navmesh. When
        // progress stops, probe the portion above a normal stair step. Prefer
        // the nearer end of the body, but never sidestep through a wall or
        // off a ledge. Let the ordinary obstacle check handle closed passages.
        float avoidBody(const MWWorld::Ptr& actor, MWWorld::MovementDirectionFlags directions, std::size_t& index)
        {
            using namespace MWPhysics;
            const auto world = MWBase::Environment::get().getWorld();
            const auto* query = world->getRayCasting();
            const auto half = world->getHalfExtents(actor);
            const float radius = std::min({ half.x(), half.y(), half.z() });
            if (radius <= 0.f || half.z() * 2.f <= Constants::sStepSizeUp)
                return 0.f;
            const auto& position = actor.getRefData().getPosition();
            const osg::Vec3f forward(std::sin(position.rot[2]), std::cos(position.rot[2]), 0);
            const osg::Vec3f right(forward.y(), -forward.x(), 0);
            const float height = Constants::sStepSizeUp + radius;
            const auto start = position.asVec3() + osg::Vec3f(0, 0, height);
            const auto target = start + forward * (radius * 1.5f);
            const auto hit = query->castSphere(start, target, radius, Layers::RAGDOLL);
            if (hit.mCollisionGroup != Layers::RAGDOLL)
                return 0.f;

            const float speed = std::max(actor.getClass().getCurrentSpeed(actor), 1.f);
            const float betterSide = hit.mHitNormal * right < 0.f ? -1.f : 1.f;
            for (float sign : { betterSide, -betterSide })
            {
                const std::size_t side = sign > 0 ? 1 : 5;
                if (!(directions & evadeDirections[side].mRequiredAnimation))
                    continue;
                float distance = 0;
                for (int step = 1; step <= 6; ++step)
                {
                    const auto next = start + right * (sign * step * radius);
                    if (query->castSphere(start, next, radius, Layers::SCENERY).mHit
                        || !query->castRay(next, next - osg::Vec3f(0, 0, height + Constants::sStepSizeUp),
                            {}, {}, Layers::SCENERY, Layers::ACTOR).mHit)
                        break;
                    distance = step * radius;
                    if (!query->castSphere(next, next + forward * (2.f * radius), radius, Layers::RAGDOLL).mHit)
                        break;
                }
                if (distance > 0.f)
                {
                    index = side;
                    return std::min(distance / speed, durationToEvade);
                }
            }
            return 0.f;
        }
    }

    bool proximityToDoor(const MWWorld::Ptr& actor, float minDist)
    {
        if (getNearbyDoor(actor, minDist).isEmpty())
            return false;
        else
            return true;
    }

    struct GetNearbyDoorVisitor
    {
        MWWorld::Ptr mResult;

        GetNearbyDoorVisitor(const MWWorld::Ptr& actor, const float minDist)
            : mPos(actor.getRefData().getPosition().asVec3())
            , mDir(actor.getRefData().getBaseNode()->getAttitude() * osg::Vec3f(0, 1, 0))
            , mMinDist(minDist)
        {
            mPos.z() = 0;
            mDir.normalize();
        }

        bool operator()(const MWWorld::Ptr& ptr)
        {
            MWWorld::LiveCellRef<ESM::Door>& ref = *static_cast<MWWorld::LiveCellRef<ESM::Door>*>(ptr.getBase());
            if (!ptr.getRefData().isEnabled() || ref.isDeleted())
                return true;

            if (ptr.getClass().getDoorState(ptr) != MWWorld::DoorState::Idle)
                return true;

            const float doorRot = ref.mData.getPosition().rot[2] - ptr.getCellRef().getPosition().rot[2];
            if (doorRot != 0)
                return true;

            osg::Vec3f doorPos(ref.mData.getPosition().asVec3());
            doorPos.z() = 0;

            osg::Vec3f actorToDoor = doorPos - mPos;
            // Door is not close enough
            if (actorToDoor.length2() > mMinDist * mMinDist)
                return true;

            actorToDoor.normalize();
            const float angle = std::acos(mDir * actorToDoor);

            // Allow 60 degrees angle between actor and door
            if (angle < -osg::PI / 3 || angle > osg::PI / 3)
                return true;

            mResult = ptr;
            return false; // found, stop searching
        }

    private:
        osg::Vec3f mPos, mDir;
        float mMinDist;
    };

    const MWWorld::Ptr getNearbyDoor(const MWWorld::Ptr& actor, float minDist)
    {
        GetNearbyDoorVisitor visitor(actor, minDist);
        actor.getCell()->forEachType<ESM::Door>(visitor);
        return visitor.mResult;
    }

    ObstacleCheck::ObstacleCheck()
        : mEvadeDirectionIndex(std::size(evadeDirections) - 1)
    {
    }

    void ObstacleCheck::clear()
    {
        mWalkState = WalkState::Initial;
    }

    bool ObstacleCheck::isEvading() const
    {
        return mWalkState == WalkState::Evade;
    }

    /*
     * input   - actor, duration (time since last check)
     * output  - true if evasive action needs to be taken
     *
     * Walking state transitions (player greeting check not shown):
     *
     * Initial ----> Norm  <--------> CheckStuck -------> Evade ---+
     *               ^ ^ | f             ^   |       t    ^   |    |
     *               | | |               |   |            |   |    |
     *               | +-+               +---+            +---+    | u
     *               | any                < t              < u     |
     *               +---------------------------------------------+
     *
     * f = one reaction time
     * t = how long before considered stuck
     * u = how long to move sideways
     *
     */
    void ObstacleCheck::update(const MWWorld::Ptr& actor, const osg::Vec3f& destination, float duration,
        MWWorld::MovementDirectionFlags supportedMovementDirection)
    {
        const auto position = actor.getRefData().getPosition().asVec3();

        if (mWalkState == WalkState::Initial)
        {
            mWalkState = WalkState::Norm;
            mStateDuration = 0;
            mPrev = position;
            mInitialDistance = (destination - position).length();
            mDestination = destination;
            return;
        }

        if (mWalkState != WalkState::Evade)
        {
            if (mDestination != destination)
            {
                mInitialDistance = (destination - mPrev).length();
                mDestination = destination;
            }

            const float distSameSpot = distanceSameSpot * actor.getClass().getCurrentSpeed(actor) * duration;
            const float prevDistance = (destination - mPrev).length();
            const float currentDistance = (destination - position).length();
            const float movedDistance = prevDistance - currentDistance;
            const float movedFromInitialDistance = mInitialDistance - currentDistance;

            mPrev = position;

            if (movedDistance >= distSameSpot && movedFromInitialDistance >= distSameSpot)
            {
                mWalkState = WalkState::Norm;
                mStateDuration = 0;
                return;
            }

            if (mWalkState == WalkState::Norm)
            {
                mWalkState = WalkState::CheckStuck;
                mStateDuration = duration;
                mInitialDistance = (destination - position).length();
                return;
            }

            mStateDuration += duration;
            constexpr float bodyReaction = .22f;
            if (mStateDuration >= bodyReaction && mStateDuration - duration < bodyReaction)
            {
                mEvadeDuration = avoidBody(actor, supportedMovementDirection, mEvadeDirectionIndex);
                if (mEvadeDuration > 0.f)
                {
                    mWalkState = WalkState::Evade;
                    mStateDuration = 0.f;
                    return;
                }
            }
            if (mStateDuration < durationSameSpot)
            {
                return;
            }

            mWalkState = WalkState::Evade;
            mStateDuration = 0;
            mEvadeDuration = durationToEvade;
            std::size_t newEvadeDirectionIndex = mEvadeDirectionIndex;
            do
            {
                ++newEvadeDirectionIndex;
                if (newEvadeDirectionIndex == std::size(evadeDirections))
                    newEvadeDirectionIndex = 0;
                if ((evadeDirections[newEvadeDirectionIndex].mRequiredAnimation & supportedMovementDirection) != 0)
                    break;
            } while (mEvadeDirectionIndex != newEvadeDirectionIndex);
            mEvadeDirectionIndex = newEvadeDirectionIndex;
            return;
        }

        mStateDuration += duration;
        if (mStateDuration >= mEvadeDuration)
        {
            // tried to evade, assume all is ok and start again
            mWalkState = WalkState::Norm;
            mStateDuration = 0;
            mPrev = position;
        }
    }

    void ObstacleCheck::takeEvasiveAction(MWMechanics::Movement& actorMovement) const
    {
        actorMovement.mPosition[0] = evadeDirections[mEvadeDirectionIndex].mMovementX;
        actorMovement.mPosition[1] = evadeDirections[mEvadeDirectionIndex].mMovementY;
    }
}
