#include "aiyield.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>
#include <vector>

#include <components/misc/mathutil.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwphysics/joltlayers.hpp"
#include "../mwphysics/raycasting.hpp"

#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/esmstore.hpp"

#include "actorutil.hpp"
#include "aiwander.hpp"
#include "combat.hpp"
#include "creaturestats.hpp"
#include "movement.hpp"
#include "npcstats.hpp"
#include "steering.hpp"

namespace MWMechanics
{
    namespace
    {
        constexpr float kMaxWalkableSlopeNormalZ = 0.71f;
        constexpr float kMaxStepDown = 44.f;
        constexpr float kMaxStepUp = 36.f;
        constexpr float kChainYieldRange = 85.f;
        constexpr int kMaxChainDepth = 2;
        constexpr float kChainNudgeInterval = 0.20f;

        osg::Vec3f horizontalUnit(const osg::Vec3f& v)
        {
            osg::Vec3f out(v.x(), v.y(), 0.f);
            const float len = out.normalize();
            return len > 1e-4f ? out : osg::Vec3f(0.f, 0.f, 0.f);
        }

        bool isLavaObject(const MWWorld::Ptr& obj)
        {
            if (obj.isEmpty())
                return false;
            std::string id = obj.getCellRef().getRefId().getRefIdString();
            for (char& ch : id)
                ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            return id.find("lava") != std::string::npos;
        }

        float measureClearance(const MWPhysics::RayCastingInterface* rays, const osg::Vec3f& origin,
            const osg::Vec3f& dir, float maxDist)
        {
            const int wallMask = MWPhysics::Layers::SCENERY | MWPhysics::Layers::DOOR;
            const auto waistHit = rays->castSphere(
                origin + osg::Vec3f(0.f, 0.f, 52.f), origin + osg::Vec3f(0.f, 0.f, 52.f) + dir * maxDist,
                16.f, wallMask, MWPhysics::Layers::ACTOR);
            float dist = maxDist;
            if (waistHit.mHit)
                dist = std::min(dist, (waistHit.mHitPos - (origin + osg::Vec3f(0.f, 0.f, 52.f))).length());
            const auto chestHit = rays->castSphere(
                origin + osg::Vec3f(0.f, 0.f, 94.f), origin + osg::Vec3f(0.f, 0.f, 94.f) + dir * maxDist,
                16.f, wallMask, MWPhysics::Layers::ACTOR);
            if (chestHit.mHit)
                dist = std::min(dist, (chestHit.mHitPos - (origin + osg::Vec3f(0.f, 0.f, 94.f))).length());
            return dist;
        }

        bool validateGroundPoint(const MWWorld::Ptr& actor, const MWPhysics::RayCastingInterface* rays,
            const osg::Vec3f& refPos, const osg::Vec3f& pointXY, float& outGroundZ)
        {
            const MWBase::World* world = MWBase::Environment::get().getWorld();
            const int groundMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;
            const osg::Vec3f from(pointXY.x(), pointXY.y(), refPos.z() + 48.f);
            const osg::Vec3f to(pointXY.x(), pointXY.y(), refPos.z() - 88.f);
            const auto hit = rays->castRay(from, to, { actor }, {}, groundMask, MWPhysics::Layers::ACTOR);
            if (!hit.mHit)
                return false;
            if (hit.mHitNormal.z() < kMaxWalkableSlopeNormalZ)
                return false;
            const float dz = hit.mHitPos.z() - refPos.z();
            if (dz < -kMaxStepDown || dz > kMaxStepUp)
                return false;
            if (isLavaObject(hit.mHitObject))
                return false;
            const MWWorld::CellStore* cell = actor.getCell();
            if (cell != nullptr)
            {
                if (world->isUnderwater(cell, hit.mHitPos + osg::Vec3f(0.f, 0.f, 12.f)))
                    return false;
                if (cell->getCell()->hasWater() && hit.mHitPos.z() < cell->getWaterLevel() + 4.f)
                    return false;
            }
            outGroundZ = hit.mHitPos.z();
            return true;
        }

        bool validateYieldCandidate(const MWWorld::Ptr& actor, const osg::Vec3f& actorPos,
            const osg::Vec3f& halfExtents, const osg::Vec3f& dir, float desiredDist, osg::Vec3f& outPos,
            float& outActualDist)
        {
            const MWBase::World* world = MWBase::Environment::get().getWorld();
            const MWPhysics::RayCastingInterface* rays = world->getRayCasting();
            if (!rays)
                return false;

            const float clearDist = measureClearance(rays, actorPos, dir, desiredDist + halfExtents.x() + 6.f);
            const float wallMargin = std::max(halfExtents.x(), halfExtents.y()) + 3.f;
            const float maxAllowed = std::max(0.f, clearDist - wallMargin);
            const float actualDist = std::min(desiredDist, maxAllowed);
            if (actualDist < 15.f)
                return false;

            const osg::Vec3f midXY = actorPos + dir * (actualDist * 0.5f);
            const osg::Vec3f endXY = actorPos + dir * actualDist;
            float midZ = actorPos.z();
            float endZ = actorPos.z();
            if (!validateGroundPoint(actor, rays, actorPos, midXY, midZ))
                return false;
            if (!validateGroundPoint(actor, rays, osg::Vec3f(midXY.x(), midXY.y(), midZ), endXY, endZ))
                return false;

            // Ensure adequate vertical headroom at the destination.
            const int ceilMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR;
            const auto ceilHit = rays->castRay(
                osg::Vec3f(endXY.x(), endXY.y(), endZ + 20.f),
                osg::Vec3f(endXY.x(), endXY.y(), endZ + std::max(96.f, halfExtents.z() * 1.9f)),
                { actor }, {}, ceilMask, MWPhysics::Layers::ACTOR);
            if (ceilHit.mHit)
                return false;

            outPos = osg::Vec3f(endXY.x(), endXY.y(), endZ);
            outActualDist = actualDist;
            return true;
        }
    }

    AiYield::AiYield(const osg::Vec3f& pushDir, bool returnToPost,
        const osg::Vec3f& postPos, float postYaw, int chainDepth)
        : mPushDir(horizontalUnit(pushDir))
        , mReturnToPost(returnToPost)
        , mPostPos(postPos)
        , mPostYaw(postYaw)
        , mChainDepth(chainDepth)
    {
    }

    bool AiYield::canNpcYield(const MWWorld::Ptr& actor, const MWWorld::Ptr& player)
    {
        if (actor.isEmpty() || player.isEmpty() || actor == player)
            return false;
        if (!actor.isInCell() || !player.isInCell() || actor.getCell() != player.getCell())
            return false;

        const MWWorld::Class& cls = actor.getClass();
        if (!cls.isNpc())
            return false;
        if (cls.getMaxSpeed(actor) <= 0.f)
            return false;
        if (cls.getNpcStats(actor).isWerewolf())
            return false;

        const CreatureStats& stats = cls.getCreatureStats(actor);
        if (stats.isDead() || stats.getKnockedDown() || stats.isParalyzed() || stats.inPairedAnimation())
            return false;
        if (stats.getDrawState() != DrawState::Nothing)
            return false;

        const AiSequence& seq = stats.getAiSequence();
        if (seq.isInCombat() || seq.isEngagedWithActor()
            || seq.hasPackage(AiPackageTypeId::Combat)
            || seq.hasPackage(AiPackageTypeId::Pursue)
            || seq.hasPackage(AiPackageTypeId::AvoidDoor)
            || seq.hasPackage(AiPackageTypeId::Cast))
            return false;

        if (isAggressive(actor, player))
            return false;

        if (const auto* luaControls = MWBase::Environment::get().getLuaManager()->getActorControls(actor))
            if (luaControls->mDisableAI)
                return false;

        const MWBase::World* world = MWBase::Environment::get().getWorld();
        if (world->isSwimming(actor) || world->isFlying(actor) || !world->isOnGround(actor))
            return false;

        return true;
    }

    bool AiYield::shouldReturnToPost(const MWWorld::Ptr& actor)
    {
        if (actor.isEmpty())
            return false;
        const AiSequence& seq = actor.getClass().getCreatureStats(actor).getAiSequence();
        for (const auto& pkg : seq)
        {
            const auto id = pkg->getTypeId();
            if (id == AiPackageTypeId::Yield || id == AiPackageTypeId::Face || id == AiPackageTypeId::AvoidDoor)
                continue;
            if (id == AiPackageTypeId::Wander)
                return static_cast<const AiWander&>(*pkg).isStationary();
            return false;
        }
        return true; // No AI package at all -> stationary guard/merchant on post.
    }

    void AiYield::notifyPush(const osg::Vec3f& pushDir)
    {
        const osg::Vec3f dir = horizontalUnit(pushDir);
        if (dir.length2() > 0.5f)
            mPushDir = dir;
        mRetriggerRequested = true;
    }

    bool AiYield::chooseYieldTarget(const MWWorld::Ptr& actor, const MWWorld::Ptr& player, bool preferRetreat)
    {
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWPhysics::RayCastingInterface* rays = world->getRayCasting();
        if (!rays)
            return false;

        const osg::Vec3f actorPos = actor.getRefData().getPosition().asVec3();
        const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();
        const osg::Vec3f halfExtents = world->getHalfExtents(actor);

        osg::Vec3f pushDir = horizontalUnit(mPushDir);
        if (pushDir.length2() < 0.5f)
            pushDir = horizontalUnit(actorPos - playerPos);
        if (pushDir.length2() < 0.5f)
            pushDir = osg::Vec3f(0.f, 1.f, 0.f);
        mPushDir = pushDir;

        const osg::Vec3f right(pushDir.y(), -pushDir.x(), 0.f);
        const osg::Vec3f left = -right;

        const float clearRight = measureClearance(rays, actorPos, right, 90.f);
        const float clearLeft = measureClearance(rays, actorPos, left, 90.f);
        const float lateralOffset = (actorPos - playerPos) * right;

        osg::Vec3f side1 = right;
        osg::Vec3f side2 = left;
        if (std::abs(clearRight - clearLeft) > 12.f)
        {
            if (clearLeft > clearRight)
                std::swap(side1, side2);
        }
        else if (lateralOffset < 0.f)
        {
            std::swap(side1, side2);
        }

        // Tier 1: Pure lateral side-step toward the corridor wall to open a passing lane.
        if (!preferRetreat)
        {
            for (const osg::Vec3f& side : { side1, side2 })
            {
                const float oppPlayerClear = measureClearance(rays, playerPos, -side, 75.f);
                const float playerSideSlack = std::max(0.f, oppPlayerClear - 29.5f);
                for (float d : { 52.f, 36.f })
                {
                    osg::Vec3f cand;
                    float actualDist = 0.f;
                    if (!validateYieldCandidate(actor, actorPos, halfExtents, side, d, cand, actualDist))
                        continue;
                    const float lateralGap = std::abs((cand - playerPos) * side) + playerSideSlack;
                    if (actualDist >= 16.f && lateralGap >= 42.f)
                    {
                        mYieldTarget = cand;
                        mHasTarget = true;
                        return true;
                    }
                }
            }
        }

        // Tier 2: Diagonal retreat + side step (great for doorway mouths and corridor bends).
        for (const osg::Vec3f& side : { side1, side2 })
        {
            const osg::Vec3f diag = horizontalUnit(pushDir * 0.72f + side * 0.69f);
            for (float d : { 95.f, 70.f, 48.f })
            {
                osg::Vec3f cand;
                float actualDist = 0.f;
                if (validateYieldCandidate(actor, actorPos, halfExtents, diag, d, cand, actualDist) && actualDist >= 26.f)
                {
                    mYieldTarget = cand;
                    mHasTarget = true;
                    return true;
                }
            }
        }

        // Tier 3: Straight retreat along the corridor to reach a wider spot.
        for (float d : { 115.f, 85.f, 55.f })
        {
            osg::Vec3f cand;
            float actualDist = 0.f;
            if (validateYieldCandidate(actor, actorPos, halfExtents, pushDir, d, cand, actualDist) && actualDist >= 24.f)
            {
                mYieldTarget = cand;
                mHasTarget = true;
                return true;
            }
        }

        // Tier 4: Corner dead-end fallback — step diagonally past the player.
        for (const osg::Vec3f& side : { side1, side2 })
        {
            const osg::Vec3f forwardSide = horizontalUnit(-pushDir * 0.50f + side * 0.86f);
            for (float d : { 75.f, 52.f })
            {
                osg::Vec3f cand;
                float actualDist = 0.f;
                if (validateYieldCandidate(actor, actorPos, halfExtents, forwardSide, d, cand, actualDist)
                    && actualDist >= 22.f)
                {
                    mYieldTarget = cand;
                    mHasTarget = true;
                    return true;
                }
            }
        }

        return false;
    }

    void AiYield::nudgeBlockingNeighbors(
        const MWWorld::Ptr& actor, const MWWorld::Ptr& player, const osg::Vec3f& moveDir)
    {
        if (mChainDepth >= kMaxChainDepth || moveDir.length2() < 0.5f)
            return;

        const osg::Vec3f actorPos = actor.getRefData().getPosition().asVec3();
        thread_local std::vector<MWWorld::Ptr> neighbors;
        neighbors.clear();
        struct ClearNeighbors
        {
            std::vector<MWWorld::Ptr>& vec;
            ~ClearNeighbors() { vec.clear(); }
        } guard{ neighbors };
        MWBase::Environment::get().getMechanicsManager()->getActorsInRange(actorPos, kChainYieldRange, neighbors);
        for (MWWorld::Ptr& neighbor : neighbors)
        {
            if (neighbor == actor || neighbor == player)
                continue;
            const osg::Vec3f delta = neighbor.getRefData().getPosition().asVec3() - actorPos;
            if (std::abs(delta.z()) > 90.f)
                continue;
            const osg::Vec3f toNeighbor = horizontalUnit(delta);
            if (toNeighbor * moveDir < 0.35f)
                continue;
            if (!canNpcYield(neighbor, player))
                continue;

            AiSequence& seq = neighbor.getClass().getCreatureStats(neighbor).getAiSequence();
            if (seq.hasPackage(AiPackageTypeId::Yield))
                continue;

            const ESM::Position nPos = neighbor.getRefData().getPosition();
            seq.stack(AiYield(moveDir, shouldReturnToPost(neighbor), nPos.asVec3(), nPos.rot[2],
                mChainDepth + 1), neighbor);
        }
    }

    bool AiYield::execute(
        const MWWorld::Ptr& actor, CharacterController& /*characterController*/, AiState& /*state*/, float duration)
    {
        const MWWorld::Ptr player = getPlayer();
        if (!canNpcYield(actor, player))
            return true;

        auto& movement = actor.getClass().getMovementSettings(actor);
        auto& stats = actor.getClass().getCreatureStats(actor);
        const osg::Vec3f actorPos = actor.getRefData().getPosition().asVec3();
        const float actorYaw = actor.getRefData().getPosition().rot[2];
        const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();
        const float distToPlayer = std::hypot(playerPos.x() - actorPos.x(), playerPos.y() - actorPos.y());

        if (!mHasTarget && mPhase == Phase::Yielding)
        {
            mLastProgressPos = actorPos;
            mPhaseTime = 0.f;
            mProgressTimer = 0.f;
            if (!chooseYieldTarget(actor, player, false))
                return true; // No safe place to yield (e.g. narrow ledge or surrounded by water).
        }

        const float prevPhaseTime = mPhaseTime;
        mPhaseTime += duration;
        stats.setMovementFlag(CreatureStats::Flag_Run, false);

        switch (mPhase)
        {
            case Phase::Yielding:
            {
                const osg::Vec3f toTarget = mYieldTarget - actorPos;
                const float distXY = std::hypot(toTarget.x(), toTarget.y());
                if (distXY <= 12.f || mPhaseTime >= 1.8f)
                {
                    movement.mPosition[0] = 0.f;
                    movement.mPosition[1] = 0.f;
                    mPhase = Phase::Waiting;
                    mPhaseTime = 0.f;
                    mRetriggerRequested = false;
                    return false;
                }

                mProgressTimer += duration;
                if (mProgressTimer >= 0.45f)
                {
                    const float moved2 = (actorPos - mLastProgressPos).length2();
                    mLastProgressPos = actorPos;
                    mProgressTimer = 0.f;
                    if (moved2 < 6.f * 6.f)
                    {
                        if (mRetries < 1 && chooseYieldTarget(actor, player, true))
                        {
                            ++mRetries;
                            mPhaseTime = 0.f;
                            reset();
                        }
                        else
                        {
                            movement.mPosition[0] = 0.f;
                            movement.mPosition[1] = 0.f;
                            mPhase = Phase::Waiting;
                            mPhaseTime = 0.f;
                            mRetriggerRequested = false;
                            return false;
                        }
                    }
                }

                const osg::Vec3f moveDir = horizontalUnit(toTarget);
                if (duration > 0.f
                    && (prevPhaseTime == 0.f
                        || std::floor(mPhaseTime / kChainNudgeInterval)
                            > std::floor(prevPhaseTime / kChainNudgeInterval)))
                {
                    nudgeBlockingNeighbors(actor, player, moveDir);
                }

                if (distXY <= 72.f)
                {
                    // Immediate polite sidestep/diagonal step without spinning in place first.
                    const osg::Vec2f localMove = Misc::rotateVec2f(osg::Vec2f(moveDir.x(), moveDir.y()), actorYaw);
                    movement.mPosition[0] = localMove.x();
                    movement.mPosition[1] = localMove.y();

                    // Politely angle toward the player while stepping aside.
                    const osg::Vec3f toPlayer = horizontalUnit(playerPos - actorPos);
                    if (toPlayer.length2() > 0.5f)
                        zTurn(actor, std::atan2(toPlayer.x(), toPlayer.y()), osg::DegreesToRadians(8.f));
                }
                else
                {
                    const bool arrived = pathTo(actor, mYieldTarget, duration,
                        MWWorld::MovementDirectionFlag_Forward | MWWorld::MovementDirectionFlag_Left
                            | MWWorld::MovementDirectionFlag_Right,
                        12.f);
                    if (arrived)
                    {
                        movement.mPosition[0] = 0.f;
                        movement.mPosition[1] = 0.f;
                        mPhase = Phase::Waiting;
                        mPhaseTime = 0.f;
                        mRetriggerRequested = false;
                    }
                }
                return false;
            }

            case Phase::Waiting:
            {
                movement.mPosition[0] = 0.f;
                movement.mPosition[1] = 0.f;

                const osg::Vec3f toPlayer = horizontalUnit(playerPos - actorPos);
                if (toPlayer.length2() > 0.5f)
                    zTurn(actor, std::atan2(toPlayer.x(), toPlayer.y()), osg::DegreesToRadians(10.f));

                if (mRetriggerRequested)
                {
                    mRetriggerRequested = false;
                    if (chooseYieldTarget(actor, player, true))
                    {
                        mPhase = Phase::Yielding;
                        mPhaseTime = 0.f;
                        mProgressTimer = 0.f;
                        mLastProgressPos = actorPos;
                        mRetries = 0;
                        reset();
                        return false;
                    }
                }

                const bool playerCleared = (mPhaseTime >= 0.4f && distToPlayer > 88.f);
                const bool timedOut = (mPhaseTime >= 2.6f && distToPlayer > 52.f);
                const bool hardTimeout = (mPhaseTime >= 4.0f);
                if (playerCleared || timedOut || hardTimeout)
                {
                    if (mReturnToPost)
                    {
                        mPhase = Phase::Returning;
                        mPhaseTime = 0.f;
                        reset();
                        return false;
                    }
                    return true;
                }
                return false;
            }

            case Phase::Returning:
            {
                if (mRetriggerRequested && distToPlayer < 62.f)
                {
                    mRetriggerRequested = false;
                    if (chooseYieldTarget(actor, player, false))
                    {
                        mPhase = Phase::Yielding;
                        mPhaseTime = 0.f;
                        mProgressTimer = 0.f;
                        mLastProgressPos = actorPos;
                        mRetries = 0;
                        reset();
                        return false;
                    }
                }

                const osg::Vec3f toPost = mPostPos - actorPos;
                const float distPostXY = std::hypot(toPost.x(), toPost.y());
                if (distPostXY <= 10.f || mPhaseTime >= 5.0f)
                {
                    movement.mPosition[0] = 0.f;
                    movement.mPosition[1] = 0.f;
                    mPhase = Phase::RestoringFacing;
                    mPhaseTime = 0.f;
                    return false;
                }

                const bool arrived = pathTo(actor, mPostPos, duration,
                    MWWorld::MovementDirectionFlag_Forward | MWWorld::MovementDirectionFlag_Left
                        | MWWorld::MovementDirectionFlag_Right,
                    10.f);
                if (arrived)
                {
                    movement.mPosition[0] = 0.f;
                    movement.mPosition[1] = 0.f;
                    mPhase = Phase::RestoringFacing;
                    mPhaseTime = 0.f;
                }
                return false;
            }

            case Phase::RestoringFacing:
            {
                movement.mPosition[0] = 0.f;
                movement.mPosition[1] = 0.f;
                if (zTurn(actor, mPostYaw, osg::DegreesToRadians(5.f)) || mPhaseTime >= 0.9f)
                    return true;
                return false;
            }
        }

        return true;
    }
}
