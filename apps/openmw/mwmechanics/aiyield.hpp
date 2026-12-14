#ifndef GAME_MWMECHANICS_AIYIELD_H
#define GAME_MWMECHANICS_AIYIELD_H

#include "typedaipackage.hpp"

#include <osg/Vec3f>

namespace MWMechanics
{
    /// Temporary AI package that has a peaceful NPC step aside (or back along a narrow corridor)
    /// when the player persistently pushes into them, and returns stationary/post NPCs back to
    /// their original post and facing once the player has passed.
    class AiYield final : public TypedAiPackage<AiYield>
    {
    public:
        AiYield(const MWWorld::Ptr& player, const osg::Vec3f& pushDir, bool returnToPost,
            const osg::Vec3f& postPos, float postYaw, int chainDepth = 0);

        bool execute(const MWWorld::Ptr& actor, CharacterController& characterController, AiState& state,
            float duration) override;

        void notifyPush(const osg::Vec3f& pushDir);

        static bool canNpcYield(const MWWorld::Ptr& actor, const MWWorld::Ptr& player);
        static bool shouldReturnToPost(const MWWorld::Ptr& actor);

        static constexpr AiPackageTypeId getTypeId() { return AiPackageTypeId::Yield; }

        static constexpr Options makeDefaultOptions()
        {
            AiPackage::Options options;
            options.mPriority = 1;
            options.mCanCancel = true;
            options.mShouldCancelPreviousAi = false;
            return options;
        }

    private:
        enum class Phase
        {
            Yielding,
            Waiting,
            Returning,
            RestoringFacing
        };

        bool chooseYieldTarget(const MWWorld::Ptr& actor, const MWWorld::Ptr& player, bool preferRetreat);
        void nudgeBlockingNeighbors(const MWWorld::Ptr& actor, const MWWorld::Ptr& player, const osg::Vec3f& moveDir);

        MWWorld::Ptr mPlayer;
        osg::Vec3f mPushDir;
        bool mReturnToPost = false;
        osg::Vec3f mPostPos;
        float mPostYaw = 0.f;
        int mChainDepth = 0;

        Phase mPhase = Phase::Yielding;
        bool mHasTarget = false;
        osg::Vec3f mYieldTarget;
        osg::Vec3f mLastProgressPos;
        float mPhaseTime = 0.f;
        float mProgressTimer = 0.f;
        int mRetries = 0;
        bool mRetriggerRequested = false;
    };
}

#endif
