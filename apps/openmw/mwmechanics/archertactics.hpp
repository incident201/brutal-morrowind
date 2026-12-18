#ifndef OPENMW_MWMECHANICS_ARCHERTACTICS_H
#define OPENMW_MWMECHANICS_ARCHERTACTICS_H

#include <components/esm/refid.hpp>
#include <components/esm3/refnum.hpp>
#include <osg/Vec2f>
#include <osg/Vec3f>

namespace MWWorld
{
    class Ptr;
}

namespace MWMechanics
{
    class CharacterController;
    struct AiCombatStorage;

    // Per combat package. All positions are short-lived and in world space.
    struct ArcherTactics
    {
        enum class Phase
        {
            Free,
            Move,
            Hide,
            Peek,
            Retreat,
            Flank,
            Search
        };
        Phase mPhase = Phase::Free;
        osg::Vec3f mDestination, mCover, mFiringPoint, mLastSeen;
        double mNextPlan = 0., mUntil = 0., mNextDodge = 0., mNextRetreat = 0., mLastSight = -100.;
        double mCloseSince = -1., mKeepBladeUntil = 0., mReactAt = 0., mHoldUntil = 0.;
        bool mHasCover = false, mThreat = false, mOwnsMovement = false, mHoldFire = false;
        ESM::RefNum mTarget;
        double mLastUpdate = -1., mNextCover = 0., mNextFlank = 0.;
        bool mPeekShot = false;
        // Nearby archers read these claims only while we have the same target.
        osg::Vec3f mFormationOrigin, mLane, mProgressPoint;
        double mFormationUntil = 0., mWaitForCover = 0., mProgressAt = 0., mSuppressRetreatUntil = 0.;
        bool mCovering = false;
        float mPreviousGap = 0.f, mClosingSpeed = 0.f;
        double mGapSample = -1., mLastAim = -1., mCloseRangeUntil = 0.;
        osg::Vec2f mShotSlope;
        osg::Vec3f mAimOffset;
        ESM::RefNum mPressureTarget;

        bool preparingShot() const { return mHasCover && (mPhase == Phase::Hide || mPhase == Phase::Peek); }
        void beginDraw(const MWWorld::Ptr& actor);
        void adjustAim(osg::Vec3f& aim, const osg::Vec3f& toTarget, bool drawing);
        void observeGap(const MWWorld::Ptr& enemy, float gap, double now);
        bool preferBlade(const MWWorld::Ptr& actor, const MWWorld::Ptr& enemy);
        void resetMovement(AiCombatStorage& storage);
        bool update(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, AiCombatStorage& storage,
            CharacterController& controller);
        static bool clearShot(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, const osg::Vec3f& origin,
            float strength, const osg::Vec3f& lead = {});
        static bool supports(const ESM::RefId& type);
        static bool enabled(const MWWorld::Ptr& actor);
        static float skill(const MWWorld::Ptr& actor);
    };
}
#endif
