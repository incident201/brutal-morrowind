#ifndef OPENMW_MWWORLD_PROJECTILEMANAGER_H
#define OPENMW_MWWORLD_PROJECTILEMANAGER_H

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <osg/PositionAttitudeTransform>
#include <osg/ref_ptr>

#include <components/esm3/effectlist.hpp>
#include <components/vfs/pathutil.hpp>

#include "../mwbase/soundmanager.hpp"

#include "../mwmechanics/movingtarget.hpp"

#include "ptr.hpp"

namespace MWPhysics
{
    class PhysicsSystem;
    class RayCastingResult;
    struct ProjectileShield;
    enum class ProjectileHitType;
}

namespace Loading
{
    class Listener;
}

namespace osg
{
    class Group;
    class Quat;
}

namespace Resource
{
    class ResourceSystem;
}

namespace MWRender
{
    class EffectAnimationTime;
    class RenderingManager;
}

namespace MWWorld
{

    class ProjectileManager
    {
    public:
        ProjectileManager(osg::Group* parent, Resource::ResourceSystem* resourceSystem,
            MWRender::RenderingManager* rendering, MWPhysics::PhysicsSystem* physics);

        /// If caster is an actor, the bolt is aimed at movingTarget if given, otherwise the actor's facing orientation
        /// is used. If caster is not an actor, fallbackDirection is used.
        void launchMagicBolt(const ESM::RefId& spellId, const MWWorld::Ptr& caster, const osg::Vec3f& fallbackDirection,
            ESM::RefNum item, const std::optional<MWMechanics::MovingTarget>& movingTarget);

        /// Capture launch-time stealth commitment for ranged sneak attacks (0 none, 1 sneak/chameleon, 2 invisibility).
        static int computeStealthInitiation(const MWWorld::Ptr& actor);

        /// With a contact already in front of the muzzle, launch only a finisher locked on that actor.
        bool launchProjectile(const MWWorld::Ptr& actor, const MWWorld::ConstPtr& projectile, const osg::Vec3f& pos,
            const osg::Quat& orient, const MWWorld::Ptr& bow, float speed, float attackStrength, float attackWindUp,
            const MWWorld::Ptr& immediateTarget = {}, float airLaunchSpeed = 0.f, bool touchedWater = false,
            bool alreadyConverged = false);

        void updateCasters();
        bool checkLaunchShield(const Ptr& caster, const osg::Vec3f& from, const osg::Vec3f& to,
            const std::vector<Ptr>& targets, MWPhysics::RayCastingResult& impact) const;

        /// Resolve an arrow, bolt or thrown weapon arriving at \a hitPosition: the hit itself and, with physical
        /// missiles, where the missile ends up (stuck in a body, a shield or a soft surface, or glancing off).
        void landProjectile(const MWWorld::Ptr& caster, const MWWorld::Ptr& target, const MWWorld::Ptr& bow,
            const MWWorld::Ptr& projectile, osg::Vec3f hitPosition, osg::Vec3f hitNormal,
            const osg::Vec3f& velocity, float attackStrength, float attackWindUp, MWPhysics::ProjectileHitType hitType, std::uint64_t finisherId = 0,
            bool finisherHit = false, float kineticEnergyScale = 1.f,
            bool finisherResisted = false, bool counterAlreadyChecked = false, int stealthInitiation = 0);

        std::pair<float, float> missileYBounds(VFS::Path::NormalizedView model) const;

        /// Place a missile as a world item with its tip \a depth past \a tip along \a direction.
        MWWorld::Ptr placeMissile(const ESM::RefId& id, const osg::Vec3f& tip, const osg::Vec3f& direction,
            float depth);

        void update(float dt);

        void processHits();

        /// Appends padded AABBs of active physical projectiles to \a out.
        void getActiveProjectileBoxes(float dt, std::vector<std::pair<osg::Vec3f, osg::Vec3f>>& out) const;

        /// Removes all current projectiles. Should be called when switching to a new worldspace.
        void clear();

        void write(ESM::ESMWriter& writer, Loading::Listener& progress) const;
        bool readRecord(ESM::ESMReader& reader, uint32_t type);
        size_t countSavedGameRecords() const;
        void saveLoaded(const ESM::ESMReader& reader);

    private:
        osg::ref_ptr<osg::Group> mParent;
        Resource::ResourceSystem* mResourceSystem;
        MWRender::RenderingManager* mRendering;
        MWPhysics::PhysicsSystem* mPhysics;
        float mCleanupTimer;

        struct State
        {
            osg::ref_ptr<osg::PositionAttitudeTransform> mNode;
            std::shared_ptr<MWRender::EffectAnimationTime> mEffectAnimationTime;

            ESM::RefNum mCaster;
            MWWorld::Ptr mCasterHandle;

            MWWorld::Ptr getCaster();

            // MW-ids of a magic projectile
            std::vector<ESM::RefId> mIdMagic;

            // MW-id of an arrow projectile
            ESM::RefId mIdArrow;

            int mProjectileId;
            bool mToDelete;
        };

        struct MagicBoltState : public State
        {
            ESM::RefId mSpellId;

            // Name of item to display as effect source in magic menu (in case we casted an enchantment)
            std::string mSourceName;

            ESM::EffectList mEffects;

            float mSpeed;
            // Refnum of the casting item
            ESM::RefNum mItem;

            std::vector<MWBase::Sound*> mSounds;
            std::set<ESM::RefId> mSoundIds;
        };

        struct ProjectileState : public State
        {
            struct Finisher
            {
                MWWorld::SafePtr mTarget;
                float mSpeed;
                float mTimeLeft;
                bool mSlowMotionRequested = false;
                bool mCounterChecked = false;
            };

            // RefID of the bow or crossbow the actor was using when this projectile was fired (may be empty)
            ESM::RefId mBowId;

            osg::Vec3f mVelocity;
            osg::Vec3f mLastPosition;
            float mAttackStrength;
            float mAttackWindUp = -1.f;
            float mAirLaunchSpeed = 0.f;
            float mModelTipOffset = 0.f;
            bool mModelFacesBackward = false;
            bool mThrown = false;
            bool mTouchedWater = false;
            bool mNeedsInitialWaterCheck = false;
            bool mDropPending = false;
            bool mFinisherResisted = false;
            bool mFinisherCounterChecked = false;
            int mStealthInitiation = 0; // Transient: 0 none, 1 sneak/chameleon, 2 invisibility at launch.
            int mSkippedActors = 0;
            MWWorld::SafePtr mResistedTarget;
            std::uint64_t mFinisherAttackId = 0;
            std::optional<Finisher> mFinisher;
        };

        std::vector<MagicBoltState> mMagicBolts;
        std::vector<ProjectileState> mProjectiles;
        std::vector<Ptr> mShieldActorScratch;
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> mShieldBoxScratch;
        mutable std::map<std::string, std::pair<float, float>, std::less<>> mMissileYBoundsCache;
        std::optional<MWPhysics::ProjectileShield> collectActorProjectileShield(const Ptr& actor) const;
        std::vector<MWPhysics::ProjectileShield> collectProjectileShields(const osg::Vec3f& nearby, float radius) const;
        float missileTip(VFS::Path::NormalizedView model, bool backward) const;

        /// Throw a missile off what it struck, or snap it when \a breakable and unlucky.
        /// Returns the loose missile, or an empty Ptr when it snapped.
        MWWorld::Ptr deflectMissile(const MWWorld::Ptr& projectile, const osg::Vec3f& hitPosition,
            const osg::Vec3f& normal, const osg::Vec3f& velocity, float bounce, bool breakable, std::string_view sound);
        /// Convert a spent underwater projectile into an ordinary dynamic physical item at its current pose.
        MWWorld::Ptr dropSpentProjectile(ProjectileState& state, const osg::Vec3f& position);

        void cleanupProjectile(ProjectileState& state);
        void cleanupMagicBolt(MagicBoltState& state);
        void periodicCleanup(float dt);

        void moveProjectiles(float dt);
        bool guideFinisher(ProjectileState& state, float duration);
        void moveMagicBolts(float dt);

        void createModel(State& state, VFS::Path::NormalizedView model, const osg::Vec3f& pos, const osg::Quat& orient,
            bool rotate, bool createLight, osg::Vec4 lightDiffuseColor, VFS::Path::NormalizedView texture = {});
        void update(State& state, float duration);

        void operator=(const ProjectileManager&);
        ProjectileManager(const ProjectileManager&);
    };

}

#endif
