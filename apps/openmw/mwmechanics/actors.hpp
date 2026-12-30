#ifndef GAME_MWMECHANICS_ACTORS_H
#define GAME_MWMECHANICS_ACTORS_H

#include <list>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "actor.hpp"
#include "clinchgrind.hpp"

namespace ESM
{
    class ESMReader;
    class ESMWriter;
}

namespace osg
{
    class Vec3f;
}

namespace Loading
{
    class Listener;
}

namespace MWRender
{
    class Animation;
}

namespace MWWorld
{
    class Ptr;
    class CellStore;
}

namespace MWMechanics
{
    class Actor;
    class CharacterController;
    class SidingCache;

    class Actors
    {
    public:
        std::list<Actor>::const_iterator begin() const { return mActors.begin(); }
        std::list<Actor>::const_iterator end() const { return mActors.end(); }
        std::size_t size() const { return mActors.size(); }

        void notifyDied(const MWWorld::Ptr& actor);

        /// Check if the target actor was detected by an observer
        /// If the observer is a non-NPC, check all actors in AI processing distance as observers
        bool isActorDetected(const MWWorld::Ptr& actor, const MWWorld::Ptr& observer) const;

        /// Update magic effects for an actor. Usually done automatically once per frame, but if we're currently
        /// paused we may want to do it manually (after equipping permanent enchantment)
        void updateMagicEffects(const MWWorld::Ptr& ptr) const;

        void addActor(const MWWorld::Ptr& ptr, bool updateImmediately = false);
        ///< Register an actor for stats management
        ///
        /// \note Dead actors are ignored.

        void removeActor(const MWWorld::Ptr& ptr, bool keepActive);
        ///< Deregister an actor for stats management
        ///
        /// \note Ignored, if \a ptr is not a registered actor.

        void resurrect(const MWWorld::Ptr& ptr) const;

        void castSpell(const MWWorld::Ptr& ptr, const ESM::RefId& spellId, bool scriptedSpell = false) const;

        void updateActor(const MWWorld::Ptr& old, const MWWorld::Ptr& ptr);
        ///< Updates an actor with a new Ptr

        void dropActors(const MWWorld::CellStore* cellStore, const MWWorld::Ptr& ignore);
        ///< Deregister all actors (except for \a ignore) in the given cell.

        void update(float duration, bool paused);
        ///< Update actor stats and store desired velocity vectors in \a movement

        void updateActor(const MWWorld::Ptr& ptr, float duration, bool deferFatigue = false) const;
        ///< This function is normally called automatically during the update process, but it can
        /// also be called explicitly at any time to force an update.

        /// Removes an actor from combat and makes all of their allies stop fighting the actor's targets
        void stopCombat(const MWWorld::Ptr& ptr) const;

        void playIdleDialogue(const MWWorld::Ptr& actor) const;
        void updateMovementSpeed(const MWWorld::Ptr& actor) const;
        void updateGreetingState(const MWWorld::Ptr& actor, Actor& actorState, bool turnOnly);
        void turnActorToFacePlayer(const MWWorld::Ptr& actor, Actor& actorState, const osg::Vec3f& dir) const;

        void rest(double hours, bool sleep) const;
        ///< Update actors while the player is waiting or sleeping.

        void updateSneaking(CharacterController* ctrl, float duration, SidingCache& cachedAllies);
        ///< Update the sneaking indicator state according to the given player character controller.

        void restoreDynamicStats(const MWWorld::Ptr& actor, double hours, bool sleep) const;

        int getHoursToRest(const MWWorld::Ptr& ptr) const;
        ///< Calculate how many hours the given actor needs to rest in order to be fully healed

        void fastForwardAi() const;
        ///< Simulate the passing of time

        int countDeaths(const ESM::RefId& id) const;
        ///< Return the number of deaths for actors with the given ID.

        bool isAttackPreparing(const MWWorld::Ptr& ptr) const;
        bool isRunning(const MWWorld::Ptr& ptr) const;
        bool isSneaking(const MWWorld::Ptr& ptr) const;

        void forceStateUpdate(const MWWorld::Ptr& ptr) const;
        bool requestSwordClinch(const MWWorld::Ptr& player, const MWWorld::Ptr& opponent);
        bool isBrutalChargedStrokeActive(const MWWorld::Ptr& actor) const;
        void swordClinchInput(bool pressed);
        void cancelSwordClinch(const MWWorld::Ptr& participant, std::string_view reason);

        bool staggerActor(const MWWorld::Ptr& ptr, std::string_view group = {}) const;
        bool tryStartAdrenalineCounterGrab(
            const MWWorld::Ptr& npc, const MWWorld::Ptr& player, float targetContact = 0.f);
        bool tryForcePlayerGrab(const MWWorld::Ptr& npc, const MWWorld::Ptr& player, std::string& reason);
        bool tryStartBrutalNpcCounterAction(const MWWorld::Ptr& npc, const MWWorld::Ptr& target,
            BrutalNpcAction action, float targetContact = 0.f) const;
        bool tryRaiseBrutalNpcGuard(
            const MWWorld::Ptr& npc, double duration, bool missile = false, bool adrenalineClash = false) const;
        bool tryForceBrutalNpcMove(
            const MWWorld::Ptr& npc, const MWWorld::Ptr& target, std::string_view move, std::string& reason);
        void cancelPlayerAttackForKick(const MWWorld::Ptr& player) const;
        void armBrutalPlayerKick(const MWWorld::Ptr& player,
            const MWBase::MechanicsManager::BrutalPlayerKickConfig& config) const;
        void cancelBrutalPlayerKick(const MWWorld::Ptr& player) const;
        void cancelBrutalActionsForFormChange(const MWWorld::Ptr& ptr);

        bool playAnimationGroup(const MWWorld::Ptr& ptr, std::string_view groupName, int mode, uint32_t number,
            bool scripted = false) const;
        bool playAnimationGroupLua(const MWWorld::Ptr& ptr, std::string_view groupName, uint32_t loops, float speed,
            std::string_view startKey, std::string_view stopKey, bool forceLoop);
        void enableLuaAnimations(const MWWorld::Ptr& ptr, bool enable);
        void skipAnimation(const MWWorld::Ptr& ptr) const;
        bool checkAnimationPlaying(const MWWorld::Ptr& ptr, std::string_view groupName) const;
        bool checkScriptedAnimationPlaying(const MWWorld::Ptr& ptr) const;
        void persistAnimationStates() const;
        void clearAnimationQueue(const MWWorld::Ptr& ptr, bool clearScripted);

        void getObjectsInRange(const osg::Vec3f& position, float radius, std::vector<MWWorld::Ptr>& out) const;

        bool isAnyObjectInRange(const osg::Vec3f& position, float radius) const;

        void cleanupSummonedCreature(ESM::RefNum creature) const;

        bool isSummonedCreature(const MWWorld::Ptr& ptr) const;

        /// Returns the list of actors which are siding with the given actor in fights
        /**ie AiFollow or AiEscort is active and the target is the actor **/
        std::vector<MWWorld::Ptr> getActorsSidingWith(const MWWorld::Ptr& actor, bool excludeInfighting = false) const;
        std::vector<MWWorld::Ptr> getActorsFollowing(const MWWorld::Ptr& actor) const;

        /// Recursive version of getActorsFollowing
        void getActorsFollowing(const MWWorld::Ptr& actor, std::set<MWWorld::Ptr>& out) const;
        /// Recursive version of getActorsSidingWith
        void getActorsSidingWith(
            const MWWorld::Ptr& actor, std::set<MWWorld::Ptr>& out, bool excludeInfighting = false) const;

        /// Get the list of AiFollow::mFollowIndex for all actors following this target
        std::vector<int> getActorsFollowingIndices(const MWWorld::Ptr& actor) const;
        std::map<int, MWWorld::Ptr> getActorsFollowingByIndex(const MWWorld::Ptr& actor) const;

        /// Returns the list of actors which are fighting the given actor
        /**ie AiCombat is active and the target is the actor **/
        std::vector<MWWorld::Ptr> getActorsFighting(const MWWorld::Ptr& actor) const;

        /// Unlike getActorsFighting, also returns actors that *would* fight the given actor if they saw him.
        std::vector<MWWorld::Ptr> getEnemiesNearby(const MWWorld::Ptr& actor) const;

        void write(ESM::ESMWriter& writer, Loading::Listener& listener) const;

        void readRecord(ESM::ESMReader& reader, uint32_t type);

        void clear(); // Clear death counter

        bool isCastingSpell(const MWWorld::Ptr& ptr) const;
        bool isReadyToBlock(const MWWorld::Ptr& ptr) const;
        bool isAttackingOrSpell(const MWWorld::Ptr& ptr) const;
        bool isMeleeAttackActive(const MWWorld::Ptr& ptr) const;
        bool isMissileAttackActive(const MWWorld::Ptr& ptr) const;

        int getGreetingTimer(const MWWorld::Ptr& ptr) const;
        float getAngleToPlayer(const MWWorld::Ptr& ptr) const;
        GreetingState getGreetingState(const MWWorld::Ptr& ptr) const;

    private:
        struct PlayerGrab
        {
            MWWorld::Ptr player, attacker;
            osg::Vec3f playerStart, attackerStart;
            float approachYaw = 0.f, turn = 0.f;
            float contact = 0.f, release = 0.f;
            float elapsed = 0.f;
            float stepDistance = 0.f;
            float stepSpeed = 0.f;
            bool holding = false;
            bool counterGrab = false;
            bool forced = false;
        };
        std::optional<PlayerGrab> mPlayerGrab;
        double mNextGrabCheck = 0.;
        bool validGrabActor(const MWWorld::Ptr& ptr) const;
        Actor* findValidGrabActor(const MWWorld::Ptr& ptr);
        void beginPlayerGrabReach(const MWWorld::Ptr& player, const MWWorld::Ptr& npc, CharacterController& ctrl,
            const osg::Vec3f& attackerStart, float yaw, float turn, float contact, float release, double now,
            float speed = 1.f, float stepDistance = 0.f, float stepSpeed = 0.f, bool counterGrab = false,
            bool forced = false, float startPoint = 0.f);
        void updatePlayerGrab(float duration);
        void dropHeldPlayer();
        void finishPlayerGrab(std::optional<osg::Vec3f> launch = std::nullopt);

        struct SwordClinch
        {
            MWWorld::Ptr player, opponent, playerWeapon, opponentWeapon;
            osg::Vec3f direction, forward, playerOrigin, opponentGoal, lastPlayerPosition, lastOpponentPosition;
            osg::Vec3f placeFrom, placeTo;
            float placeYawFrom = 0.f, placeTime = 0.f, placeAge = 0.f;
            bool placing = false;
            uint64_t id = 0;
            int phase = 0; // Pending until outside the melee text-key callback.
            int clicks = 0, requiredClicks = 3, settledFrames = 0;
            float age = 0.f, duration = 1.4333333f, distance = 81.07684f, settledTime = 0.f, entryGrace = 0.f;
            bool resolved = false, waitingRelease = false;
            bool opponentDisarmed = false; // The win itself removed the opponent's weapon.
            ClinchGrind grind;
        };
        std::optional<SwordClinch> mSwordClinch;
        uint64_t mNextSwordClinchId = 0;
        bool mSwordClinchUseHeld = false;
        void updateSwordClinch(float duration, bool paused);
        void finishSwordClinch(std::string_view reason, bool preserveRecovery = false, bool emitEvents = true);
        void resolveSwordClinch(std::string_view result, std::string_view reason);
        bool validSwordClinch(bool geometry, std::string* reason = nullptr) const;
        void publishSwordClinch();

        std::map<ESM::RefId, int> mDeathCount;
        std::list<Actor> mActors;
        std::map<const MWWorld::LiveCellRefBase*, std::list<Actor>::iterator> mIndex;
        struct CollisionCacheEntry
        {
            MWWorld::Ptr mPtr;
            float mMaxSpeed;
            osg::Vec3f mPos;
            float mRotZ;
            osg::Vec3f mHalfExtents;
            Movement* mMovement;
        };
        mutable std::vector<CollisionCacheEntry> mCollisionCache;

        // We should add a delay between summoned creature death and its corpse despawning
        float mTimerDisposeSummonsCorpses = 0.2f;
        unsigned mNextHeadTrackSlot = 0;
        float mTimerUpdateEquippedLight = 0;
        float mTimerUpdateHello = 0;
        float mSneakTimer = 0; // Times update of sneak icon
        float mSneakSkillTimer = 0; // Times sneak skill progress from "avoid notice"

        void updateVisibility(const MWWorld::Ptr& ptr, CharacterController& ctrl,
            MWRender::Animation* cachedAnim = nullptr) const;

        void adjustMagicEffects(const MWWorld::Ptr& creature, float duration) const;

        void updateFatigue(const MWWorld::Ptr& ptr, float duration, bool sprinting, bool attacksPaused = false) const;

        struct AdrenalineArrestCache
        {
            bool mComputed = false;
            bool mHasMultiple = false;
            MWWorld::Ptr mFirstFighter;
        };

        void updateBrutalAdrenalineArrest(
            const MWWorld::Ptr& guard, SidingCache& cachedAllies, AdrenalineArrestCache* arrestCache = nullptr) const;
        void updateCrimePursuit(const MWWorld::Ptr& ptr, float duration, SidingCache& cachedAllies,
            AdrenalineArrestCache* arrestCache = nullptr) const;

        void killDeadActors();

        void purgeSpellEffects(ESM::RefNum creature) const;

        void predictAndAvoidCollisions(float duration) const;

        ESM::RefNum mPushYieldTarget;
        float mPushYieldTime = 0.f;
        osg::Vec3f mPushYieldDir;
        void updatePeacefulYield(float duration);
        void updatePeacefulSqueezePose(float duration) const;

        /** Start combat between two actors
            @Notes: If againstPlayer = true then actor2 should be the Player.
                    If one of the combatants is creature it should be actor1.
        */
        void engageCombat(const MWWorld::Ptr& actor1, const MWWorld::Ptr& actor2, SidingCache& cachedAllies,
            bool againstPlayer) const;
    };

    class SidingCache
    {
        const Actors& mActors;
        const bool mExcludeInfighting;
        std::map<MWWorld::Ptr, std::set<MWWorld::Ptr>> mCache;

    public:
        SidingCache(const Actors& actors, bool excludeInfighting)
            : mActors(actors)
            , mExcludeInfighting(excludeInfighting)
        {
        }

        /// Recursive version of getActorsSidingWith that takes, returns a cached set of allies
        const std::set<MWWorld::Ptr>& getActorsSidingWith(const MWWorld::Ptr& actor);
    };
}

#endif
