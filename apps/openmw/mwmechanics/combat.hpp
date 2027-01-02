#ifndef OPENMW_MECHANICS_COMBAT_H
#define OPENMW_MECHANICS_COMBAT_H

#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <osg/Vec3f>

#include <components/esm/refid.hpp>

#include "../mwworld/ptr.hpp"

namespace MWRender
{
    struct ProjectileContact;
}

namespace MWMechanics
{
    inline constexpr float sNpcGuardContactMargin = 4.f;
    // Above this height over the feet the NPC reaches instead of crouching.
    inline constexpr float sBrutalPickupTableHeight = 25.f;
    inline constexpr bool canReachBrutalPickupHeight(float height)
    {
        return height > -80.f && height < 105.f;
    }

    inline constexpr float sBrutalLethalMagicWindow = 3.f;

    struct BrutalLethalMagicResult
    {
        bool mKilled = false;
        float mDamageDealt = 0.f;
        bool mExplosiveElement = false;
        bool mPoisonOnly = false;
    };

    bool canCompressLethalMagic(const MWWorld::Ptr& target);
    bool isHealthDamageMagicEffect(ESM::RefId effectId);
    bool isAppliedLethalMagicEffect(std::int32_t flags);
    bool shouldScaleLethalMagicDamage(ESM::RefId effectId, bool affectsBaseValues);
    void attributeLethalMagicKill(
        const MWWorld::Ptr& victim, const MWWorld::Ptr& fallbackAttacker, bool exactAttacker = false);
    BrutalLethalMagicResult compressLethalMagicDamage(const MWWorld::Ptr& target,
        float windowSeconds = sBrutalLethalMagicWindow, const MWWorld::Ptr& fallbackAttacker = MWWorld::Ptr());
    bool isChargedMeleeAttackLethal(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim,
        const MWWorld::Ptr& weapon, int attackType, float magicWindowSeconds = sBrutalLethalMagicWindow);
    void startMagicLethalRagdoll(const MWWorld::Ptr& target, const osg::Vec3f& velocity, const osg::Vec3f& hitPoint);

    // NPC melee tactics and poses also apply to suitably equipped humanoid creatures.
    bool usesNpcMelee(const MWWorld::Ptr& actor);
    std::uint64_t nextCombatAttackId();
    std::uint64_t getLastCombatAttackId();
    void restoreCombatAttackId(std::uint64_t id);
    void resetCombatAttackId();
    bool supportsRangedFinisher(ESM::RefId weaponType);

    struct MeleeSweepHitInfo;

    // Supply the waist center only when the same swing can also bisect the target.
    unsigned wristContact(const MWWorld::Ptr& target, const osg::Vec3f& origin, const osg::Vec3f& aim, int type,
        const osg::Vec3f* contact = nullptr, float reach = 0.f, bool competingCut = false,
        const osg::Vec3f* waistCenter = nullptr, const MeleeSweepHitInfo* sweepInfo = nullptr);
    bool startWristWound(const MWWorld::Ptr& target, bool powered, unsigned handMask = 0u);
    bool isPairedHitProtected(const MWWorld::Ptr& actor);
    bool isBrutalMeleeExhausted(const MWWorld::Ptr& actor);
    bool rollExhaustedPlayerGuardBreakerKnockdown(const MWWorld::Ptr& target);
    bool isBrutalWeakMeleeStrike(const MWWorld::Ptr& actor);
    void recordBrutalNpcHealthLoss(const MWWorld::Ptr& actor, float previousHealth);

    bool applyOnStrikeEnchantment(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, const MWWorld::Ptr& object,
        const osg::Vec3f& hitPosition, const bool fromProjectile = false, const bool deferLethalForHitAction = false);

    /// @return can we block the attack?
    // Dark Messiah sword parry outcomes (CreatureStats::mBrutalParryResult).
    enum BrutalParryResult
    {
        BrutalParry_None = 0,
        BrutalParry_Parried = 1, // Parry_Parry_Sword: the blow is deflected
        BrutalParry_Broken = 2, // Parry_Break_Sword: the guard is knocked open
        BrutalParry_Timed = 3, // our timed parry: deflected and the attacker recoils
    };

    // A parrying weapon can break or be disarmed before Lua receives the hit.
    // Preserve its record and the actual guard surface separately from the
    // body hit used by damage, enchantments and follow-through.
    struct WeaponGuardContact
    {
        ESM::RefId mWeapon;
        osg::Vec3f mPoint;
        std::string mTexture;
        bool mDisarmed = false;
    };

    struct BrutalAdrenalineDisarmParams
    {
        float mAttackerSkill = 50.f;
        float mDefenderSkill = 50.f;
        float mAttackerStrength = 50.f;
        float mDefenderStrength = 50.f;
        float mDefenderFatigueRatio = 1.f;
        float mDefenderHealthRatio = 1.f;
        bool mShield = false;
        bool mActiveGuard = true;
        bool mAttackerTwoHanded = false;
        bool mAttackerLightWeapon = false;
        bool mDefenderTwoHanded = false;
    };

    struct MeleeSweepHitInfo
    {
        bool mFromWeaponSweep = false;
        bool mHitGuardSurface = false;
        bool mSkipEmptyWorldFallback = false;
        bool mHasSweepSegment = false;
        osg::Vec3f mSweepFrom;
        osg::Vec3f mSweepTo;
        osg::Vec3f mSweepDirection;
        osg::Vec3f mContactNormal;
        ESM::RefId mGuardWeapon;
        std::string mGuardTexture;
    };

    bool blockMeleeAttack(const MWWorld::Ptr& attacker, const MWWorld::Ptr& blocker, const MWWorld::Ptr& weapon,
        float damage, float attackStrength, const osg::Vec3f& hitPosition, int contactPart,
        WeaponGuardContact& guard, bool brutalPowered = false, const MeleeSweepHitInfo* sweepInfo = nullptr);

    /// Unified shield-material classifier (excludes nonmetal families before checking metal keywords).
    bool isMetalShieldName(std::string_view id, std::string_view model);
    bool isMetalShield(const MWWorld::ConstPtr& shield);

    bool isWeaknessMagicEffect(ESM::RefId effectId);
    float computeBrutalAdrenalineExecThreshold(float strongEnemyTier);
    float computeBrutalAdrenalineCounterHpFactor(float hpFrac);
    float computeBrutalAdrenalineDisarmChance(const BrutalAdrenalineDisarmParams& params);
    float getBrutalStrongEnemyTier(const MWWorld::Ptr& target, const MWWorld::Ptr& attacker);
    bool isBrutalAdrenalineExecutionResisted(const MWWorld::Ptr& target, const MWWorld::Ptr& attacker);
    float getBrutalAdrenalineCounterChance(const MWWorld::Ptr& target, const MWWorld::Ptr& attacker);
    void beginBrutalAdrenalineClash(const MWWorld::Ptr& player, const MWWorld::Ptr& target);
    void endBrutalAdrenalineClash(const MWWorld::Ptr& player, std::string_view reason);
    bool shouldBeginBrutalAdrenalineReleaseCounter(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim);
    bool executeBrutalAdrenalineReleaseCounter(
        const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, float playerTimeToHit = 0.22f);
    bool tryBeginBrutalAdrenalineReleaseCounter(
        const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, float playerTimeToHit = 0.22f);
    void interruptPlayerAdrenalineStrike(const MWWorld::Ptr& player, const MWWorld::Ptr& defender, float penalty = 20.f);
    enum class BrutalRangedCounter
    {
        None,
        ShieldGuard,
        Dodge
    };
    bool shouldCounterBrutalAdrenalineDaggerThrow(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim);
    BrutalRangedCounter tryCounterBrutalAdrenalineDaggerThrow(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim,
        const osg::Vec3f& projectilePos, const osg::Vec3f& projectileDir);
    bool tryCounterBrutalAdrenalineRanged(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim,
        const osg::Vec3f& projectilePos, const osg::Vec3f& projectileDir);

    enum class GuardImpact { Shield, Kick, Haft, OpeningKick, Shove, Shoulder };
    void applyBrutalNpcGuardBreakerHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& target, GuardImpact impact,
        const osg::Vec3f& pushDirection, bool adrenalineCounter = false);
    // Strong NPC visual defences against ordinary player kicks (never bypasses super-kick or rear/broken-guard kicks).
    bool tryBlockPlayerKickWithShield(const MWWorld::Ptr& player, const MWWorld::Ptr& target,
        const osg::Vec3f& direction, const osg::Vec3f& contactPos);
    bool tryBraceCounterAgainstPlayerKick(const MWWorld::Ptr& player, const MWWorld::Ptr& target,
        const osg::Vec3f& direction, const osg::Vec3f& contactPos);

    /// @return does normal weapon resistance and weakness apply to the weapon?
    bool isNormalWeapon(const MWWorld::Ptr& weapon);

    void resistNormalWeapon(
        const MWWorld::Ptr& actor, const MWWorld::Ptr& attacker, const MWWorld::Ptr& weapon, float& damage);

    void applyWerewolfDamageMult(const MWWorld::Ptr& actor, const MWWorld::Ptr& weapon, float& damage);

    /// @note for a thrown weapon, \a weapon == \a projectile, for bows/crossbows, \a projectile is the arrow/bolt
    /// @note \a victim may be empty (e.g. for a hit on terrain), a non-actor (environment objects) or an actor
    /// What became of an arrow, bolt or thrown weapon that reached an actor.
    enum class ProjectileOutcome
    {
        NoActor, ///< Hit no actor: the world, an object or nothing.
        Missed, ///< Reached an actor but did not hurt it (a failed hit roll).
        Body, ///< Hurt the actor.
        Shield, ///< Stopped by a raised wooden, chitin or other soft shield.
        MetalShield, ///< Stopped by a raised metal shield.
        Parried, ///< Turned by a raised weapon.
    };

    /// With \a flight (the missile's path through the victim, from and to), a raised shield stops it only
    /// when that path actually crosses the shield.
    ProjectileOutcome projectileHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, MWWorld::Ptr weapon,
        const MWWorld::Ptr& projectile, const osg::Vec3f& hitPosition, float attackStrength, float attackWindUp,
        const std::pair<osg::Vec3f, osg::Vec3f>* flight = nullptr, std::uint64_t attackId = 0, bool finisherHit = false,
        const MWRender::ProjectileContact* contact = nullptr, bool shieldHit = false, float kineticEnergyScale = 1.f,
        bool finisherResisted = false, bool counterAlreadyChecked = false, int stealthInitiation = 0);
    bool canInterceptProjectileWithShield(const MWWorld::Ptr& blocker);

    /// Brutal physical missiles: falling arcs, contact hits, sticking and glancing.
    bool physicalProjectiles();
    bool isMissileItem(const MWWorld::Ptr& item);
    /// Launch speed of an arrow or bolt (thrown == false) or a thrown weapon at the given draw strength.
    float getProjectileLaunchSpeed(bool thrown, float attackStrength, bool playerBow = false);
    /// Downward acceleration of arrows, bolts and thrown weapons, in units per second squared.
    float getProjectileGravity();

    /// Get the chance (in percent) for \a attacker to successfully hit \a victim with a given weapon skill value
    float getHitChance(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, int skillValue);

    /// Applies damage to attacker based on the victim's elemental shields.
    void applyElementalShields(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim);

    /// @param damage Unmitigated weapon damage of the attack
    /// @param hit Was the attack successful?
    /// @param weapon The weapon used.
    /// @note if the weapon is unequipped as result of condition damage, a new Ptr will be assigned to \a weapon.
    void reduceWeaponCondition(float damage, bool hit, MWWorld::Ptr& weapon, const MWWorld::Ptr& attacker);

    /// Adjust weapon damage based on its condition. A used weapon will be less effective.
    void adjustWeaponDamage(float& damage, const MWWorld::Ptr& weapon, const MWWorld::Ptr& attacker);

    void getHandToHandDamage(
        const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, float& damage, bool& healthdmg, float attackStrength);

    /// Apply the fatigue loss incurred by attacking with the given weapon (weapon may be empty = hand-to-hand)
    void applyFatigueLoss(
        const MWWorld::Ptr& attacker, const MWWorld::Ptr& weapon, float attackStrength, bool melee = true);

    int getFightTerm(const MWWorld::Ptr& actor, const MWWorld::Ptr& target);
    float getFightDispositionBias(float disposition);
    float getFightDistanceBias(const MWWorld::Ptr& actor1, const MWWorld::Ptr& actor2);
    float getAggroDistance(const MWWorld::Ptr& actor, const osg::Vec3f& lhs, const osg::Vec3f& rhs);
    bool isAggressionCapable(const MWWorld::Ptr& actor);
    bool isAggressive(const MWWorld::Ptr& actor, const MWWorld::Ptr& target);

    // Cursed distance calculation used for combat proximity and hit checks in Morrowind
    float getDistanceToBounds(const MWWorld::Ptr& actor, const MWWorld::Ptr& target);

    float getMeleeWeaponReach(const MWWorld::Ptr& actor, const MWWorld::Ptr& weapon);

    bool isInMeleeReach(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, const float reach);
    bool isSweepContactInMeleeReach(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, const float reach);

    // Current gameplay eye and actor-directed aim, independent of observer cameras.
    std::pair<osg::Vec3f, osg::Vec3f> getMeleeAim(const MWWorld::Ptr& actor);

    osg::Vec3f getMeleeTorsoPosition(const MWWorld::Ptr& actor);

    // Vanilla targeting keeps its selected victim and accuracy roll. At the hit
    // key, only refresh physical guard contact and intervening actor cover.
    void refreshMeleeGuardContact(const MWWorld::Ptr& actor, MWWorld::Ptr& victim,
        osg::Vec3f& hitPosition, int& contactPart);

    // A protruding guard item can be reached before its owner's body. This does
    // not extend the distance at which the owner can receive body damage.
    bool hasReachableNpcGuardContact(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float reach,
        const osg::Vec3f& hitPosition, int contactPart);

    // Directed surface contact for the player; AI retains its selected combat target.
    // A player melee swing ("slash", "chop", "thrust" or "any") sweeps a fan of rays
    // along its stroke; an empty swing keeps the single aimed ray.
    std::pair<MWWorld::Ptr, osg::Vec3f> getHitContact(const MWWorld::Ptr& actor, float reach, int* contactPart = nullptr,
        std::string_view swing = {});

    bool friendlyHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& target, bool complain);
}

#endif
