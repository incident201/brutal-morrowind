#include "actor.hpp"

#include <components/esm3/loadmgef.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/soundmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/brutaloptions.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/disease.hpp"
#include "../mwmechanics/meleeocclusion.hpp"
#include "../mwmechanics/magiceffects.hpp"
#include "../mwmechanics/movement.hpp"

#include "../mwphysics/physicssystem.hpp"

#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/inventorystore.hpp"
#include "../mwworld/worldmodel.hpp"

namespace MWClass
{
    Actor::HitResponse Actor::hitResponse(const MWMechanics::CreatureStats& stats, bool melee,
        bool charged, bool weak, bool ignoreStagger)
    {
        const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
        const bool light = melee && !charged;
        const bool allowed = !ignoreStagger && (melee ? stats.mBrutalHitReaction.allows(weak, light, now) : !weak);
        return { now, light, melee && charged, allowed };
    }

    bool Actor::HitResponse::interruptsLeap(const MWWorld::Ptr& ptr, const MWMechanics::CreatureStats& stats) const
    {
        return allowed && charged && stats.mBrutalNpcLeapDrop && !stats.isDead()
            && !MWBase::Environment::get().getWorld()->isOnGround(ptr);
    }

    bool Actor::queueMeleeFall(
        const MWWorld::Ptr& ptr, const MWWorld::Ptr& attacker, MWMechanics::CreatureStats& stats)
    {
        osg::Vec3f direction = ptr.getRefData().getPosition().asVec3() - attacker.getRefData().getPosition().asVec3();
        direction.z() = 0.f;
        if (direction.normalize() <= 1e-3f)
            return false;
        constexpr float push = 225.f; // A combo blow's knockdown push (impact 1.5).
        stats.mBrutalWoundedFall = direction * push + osg::Vec3f(0.f, 0.f, push * .35f);
        stats.mBrutalWoundedFallAttacker = MWWorld::SafePtr(attacker);
        return true;
    }

    void Actor::HitResponse::record(MWMechanics::CreatureStats& stats, float healthDamage, bool weak) const
    {
        if (allowed && light && (stats.getHitRecovery() || stats.getKnockedDown()
                || stats.mBrutalWoundedFall.length2() > 0.f))
            stats.mBrutalHitReaction.mLightReaction = true;
        if (light && healthDamage > 0.f && !weak)
            stats.mBrutalNpcCombat.recordLoss(time, healthDamage);
        if (allowed && charged && stats.getHitRecovery()
            && stats.mBrutalHeavyPressure >= 2 && time - stats.mBrutalLastHeavyPressureAt <= 6.0)
            stats.mBrutalHitReaction.mHeavyReaction = true;
    }

    void Actor::hit(const MWWorld::Ptr& ptr, float attackStrength, float attackWindUp, int type, const MWWorld::Ptr& victim,
        const osg::Vec3f& hitPosition, bool success, int contactPart, bool groundFinisher,
        const MWWorld::Ptr* followThroughWeapon, const MWMechanics::MeleeSweepHitInfo* sweepInfo) const
    {
        if (!followThroughWeapon)
        {
            MWMechanics::BrutalStamina::beginStrike(getCreatureStats(ptr).mBrutalStamina,
                MWMechanics::isBrutalMeleeExhausted(ptr));
            if (!(sweepInfo && sweepInfo->mFromWeaponSweep))
                ++getCreatureStats(ptr).mBrutalMeleeStrokeId;
        }
        MWWorld::InventoryStore& inv = getInventoryStore(ptr);
        MWWorld::ContainerStoreIterator weaponslot = inv.getSlot(getCreatureStats(ptr).mBrutalOffhandStrike
                ? MWWorld::InventoryStore::Slot_CarriedLeft : MWWorld::InventoryStore::Slot_CarriedRight);
        MWWorld::Ptr weapon;
        if (followThroughWeapon)
            weapon = *followThroughWeapon;
        else if (weaponslot != inv.end() && weaponslot->getType() == ESM::Weapon::sRecordId)
            weapon = *weaponslot;

        // One receipt per native melee hit frame, including empty/range/occlusion failures.
        const uint64_t brutalAttackId = MWMechanics::nextCombatAttackId();
        bool brutalPowered = false, brutalBlocked = false, brutalSuccessful = false;
        float brutalMultiplier = 1.f, damage = 0.f;
        std::string brutalToken;
        auto& armed = getCreatureStats(ptr).mPowerStrike;
        // The charge belongs to the right hand; the left dagger's strike neither carries nor clears it.
        const bool offhand = getCreatureStats(ptr).mBrutalOffhandStrike;
        if (!followThroughWeapon && !offhand && !armed.token.empty()
            && (armed.weapon.ptrOrEmpty() != weapon || getCreatureStats(ptr).isDead()))
            armed = {};
        if (!followThroughWeapon && !groundFinisher && !offhand && !getCreatureStats(ptr).mBrutalFastStrike && !armed.token.empty()
            && attackStrength >= armed.minimumStrength)
        {
            brutalPowered = true;
            brutalMultiplier = armed.multiplier;
            brutalToken = armed.token;
            getCreatureStats(ptr).mLastConsumedPowerStrikeToken = brutalToken;
            getCreatureStats(ptr).mBrutalPoweredStrokeId = getCreatureStats(ptr).mBrutalMeleeStrokeId;
            armed = {}; // Consumed even if the charged swing misses, is blocked, or hits cover.
        }
        struct Receipt { std::function<void()> send; ~Receipt() { send(); } } receipt{ [&] {
            if (!brutalToken.empty() && getCreatureStats(ptr).mBrutalPowerCounter.token == brutalToken)
                getCreatureStats(ptr).mBrutalPowerCounter = {};
            MWBase::Environment::get().getLuaManager()->meleeResolved(ptr, victim, weapon, brutalAttackId,
                brutalToken, brutalPowered, brutalSuccessful, brutalBlocked, damage, attackStrength, hitPosition);
        } };
        // The jump already paid its full cost at commitment, even on a miss.
        if (!followThroughWeapon && !(getCreatureStats(ptr).mBrutalNpcLeapDrop
                && Settings::game().mBrutalStamina && Settings::game().mBrutalStaminaCombat))
            MWMechanics::applyFatigueLoss(ptr, weapon, attackStrength);

        if (victim.isEmpty())
        {
            const bool skipFallback = sweepInfo && sweepInfo->mSkipEmptyWorldFallback;
            if (!skipFallback && !groundFinisher && !followThroughWeapon && ptr == MWMechanics::getPlayer()
                && (Settings::game().mBrutalRagdoll || Settings::game().mBrutalDynamicProps))
            {
                MWBase::World* world = MWBase::Environment::get().getWorld();
                const auto [aimOrigin, aimDir] = MWMechanics::getMeleeAim(ptr);
                const float reach = MWMechanics::getMeleeWeaponReach(ptr, weapon) + world->getHalfExtents(ptr).y();
                const bool charged = MWMechanics::isBrutalChargedAttack(ptr, attackStrength);
                const bool weak = MWMechanics::isBrutalWeakMeleeStrike(ptr);
                const bool slashRight = getCreatureStats(ptr).mBrutalSlashRight;
                bool hitRagdoll = false;
                if (Settings::game().mBrutalRagdoll)
                    hitRagdoll = world->applyMeleeRagdollHit(
                        ptr, weapon, type, attackStrength, charged, weak, slashRight, aimOrigin, aimDir, reach);
                if (!hitRagdoll && Settings::game().mBrutalDynamicProps)
                    world->applyMeleePropHit(
                        ptr, weapon, type, attackStrength, charged, weak, slashRight, aimOrigin, aimDir, reach);
            }
            return;
        }
        if (MWMechanics::isPairedHitProtected(victim))
            return;

        const MWWorld::Class& othercls = victim.getClass();
        MWMechanics::CreatureStats& otherstats = othercls.getCreatureStats(victim);
        if (otherstats.isDead()) // Can't hit dead actors
            return;

        const float reach = MWMechanics::getMeleeWeaponReach(ptr, weapon);
        const bool fromSweep = sweepInfo && sweepInfo->mFromWeaponSweep;
        const bool sweepGuard = fromSweep && sweepInfo->mHitGuardSurface;
        // A physical swept weapon intersection proved blade contact, still bounded by a sane reach envelope
        // so animation/projection outliers can never land hits across empty air.
        const float sweepReachCap = reach * (ptr == MWMechanics::getPlayer() ? 1.15f : 1.05f);
        const bool bodyInReach = groundFinisher
            || (fromSweep && !sweepGuard && MWMechanics::isInMeleeReach(ptr, victim, sweepReachCap))
            || MWMechanics::isInMeleeReach(ptr, victim, reach);
        if (!bodyInReach && !sweepGuard && !MWMechanics::hasReachableNpcGuardContact(ptr, victim, reach, hitPosition, contactPart))
            return;

        if (!groundFinisher && !fromSweep && Settings::game().mMeleeContactAlwaysHits
            && !MWBase::Environment::get().getWorld()->getLOS(ptr, victim))
            return;
        // Recheck at the hit frame too: another actor can enter the path after
        // target evaluation, while this strike must keep its selected victim.
        if (!fromSweep && MWMechanics::isNpcMeleeOccluded(ptr, victim, hitPosition))
            return;

        if (ptr == MWMechanics::getPlayer() && !followThroughWeapon)
            MWBase::Environment::get().getWindowManager()->setEnemy(victim);

        if (!success)
        {
            MWBase::Environment::get().getLuaManager()->onHit(ptr, victim, weapon, MWWorld::Ptr(), type, attackStrength, attackWindUp,
                damage, false, hitPosition, false, MWMechanics::DamageSourceType::Melee,
                brutalAttackId, brutalPowered, false, contactPart);
            if (!followThroughWeapon)
                MWMechanics::reduceWeaponCondition(damage, false, weapon, ptr);
            MWMechanics::resistNormalWeapon(victim, ptr, weapon, damage);
            return;
        }

        bool healthdmg;
        if (!weapon.isEmpty())
        {
            const unsigned char* attack = nullptr;
            if (type == ESM::Weapon::AT_Chop)
                attack = weapon.get<ESM::Weapon>()->mBase->mData.mChop.data();
            else if (type == ESM::Weapon::AT_Slash)
                attack = weapon.get<ESM::Weapon>()->mBase->mData.mSlash.data();
            else if (type == ESM::Weapon::AT_Thrust)
                attack = weapon.get<ESM::Weapon>()->mBase->mData.mThrust.data();
            if (attack)
            {
                damage = attack[0] + ((attack[1] - attack[0]) * attackStrength);
            }
            MWMechanics::adjustWeaponDamage(damage, weapon, ptr);
            damage *= brutalMultiplier * getCreatureStats(ptr).mBrutalComboMultiplier;
            if (followThroughWeapon)
                damage *= .5f;
            else
                MWMechanics::reduceWeaponCondition(damage, true, weapon, ptr);
            MWMechanics::resistNormalWeapon(victim, ptr, weapon, damage);
            MWMechanics::applyWerewolfDamageMult(victim, weapon, damage);
            healthdmg = true;
        }
        else
        {
            MWMechanics::getHandToHandDamage(ptr, victim, damage, healthdmg, attackStrength);
        }

        // Snapshot fatigue before this stroke's first guard cost. Follow-through
        // contacts share it, so depleting fatigue cannot weaken half of a sweep.
        if (MWMechanics::isBrutalWeakMeleeStrike(ptr))
            damage *= MWMechanics::BrutalStamina::ExhaustedDamageMultiplier;

        MWMechanics::WeaponGuardContact guard;
        osg::Vec3f contactPos = hitPosition;
        // Resolve any pre-committed in-flight adrenaline counter (or fallback for an
        // unpredicted target) BEFORE guard-contact handling so a countering defender's
        // advancing shield/weapon is never guard-broken or disarmed by the blow it is countering.
        bool brutalPoweredResisted = false;
        bool adrenalineCountered = false;
        MWMechanics::BrutalAdrenalineCounterKind counterKind = MWMechanics::BrutalAdrenalineCounterKind::None;
        if (!groundFinisher && brutalPowered && ptr == MWMechanics::getPlayer()
            && victim != MWMechanics::getPlayer())
        {
            MWMechanics::BrutalAdrenalineCounterOutcome counter = MWMechanics::BrutalAdrenalineCounterOutcome::None;
            auto& attackerStats = getCreatureStats(ptr);
            auto& pending = attackerStats.mBrutalPowerCounter;
            if (!brutalToken.empty() && pending.token == brutalToken && pending.target.ptrOrEmpty() == victim
                && pending.weapon.ptrOrEmpty() == weapon
                && pending.outcome != MWMechanics::CreatureStats::BrutalPowerCounter::Outcome::Unchecked)
            {
                const auto outcome = pending.outcome;
                const auto kind = pending.kind;
                pending = {};
                if (outcome == MWMechanics::CreatureStats::BrutalPowerCounter::Outcome::Countered)
                {
                    if (MWMechanics::isBrutalAdrenalineCounterActive(victim, kind))
                    {
                        counter = MWMechanics::BrutalAdrenalineCounterOutcome::Countered;
                        counterKind = kind;
                    }
                    else
                        counter = MWMechanics::BrutalAdrenalineCounterOutcome::Resisted;
                }
                else if (outcome == MWMechanics::CreatureStats::BrutalPowerCounter::Outcome::Resisted)
                    counter = MWMechanics::BrutalAdrenalineCounterOutcome::Resisted;
            }
            else
            {
                if (!brutalToken.empty() && pending.token == brutalToken)
                    pending = {};
                counter = MWMechanics::tryCounterBrutalAdrenalineMelee(
                    ptr, victim, weapon, hitPosition, false, false, &counterKind);
            }
            adrenalineCountered = counter == MWMechanics::BrutalAdrenalineCounterOutcome::Countered;
            brutalPoweredResisted = counter == MWMechanics::BrutalAdrenalineCounterOutcome::Resisted;
        }

        if (!bodyInReach)
        {
            // The extended blade/shield can receive an impact while its owner
            // remains beyond body reach. Opening that guard cannot damage the
            // distant body or apply on-strike enchantments through the item.
            if (adrenalineCountered)
            {
                MWMechanics::applyBrutalAdrenalineCounterContact(
                    ptr, victim, weapon, contactPos, guard, counterKind);
                brutalBlocked = true;
            }
            else
                brutalBlocked = MWMechanics::blockMeleeAttack(
                    ptr, victim, weapon, damage, attackStrength, hitPosition, contactPart, guard, brutalPowered, sweepInfo);
            damage = 0.f;
            brutalSuccessful = true;
            MWBase::Environment::get().getLuaManager()->onHit(ptr, victim, weapon, MWWorld::Ptr(), type, attackStrength,
                attackWindUp, damage, healthdmg, contactPos, true, MWMechanics::DamageSourceType::Melee,
                brutalAttackId, brutalPowered, brutalBlocked, contactPart, false, nullptr, false, false, false, &guard);
            return;
        }

        MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::Store<ESM::GameSetting>& store = world->getStore().get<ESM::GameSetting>();

        if (ptr == MWMechanics::getPlayer())
        {
            ESM::RefId weapskill = ESM::Skill::HandToHand;
            if (!weapon.isEmpty())
                weapskill = weapon.getClass().getEquipmentSkill(weapon);
            if (!followThroughWeapon)
                skillUsageSucceeded(ptr, weapskill, ESM::Skill::Weapon_SuccessfulHit);

            const MWMechanics::AiSequence& seq = victim.getClass().getCreatureStats(victim).getAiSequence();

            bool unaware
                = !seq.isInCombat() && !MWBase::Environment::get().getMechanicsManager()->awarenessCheck(ptr, victim);
            if (unaware)
            {
                damage *= store.find("fCombatCriticalStrikeMult")->mValue.getFloat();
                MWBase::Environment::get().getWindowManager()->messageBox("#{sTargetCriticalStrike}");
                if (healthdmg)
                {
                    MWBase::Environment::get().getSoundManager()->playSound3D(
                        victim, ESM::RefId::stringRefId("critical damage"), 1.0f, 1.0f);
                }
            }
        }

        if (othercls.getCreatureStats(victim).getKnockedDown())
            damage *= store.find("fCombatKODamageMult")->mValue.getFloat();

        const bool hadWeaponParry = othercls.getCreatureStats(victim).mBrutalParry;
        if (adrenalineCountered)
        {
            MWMechanics::applyBrutalAdrenalineCounterContact(
                ptr, victim, weapon, contactPos, guard, counterKind);
            brutalBlocked = true;
        }
        else
            brutalBlocked = !groundFinisher
                && MWMechanics::blockMeleeAttack(
                    ptr, victim, weapon, damage, attackStrength, hitPosition, contactPart, guard, brutalPowered, sweepInfo);
        if (brutalBlocked)
        {
            damage = 0.f;
            brutalPoweredResisted = false;
        }
        else if (brutalPoweredResisted)
            damage *= 2.5f;

        // Weapon parries and sword clinches deflect blade-to-blade before flesh/armor contact:
        // do not fire on-strike enchantments or elemental shields (vanilla shield blocks still trigger them).
        const bool bladeDeflected = brutalBlocked
            && (adrenalineCountered || hadWeaponParry || othercls.getCreatureStats(victim).mBrutalParry
                || MWMechanics::isPairedHitProtected(victim));

        // Apply "On hit" enchanted weapons
        bool appliedOnStrikeMagic = false;
        if (!followThroughWeapon && !bladeDeflected)
            appliedOnStrikeMagic = MWMechanics::applyOnStrikeEnchantment(ptr, victim, weapon, hitPosition, false, true);

        if (!bladeDeflected)
            MWMechanics::applyElementalShields(ptr, victim);

        if (victim == MWMechanics::getPlayer() && MWBase::Environment::get().getWorld()->getGodModeState())
            damage = 0;

        MWMechanics::diseaseContact(victim, ptr);

        brutalSuccessful = true;
        MWBase::Environment::get().getLuaManager()->onHit(ptr, victim, weapon, MWWorld::Ptr(), type, attackStrength,
            attackWindUp, damage, healthdmg, contactPos, true, MWMechanics::DamageSourceType::Melee, brutalAttackId,
            brutalPowered, brutalBlocked, contactPart, groundFinisher, nullptr,
            MWMechanics::isBrutalChargedAttack(ptr, attackStrength), appliedOnStrikeMagic, false, &guard, nullptr,
            brutalPoweredResisted, sweepInfo);
    }

    void Actor::adjustPosition(const MWWorld::Ptr& ptr, bool force) const
    {
        MWBase::Environment::get().getWorld()->adjustPosition(ptr, force);
    }

    void Actor::insertObject(const MWWorld::Ptr& ptr, const std::string& model, const osg::Quat& rotation,
        MWPhysics::PhysicsSystem& physics) const
    {
        physics.addActor(ptr, VFS::Path::toNormalized(model));
        if (getCreatureStats(ptr).isDead() && getCreatureStats(ptr).isDeathAnimationFinished())
            MWBase::Environment::get().getWorld()->enableActorCollision(ptr, false);
    }

    bool Actor::useAnim() const
    {
        return true;
    }

    osg::Vec3f Actor::getRotationVector(const MWWorld::Ptr& ptr) const
    {
        MWMechanics::Movement& movement = getMovementSettings(ptr);
        osg::Vec3f vec(movement.mRotation[0], movement.mRotation[1], movement.mRotation[2]);
        movement.mRotation[0] = 0.0f;
        movement.mRotation[1] = 0.0f;
        movement.mRotation[2] = 0.0f;
        return vec;
    }

    float Actor::getEncumbrance(const MWWorld::Ptr& ptr) const
    {
        float weight = getContainerStore(ptr).getWeight();
        const MWMechanics::MagicEffects& effects = getCreatureStats(ptr).getMagicEffects();
        weight -= effects.getOrDefault(MWMechanics::EffectKey(ESM::MagicEffect::Feather)).getMagnitude();
        if (ptr != MWMechanics::getPlayer() || !MWBase::Environment::get().getWorld()->getGodModeState())
            weight += effects.getOrDefault(MWMechanics::EffectKey(ESM::MagicEffect::Burden)).getMagnitude();
        return (weight < 0) ? 0.0f : weight;
    }

    bool Actor::allowTelekinesis(const MWWorld::ConstPtr& ptr) const
    {
        return false;
    }

    bool Actor::isActor() const
    {
        return true;
    }

    float Actor::getCurrentSpeed(const MWWorld::Ptr& ptr) const
    {
        const MWMechanics::Movement& movementSettings = ptr.getClass().getMovementSettings(ptr);
        const bool kineticPlayer = movementSettings.mIsStrafing && ptr == MWMechanics::getPlayer()
            && MWMechanics::brutalKineticPlayerMovement();
        return movementSettings.getSpeed(getMaxSpeed(ptr), kineticPlayer);
    }

    bool Actor::consume(const MWWorld::Ptr& consumable, const MWWorld::Ptr& actor) const
    {
        MWMechanics::CastSpell cast(actor, actor);
        const ESM::RefId& recordId = consumable.getCellRef().getRefId();
        MWBase::Environment::get().getWorldModel()->registerPtr(consumable);
        MWBase::Environment::get().getLuaManager()->itemConsumed(consumable, actor);
        actor.getClass().getContainerStore(actor).remove(consumable, 1);
        if (cast.cast(recordId))
        {
            MWBase::Environment::get().getWorld()->breakInvisibility(actor);
            return true;
        }
        return false;
    }
}
