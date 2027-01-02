#include "actorutil.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/player.hpp"

#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/magiceffects.hpp"

#include <components/esm3/loadmgef.hpp>

namespace MWMechanics
{
    MWWorld::Ptr getPlayer()
    {
        return MWBase::Environment::get().getWorld()->getPlayerPtr();
    }

    bool isPlayerInCombat()
    {
        return MWBase::Environment::get().getWorld()->getPlayer().isInCombat();
    }

    bool canActorMoveByZAxis(const MWWorld::Ptr& actor)
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        return (actor.getClass().canSwim(actor) && world->isSwimming(actor)) || world->isFlying(actor);
    }

    bool hasWaterWalking(const MWWorld::Ptr& actor)
    {
        const MWMechanics::MagicEffects& effects = actor.getClass().getCreatureStats(actor).getMagicEffects();
        return effects.getOrDefault(ESM::MagicEffect::WaterWalking).getMagnitude() > 0;
    }

    bool isTargetMagicallyHidden(const MWWorld::Ptr& actor)
    {
        const MagicEffects& magicEffects = actor.getClass().getCreatureStats(actor).getMagicEffects();
        return (magicEffects.getOrDefault(ESM::MagicEffect::Invisibility).getMagnitude() > 0)
            || (magicEffects.getOrDefault(ESM::MagicEffect::Chameleon).getMagnitude() >= 75);
    }

    bool isTargetUnawareOfAttacker(
        const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, bool fromRearCone, bool assumeMagicallyHidden)
    {
        if (attacker.isEmpty() || victim.isEmpty() || !attacker.getClass().isActor() || !victim.getClass().isActor())
            return false;
        if (assumeMagicallyHidden)
            return true;
        auto world = MWBase::Environment::get().getWorld();
        auto mech = MWBase::Environment::get().getMechanicsManager();
        const auto& victimStats = victim.getClass().getCreatureStats(victim);
        const auto& seq = victimStats.getAiSequence();
        const bool hostileToAttacker = seq.isInCombat(attacker) || seq.isInPursuit();

        // Out of combat with attacker (either idle or fighting someone else):
        // when the caller already enforces a rear cone (backstab), allow low-Sneak approaches
        // behind an unalerted/distracted target's back; otherwise check full awareness.
        if (!hostileToAttacker)
        {
            if (fromRearCone)
                return true;
            return !(world->getLOS(victim, attacker) && mech->awarenessCheck(attacker, victim, true));
        }

        // Fighting/pursuing the attacker directly: must not currently be detected, and must be
        // magically hidden or sneaking out of sight for at least 2 seconds (prevents circle-strafe cheese).
        if (world->getLOS(victim, attacker) && mech->awarenessCheck(attacker, victim, true))
            return false;
        if (isTargetMagicallyHidden(attacker))
            return true;
        const auto& attackerEffects = attacker.getClass().getCreatureStats(attacker).getMagicEffects();
        const bool partialChameleon
            = attackerEffects.getOrDefault(ESM::MagicEffect::Chameleon).getMagnitude() >= 50.f;
        if (!mech->isSneaking(attacker) && !partialChameleon)
            return false;
        const double now = world->getTimeManager()->getSimulationTime();
        return (now - victimStats.mBrutalLastSawPlayerAt) >= 2.0;
    }
}
