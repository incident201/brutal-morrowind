#include "pickpocket.hpp"

#include <algorithm>
#include <components/esm3/loadmgef.hpp>
#include <components/misc/rng.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include "../mwworld/class.hpp"
#include "../mwworld/esmstore.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"

#include "npcstats.hpp"

namespace MWMechanics
{

    Pickpocket::Pickpocket(const MWWorld::Ptr& thief, const MWWorld::Ptr& victim)
        : mThief(thief)
        , mVictim(victim)
    {
    }

    float Pickpocket::getChanceModifier(const MWWorld::Ptr& ptr, float add)
    {
        NpcStats& stats = ptr.getClass().getNpcStats(ptr);
        float agility = stats.getAttribute(ESM::Attribute::Agility).getModified();
        float luck = stats.getAttribute(ESM::Attribute::Luck).getModified();
        float sneak = static_cast<float>(ptr.getClass().getSkill(ptr, ESM::Skill::Sneak));
        return (add + 0.2f * agility + 0.1f * luck + sneak) * stats.getFatigueTerm();
    }

    bool Pickpocket::getDetected(float valueTerm)
    {
        float x = getChanceModifier(mThief);
        float y = getChanceModifier(mVictim, valueTerm);

        // Respect victim facing direction and thief's Chameleon/Invisibility magic.
        const auto& thiefEffects = mThief.getClass().getCreatureStats(mThief).getMagicEffects();
        const float chameleon = thiefEffects.getOrDefault(ESM::MagicEffect::Chameleon).getMagnitude();
        const float invisibility = thiefEffects.getOrDefault(ESM::MagicEffect::Invisibility).getMagnitude();
        if (mVictim.getRefData().getBaseNode())
        {
            osg::Vec3f toThief = mThief.getRefData().getPosition().asVec3()
                - mVictim.getRefData().getPosition().asVec3();
            toThief.z() = 0.f;
            osg::Vec3f victimFwd = mVictim.getRefData().getBaseNode()->getAttitude() * osg::Vec3f(0, 1, 0);
            victimFwd.z() = 0.f;
            if (toThief.normalize() > 1e-3f && victimFwd.normalize() > 1e-3f && (victimFwd * toThief) <= 0.f)
                y *= 0.75f;
        }

        float t = 2 * x - y + 0.5f * chameleon + (invisibility > 0.f ? 50.f : 0.f);

        float pcSneak = static_cast<float>(mThief.getClass().getSkill(mThief, ESM::Skill::Sneak));
        int iPickMinChance = MWBase::Environment::get()
                                 .getESMStore()
                                 ->get<ESM::GameSetting>()
                                 .find("iPickMinChance")
                                 ->mValue.getInteger();
        int iPickMaxChance = MWBase::Environment::get()
                                 .getESMStore()
                                 ->get<ESM::GameSetting>()
                                 .find("iPickMaxChance")
                                 ->mValue.getInteger();

        auto& prng = MWBase::Environment::get().getWorld()->getPrng();
        int roll = Misc::Rng::roll0to99(prng);
        const float minChance = iPickMinChance > 0 ? (pcSneak / iPickMinChance) : 0.f;
        if (iPickMinChance > 0 && t < minChance)
        {
            return (roll > int(minChance));
        }
        else
        {
            const float maxChance = (chameleon >= 100.f || invisibility > 0.f)
                ? std::max(static_cast<float>(iPickMaxChance), 95.f)
                : static_cast<float>(iPickMaxChance);
            t = std::min(maxChance, t);
            return (roll > int(t));
        }
    }

    bool Pickpocket::pick(const MWWorld::Ptr& item, int count)
    {
        float stackValue = static_cast<float>(item.getClass().getValue(item) * count);
        float fPickPocketMod = MWBase::Environment::get()
                                   .getESMStore()
                                   ->get<ESM::GameSetting>()
                                   .find("fPickPocketMod")
                                   ->mValue.getFloat();
        float valueTerm = 10 * fPickPocketMod * stackValue;

        return getDetected(valueTerm);
    }

    bool Pickpocket::finish()
    {
        return getDetected(0.f);
    }

}
