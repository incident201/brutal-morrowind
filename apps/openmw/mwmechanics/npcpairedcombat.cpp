#include "npcpairedcombat.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include <components/misc/rng.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwrender/animation.hpp"
#include "../mwworld/class.hpp"

namespace MWMechanics::NpcPairedCombat
{
    std::string_view family(const ESM::RefId& type)
    {
        if (type == ESM::WeaponType::LongBladeTwoHand)
            return "claymore";
        if (type == ESM::WeaponType::AxeTwoHand)
            return "axe";
        if (type == ESM::WeaponType::BluntTwoClose)
            return "hammer";
        if (type == ESM::WeaponType::SpearTwoWide)
            return "spear";
        if (type == ESM::WeaponType::BluntTwoWide)
            return "staff";
        return {};
    }

    float reach(const MWWorld::Ptr& actor, const MWRender::Animation& animation, std::string_view stroke)
    {
        float length = animation.getNpcWeaponTip();
        if (length <= 0.f || !animation.getWeaponsShown() || !animation.hasNpcPairedGroup("brutal_npc_weapon_check"))
            return 0.f;

        // Forward displacement of Weapon Bone at the baked contacts. A
        // polearm slides through the front hand on a thrust. On a reverse
        // staff strike measure the end behind the grip, including its ferrule.
        const auto set = animation.getNpcPairedFamily();
        const bool point = stroke.empty() || stroke == "thrust";
        float extension = point && set == "spear" ? 63.f : point && set == "staff" ? 54.f : 45.f;
        if (set == "staff" && !stroke.empty() && animation.getNpcWeaponButt() > 0.f)
        {
            constexpr std::string_view combo = "brutal_npc_attack_fast";
            if (animation.isPlaying("brutal_npc_dodgestrike_left")
                || (animation.isPlaying(combo)
                    && animation.getCurrentTime(combo) >= animation.getTextKeyTime(combo, "swing2")))
            {
                extension = 41.f;
                length = animation.getNpcWeaponButt();
            }
        }
        const float factor = actor.getCellRef().getScale();
        osg::Vec3f scale(factor, factor, factor);
        actor.getClass().adjustScale(actor, scale, true);
        const float radius = MWBase::Environment::get().getWorld()->getHalfExtents(actor).y();
        const float gap = (length + extension) * scale.x() - radius;
        // Allow for the final lean, a moving target and frame sampling.
        // Never increase the reach allowed by the weapon record.
        return stroke.empty() ? std::clamp(gap, 52.f, 250.f) : std::max(gap + 12.f, 0.f);
    }

    bool hasSwingRoom(const MWWorld::Ptr& actor)
    {
        // Only probe at a decision, never on every animation update. Check solid
        // architecture and doors at shoulder swing height, and allow ordinary
        // outdoor hillsides so sloped terrain does not lock out wide 2H swings.
        const auto world = MWBase::Environment::get().getWorld();
        const auto& pos = actor.getRefData().getPosition();
        const float h = world->getHalfExtents(actor).z();
        const osg::Vec3f forward(std::sin(pos.rot[2]), std::cos(pos.rot[2]), 0.f);
        const osg::Vec3f right(forward.y(), -forward.x(), 0.f);
        const auto origin = pos.asVec3() + osg::Z_AXIS * (h * 1.48f) + forward * 12.f;
        const auto* rays = world->getRayCasting();
        constexpr int wallMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR;
        const float wallSpan = std::clamp(h * 1.02f, 52.f, 74.f);
        const float terrainSpan = std::clamp(h * 0.72f, 40.f, 54.f);
        for (float side : { -1.f, 1.f })
        {
            if (rays->castSphere(origin, origin + right * (wallSpan * side), 7.f, wallMask).mHit)
                return false;
            // Only reject terrain when a steep bank/cliff rises right beside the shoulders.
            const auto slopeEnd = origin + right * (terrainSpan * side) + osg::Z_AXIS * 24.f;
            if (rays->castSphere(origin, slopeEnd, 6.f, MWPhysics::Layers::HEIGHTMAP).mHit)
                return false;
        }
        return true;
    }

    std::string_view chooseStroke(
        const MWWorld::Ptr& actor, const ESM::Weapon& weapon, int previous, std::string_view preferred)
    {
        // Damage, not a localised item name, distinguishes an edged halberd
        // from a point-only spear. Never promote a token one-damage thrust
        // on a hammer to the same weight as a real attack.
        const auto& data = weapon.mData;
        const auto power = [](const auto& range) { return .5f * (range[0] + range[1]); };
        const bool spear = data.mType == ESM::WeaponType::SpearTwoWide;
        const bool heavy = data.mType == ESM::WeaponType::AxeTwoHand || data.mType == ESM::WeaponType::BluntTwoClose;
        const bool room = hasSwingRoom(actor);
        std::array<float, 3> weights{ power(data.mChop), power(data.mSlash), power(data.mThrust) };
        if (spear)
        {
            weights[0] *= weights[0] >= weights[2] * .55f ? .95f : .32f;
            weights[1] *= .40f;
            weights[2] *= 1.65f;
        }
        else if (heavy)
        {
            weights[0] *= 1.5f;
            weights[2] *= .35f;
        }
        else if (data.mType == ESM::WeaponType::LongBladeTwoHand)
            weights[1] *= 1.32f;
        if (!room && (weights[0] > 0.f || weights[2] > 0.f))
            weights[1] = 0.f;
        constexpr std::array<std::string_view, 3> kinds{ "chop", "slash", "thrust" };
        float total = 0.f;
        for (std::size_t i = 0; i < kinds.size(); ++i)
        {
            if (preferred == kinds[i])
                weights[i] *= 1.65f;
            if (previous == static_cast<int>(i))
                weights[i] *= spear ? .55f : .22f;
            total += weights[i];
        }
        auto& rng = MWBase::Environment::get().getWorld()->getPrng();
        float roll = Misc::Rng::rollProbability(rng) * total;
        for (std::size_t i = 0; i < kinds.size(); ++i)
        {
            roll -= weights[i];
            if (roll < 0.f)
                return kinds[i];
        }
        return spear ? "thrust" : "chop";
    }
}
