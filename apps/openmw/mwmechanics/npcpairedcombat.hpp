#ifndef OPENMW_MWMECHANICS_NPCPAIREDCOMBAT_H
#define OPENMW_MWMECHANICS_NPCPAIREDCOMBAT_H

#include <string_view>

#include <components/esm3/loadweap.hpp>
#include "../mwworld/ptr.hpp"

namespace MWRender
{
    class Animation;
}

namespace MWMechanics::NpcPairedCombat
{
    std::string_view family(const ESM::RefId& type);
    bool hasSwingRoom(const MWWorld::Ptr& actor);
    // Empty stroke asks for a starting distance. A hit key asks for a
    // contact limit. Both measure the gap between actor bounds.
    float reach(const MWWorld::Ptr& actor, const MWRender::Animation& animation, std::string_view stroke = {});
    std::string_view chooseStroke(const MWWorld::Ptr& actor, const ESM::Weapon& weapon, int previous,
        std::string_view preferred = {});
}

#endif
