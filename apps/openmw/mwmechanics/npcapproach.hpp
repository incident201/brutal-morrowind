#ifndef OPENMW_MWMECHANICS_NPCAPPROACH_H
#define OPENMW_MWMECHANICS_NPCAPPROACH_H

#include "brutalgroupcombat.hpp"

#include <osg/Vec3f>

namespace MWWorld
{
    class Ptr;
}

namespace MWMechanics
{
    struct NpcApproach
    {
        BrutalNpcAction action = BrutalNpcAction::None;
        osg::Vec3f direction, landing;
        float run = 0.f;
        float lift = 0.f;
        float flight = 0.f;
        float drop = 0.f;
        bool launched = false;
        bool planted = false;
        float airTime = 0.f;

        bool active() const { return action != BrutalNpcAction::None; }
        bool jump() const { return action == BrutalNpcAction::AttackJump; }
        static NpcApproach plan(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float retreat,
            float pursuit, float reach, float roll);
        bool launch(const MWWorld::Ptr& actor);
        float travel(float time) const;
    };
}

#endif
