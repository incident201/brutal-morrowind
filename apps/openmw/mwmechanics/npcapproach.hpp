#ifndef OPENMW_MWMECHANICS_NPCAPPROACH_H
#define OPENMW_MWMECHANICS_NPCAPPROACH_H

#include "brutalgroupcombat.hpp"

#include <osg/Vec3f>

namespace ESM
{
    struct Weapon;
}

namespace MWWorld
{
    class Ptr;
}

namespace MWMechanics
{
    struct NpcApproach
    {
        enum class Leap
        {
            Situational,
            OpenGround,
            Forced,
        };

        static constexpr float MinDistance = 116.f;
        static constexpr float MinOpenLeapDistance = 120.f;
        static constexpr float MaxDistance = 420.f;
        // Morrowind's vanilla gravity (627 u/s^2) makes horizontal NPC leap arcs
        // float in slow motion for ~1s. Use snappier athletic gravity during leaps.
        static constexpr float GravityMultiplier = 1.85f;

        BrutalNpcAction action = BrutalNpcAction::None;
        osg::Vec3f direction, landing;
        float run = 0.f;
        float lift = 0.f;
        float flight = 0.f;
        float drop = 0.f;
        float targetReach = 100.f;
        bool openGround = false;
        bool launched = false;
        bool planted = false;
        float airTime = 0.f;

        bool active() const { return action != BrutalNpcAction::None; }
        bool jump() const { return action == BrutalNpcAction::AttackJump; }
        static bool canOpenGroundLeap(
            bool isNpc, int level, float weaponSkill, float agility, float acrobatics);
        static bool canOpenGroundLeap(const MWWorld::Ptr& actor, const ESM::Weapon& weapon);
        static NpcApproach plan(const MWWorld::Ptr& actor, const MWWorld::Ptr& target, float retreat,
            bool chasing, float reach, float roll, Leap leap = Leap::Situational);
        bool launch(const MWWorld::Ptr& actor, const MWWorld::Ptr& target);
        float travel(float time) const;
    };
}

#endif
