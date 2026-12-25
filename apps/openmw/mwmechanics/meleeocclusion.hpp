#ifndef OPENMW_MWMECHANICS_MELEEOCCLUSION_H
#define OPENMW_MWMECHANICS_MELEEOCCLUSION_H

#include <algorithm>
#include <cmath>
#include <span>
#include <vector>

#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwworld/class.hpp"

#include "actorutil.hpp"
#include "combat.hpp"
#include "creaturestats.hpp"

namespace MWMechanics
{
    // A bystander intercepts an NPC attack without becoming a damage target.
    // Other opponents can share an armed stroke if their meshes also intersect it.
    inline bool isNpcMeleeOccluded(const MWWorld::Ptr& attacker, const MWWorld::Ptr& target, const osg::Vec3f& contact,
        std::span<const MWWorld::Ptr> sweepTargets, std::vector<MWWorld::ConstPtr>& ignoreScratch)
    {
        if ((!Settings::game().mBrutalMeleeGeometry && !Settings::game().mDarkMessiahNpcCombat)
            || attacker == getPlayer() || target.isEmpty())
            return false;

        const osg::Vec3f origin = getMeleeAim(attacker).first;
        const osg::Vec3f endpoint = Settings::game().mBrutalMeleeGeometry ? contact : getMeleeTorsoPosition(target);
        const float rayLen2 = (endpoint - origin).length2();
        if (rayLen2 < 1e-6f)
            return false;
        const float rayLen = std::sqrt(rayLen2);
        const auto* rays = MWBase::Environment::get().getWorld()->getRayCasting();
        ignoreScratch.clear();
        ignoreScratch.push_back(attacker);
        ignoreScratch.push_back(target);
        constexpr int maxRecasts = 16;
        for (int iteration = 0; iteration < maxRecasts; ++iteration)
        {
            // Actor-only geometry supplements the existing rendered contact and
            // world-cover checks; the target's shield may extend outside its hull.
            const auto hit = rays->castRay(origin, endpoint, ignoreScratch, {}, MWPhysics::Layers::ACTOR);
            if (!hit.mHit || (hit.mHitPos - origin).length() + .05f >= rayLen)
                return false;
            if (hit.mHitObject.isEmpty() || !hit.mHitObject.getClass().isActor())
                return true;
            if (!hit.mHitObject.getClass().getCreatureStats(hit.mHitObject).isDead()
                && std::find(sweepTargets.begin(), sweepTargets.end(), hit.mHitObject) == sweepTargets.end())
                return true;

            // Skip an eligible opponent or a dead actor whose hull is being retired.
            if (std::find(ignoreScratch.begin(), ignoreScratch.end(), hit.mHitObject) != ignoreScratch.end())
                return true;
            ignoreScratch.push_back(hit.mHitObject);
        }
        return true;
    }

    inline bool isNpcMeleeOccluded(const MWWorld::Ptr& attacker, const MWWorld::Ptr& target, const osg::Vec3f& contact,
        std::span<const MWWorld::Ptr> sweepTargets = {})
    {
        std::vector<MWWorld::ConstPtr> ignore;
        return isNpcMeleeOccluded(attacker, target, contact, sweepTargets, ignore);
    }
}

#endif
