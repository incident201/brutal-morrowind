#ifndef OPENMW_MWPHYSICS_RAYCASTING_H
#define OPENMW_MWPHYSICS_RAYCASTING_H

#include <optional>
#include <span>
#include <vector>

#include <osg/Vec3f>

#include "../mwworld/ptr.hpp"

#include "joltlayers.hpp"

namespace MWPhysics
{
    class RayCastingResult
    {
    public:
        bool mHit = false;
        osg::Vec3f mHitPos;
        osg::Vec3f mHitNormal;
        MWWorld::Ptr mHitObject;
        int mHitPart = -1; // Render contact only: ESM::PartReferenceType, otherwise unknown.
        int mCollisionGroup = 0; // Collision layer bits, if available.
    };

    class RayCastingInterface
    {
    public:
        virtual ~RayCastingInterface() = default;

        /// @param ignore Optional, a list of Ptr to ignore in the list of results. targets are actors to filter for,
        /// ignoring all other actors.
        virtual RayCastingResult castRay(const osg::Vec3f& from, const osg::Vec3f& to,
            const std::vector<MWWorld::ConstPtr>& ignore = {}, const std::vector<MWWorld::Ptr>& targets = {},
            int mask = CollisionMask_Default, int group = 0xff) const = 0;

        RayCastingResult castRay(const osg::Vec3f& from, const osg::Vec3f& to, int mask) const
        {
            return castRay(from, to, {}, {}, mask);
        }

        virtual RayCastingResult castSphere(const osg::Vec3f& from, const osg::Vec3f& to, float radius,
            int mask = CollisionMask_Default, int group = 0xff, std::span<const MWWorld::ConstPtr> ignore = {}) const = 0;

        /// Sweep the actual movement hull between two foot positions.
        virtual bool isActorPathClear(const MWWorld::Ptr& actor, const osg::Vec3f& from,
            const osg::Vec3f& to) const = 0;

        /// Find a supported, unoccupied landing near the arrival point, before the first actor update.
        virtual std::optional<osg::Vec3f> findActorLanding(const MWWorld::Ptr& actor,
            const osg::Vec3f& origin, const osg::Vec3f& candidate) const = 0;

        /// Return true if actor1 can see actor2.
        virtual bool getLineOfSight(const MWWorld::ConstPtr& actor1, const MWWorld::ConstPtr& actor2) const = 0;
    };
}

#endif
