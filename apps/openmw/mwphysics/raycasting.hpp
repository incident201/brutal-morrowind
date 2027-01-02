#ifndef OPENMW_MWPHYSICS_RAYCASTING_H
#define OPENMW_MWPHYSICS_RAYCASTING_H

#include <optional>
#include <span>
#include <vector>

#include <osg/BoundingBox>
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
        float mFraction = -1.f; // Cast centre's travel fraction, when available.
    };

    class RayCastingInterface
    {
    public:
        virtual ~RayCastingInterface() = default;

        struct ActorCandidate
        {
            MWWorld::Ptr actor;
            bool ragdoll = false;
            osg::BoundingBox bounds{};
        };
        // Distinct live hulls or ragdoll owners intersecting a world-space box.
        // These are broad-phase candidates only. Returns the populated prefix
        // of the caller's storage, and reports a truncated result explicitly.
        virtual std::span<ActorCandidate> queryActorBounds(
            const osg::Vec3f& min, const osg::Vec3f& max, std::span<ActorCandidate> storage, bool& truncated) const = 0;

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

        // A query-only spheroid. The two transverse radii are equal.
        virtual RayCastingResult castEllipsoid(const osg::Vec3f& from, const osg::Vec3f& to, const osg::Vec3f& axis,
            float radial, float axial, int mask, int group, std::span<const MWWorld::ConstPtr> ignore) const = 0;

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
