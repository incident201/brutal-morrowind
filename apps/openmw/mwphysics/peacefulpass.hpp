#ifndef OPENMW_MWPHYSICS_PEACEFULPASS_H
#define OPENMW_MWPHYSICS_PEACEFULPASS_H

#include <algorithm>
#include <cmath>

#include <osg/Vec2f>
#include <osg/Vec3f>

namespace MWPhysics
{
    // Anatomical humanoid shoulder/torso radius used strictly for peaceful
    // humanoid-vs-humanoid passing. World/terrain/door sweeps always use the
    // full vanilla BoxShape so actors never slip into unintended gaps.
    inline constexpr float kDefaultPeacefulPassRadius = 19.5f;
    inline constexpr float kReferenceHumanoidHalfExtentXY = 28.48f;

    inline float computePeacefulPassRadius(const osg::Vec3f& halfExtents)
    {
        const float minXY = std::min(halfExtents.x(), halfExtents.y());
        if (minXY <= 0.f)
            return 0.f;
        const float scaled = kDefaultPeacefulPassRadius * (minXY / kReferenceHumanoidHalfExtentXY);
        return std::clamp(scaled, std::min(14.f, minXY), minXY);
    }

    struct PeacefulCylinderHit
    {
        bool mHit = false;
        bool mForceEarlyOut = false;
        float mFraction = 1.f;
        osg::Vec3f mNormal;
        osg::Vec3f mHitPoint;
    };

    // Analytic swept-cylinder test between two vertical cylinders centered at
    // posA (radiusA, halfZA) and posB (radiusB, halfZB) as A translates by motion.
    // Returns no hit when moving outside or away from the inner peaceful cylinder,
    // allowing smooth grazing passes with zero box-corner snags.
    inline PeacefulCylinderHit sweepPeacefulCylinders(const osg::Vec3f& posA, float radiusA, float halfZA,
        const osg::Vec3f& posB, float radiusB, float halfZB, const osg::Vec3f& motion)
    {
        PeacefulCylinderHit result;
        const float combinedR = radiusA + radiusB;
        const float combinedZ = halfZA + halfZB;
        if (combinedR <= 0.f || combinedZ <= 0.f)
            return result;

        const float dz0 = posA.z() - posB.z();
        const float vz = motion.z();

        // Compute the [tZ0, tZ1] subset of [0, 1] during which vertical slabs overlap.
        float tZ0 = 0.f;
        float tZ1 = 1.f;
        if (std::abs(vz) <= 1e-6f)
        {
            if (std::abs(dz0) >= combinedZ)
                return result;
        }
        else
        {
            float tEnter = (-combinedZ - dz0) / vz;
            float tExit = (combinedZ - dz0) / vz;
            if (tEnter > tExit)
                std::swap(tEnter, tExit);
            if (tExit <= 0.f || tEnter >= 1.f)
                return result;
            tZ0 = std::max(0.f, tEnter);
            tZ1 = std::min(1.f, tExit);
            if (tZ0 > tZ1)
                return result;
        }

        const osg::Vec2f d0(posA.x() - posB.x(), posA.y() - posB.y());
        const osg::Vec2f v(motion.x(), motion.y());

        // Vertical stacking cap contact: A starts vertically outside B's slab and moves into it.
        if (std::abs(dz0) >= combinedZ - 1.5f)
        {
            const float capSign = dz0 >= 0.f ? 1.f : -1.f;
            if (capSign * vz < 0.f)
            {
                const osg::Vec2f dCap = d0 + v * tZ0;
                if (dCap.length2() < combinedR * combinedR)
                {
                    result.mHit = true;
                    result.mForceEarlyOut = (tZ0 <= 0.f);
                    result.mFraction = tZ0;
                    result.mNormal = osg::Vec3f(0.f, 0.f, capSign);
                    result.mHitPoint = osg::Vec3f(
                        posB.x() + dCap.x() * (radiusB / combinedR),
                        posB.y() + dCap.y() * (radiusB / combinedR),
                        posB.z() + capSign * halfZB);
                    return result;
                }
            }
        }

        const float dist2 = d0.length2();
        const float r2 = combinedR * combinedR;

        // Already overlapping (or flush) horizontally at t = 0 while vertically overlapping.
        if (dist2 <= r2 && std::abs(dz0) < combinedZ)
        {
            if (dist2 > 1e-4f)
            {
                osg::Vec2f normalXY = d0;
                normalXY.normalize();
                if (normalXY * v < 0.f)
                {
                    result.mHit = true;
                    result.mForceEarlyOut = true;
                    result.mFraction = 0.f;
                    result.mNormal = osg::Vec3f(normalXY.x(), normalXY.y(), 0.f);
                    result.mHitPoint = osg::Vec3f(
                        posB.x() + normalXY.x() * radiusB,
                        posB.y() + normalXY.y() * radiusB,
                        posA.z());
                }
                return result;
            }

            // Coincident XY centers: resist inward horizontal movement to prevent oscillation.
            if (v.length2() > 1e-6f)
            {
                osg::Vec2f normalXY = -v;
                normalXY.normalize();
                result.mHit = true;
                result.mForceEarlyOut = true;
                result.mFraction = 0.f;
                result.mNormal = osg::Vec3f(normalXY.x(), normalXY.y(), 0.f);
                result.mHitPoint = posB;
            }
            return result;
        }

        // Outside the cylinder at t = 0: solve |d0 + v * t|^2 = R^2.
        const float a = v.length2();
        if (a <= 1e-8f)
            return result;
        const float b = d0 * v;
        if (b >= 0.f)
            return result; // Moving away or strictly perpendicular.
        const float c = dist2 - r2;
        const float disc = b * b - a * c;
        if (disc < 0.f)
            return result;

        const float t = (-b - std::sqrt(disc)) / a;
        if (t < 0.f || t > 1.f)
            return result;
        if (t < tZ0 || t > tZ1)
            return result;

        const osg::Vec2f dHit = d0 + v * t;
        osg::Vec2f normalXY = dHit;
        if (normalXY.normalize() <= 1e-6f)
            return result;

        result.mHit = true;
        result.mFraction = t;
        result.mNormal = osg::Vec3f(normalXY.x(), normalXY.y(), 0.f);
        result.mHitPoint = osg::Vec3f(
            posB.x() + normalXY.x() * radiusB,
            posB.y() + normalXY.y() * radiusB,
            posA.z() + vz * t);
        return result;
    }
}

#endif
