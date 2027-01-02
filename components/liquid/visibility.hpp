#ifndef OPENMW_COMPONENTS_LIQUID_VISIBILITY_H
#define OPENMW_COMPONENTS_LIQUID_VISIBILITY_H

#include "simulation.hpp"

#include <osg/Matrixd>

namespace Liquid
{
    struct WetBounds;

    // Eye-space depth is positive in front of the camera. The four side
    // planes have unit normals and pass through the eye, so testing a sphere
    // takes dot products and no per-particle matrices or perspective divides.
    class Visibility
    {
    public:
        Visibility(const osg::Vec3d& origin, const Vec& forward, const Vec& right, const osg::Matrixd& projection,
            int height, float nearDistance, float farDistance);

        Vec relative(const osg::Vec3d& world) const { return world - mOrigin; }
        float depth(const Vec& p) const { return (p - mEye) * mForward; }
        bool intersects(const Vec& p, float extent) const;
        bool intersects(const WetBounds& bounds) const;
        float pixels(float radius, float distance) const { return mFocal * radius / std::max(nearClip, distance); }

        const float nearClip;

    private:
        osg::Vec3d mOrigin;
        Vec mEye, mForward;
        std::array<Vec, 4> mSides;
        float mFar, mFocal;
    };

    // Limit screen reads independently of simulation detail and batch size.
    // Semi-axes and coverage estimates are in pixels of the player's view.
    class LensBudget
    {
    public:
        explicit LensBudget(const Options& options);
        bool claim(float minor, float major, float opacity);
        bool claimDrop(float radius, float stretch, float opacity);
        unsigned count() const { return mCount; }
        float coverage() const { return mCoverage; }
        unsigned skipped() const { return mSkipped; }

    private:
        unsigned mCount = 0, mSkipped = 0;
        float mCoverage = 0, mBudget;
    };
}

#endif
