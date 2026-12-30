#ifndef OPENMW_COMPONENTS_LIQUID_VISIBILITY_H
#define OPENMW_COMPONENTS_LIQUID_VISIBILITY_H

#include "simulation.hpp"

#include <osg/Matrixd>

namespace Liquid
{
    // Eye-space depth is positive in front of the camera. The four side
    // planes have unit normals and pass through the eye, so testing a sphere
    // takes dot products and no per-particle matrices or perspective divides.
    class Visibility
    {
    public:
        Visibility(const Vec& origin, const Vec& forward, const Vec& right, const osg::Matrixd& projection, int height,
            float nearDistance, float farDistance);

        float depth(const Vec& p) const { return (p - mEye) * mForward; }
        bool intersects(const Vec& p, float extent) const;
        float pixels(float radius, float distance) const { return mFocal * radius / std::max(nearClip, distance); }

        const float nearClip;

    private:
        Vec mEye, mForward;
        std::array<Vec, 4> mSides;
        float mFar, mFocal;
    };
}

#endif
