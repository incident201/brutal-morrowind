#include "visibility.hpp"

namespace Liquid
{
    Visibility::Visibility(const Vec& origin, const Vec& forward, const Vec& right, const osg::Matrixd& projection,
        int height, float nearDistance, float farDistance)
        : nearClip(std::max(.001f, nearDistance))
        , mEye(origin)
        , mForward(forward)
        , mFar(farDistance)
        , mFocal(.5f * height * static_cast<float>(projection(1, 1)))
    {
        const Vec up = right ^ forward;
        for (int i = 0; i < 2; ++i)
        {
            // Projection offsets include the shifted crosshair and subpixel jitter.
            const Vec axis = (i == 0 ? right : up) * static_cast<float>(projection(i, i))
                - forward * static_cast<float>(projection(2, i));
            mSides[2 * i] = forward + axis;
            mSides[2 * i + 1] = forward - axis;
        }
        for (auto& side : mSides)
            side.normalize();
    }

    bool Visibility::intersects(const Vec& p, float extent) const
    {
        const Vec relative = p - mEye;
        const float z = relative * mForward;
        if (z + extent < nearClip || z - extent > mFar)
            return false;
        for (const Vec& side : mSides)
            if (side * relative < -extent)
                return false;
        return true;
    }
}
