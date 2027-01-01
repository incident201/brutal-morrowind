#include "visibility.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "projection.hpp"

namespace Liquid
{
    Visibility::Visibility(const osg::Vec3d& origin, const Vec& forward, const Vec& right,
        const osg::Matrixd& projection, int height, float nearDistance, float farDistance)
        : nearClip(std::max(.001f, nearDistance))
        , mOrigin(origin)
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

    bool Visibility::intersects(const WetBounds& bounds) const
    {
        if (!bounds.world.valid())
            return false;

        // A wide, thin sheet can be entirely behind the camera even when
        // its bounding sphere contains the eye. Both boxes enclose every
        // vertex. A single separating plane in either basis rejects the batch.
        const auto inside = [](const auto& box, const osg::Vec3d& eye, const osg::Vec3d& n, double offset) {
            const unsigned corner = (n.x() > 0) | ((n.y() > 0) << 1) | ((n.z() > 0) << 2);
            return (osg::Vec3d(box.corner(corner)) - eye) * n >= offset;
        };
        const osg::Vec3d diagonalEye = WetBounds::rotate(mOrigin);
        const auto visible = [&](const Vec& n, double offset) {
            return inside(bounds.world, mOrigin, n, offset)
                && inside(bounds.diagonal, diagonalEye, WetBounds::rotate(n), offset);
        };
        return visible(mForward, nearClip) && visible(-mForward, -mFar)
            && std::ranges::all_of(mSides, [&](const Vec& n) { return visible(n, 0); });
    }

    LensBudget::LensBudget(const Options& options)
        : mBudget(!options.refraction || options.quality == Quality::Low
                ? 0.f
                : Limits::lensPixels * (options.quality == Quality::Medium ? .5f : 1.f))
    {
    }

    bool LensBudget::claimDrop(float radius, float stretch, float opacity)
    {
        const float width = radius / std::sqrt(stretch);
        const float length = radius * stretch;
        // The shader uses the shorter optical path, but looking along
        // the axis of a flattened drop can expose the whole wide face.
        return length > 10.f && claim(width, std::max(width, length), opacity);
    }

    bool LensBudget::claim(float minor, float major, float opacity)
    {
        if (mBudget == 0 || minor <= 10.f || opacity <= .05f || opacity >= .99f)
            return false;
        const float area = std::numbers::pi_v<float> * minor * major;
        // A single close-up can cover more than this target by itself.
        // Keep its refraction, but never stack other lenses over it.
        if (mCount >= Limits::lenses || (mCount && mCoverage + area > mBudget))
        {
            ++mSkipped;
            return false;
        }
        mCoverage += area;
        ++mCount;
        return true;
    }
}
