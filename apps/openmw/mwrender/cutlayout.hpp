#ifndef OPENMW_MWRENDER_CUTLAYOUT_H
#define OPENMW_MWRENDER_CUTLAYOUT_H

#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include <osg/Matrixf>

namespace MWRender
{
    // Geometry belongs to the joint at the instant of the cut. In contrast,
    // a physics save describes the two sides *after* they have moved apart.
    struct CutLayout
    {
        static constexpr unsigned Limbs = 15, Head = 16, Waist = 32, All = Limbs | Head | Waist;
        static constexpr std::size_t byteSize(unsigned bits) { return 5 + std::popcount(bits) * 16 * sizeof(float); }
        static constexpr std::size_t MaxBytes = 5 + 6 * 16 * sizeof(float);

        struct Plane
        {
            osg::Matrixf childInParent;
            osg::Vec3f normalInParent;
            float distance = 0;

            bool valid() const
            {
                if (!std::isfinite(distance) || std::abs(distance) > 1024.f
                    || !std::isfinite(normalInParent.length2()) || std::abs(normalInParent.length2() - 1.f) > .001f)
                    return false;
                for (int i = 0; i < 3; ++i)
                {
                    if (!std::isfinite(childInParent(3, i)) || std::abs(childInParent(3, i)) > 4096.f)
                        return false;
                    const float n = osg::Vec3f(childInParent(i, 0), childInParent(i, 1), childInParent(i, 2)).length2();
                    if (!std::isfinite(n) || n < .0001f || n > 10000.f)
                        return false;
                }
                osg::Matrixf inverse;
                return inverse.invert(childInParent);
            }
        };

        unsigned mask = 0;
        std::array<Plane, 6> planes;

        Plane& operator[](unsigned bit) { return planes[std::countr_zero(bit)]; }
        const Plane& operator[](unsigned bit) const { return planes[std::countr_zero(bit)]; }

        std::string encode() const
        {
            if (!mask || (mask & ~All))
                return {};
            std::string out("DCL1");
            out.push_back(static_cast<char>(mask));
            const auto write = [&](float value) {
                const auto bits = std::bit_cast<std::uint32_t>(value);
                for (unsigned shift = 0; shift < 32; shift += 8)
                    out.push_back(static_cast<char>((bits >> shift) & 255));
            };
            for (unsigned bit = 1; bit <= Waist; bit <<= 1)
            {
                if (!(mask & bit))
                    continue;
                const auto& plane = (*this)[bit];
                if (!plane.valid())
                    return {};
                for (int row = 0; row < 4; ++row)
                    for (int col = 0; col < 3; ++col)
                        write(plane.childInParent(row, col));
                for (int i = 0; i < 3; ++i)
                    write(plane.normalInParent[i]);
                write(plane.distance);
            }
            return out;
        }

        static std::optional<CutLayout> decode(std::string_view bytes, unsigned expectedMask)
        {
            if (!expectedMask || (expectedMask & ~All) || !bytes.starts_with("DCL1")
                || bytes.size() != byteSize(expectedMask)
                || static_cast<unsigned char>(bytes[4]) != expectedMask)
                return {};
            CutLayout out;
            out.mask = expectedMask;
            std::size_t cursor = 5;
            const auto read = [&]() {
                std::uint32_t bits = 0;
                for (unsigned shift = 0; shift < 32; shift += 8)
                    bits |= std::uint32_t(static_cast<unsigned char>(bytes[cursor++])) << shift;
                return std::bit_cast<float>(bits);
            };
            for (unsigned bit = 1; bit <= Waist; bit <<= 1)
            {
                if (!(expectedMask & bit))
                    continue;
                auto& plane = out[bit];
                for (int row = 0; row < 4; ++row)
                    for (int col = 0; col < 3; ++col)
                        plane.childInParent(row, col) = read();
                for (int i = 0; i < 3; ++i)
                    plane.normalInParent[i] = read();
                plane.distance = read();
                if (!plane.valid())
                    return {};
            }
            return out;
        }
    };
}

#endif
