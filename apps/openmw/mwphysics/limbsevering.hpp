#ifndef OPENMW_MWPHYSICS_LIMBSEVERING_H
#define OPENMW_MWPHYSICS_LIMBSEVERING_H

#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>
#include <Jolt/Jolt.h>
#include <Jolt/Math/Real.h>

namespace MWPhysics::LimbSevering
{
    inline constexpr unsigned LeftLeg = 1, RightLeg = 2, LeftArm = 4, RightArm = 8;
    inline constexpr std::size_t PartCount = 11;
    inline constexpr std::size_t MaxParts = 64;
    inline constexpr std::size_t PoseBytes = 8 + PartCount * 7 * sizeof(float);
    inline constexpr float MaximumOffset = 131072;
    inline constexpr float SeparationSpeed = 40;
    inline constexpr std::array<std::size_t, 4> Roots{ 8, 10, 3, 5 };
    inline constexpr std::array<std::string_view, 4> RootBones{
        "Bip01 L Calf", "Bip01 R Calf", "Bip01 L UpperArm", "Bip01 R UpperArm"
    };

    // Controller island numbers differ from the bits used in game events.
    inline constexpr unsigned UpperBody = 5, Head = 6;
    inline constexpr unsigned FragmentCount = 7;

    // Plan a transaction on a copy. A second cut can split the upper half,
    // but must never reassign, wake or launch a piece that left it earlier.
    struct Split
    {
        explicit Split(const std::vector<unsigned>& fragments)
            : before(fragments)
            , after(fragments)
        {
        }

        template <class Descendant>
        void separate(std::size_t root, unsigned piece, Descendant isDescendant)
        {
            const unsigned origin = before[root];
            sources |= 1u << origin;
            for (std::size_t i = 0; i < after.size(); ++i)
                if (after[i] == origin && isDescendant(i, root))
                    after[i] = piece;
        }

        bool affected(std::size_t i) const { return (sources & (1u << before[i])) != 0; }
        bool detached(std::size_t i) const { return after[i] != before[i]; }

        const std::vector<unsigned>& before;
        std::vector<unsigned> after;
        unsigned sources = 0;
    };

    inline bool validMask(unsigned mask) { return mask != 0 && (mask & ~15u) == 0; }

    // All part indexes match the native eleven-body ragdoll. Shoulder fragments
    // retain their elbow; knees release a calf whose shape already owns the foot.
    inline unsigned fragment(std::size_t part, unsigned mask)
    {
        if ((mask & LeftLeg) && part == 8) return 1;
        if ((mask & RightLeg) && part == 10) return 2;
        if ((mask & LeftArm) && (part == 3 || part == 4)) return 3;
        if ((mask & RightArm) && (part == 5 || part == 6)) return 4;
        return 0;
    }

    inline JPH::Vec3 separationVelocity(const JPH::Vec3& direction)
    {
        if (!std::isfinite(direction.GetX()) || !std::isfinite(direction.GetY()) || !std::isfinite(direction.GetZ())
            || !std::isfinite(direction.LengthSq()) || direction.LengthSq() < float(1e-12))
            return JPH::Vec3(0, 0, 0);
        return direction.Normalized() * SeparationSpeed;
    }

    inline bool finiteRigid(const JPH::RMat44& transform)
    {
        const auto& p = transform.GetTranslation();
        if (!std::isfinite(p.GetX()) || !std::isfinite(p.GetY()) || !std::isfinite(p.GetZ())) return false;
        const auto& basis = transform.GetRotation();
        for (int row = 0; row < 3; ++row)
        {
            for (int column = 0; column < 3; ++column)
                if (!std::isfinite(basis.GetColumn3(row)[column])) return false;
            if (std::abs(basis.GetColumn3(row).LengthSq() - 1) > float(.001)) return false;
            for (int other = 0; other < row; ++other)
                if (std::abs(basis.GetColumn3(row).Dot(basis.GetColumn3(other))) > float(.001)) return false;
        }
        return std::abs(basis.GetDeterminant3x3() - 1) <= float(.001);
    }

    inline void appendUnsigned(std::string& out, std::uint32_t value)
    {
        for (unsigned shift = 0; shift < 32; shift += 8)
            out.push_back(static_cast<char>((value >> shift) & 0xff));
    }

    // LSP1-3 store centre-of-mass positions. LSP3 expresses the rotation
    // of each NIF bone instead of the pose-dependent frame used to fit its hull.
    enum class Orientation { Body, Bone, FragmentBone };

    // FSP1 uses bone pivots and carries every removed joint, even when both arms and both legs
    // are intact. Older limb payloads deliberately retain the four-bit mask.
    inline bool validPoseMask(unsigned mask, Orientation orientation)
    {
        return orientation == Orientation::FragmentBone ? mask != 0 && !(mask & ~63u) : validMask(mask);
    }

    inline std::string encodePose(unsigned mask, const std::vector<JPH::RMat44>& world,
        const JPH::RMat44& actorFrame, Orientation orientation = Orientation::Body)
    {
        if (!validPoseMask(mask, orientation) || world.empty() || world.size() > MaxParts || !finiteRigid(actorFrame)) return {};
        const bool legacy = orientation == Orientation::Body && world.size() == PartCount;
        std::string bytes(orientation == Orientation::FragmentBone ? "FSP1"
            : orientation == Orientation::Bone ? "LSP3" : legacy ? "LSP1" : "LSP2");
        bytes.reserve((legacy ? 8 : 12) + world.size() * 7 * sizeof(float));
        appendUnsigned(bytes, mask);
        if (!legacy)
            appendUnsigned(bytes, static_cast<std::uint32_t>(world.size()));
        for (const auto& transform : world)
        {
            if (!finiteRigid(transform)) return {};
            const auto relative = actorFrame.InversedRotationTranslation() * transform;
            const JPH::Vec3 p(relative.GetTranslation());
            if (std::abs(p.GetX()) > MaximumOffset || std::abs(p.GetY()) > MaximumOffset || std::abs(p.GetZ()) > MaximumOffset)
                return {};
            auto q = relative.GetQuaternion();
            q = q.Normalized();
            for (float value : { p.GetX(), p.GetY(), p.GetZ(), q.GetX(), q.GetY(), q.GetZ(), q.GetW() })
                appendUnsigned(bytes, std::bit_cast<std::uint32_t>(static_cast<float>(value)));
        }
        return bytes;
    }

    inline std::optional<std::vector<JPH::RMat44>> decodePose(
        std::string_view bytes, unsigned mask, std::size_t expectedParts, const JPH::RMat44& actorFrame,
        Orientation orientation = Orientation::Body)
    {
        if (!validPoseMask(mask, orientation) || expectedParts == 0 || expectedParts > MaxParts || !finiteRigid(actorFrame)
            || bytes.size() < 8)
            return {};
        const bool isV1 = bytes.substr(0, 4) == "LSP1";
        if (orientation == Orientation::FragmentBone ? !bytes.starts_with("FSP1")
            : orientation == Orientation::Bone ? !bytes.starts_with("LSP3") : !isV1 && !bytes.starts_with("LSP2"))
            return {};
        std::size_t cursor = 4;
        const auto readUnsigned = [&]() {
            std::uint32_t bits = 0;
            for (unsigned shift = 0; shift < 32; shift += 8)
                bits |= std::uint32_t(static_cast<unsigned char>(bytes[cursor++])) << shift;
            return bits;
        };
        if (readUnsigned() != mask) return {};
        std::size_t count = PartCount;
        if (!isV1)
        {
            if (bytes.size() < 12) return {};
            count = readUnsigned();
        }
        if (count != expectedParts) return {};
        const std::size_t expectedBytes = (isV1 ? 8 : 12) + count * 7 * sizeof(float);
        if (bytes.size() != expectedBytes) return {};
        const auto read = [&]() { return std::bit_cast<float>(readUnsigned()); };
        std::vector<JPH::RMat44> world(count);
        for (auto& transform : world)
        {
            const float x = read(), y = read(), z = read();
            const float qx = read(), qy = read(), qz = read(), qw = read();
            const JPH::Vec3 p(x, y, z);
            JPH::Quat q(qx, qy, qz, qw);
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)
                || std::abs(p.GetX()) > MaximumOffset || std::abs(p.GetY()) > MaximumOffset || std::abs(p.GetZ()) > MaximumOffset
                || !std::isfinite(qx) || !std::isfinite(qy) || !std::isfinite(qz) || !std::isfinite(qw)
                || !std::isfinite(q.LengthSq()) || std::abs(q.LengthSq() - 1) > float(.001)) return {};
            q = q.Normalized();
            transform = actorFrame * JPH::RMat44::sRotationTranslation(q, JPH::RVec3(p));
            if (!finiteRigid(transform)) return {};
        }
        return world;
    }

    inline std::string encodePose(unsigned mask, const std::array<JPH::RMat44, PartCount>& world,
        const JPH::RMat44& actorFrame)
    {
        return encodePose(mask, std::vector<JPH::RMat44>(world.begin(), world.end()), actorFrame);
    }

    inline std::optional<std::array<JPH::RMat44, PartCount>> decodePose(
        std::string_view bytes, unsigned mask, const JPH::RMat44& actorFrame)
    {
        const auto decoded = decodePose(bytes, mask, PartCount, actorFrame);
        if (!decoded || decoded->size() != PartCount) return {};
        std::array<JPH::RMat44, PartCount> out;
        std::copy(decoded->begin(), decoded->end(), out.begin());
        return out;
    }
}
#endif
