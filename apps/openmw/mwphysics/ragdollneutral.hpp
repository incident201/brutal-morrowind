#ifndef OPENMW_MWPHYSICS_RAGDOLLNEUTRAL_H
#define OPENMW_MWPHYSICS_RAGDOLLNEUTRAL_H
#include <array>
#include <Jolt/Jolt.h>
#include <Jolt/Math/Quat.h>

namespace MWPhysics
{
    // Creature hips use a 68 degree half cone for flexion. Aim the cone
    // forward so the knees can reach the chest without permitting the
    // same excursion behind the pelvis. Mirroring changes only abduction.
    inline JPH::Vec3 bipedHipLimitAxis(JPH::Vec3Arg right, JPH::Vec3Arg forward, JPH::Vec3Arg up, float side)
    {
        const auto flexion = JPH::Quat::sRotation(right, JPH::DegreesToRadians(35.f));
        const auto abduction = JPH::Quat::sRotation(forward, JPH::DegreesToRadians(-side * 10.f));
        return flexion * abduction * -up;
    }

    // Authored editable standard-humanoid profile. Actor axes R=+X,F=+Y,U=+Z;
    // visual long-bone +X follows its segment. Not captured from a death pose.
    struct RagdollNeutralProfile
    {
        std::array<JPH::Quat, 11> neutral;
        std::array<JPH::Quat, 11> limitCenter;
        RagdollNeutralProfile()
        {
            const auto rx = [](float angle) { return JPH::Quat::sRotation(JPH::Vec3::sAxisX(), JPH::DegreesToRadians(angle)); };
            const auto ry = [](float angle) { return JPH::Quat::sRotation(JPH::Vec3::sAxisY(), JPH::DegreesToRadians(angle)); };
            const auto upper = ry(-90);
            const auto arm = ry(90) * rx(180);
            const auto leg = ry(90);
            neutral[0] = upper;
            neutral[1] = rx(-5) * upper;
            neutral[2] = rx(-20) * upper;
            for (int side = 0; side < 2; ++side)
            {
                const float sign = side == 0 ? 1 : -1;
                neutral[3 + side * 2] = rx(20) * ry(sign * 10) * arm;
                neutral[4 + side * 2] = rx(20) * ry(sign * 10) * rx(55) * arm;
                neutral[7 + side * 2] = rx(30) * ry(sign * 5) * leg;
                neutral[8 + side * 2] = rx(30) * ry(sign * 5) * rx(-45) * leg;
            }
            limitCenter = neutral;
            for (int side = 0; side < 2; ++side)
            {
                const float sign = side == 0 ? 1 : -1;
                limitCenter[3 + side * 2] = rx(20) * ry(sign * 45) * arm;
                limitCenter[4 + side * 2] = rx(20) * ry(sign * 10) * rx(70) * arm;
                limitCenter[8 + side * 2] = rx(30) * ry(sign * 5) * rx(-70) * leg;
            }
        }
    };
}
#endif
