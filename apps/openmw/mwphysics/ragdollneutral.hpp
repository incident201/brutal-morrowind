#ifndef OPENMW_MWPHYSICS_RAGDOLLNEUTRAL_H
#define OPENMW_MWPHYSICS_RAGDOLLNEUTRAL_H
#include "creaturerig.hpp"

#include <components/misc/convert.hpp>
#include <components/physicshelpers/shapetransform.hpp>

#include <array>
#include <Jolt/Jolt.h>
#include <Jolt/Math/Quat.h>

namespace MWPhysics
{
    inline JPH::Quat extractMatrixQuat(const osg::Matrixf& transform)
    {
        const auto frame = PhysicsSystemHelpers::decomposeShapeTransform(transform);
        return frame ? frame->mRotation : JPH::Quat::sIdentity();
    }

    inline JPH::Quat makeJointQuat(JPH::Vec3 x, JPH::Vec3Arg zHint)
    {
        x = x.NormalizedOr(JPH::Vec3::sAxisX());
        auto y = zHint.Cross(x);
        if (y.LengthSq() < 1.e-6f)
            y = (std::abs(x.GetZ()) < .9f ? JPH::Vec3::sAxisZ() : JPH::Vec3::sAxisY()).Cross(x);
        y = y.Normalized();
        auto basis = JPH::Mat44::sIdentity();
        basis.SetAxisX(x);
        basis.SetAxisY(y);
        basis.SetAxisZ(x.Cross(y));
        return basis.GetQuaternion().Normalized();
    }

    struct CreatureJointBasis
    {
        JPH::Quat mParent, mChild;
    };

    inline CreatureJointBasis creatureJointBasis(const CreatureRigPart& parent, const CreatureRigPart& child)
    {
        // Transform directions with the full signed basis first. A mirrored
        // NIF limb cannot be oriented by a rotation quaternion alone.
        const auto x = Misc::Convert::toJolt<JPH::Vec3>(osg::Matrixf::transform3x3(child.mAxis, child.mBindWorld));
        const auto z = child.mHasBendAxis
            ? Misc::Convert::toJolt<JPH::Vec3>(
                osg::Matrixf::transform3x3(child.mBindBendAxisParent, parent.mBindWorld)).NormalizedOr(JPH::Vec3::sAxisZ())
            : JPH::Vec3::sAxisZ();
        auto frame = makeJointQuat(x, z);
        if (parent.mIsThin && !child.mIsThin && !child.mHasDistalBone && !child.mIsRider)
        {
            // A broad claw at the end of a thin limb can be widest across
            // the grip. Twisting around that axis swings its whole mass into
            // the torso. Align twist with the lever from pivot to mass center
            // and carry the bend plane along by the shortest rotation.
            const auto lever = Misc::Convert::toJolt<JPH::Vec3>(
                osg::Matrixf::transform3x3(child.mCenter, child.mBindWorld));
            const auto axis = frame.RotateAxisX();
            frame = (JPH::Quat::sFromTo(axis, lever.NormalizedOr(axis)) * frame).Normalized();
        }
        return { extractMatrixQuat(parent.mBindWorld).Conjugated() * frame,
            extractMatrixQuat(child.mBindWorld).Conjugated() * frame };
    }

    inline JPH::Vec3 creatureDistalAxis(const CreatureRigPart& part)
    {
        const auto axis = osg::Matrixf::transform3x3(part.mAxis, part.mBindWorld);
        const auto arm = osg::Matrixf::transform3x3(part.mCenter, part.mBindWorld);
        return Misc::Convert::toJolt<JPH::Vec3>(axis * arm < 0.f ? -axis : axis).NormalizedOr(-JPH::Vec3::sAxisZ());
    }

    // Express an anatomical frame defined in the model's bind pose in a
    // body's local space. The body's axes can be chosen independently of
    // the visual bone, including when rebuilding from an already bent pose.
    inline JPH::Quat creatureBindToBody(
        const CreatureRigPart& part, const osg::Matrixf& bone, JPH::QuatArg body)
    {
        return (body.Conjugated() * extractMatrixQuat(bone) * extractMatrixQuat(part.mBindWorld).Conjugated())
            .Normalized();
    }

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
