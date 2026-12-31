#ifndef OPENMW_MWPHYSICS_PLAYERKINETICS_H
#define OPENMW_MWPHYSICS_PLAYERKINETICS_H

#include <algorithm>
#include <cmath>

namespace MWPhysics::PlayerKinetics
{
    // Dark Messiah's player movement, in Morrowind units (1 DM inch = DmScale units).
    // Speeds are the server's hl2_* ConVars as selected by its movement-state table:
    // the default gait uses hl2_sprintspeed, Alt (+speed) hl2_walkspeed and Shift
    // (+sprint) hl2_megasprintspeed. Ground movement follows Source's sv_accelerate 10,
    // sv_friction 4 and sv_stopspeed 50; air movement sv_airaccelerate 10 with HL2's
    // 30-inch air wish-speed cap.
    inline constexpr float DmScale = 1.84265547703229f;
    inline constexpr float WalkSpeed = 100.f * DmScale; // hl2_walkspeed
    inline constexpr float RunSpeed = 180.f * DmScale; // hl2_sprintspeed
    inline constexpr float SprintSpeed = 270.f * DmScale; // hl2_megasprintspeed
    inline constexpr float SneakSpeed = 50.f * DmScale; // hl2_duckspeed
    inline constexpr float SwimSpeed = 180.f;
    inline constexpr float FlySpeed = 220.f;
    inline constexpr float JumpSpeed = 320.f;
    inline constexpr float Accelerate = 10.f; // per second, times the wish speed
    inline constexpr float Friction = 4.f;
    inline constexpr float RushSurfaceFriction = .6f; // mmplayer_rushattack_friction
    inline constexpr float SlideFriction = 1.f;
    // Authored slide entry push; cap repeated entries at 115% of sprint speed.
    inline constexpr float SlideEntrySpeedMultiplier = 1.15f;
    // Allow the queued physical knockdown to replace a contacted NPC's standing
    // hull. The cumulative budget bounds failed handoffs over the whole glide.
    inline constexpr float SlideActorContactDuration = .75f;
    inline constexpr float SlideHeightFraction = 0.42f;
    inline constexpr float StopSpeed = 50.f * DmScale;
    inline constexpr float AirAccelerate = 10.f;
    inline constexpr float AirWishCap = 30.f * DmScale;

    inline constexpr float jumpSpeed(float acrobatics)
    {
        // Skill 50 gives the default kinetic jump. The upper limit covers
        // one Icarian Flight scroll even at full mastery.
        const float skill = std::clamp(acrobatics, 0.f, 1100.f);
        constexpr float reference = 50.f / 15.f;
        constexpr float referenceSquared = reference * reference;
        const float early = std::min(skill, 50.f) / 15.f;
        const float earlySquared = early * early;
        const float earlyBonus = (earlySquared * earlySquared - referenceSquared * referenceSquared) / 15.f;
        const float linearBonus = .8f * std::max(skill - 50.f, 0.f);
        const float excess = std::max(skill - 100.f, 0.f);
        // The quadratic term starts with zero slope at 100 and builds up
        // for strong Fortify Acrobatics effects.
        return JumpSpeed + earlyBonus + linearBonus + .0014f * excess * excess;
    }

    enum Gait { Gait_Stance = 0, Gait_Walk = 1, Gait_Run = 2, Gait_Sprint = 3 };

    // Keep the imported gaits at Speed 50. Both ends are flat so the run
    // meets its cap and the sprint enters its magical range without a kink.
    inline constexpr float speedResponse(float speed)
    {
        const double x = std::clamp(speed, 0.f, 100.f) / 100.;
        return static_cast<float>(2. * x * x * (3. - 2. * x) - 1.);
    }

    struct GroundMotion
    {
        float mSpeed = 0.f;
        float mCadence = 1.f;
        float mStride = 1.f;
        float mVelocityX = 0.f;
        float mVelocityY = 0.f;
    };

    inline constexpr GroundMotion runMotion(float speed)
    {
        const float rate = 1.f + .12f * speedResponse(speed);
        return { RunSpeed * rate, rate };
    }

    inline constexpr float magicalSpeedBonus(float speed)
    {
        // Square in double so even extreme finite Fortify effects stay bounded.
        const double excess = std::max(0.f, speed - 100.f);
        return static_cast<float>(excess * excess / (excess * excess + 160. * 160.));
    }

    inline constexpr GroundMotion sprintMotion(float speed)
    {
        const float bonus = magicalSpeedBonus(speed);
        const float natural = 1.f + .15f * speedResponse(speed);
        const float pace = natural + 1.15f * bonus;
        const float cadence = natural + .20f * bonus;
        // Keep the leg IK stride extension within the proven anatomical envelope
        // (up to 1.8 / 1.35 = 1.333x) so extreme Fortify Speed never over-extends
        // human or beast-race legs.
        const float stride = (natural + .65f * bonus) / cadence;
        return { SprintSpeed * pace, cadence, stride };
    }

    // Relative to a six-second bar at Athletics 50. Cost grows strictly slower
    // than sprint pace above Speed 100 so total sprint distance on a full bar
    // never drops as Speed increases.
    inline constexpr float sprintFatigueMultiplier(float speed)
    {
        if (speed <= 100.f)
            return 1.f + .06f * speedResponse(speed);
        return 1.06f + .34f * magicalSpeedBonus(speed);
    }

    inline constexpr bool sprintDirection(float x, float y)
    {
        return y > .3f && x * x <= .09f;
    }

    inline constexpr GroundMotion sneakMotion(float sneakSkill, float speed, float agility, bool crouchSprint)
    {
        const float sneakFrac = std::clamp(sneakSkill, 0.f, 100.f) / 100.f;
        const float speedFrac = std::clamp(speed, 0.f, 100.f) / 100.f;
        const float agilityFrac = std::clamp(agility, 0.f, 100.f) / 100.f;
        const float rating = 0.60f * sneakFrac + 0.25f * speedFrac + 0.15f * agilityFrac;
        const float magBonus = magicalSpeedBonus(speed);
        float pace = SneakSpeed * (1.08f + 1.32f * rating + 0.35f * magBonus);
        if (crouchSprint)
            pace = std::min(pace * 1.45f, RunSpeed * 0.90f);
        const float ratio = pace / SneakSpeed;
        // Keep crouch leg animation brisk without frantic shuffling, and keep
        // leg IK stride extension inside the proven 1.333x anatomical envelope.
        const float cadence = std::min(1.55f, 1.f + 0.35f * std::max(0.f, ratio - 1.f));
        const float stride = std::clamp(ratio / cadence, 1.f, 1.333f);
        return { pace, cadence, stride };
    }

    // DM's directional speeds: x = side input, y = forward input.
    inline GroundMotion directionalMotion(int gait, bool sneak, float x, float y, float speed,
        float inputMagnitude = 1.f, float sneakSkill = 50.f, float agility = 50.f, bool overloaded = false)
    {
        const float len = std::hypot(x, y);
        const float nx = len > 0.f ? x / len : 0.f;
        const float ny = len > 0.f ? y / len : 0.f;
        const auto isotropic = [nx, ny](float pace, float cadence = 1.f, float stride = 1.f) {
            return GroundMotion{ pace, cadence, stride, nx * pace, ny * pace };
        };
        const bool side = nx * nx > .09f, forward = ny > .3f, back = ny < -.3f;
        if (sneak)
        {
            if (overloaded)
            {
                const float dirScale = back ? (side ? 0.70f : 0.60f) : forward ? (side ? 0.95f : 1.00f) : 0.85f;
                return isotropic(SneakSpeed * dirScale, inputMagnitude, 1.f);
            }
            const bool crouchSprint = gait == Gait_Sprint && sprintDirection(nx, ny);
            const GroundMotion base = sneakMotion(sneakSkill, speed, agility, crouchSprint);
            const float dirScale = crouchSprint ? 1.f
                : back                          ? (side ? 0.70f : 0.60f)
                : forward                       ? (side ? 0.95f : 1.00f)
                                                : 0.85f;
            const float pace = base.mSpeed * dirScale;
            const float ratio = pace / SneakSpeed;
            const float cadence = std::min(1.55f, 1.f + 0.35f * std::max(0.f, ratio - 1.f));
            const float stride = std::clamp(ratio / cadence, 1.f, 1.333f);
            return isotropic(pace, cadence * inputMagnitude, stride);
        }
        if (back)
            return isotropic(DmScale * (side ? 80.f : 60.f));
        if (gait == Gait_Walk)
            return isotropic(DmScale * (forward && side ? 80.f : 100.f));
        if (gait == Gait_Sprint && sprintDirection(nx, ny))
        {
            const GroundMotion motion = sprintMotion(speed);
            // The arm track also follows the magnitude of the analog stick.
            return isotropic(motion.mSpeed, motion.mCadence * inputMagnitude, motion.mStride);
        }
        // Scale only the forward (+Y) running component with Speed; lateral
        // strafing keeps Dark Messiah's base run speed and combines by vector sum.
        const float forwardSpeed = ny > 0.f ? runMotion(speed).mSpeed : RunSpeed;
        const float vx = nx * RunSpeed;
        const float vy = ny * forwardSpeed;
        const float pace = len > 0.f ? std::hypot(vx, vy) : RunSpeed;
        return { pace, (pace / RunSpeed) * inputMagnitude, 1.f, vx, vy };
    }
}
#endif
