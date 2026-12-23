#include "projectilemodel.hpp"

#include "animation.hpp"

#include <algorithm>
#include <cmath>

namespace MWRender
{
    namespace
    {
        using Grip = ThrownWeaponModel::Grip;
        // Sections measured in NIF root space (TES3 with both expansions and
        // Tamriel_Data 12 / TR 26.11.19). Blade contacts sit just behind the tip.
        // Entries are by mesh: enchantments and alternate records share a mount.
        // Animated axes and the Dwemer junk star supply their own transforms.
        const ThrownWeaponModel sThrownModels[]{
            { "meshes/els/w/els_w_copper_dart.nif", { 0.81f, 7.50f, 0.00f }, -3.07f, 18.28f, true, Grip::Shaft },
            { "meshes/els/w/els_w_cpr_throw_knife.nif", { 0.89f, 1.39f, -1.17f }, -1.73f, 17.78f, true, Grip::Blade },
            { "meshes/hf/w/rga_w_iron_mambele.nif", { 0.85f, 0.00f, -1.75f }, -3.84f, 19.24f, false, Grip::Edge },
            { "meshes/hf/w/rga_w_iron_throwknife.nif", { 1.19f, 0.32f, -1.99f }, -2.88f, 18.32f, true, Grip::Blade },
            { "meshes/pc/w/pc_w_admnt_star.nif", { 1.40f, 0.02f, -1.61f }, -4.95f, 7.94f, false, Grip::Edge },
            { "meshes/pc/w/pc_w_oathbnd_javelin.nif", { 0.33f, 0.00f, -0.07f }, -25.73f, 40.41f, true, Grip::Shaft },
            { "meshes/pc/w/pc_w_reman_javelin.nif", { 0.33f, 0.00f, -0.07f }, -25.73f, 40.41f, true, Grip::Shaft },
            { "meshes/pi/w/pi_w_bone_thstar.nif", { 0.00f, 0.42f, -0.68f }, -1.99f, 8.77f, false, Grip::Edge },
            { "meshes/pi/w/pi_w_bronze_dart.nif", { 0.44f, 6.00f, 0.02f }, -2.34f, 12.30f, true, Grip::Shaft },
            { "meshes/pi/w/pi_w_bronze_thknife.nif", { 0.49f, 0.35f, 0.00f }, -2.71f, 16.40f, true, Grip::Blade },
            { "meshes/pi/w/pi_w_bronze_throw_axe.nif", { 0.01f, 0.01f, 0.00f }, -4.55f, 13.17f, false, Grip::TransverseAxe },
            { "meshes/pi/w/pi_w_bronze_thstar.nif", { 1.35f, -0.60f, -0.03f }, -1.28f, 7.17f, false, Grip::Edge },
            { "meshes/pi/w/pi_w_chitin_dart.nif", { 0.77f, 12.00f, 0.00f }, -2.29f, 26.09f, true, Grip::Shaft },
            { "meshes/pi/w/pi_w_chitin_knife.nif", { 1.96f, 0.46f, 0.00f }, -2.74f, 22.23f, true, Grip::Blade },
            { "meshes/pi/w/pi_w_chitin_star.nif", { 1.40f, 0.93f, -1.38f }, -4.97f, 6.44f, false, Grip::Edge },
            { "meshes/pi/w/pi_w_chitin_throw_axe.nif", { -0.10f, -0.34f, 0.00f }, -3.67f, 11.50f, false, Grip::TransverseAxe },
            { "meshes/pi/w/pi_w_obsidian_dart.nif", { 1.50f, 9.00f, -0.78f }, -1.95f, 17.17f, true, Grip::Shaft },
            { "meshes/pi/w/pi_w_obsidian_knife.nif", { 1.52f, 0.85f, -1.52f }, -2.35f, 19.49f, true, Grip::Blade },
            { "meshes/pi/w/pi_w_obsidian_star.nif", { 1.50f, 0.54f, -1.39f }, -4.79f, 6.15f, false, Grip::Edge },
            { "meshes/pi/w/pi_w_obsidian_t_axe.nif", { 0.12f, 0.42f, 0.00f }, -5.88f, 10.83f, false, Grip::TransverseAxe },
            { "meshes/pi/w/pi_w_shellmold_dart.nif", { 1.49f, 8.00f, -0.78f }, -1.76f, 16.65f, true, Grip::Shaft },
            { "meshes/pi/w/pi_w_shellmold_star.nif", { 1.20f, 0.20f, -1.33f }, -4.99f, 8.27f, false, Grip::Edge },
            { "meshes/pi/w/pi_w_tooth_thknife.nif", { 0.64f, 1.04f, -1.63f }, -0.66f, 10.00f, true, Grip::Blade },
            { "meshes/pi/w/pi_w_urchindart.nif", { 0.01f, -4.00f, -0.02f }, -18.95f, 7.28f, true, Grip::Shaft },
            { "meshes/pi/w/pi_w_yiron_dart.nif", { 0.92f, 10.00f, -0.50f }, -1.79f, 17.37f, true, Grip::Shaft },
            { "meshes/pi/w/pi_w_yiron_hvydart.nif", { 0.87f, 8.00f, -0.92f }, -2.84f, 22.79f, true, Grip::Shaft },
            { "meshes/pi/w/pi_w_yiron_slicer.nif", { 1.50f, 0.81f, -1.44f }, -0.31f, 7.75f, false, Grip::Edge },
            { "meshes/pi/w/pi_w_yiron_thdagger.nif", { 1.26f, 0.77f, -1.44f }, -2.43f, 24.25f, true, Grip::Blade },
            { "meshes/pi/w/pi_w_yiron_thknife.nif", { 1.36f, -0.73f, -1.50f }, -3.93f, 21.90f, true, Grip::Blade },
            { "meshes/pi/w/pi_w_yiron_thneedle1.nif", { 2.50f, 0.38f, -1.43f }, -3.36f, 7.79f, false, Grip::Edge },
            { "meshes/pi/w/pi_w_yiron_thneedle2.nif", { 1.40f, 1.50f, -1.35f }, -5.53f, 8.52f, false, Grip::Edge },
            { "meshes/pi/w/pi_w_yiron_thstar.nif", { 1.40f, -0.11f, -1.43f }, -3.66f, 7.59f, false, Grip::Edge },
            { "meshes/sky/w/sky_haaf_spol_thknife.nif", { 0.41f, 1.16f, -1.20f }, -1.78f, 16.58f, true, Grip::Blade },
            { "meshes/tr/w/tr_w_adamantium_dart.nif", { 1.28f, 7.00f, -1.04f }, -2.34f, 14.65f, true, Grip::Shaft },
            { "meshes/tr/w/tr_w_adamantium_knife.nif", { 2.12f, 1.24f, -1.39f }, -1.96f, 25.81f, true, Grip::Blade },
            { "meshes/tr/w/tr_w_bone_dart.nif", { 0.84f, 7.00f, -1.12f }, 0.37f, 19.00f, true, Grip::Shaft },
            { "meshes/tr/w/tr_w_bonemold_star.nif", { 1.90f, 0.38f, -1.30f }, -5.14f, 6.74f, false, Grip::Edge },
            { "meshes/tr/w/tr_w_chitin_dart.nif", { 0.84f, 10.00f, -1.20f }, -1.90f, 17.66f, true, Grip::Shaft },
            { "meshes/tr/w/tr_w_chitin_javelin_01.nif", { 0.20f, 0.00f, 0.01f }, -29.25f, 46.46f, true, Grip::Shaft },
            { "meshes/tr/w/tr_w_chitin_knife.nif", { 2.05f, -0.24f, -1.64f }, -3.44f, 28.02f, true, Grip::Blade },
            { "meshes/tr/w/tr_w_cork_dart.nif", { 0.64f, 8.84f, -1.35f }, -0.21f, 20.55f, true, Grip::Shaft },
            { "meshes/tr/w/tr_w_dae_throwkinfe.nif", { 0.96f, -0.04f, -2.00f }, -3.24f, 20.34f, true, Grip::Blade },
            { "meshes/tr/w/tr_w_daedric_star.nif", { 1.25f, 1.81f, -1.46f }, -4.61f, 6.90f, false, Grip::Edge },
            { "meshes/tr/w/tr_w_dreugh_dart.nif", { 0.88f, 9.00f, -0.74f }, -0.50f, 16.71f, true, Grip::Shaft },
            { "meshes/tr/w/tr_w_dreugh_knife.nif", { 1.91f, 1.84f, -1.47f }, -1.36f, 21.60f, true, Grip::Blade },
            { "meshes/tr/w/tr_w_dreugh_star.nif", { 2.00f, 0.43f, -1.50f }, -3.17f, 7.22f, false, Grip::Edge },
            { "meshes/tr/w/tr_w_dwemer_knife.nif", { 1.04f, 0.51f, -1.46f }, -2.69f, 21.95f, true, Grip::Blade },
            { "meshes/tr/w/tr_w_dwemer_star.nif", { 1.60f, -1.37f, -1.43f }, -3.78f, 7.38f, false, Grip::Edge },
            { "meshes/tr/w/tr_w_ebony_knife.nif", { 2.05f, 1.84f, -1.44f }, -1.36f, 24.52f, true, Grip::Blade },
            { "meshes/tr/w/tr_w_glass_dart.nif", { 0.84f, 12.00f, -1.20f }, -3.00f, 22.34f, true, Grip::Shaft },
            { "meshes/tr/w/tr_w_imp_dart.nif", { 0.94f, 12.00f, -1.23f }, -2.60f, 22.97f, true, Grip::Shaft },
            { "meshes/tr/w/tr_w_imp_knife.nif", { 1.10f, 0.26f, -1.48f }, -2.94f, 21.92f, true, Grip::Blade },
            { "meshes/tr/w/tr_w_imp_star.nif", { 1.60f, 0.12f, -1.60f }, -3.79f, 8.25f, false, Grip::Edge },
            { "meshes/tr/w/tr_w_iron_dart.nif", { 0.78f, 9.00f, -0.97f }, -2.57f, 20.01f, true, Grip::Shaft },
            { "meshes/tr/w/tr_w_iron_javelin_01.nif", { 0.29f, 0.00f, -0.05f }, -28.15f, 45.57f, true, Grip::Shaft },
            { "meshes/tr/w/tr_w_iron_star.nif", { 1.90f, 0.65f, -1.36f }, -6.12f, 7.42f, false, Grip::Edge },
            { "meshes/tr/w/tr_w_iron_tknife_02.nif", { 1.35f, 0.67f, -1.50f }, -2.53f, 21.58f, true, Grip::Blade },
            { "meshes/tr/w/tr_w_mithril_knife.nif", { 1.66f, 0.58f, -1.32f }, -2.62f, 22.67f, true, Grip::Blade },
            { "meshes/tr/w/tr_w_nordic_bolt.nif", { 0.00f, -8.00f, 0.03f }, -19.30f, 1.47f, false, Grip::Shaft },
            { "meshes/tr/w/tr_w_nordic_dart.nif", { 1.28f, 7.00f, -1.13f }, -1.78f, 14.82f, true, Grip::Shaft },
            { "meshes/tr/w/tr_w_nordic_knife.nif", { 2.12f, -1.24f, -1.29f }, -4.44f, 27.01f, true, Grip::Blade },
            { "meshes/tr/w/tr_w_orcish_dart.nif", { 1.44f, 10.00f, -1.17f }, -1.50f, 15.05f, true, Grip::Shaft },
            { "meshes/tr/w/tr_w_orcish_knife.nif", { 2.06f, -0.26f, -1.44f }, -3.46f, 27.11f, true, Grip::Blade },
            { "meshes/tr/w/tr_w_orcish_star.nif", { 1.65f, 0.13f, -1.59f }, -6.06f, 6.07f, false, Grip::Edge },
            { "meshes/tr/w/tr_w_silver_javelin_01.nif", { 0.25f, 0.00f, -0.03f }, -28.15f, 45.57f, true, Grip::Shaft },
            { "meshes/tr/w/tr_w_silver_knife.nif", { 2.04f, 0.65f, -1.65f }, -2.55f, 25.37f, true, Grip::Blade },
            { "meshes/va/w/va_w_wenbone_dart.nif", { 0.97f, 12.00f, 0.00f }, -2.64f, 23.21f, true, Grip::Shaft },
            { "meshes/va/w/va_w_wenbone_knife.nif", { 1.30f, 0.97f, -1.53f }, -2.23f, 20.71f, true, Grip::Blade },
            { "meshes/va/w/va_w_wenbone_star.nif", { 1.40f, 1.55f, -1.39f }, -5.48f, 6.47f, false, Grip::Edge },
            { "meshes/w/w_art_azurastar .nif", { 1.90f, 0.06f, -1.38f }, -3.84f, 7.72f, false, Grip::Edge },
            { "meshes/w/w_chitin_star.nif", { 1.35f, 0.52f, -1.40f }, -4.61f, 6.11f, false, Grip::Edge },
            { "meshes/w/w_dagger_dragon.nif", { 0.06f, 24.33f, 0.44f }, -6.99f, 27.53f, false, Grip::Blade },
            { "meshes/w/w_dart_daedric.nif", { 0.86f, 16.00f, -0.26f }, -2.30f, 19.26f, true, Grip::Shaft },
            { "meshes/w/w_dart_ebony.nif", { 0.84f, 12.00f, -1.20f }, -3.10f, 22.33f, true, Grip::Shaft },
            { "meshes/w/w_dart_silver.nif", { 1.44f, 7.50f, -1.16f }, -1.98f, 15.86f, true, Grip::Shaft },
            { "meshes/w/w_dart_steel.nif", { 0.89f, 7.00f, -1.17f }, -1.77f, 17.85f, true, Grip::Shaft },
            { "meshes/w/w_dwarvenspheredart.nif", { 0.05f, 0.48f, 0.00f }, -5.75f, 28.78f, false, Grip::Shaft },
            { "meshes/w/w_knife_glass.nif", { 1.17f, 0.88f, -1.94f }, -2.32f, 22.26f, true, Grip::Blade },
            { "meshes/w/w_knife_iron.nif", { 1.35f, 0.67f, -1.50f }, -2.53f, 21.58f, true, Grip::Blade },
            { "meshes/w/w_silver_spear.nif", { 0.08f, 0.00f, -0.01f }, -53.95f, 53.95f, false, Grip::Shaft },
            { "meshes/w/w_silver_star.nif", { 1.90f, 0.26f, -1.60f }, -3.55f, 7.93f, false, Grip::Edge },
            { "meshes/w/w_star_ebony.nif", { 1.60f, 0.52f, -1.46f }, -4.69f, 6.92f, false, Grip::Edge },
            { "meshes/w/w_star_glass.nif", { 2.40f, 0.58f, -1.33f }, -5.91f, 6.98f, false, Grip::Edge },
            { "meshes/w/w_steel_knife.nif", { 1.69f, 0.47f, -1.36f }, -2.73f, 26.11f, true, Grip::Blade },
            { "meshes/w/w_steel_star .nif", { 1.90f, 0.06f, -1.38f }, -3.84f, 7.72f, false, Grip::Edge },
        };
    }

    const ThrownWeaponModel* getThrownWeaponModel(VFS::Path::NormalizedView model)
    {
        const auto it = std::ranges::lower_bound(sThrownModels, model.value(), {}, &ThrownWeaponModel::mPath);
        return it != std::end(sThrownModels) && it->mPath == model.value() ? it : nullptr;
    }

    ThrownWeaponMount::ThrownWeaponMount(const ThrownWeaponModel& model, Rig rig, const Animation& animation)
        : mGrip(model.mGrip)
        , mFlight(model.mBackward ? osg::PI : 0., osg::Z_AXIS)
        , mStart(animation.getTextKeyTime("throwweapon: shoot max attack"))
        , mRelease(animation.getTextKeyTime("throwweapon: shoot release"))
    {
        // The procedural hand turns palm down, with +Y along the fingers.
        // The original hand rigs have +Y across the knuckles instead.
        const bool knife = model.mKind == Grip::Blade;
        if (rig == Rig::Thrower)
        {
            mPinch.set(1.f, .9f, -1.35f);
            if (model.mKind == Grip::TransverseAxe)
                mHeld.makeRotate(osg::PI_2, osg::Y_AXIS);
            else if (knife)
            {
                // Seat the point behind the curled fingers, between palm and thumb.
                mPinch.set(1.f, -.6f, -.75f);
                // mFlight accounts for reversed blades. Point the handle
                // along -X and undo the thrower's 25 degree ready pronation
                // so long handles clear the face on the way to the windup.
                mHeld = osg::Quat(-osg::PI_2, osg::Z_AXIS)
                    * osg::Quat(osg::DegreesToRadians(25.), osg::Y_AXIS);
            }
            else if (model.mMaxY - model.mMinY > 40.f)
                mHeld.makeRotate(.55, osg::Z_AXIS);
        }
        else
        {
            mPinch = rig == Rig::FirstPerson ? osg::Vec3f(.7f, .1f, -1.2f) : osg::Vec3f(1.f, .1f, -1.35f);
            if (model.mKind == Grip::TransverseAxe)
                mHeld.makeRotate(-osg::PI_2, osg::X_AXIS);
            else if (knife)
                mHeld.makeRotate(osg::PI, osg::Z_AXIS);
            if (rig == Rig::FirstPerson)
            {
                // Inverse Weapon Bone frame at event 2132 in the first-person
                // throw. Correct roll as well as aim so flat blades stay flat.
                mReleased.set(osg::Matrixf(
                    .128717f, .248883f, .959942f, 0.f,
                    .991323f, -.058328f, -.117802f, 0.f,
                    .026673f, .966775f, -.254231f, 0.f,
                    0.f, 0.f, 0.f, 1.f));
            }
            else
                mReleased.makeRotate(-osg::PI_2, osg::Y_AXIS);
        }
        update(-1.f);
    }

    void ThrownWeaponMount::update(float time)
    {
        // After release the empty hand returns to the grip before reattachment.
        const float u = mStart >= 0.f && mStart < mRelease && time < mRelease
            ? std::clamp((time - mStart) / (mRelease - mStart), 0.f, 1.f) : 0.f;
        osg::Quat rotation;
        rotation.slerp(u * u * (3.f - 2.f * u), mHeld, mReleased);
        setMatrix(osg::Matrixf::translate(-mGrip) * osg::Matrixf::rotate(mFlight * rotation)
            * osg::Matrixf::translate(mPinch));
    }

    osg::Vec3f ThrownWeaponMount::launchOrigin(const osg::Matrixf& world, const osg::Quat& aim) const
    {
        // The text key can fire between rendered poses. Preserve the contact
        // point while switching to the exact launch pitch and yaw.
        return mGrip * world - (mFlight * aim) * mGrip;
    }
}
