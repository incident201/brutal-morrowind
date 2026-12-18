#ifndef OPENMW_MWRENDER_PROJECTILEMODEL_H
#define OPENMW_MWRENDER_PROJECTILEMODEL_H

#include <osg/MatrixTransform>

#include <components/vfs/pathutil.hpp>

namespace MWRender
{
    class Animation;

    struct ThrownWeaponModel
    {
        enum class Grip { Blade, Shaft, Edge, TransverseAxe };
        std::string_view mPath;
        osg::Vec3f mGrip;
        float mMinY;
        float mMaxY;
        bool mBackward;
        Grip mKind;
    };

    const ThrownWeaponModel* getThrownWeaponModel(VFS::Path::NormalizedView model);

    inline bool projectileModelFacesBackward(VFS::Path::NormalizedView model)
    {
        const auto* weapon = getThrownWeaponModel(model);
        return weapon && weapon->mBackward;
    }

    // One point of contact for the whole motion. Each rig turns about that
    // point to deliver the projectile in its flight frame at the release key.
    class ThrownWeaponMount final : public osg::MatrixTransform
    {
    public:
        enum class Rig { Thrower, FirstPerson, Native };
        ThrownWeaponMount(const ThrownWeaponModel& model, Rig rig, const Animation& animation);
        void update(float time);
        osg::Vec3f launchOrigin(const osg::Matrixf& world, const osg::Quat& aim) const;

    private:
        osg::Vec3f mGrip, mPinch;
        osg::Quat mFlight, mHeld, mReleased;
        float mStart, mRelease;
    };
}

#endif
