#ifndef GAME_RENDER_CREATUREANIMATION_H
#define GAME_RENDER_CREATUREANIMATION_H

#include "../mwworld/inventorystore.hpp"
#include "weaponactoranimation.hpp"

namespace MWWorld
{
    class Ptr;
}

namespace MWRender
{
    class CreatureAnimation : public ActorAnimation
    {
    public:
        CreatureAnimation(
            const MWWorld::Ptr& ptr, const std::string& model, Resource::ResourceSystem* resourceSystem, bool animated);
        virtual ~CreatureAnimation() {}
    };

    // For creatures with weapons and shields
    // Animation is already virtual anyway, so might as well make a separate class.
    // Most creatures don't need weapons/shields, so this will save some memory.
    class CreatureWeaponAnimation : public WeaponActorAnimation, public MWWorld::InventoryStoreListener
    {
    public:
        CreatureWeaponAnimation(
            const MWWorld::Ptr& ptr, const std::string& model, Resource::ResourceSystem* resourceSystem, bool animated);
        ~CreatureWeaponAnimation() override;

        void removeFromScene() override;
        void restoreTransientPose() override;

        void equipmentChanged() override;
        void reloadBrutalAnimations() override;
        osg::Node* getPartNode(ESM::PartReferenceType part) const override;
        int getPartForNodePath(const osg::NodePath& path) const override;

        bool getWeaponsShown() const override { return mShowWeapons; }
        void showWeapons(bool showWeapon) override;

        bool getCarriedLeftShown() const override { return mShowCarriedLeft; }
        void showCarriedLeft(bool show) override;

        void updateParts();

        void updatePart(PartHolderPtr& scene, int slot);

        void attachArrow() override;
        void detachArrow() override;
        void releaseArrow(float attackStrength, float attackWindUp) override;
        // WeaponAnimation
        osg::Group* getArrowBone() override;
        osg::Node* getWeaponNode() override;
        Resource::ResourceSystem* getResourceSystem() override;
        void showWeapon(bool show) override { showWeapons(show); }
        void setWeaponGroup(const std::string& group, bool relativeDuration) override
        {
            mWeaponAnimationTime->setGroup(group, relativeDuration);
        }

        void addControllers() override;

        osg::Vec3f runAnimation(float duration) override;

        /// A relative factor (0-1) that decides if and how much the skeleton should be pitched
        /// to indicate the facing orientation of the character.
        void setPitchFactor(float factor) override { mPitchFactor = factor; }

        std::shared_ptr<const ESM::ReleasedEquipmentState> captureReleasedEquipment(int slot,
            const osg::Matrixf& itemRoot, float mass, float& maxWorldVertexError) const override;
        osg::Matrixf getShieldReleaseTransform(const osg::Matrixf& releasedRoot) const override;
        bool getReleasedEquipmentOwnerIsLeft(int slot) const override;

    protected:
        bool isArrowAttached() const override;
        std::vector<const osg::Node*> getDismembermentExcludedRoots() const override;

    private:
        bool hasHumanoidRig() const;
        bool skipAdditionalAnimation(const VFS::Path::Normalized& kf) const override;
        void updateMeleeSelection();
        bool mOneHandClipsLoaded = false;
        PartHolderPtr mWeapon;
        PartHolderPtr mShield;
        VFS::Path::Normalized mWeaponModel;
        VFS::Path::Normalized mShieldModel;
        bool mShowWeapons;
        bool mShowCarriedLeft;

        std::shared_ptr<WeaponAnimationTime> mWeaponAnimationTime;
    };
}

#endif
