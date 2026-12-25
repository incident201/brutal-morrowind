#ifndef GAME_RENDER_ACTORANIMATION_H
#define GAME_RENDER_ACTORANIMATION_H

#include "../mwworld/detachedfragment.hpp"
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <osg/StateSet>
#include <osg/ref_ptr>

#include <components/vfs/pathutil.hpp>

#include "../mwworld/containerstore.hpp"

#include "animation.hpp"
#include "npcblood.hpp"

namespace osg
{
    class Node;
    class NodeVisitor;
}

namespace ESM
{
    struct ReleasedEquipmentState;
}

namespace MWWorld
{
    class ConstPtr;
}

namespace SceneUtil
{
    class LightSource;
    class LightListCallback;
}

namespace MWRender
{
    struct DecapitationGeometry;
    struct LimbSeveringGeometry;
    struct CutSources;
    struct CutLayout;

    class ActorAnimation : public Animation, public MWWorld::ContainerStoreListener
    {
    public:
        ActorAnimation(
            const MWWorld::Ptr& ptr, osg::ref_ptr<osg::Group> parentNode, Resource::ResourceSystem* resourceSystem);
        virtual ~ActorAnimation();

        void itemAdded(const MWWorld::ConstPtr& item, int count) override;
        void itemRemoved(const MWWorld::ConstPtr& item, int count) override;
        virtual bool isArrowAttached() const { return false; }
        bool severWrists(unsigned handMask = 3u);
        void setSeveredHandPose(unsigned side, const osg::Matrixf& transform);
        bool useShieldAnimations() const override;
        bool updateCarriedLeftVisible(ESM::RefId weaptype) const override;

        osg::Vec3f runAnimation(float duration) override;
        void removeFromScene() override;
        void restoreTransientPose() override;
        virtual void restoreGuardPoses() {}
        void restoreGuardAndHitPoses();
        void applyHitPose();
        void addHitImpulse(const osg::Vec3f& point, const osg::Vec3f& direction, int part, float force,
            const std::optional<osg::Vec3f>& heavySource);

        virtual bool canSeverLegs() const;
        void clearCuts();
        std::string getCutLayout() const;
        bool restoreCutLayout(unsigned mask, std::string_view data);
        std::string getHeadCutPoseData() const;
        bool restoreHeadCutPoseData(std::string_view data);
        bool setHeadSevered(bool severed);
        bool setTorsoSevered(bool severed);
        bool setLimbsSevered(unsigned mask);
        unsigned getSeveredLimbsMask() const;
        bool isHeadSevered() const;
        bool isTorsoSevered() const;
        std::map<std::string, double> getDecapitationStats() const;
        std::map<std::string, osg::Vec3f> getDecapitationSurfacesForAudit() const;
        std::map<std::string, double> getBisectionStats() const;
        std::map<std::string, osg::Vec3f> getBisectionSurfacesForAudit() const;
        std::map<std::string, double> getLimbSeveringStats() const;
        std::map<std::string, osg::Vec3f> getLimbSeveringSurfacesForAudit() const;
        std::map<std::string, osg::Vec3f> getDetachedBoundsForAudit(unsigned fragment) const;
        osg::Node* getDetachedHeadNode() const;
        const LimbSeveringGeometry* getDetachedLimbGeometry() const { return mLimbSevering.get(); }
        std::vector<osg::Node*> getDetachedFragmentNodes(unsigned fragment) const;
        void setDetachedVisibility(float torsoAlpha, const MWWorld::DetachedFragmentValues& fragmentAlphas);
        void clearDetachedVisibility();
        bool hasDetachedVisibility() const { return mDismemberedVisibility.valid(); }
        bool requiresActiveRagdollBounds() const override
        {
            return mDismemberedVisibility.valid() || isHeadSevered() || isTorsoSevered() || getSeveredLimbsMask() != 0;
        }
        bool isVisibleForIntersection(const osg::NodePath& path) const;
        float getTorsoVisibilityAlpha() const;
        std::map<unsigned, float> getDetachedVisibilityAlphas() const;
        std::size_t getDetachedVisibilityValidNodes() const;
        void startCutBloodFlow(float intensityScale = 1.f);
        void startBisectionBloodFlow(float intensityScale = 1.f);
        void startLimbSeveringBloodFlow(float intensityScale = 1.f);
        std::optional<CutPoolPoint> getCutPoolPoint(BloodPoolOutlet outlet) const;
        virtual bool addBloodDecal(const osg::Vec3f& position, const osg::Vec3f& outward,
            std::string_view kind, bool power, int hitPart = -1);
        virtual std::string getBloodDecalData() const;
        virtual void refreshBloodDecals();
        virtual bool restoreBloodDecals(std::string_view data, bool merge = false);
        virtual std::map<std::string, double> getBloodDecalStats() const;
        virtual std::shared_ptr<const ESM::ReleasedEquipmentState> captureReleasedEquipment(
            int slot, const osg::Matrixf& itemRoot, float mass, float& maxWorldVertexError) const
        {
            return {};
        }
        virtual osg::Matrixf getShieldReleaseTransform(const osg::Matrixf& releasedRoot) const { return {}; }
        virtual bool getReleasedEquipmentOwnerIsLeft(int slot) const { return false; }

    protected:
        struct CutBloodFlow;
        std::shared_ptr<CutBloodFlow> mCutBloodFlow;
        class DismemberedVisibilityCallback;
        osg::ref_ptr<DismemberedVisibilityCallback> mDismemberedVisibility;
        struct CreatureBloodDecals;
        std::shared_ptr<CreatureBloodDecals> mCreatureBloodDecals;
        void prewarmCreatureBloodDecals();
        void rebuildCreatureBloodDecals();
        void transferCreatureBloodDecalsToLimbs(LimbSeveringGeometry& target, bool bindSources = false);
        void updateCutBloodFlow(float dt);
        void emitCutBloodFlow(osg::NodeVisitor& visitor);
        void clearCutBloodFlow();
        struct HitPose;
        std::shared_ptr<HitPose> mHitPose;
        void updateHitPose(float dt);
        void clearHitPose();
        void updateActorPose(float dt);

        std::optional<osg::Matrixf> mRestoredHeadInNeck;
        std::unique_ptr<DecapitationGeometry> mDecapitation;
        std::unique_ptr<LimbSeveringGeometry> mLimbSevering;
        std::unique_ptr<CutLayout> mStandaloneCut;
        unsigned mCutSeed = 0;
        unsigned mFailedCutMask = 0;
        unsigned mFailedFixedCutMask = 0;
        unsigned mFailedLegCutMask = 0;
        std::uint64_t mFailedLegPoseHash = 0;
        unsigned cutSeed();
        void rememberHeadCut();
        int mDecapitationFailure = 0;
        int mLimbSeveringFailure = 0;
        osg::ref_ptr<osg::StateSet> mDecapitationCapState;
        osg::ref_ptr<osg::StateSet> mDecapitationHeadCapState;
        std::size_t mDecapitationPrewarmQueued = 0;
        std::size_t mDecapitationWarmDrawn = 0, mDecapitationWarmTimedOut = 0, mDecapitationWarmDrawables = 0;

        bool prewarmDecapitationMaterial();
        virtual bool canPrewarmDecapitationMaterial() const;
        virtual bool hasPendingDecapitationWarm() const { return false; }
        virtual unsigned getLimbReplacedPartMask() const { return 0; }
        virtual std::vector<const osg::Node*> getDismembermentExcludedRoots() const;
        // Modular NPCs can use existing part boundaries for a single cut.
        // Continuous creature skins always use the shared partition.
        virtual bool rebuildStandaloneHead(bool = false) { return false; }
        virtual bool collectCutSources(CutSources& out);
        virtual void commitCutSources(const CutSources&) {}
        virtual void bindCutDecals(LimbSeveringGeometry& geometry);
        unsigned cutMask() const;
        bool rebuildCuts(unsigned mask, const CutLayout* restored = nullptr);
        std::map<std::string, double> combinedCutStats(unsigned bit) const;
        std::map<std::string, osg::Vec3f> cutSurfaces(unsigned mask) const;
        void refreshDetachedVisibilityNodes();

        osg::Group* getBoneByName(std::string_view boneName) const;
        void updateHolsteredWeapon(bool showHolsteredWeapons);
        void updateHolsteredShield(bool showCarriedLeft);
        void updateQuiver();
        VFS::Path::Normalized getShieldMesh(const MWWorld::ConstPtr& shield, bool female) const;
        virtual std::string getSheathedShieldMesh(const MWWorld::ConstPtr& shield) const;
        std::string_view getHolsteredWeaponBoneName(const MWWorld::ConstPtr& weapon);

        PartHolderPtr attachMesh(
            VFS::Path::NormalizedView model, std::string_view bonename, const osg::Vec4f* glowColor = nullptr);

        osg::ref_ptr<osg::Node> attach(VFS::Path::NormalizedView model, std::string_view bonename,
            std::string_view bonefilter, bool isLight, bool allowLeftMirror = true);

        PartHolderPtr mScabbard;
        PartHolderPtr mHolsteredShield;

    private:
        void addHiddenItemLight(const MWWorld::ConstPtr& item, const ESM::Light* esmLight);
        void removeHiddenItemLight(const MWWorld::ConstPtr& item);
        void resetControllers(osg::Node* node);
        void removeFromSceneImpl();

        typedef std::map<MWWorld::ConstPtr, osg::ref_ptr<SceneUtil::LightSource>> ItemLightMap;
        ItemLightMap mItemLights;
    };

}

#endif
