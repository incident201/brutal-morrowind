#ifndef GAME_RENDER_ANIMATION_H
#define GAME_RENDER_ANIMATION_H

#include "animationpriority.hpp"
#include "animblendcontroller.hpp"
#include "blendmask.hpp"
#include "bonegroup.hpp"

#include "../mwworld/movementdirection.hpp"
#include "../mwworld/ptr.hpp"

#include <components/misc/strings/algorithm.hpp>
#include <components/sceneutil/animblendrules.hpp>
#include <components/sceneutil/controller.hpp>
#include <components/sceneutil/nodecallback.hpp>
#include <components/sceneutil/textkeymap.hpp>
#include <components/sceneutil/util.hpp>
#include <components/vfs/pathutil.hpp>

#include <osg/MatrixTransform>
#include <osg/observer_ptr>
#include <atomic>
#include <map>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace ESM
{
    struct Creature;
    struct Light;
    struct MagicEffect;
}

namespace Resource
{
    class ResourceSystem;
}

namespace SceneUtil
{
    struct KeyframeHolder;
    class KeyframeController;
    class LightSource;
    class LightListCallback;
    class Skeleton;
    struct LightCommon;
}

namespace MWRender
{

    struct ProjectileContact
    {
        osg::Vec3f mPosition;
        osg::Vec3f mNormal;
        int mPart = -1;
    };

    enum class ProjectileAttachment
    {
        NoSurface,
        Attached,
        Crowded,
    };

    struct NpcAnimationClip;
    class CorpseBatcher;
    class ResetAccumRootCallback;
    class RotateController;
    class TransparencyUpdater;

    using ActiveControllersVector = std::vector<std::pair<osg::ref_ptr<osg::Node>, osg::ref_ptr<osg::Callback>>>;

    class EffectAnimationTime : public SceneUtil::ControllerSource
    {
    private:
        float mTime;

    public:
        float getValue(osg::NodeVisitor* nv) override;

        void addTime(float duration);
        void resetTime(float time);
        float getTime() const;

        EffectAnimationTime()
            : mTime(0)
        {
        }
    };

    struct WeaponSweepResult;

    /// @brief Detaches the node from its parent when the object goes out of scope.
    class PartHolder
    {
    public:
        PartHolder(osg::ref_ptr<osg::Node> node, VFS::Path::NormalizedView model);

        ~PartHolder();

        const osg::ref_ptr<osg::Node>& getNode() const { return mNode; }

        const VFS::Path::Normalized& getModel() const { return mModel; }

    private:
        osg::ref_ptr<osg::Node> mNode;
        VFS::Path::Normalized mModel;

        void operator=(const PartHolder&);
        PartHolder(const PartHolder&);
    };
    using PartHolderPtr = std::unique_ptr<PartHolder>;

    struct EffectParams
    {
        std::string mModelName; // Just here so we don't add the same effect twice
        std::shared_ptr<EffectAnimationTime> mAnimTime;
        float mMaxControllerLength;
        std::string mEffectId;
        bool mLoop;
        std::string mBoneName;
        osg::observer_ptr<osg::Group> mInsertRoot;
        osg::observer_ptr<osg::Node> mRagdollTrackBone;
        std::shared_ptr<bool> mRagdollActive;
        osg::Vec3f mBaseOffset;
        osg::Vec3f mStandingTrackLocal;
        bool mTrackRagdollTorso = false;
    };

    // Scene graph callbacks hold osg::observer_ptrs and lock them for each traversal.
    class Animation : public osg::Referenced
    {
    public:
        using BlendMask = MWRender::BlendMask;
        using BoneGroup = MWRender::BoneGroup;
        using AnimPriority = MWRender::AnimPriority;

        class TextKeyListener
        {
        public:
            virtual void handleTextKey(
                std::string_view groupname, SceneUtil::TextKeyMap::ConstIterator key, const SceneUtil::TextKeyMap& map)
                = 0;

            // The weapon is sampled after the pose and camera callbacks.
            virtual void finishSwordWallSweep(bool /*blocked*/) {}
            virtual void onWeaponSweepSampled(
                std::uint64_t /*swing*/, const WeaponSweepResult& /*result*/, bool /*wallBlocked*/) {}

            virtual ~TextKeyListener() = default;
        };

        void setTextKeyListener(TextKeyListener* listener);

        virtual bool updateCarriedLeftVisible(ESM::RefId weaptype) const { return false; }

        // Only the separate player torso/legs opt into visual crouch crossfades.
        virtual bool useBodyCrouchTransitions() const { return false; }
        virtual bool usePrimaryCrouchTransitions() const { return false; }
        virtual bool consumeSkipHeldGripBlend() { return false; }

        typedef std::unordered_map<std::string, osg::ref_ptr<osg::MatrixTransform>, Misc::StringUtils::CiHash,
            Misc::StringUtils::CiEqual>
            NodeMap;

    protected:
        class AnimationTime : public SceneUtil::ControllerSource
        {
        private:
            std::shared_ptr<float> mTimePtr;

        public:
            void setTimePtr(std::shared_ptr<float> time) { mTimePtr = std::move(time); }
            std::shared_ptr<float> getTimePtr() const { return mTimePtr; }

            float getValue(osg::NodeVisitor* nv) override;
        };

        class NullAnimationTime : public SceneUtil::ControllerSource
        {
        public:
            float getValue(osg::NodeVisitor* nv) override { return 0.f; }
        };

        struct AnimSource;

        struct AnimState
        {
            std::shared_ptr<AnimSource> mSource;
            float mStartTime = 0;
            float mEntryTime = 0;
            float mLoopStartTime = 0;
            float mLoopStopTime = 0;
            float mStopTime = 0;

            std::shared_ptr<float> mTime = std::make_shared<float>(0.0f);
            float mSpeedMult = 1;

            bool mPlaying = false;
            bool mLoopingEnabled = true;
            uint32_t mLoopCount = 0;

            AnimPriority mPriority{ 0 };
            int mBlendMask = 0;
            bool mAutoDisable = true;

            std::string mGroupname;
            std::string mStartKey;
            std::string mStopKey;

            float getCompletion() const;
            float getTime() const { return *mTime; }
            void setTime(float time) { *mTime = time; }
            bool blendMaskContains(size_t blendMask) const { return (mBlendMask & (1 << blendMask)); }
            bool shouldLoop() const { return getTime() >= mLoopStopTime && mLoopingEnabled && mLoopCount > 0; }
        };

        typedef std::map<std::string, AnimState, std::less<>> AnimStateMap;

        /// Loop markers of a state's group in its own source, within the state's start..stop range.
        /// Falls back to start..stop when the group has no loop markers.
        std::pair<float, float> getLoopRange(const AnimState& state) const;
        AnimStateMap mStates;

        typedef std::vector<std::shared_ptr<AnimSource>> AnimSourceList;
        AnimSourceList mAnimSources;
        using KeyframeList = std::vector<std::shared_ptr<const SceneUtil::KeyframeHolder>>;
        void appendKeyframes(KeyframeList& out) const;

        std::unordered_set<std::string_view> mSupportedAnimations;
        // Only groups from the selected weapon set. Never advertise cached
        // melee clips to scripts after a creature switched to a bow or spell.
        std::unordered_set<std::string_view> mNpcMeleeGroups;
        mutable std::vector<std::pair<std::string, MWWorld::MovementDirectionFlags>> mSupportedDirections;

        osg::ref_ptr<osg::Group> mInsert;

        struct StuckProjectile
        {
            osg::observer_ptr<osg::Group> mParent;
            osg::ref_ptr<osg::MatrixTransform> mNode;
            ESM::RefId mItem;
            std::string mBone;
            osg::Vec3f mTipInParent;
            std::uint64_t mAttackId = 0; // Transient, used only while resolving a guided hit.
        };
        std::vector<StuckProjectile> mStuckProjectiles;
        // Phase-matched (playing, original) key times per group and playing source.
        struct GroupTimeMap
        {
            std::vector<std::pair<float, float>> mTable;
            std::vector<std::pair<float, float>> mFastBowTable;
            float mPlayingStart = 0.f;
            float mOriginalStart = 0.f;
        };
        mutable std::map<std::pair<std::string, const AnimSource*>, GroupTimeMap, std::less<>> mGroupTimeMaps;
        float mStuckProjectileCheck = 0.f;
        /// Remove stuck missiles whose items are no longer carried.
        void syncStuckProjectiles();
        void saveBodyProjectiles() const;
        void restoreBodyProjectiles();
        void restoreStuckProjectile(osg::Group& parent, const ESM::RefId& item, const osg::Matrixf& transform,
            std::string_view bone = {});
        void mountProjectile(osg::Node& projectile, osg::Group& parent, const osg::Matrixf& transform,
            const ESM::RefId& item, std::string_view bone, float modelTip);
        ProjectileAttachment addStuckProjectile(VFS::Path::NormalizedView model, const osg::Vec3f& tipPosition,
            const osg::Vec3f& flight, const ESM::RefId& item, osg::Group& parent, const osg::Matrixf& parentToWorld,
            std::string_view bone = {});

        osg::ref_ptr<osg::Group> mObjectRoot;
        SceneUtil::Skeleton* mSkeleton;

        // The node expected to accumulate movement during movement animations.
        osg::ref_ptr<osg::Node> mAccumRoot;

        // The controller animating that node.
        osg::ref_ptr<SceneUtil::KeyframeController> mAccumCtrl;

        // Used to reset the position of the accumulation root every frame - the movement should be applied to the
        // physics system
        osg::ref_ptr<ResetAccumRootCallback> mResetAccumRootCallback;

        // Keep track of controllers that we added to our scene graph.
        // We may need to rebuild these controllers when the active animation groups / sources change.
        ActiveControllersVector mActiveControllers;

        // Keep track of the animation controllers for easy access
        std::map<osg::ref_ptr<osg::Node>, osg::ref_ptr<NifAnimBlendController>> mAnimBlendControllers;
        std::map<osg::ref_ptr<osg::Node>, osg::ref_ptr<BoneAnimBlendController>> mBoneAnimBlendControllers;

        std::shared_ptr<AnimationTime> mAnimationTimePtr[sNumBlendMasks];

        mutable std::mutex mNodeMapMutex;
        mutable NodeMap mNodeMap;
        mutable std::atomic<bool> mNodeMapCreated{ false };
        struct RagdollBoneCacheEntry
        {
            std::string name;
            osg::observer_ptr<osg::MatrixTransform> node;
            osg::observer_ptr<osg::Node> parent;
            bool hasNode = false;
            bool hasParent = false;
            int parentCacheIdx = -1;
        };
        mutable std::vector<RagdollBoneCacheEntry> mRagdollBoneNodeCache;
        mutable unsigned int mRagdollCacheStructureVersion = 0;
        bool mRagdollPose = false;
        bool mRagdollAsleep = false;
        enum class CorpseBatchState { Unregistered, Pending, Published };
        CorpseBatchState mCorpseBatchState = CorpseBatchState::Unregistered;
        unsigned char mSnapshotRetryDelay = 0;
        unsigned mRagdollSleepFrames = 0;
        CorpseBatcher* mCorpseBatcher = nullptr;
        std::shared_ptr<float> mRagdollRecoveryProgress;
        float mRagdollRecoveryDuration=0.f;
        float mRagdollRecoveryExtensionBudget = 0.f;
        ActiveControllersVector mRagdollRecoveryControllers;
        ActiveControllersVector mRagdollEmbeddedControllers;
        int mRequestedActive = 2;
        std::vector<std::pair<osg::ref_ptr<osg::MatrixTransform>, osg::Matrixf>> mRagdollLocalPose;
        std::shared_ptr<bool> mRagdollActive = std::make_shared<bool>(false);

        MWWorld::Ptr mPtr;

        Resource::ResourceSystem* mResourceSystem;

        osg::Vec3f mAccumulate;

        TextKeyListener* mTextKeyListener;

        osg::ref_ptr<RotateController> mHeadController;
        osg::ref_ptr<RotateController> mSpineController;
        osg::ref_ptr<RotateController> mRootController;
        float mHeadYawRadians;
        float mHeadPitchRadians;
        float mUpperBodyYawRadians;
        float mLegsYawRadians;
        float mBodyPitchRadians;

        osg::ref_ptr<RotateController> addRotateController(std::string_view bone);
        void updateRotationControllers();
        bool usesNpcCombatPoseHistory() const;
        std::optional<Nif::Matrix3> mNpcRootBindRotation;
        osg::ref_ptr<osg::Callback> mUnkeyedNpcRoot;

        bool mHasMagicEffects;

        osg::ref_ptr<SceneUtil::LightSource> mGlowLight;
        osg::ref_ptr<SceneUtil::GlowUpdater> mGlowUpdater;
        std::vector<osg::observer_ptr<SceneUtil::GlowUpdater>> mEquipmentGlowUpdaters;
        void registerEquipmentGlow(SceneUtil::GlowUpdater* updater);
        osg::ref_ptr<TransparencyUpdater> mTransparencyUpdater;
        osg::ref_ptr<SceneUtil::LightSource> mExtraLightSource;

        float mAlpha;
        float mActorFade;

        mutable std::map<std::string, float, std::less<>> mAnimVelocities;

        // Sources from animations/brutal_npc_wounded/ take part only while this is set.
        bool mBrutalWounded = false;
        bool mNpcCombatWalking = false;
        // Only a compatible creature currently equipped for melee may consume
        // imported NPC groups. Spells, bows and other creatures retain their clips.
        bool mCreatureMelee = false;
        // A custom rig can borrow selected full-body actions without replacing
        // its own attacks, locomotion, hit reactions or guard geometry.
        uint8_t mCreatureSpecialCaps = 0;
        // Only bind the family an NPC actually equips. Controllers are local to the skeleton.
        std::string mNpcPairedFamily;
        float mNpcWeaponTip = 0.f;
        float mNpcWeaponButt = 0.f;
        void selectNpcMeleeFamily(std::string_view family, const std::string& model);
        bool sourceInUse(const AnimSource& source) const;
        std::optional<float> findTextKeyTime(std::string_view prefix) const;

        osg::ref_ptr<SceneUtil::LightListCallback> mLightListCallback;

        bool mPlayScriptedOnly;
        bool mRequiresBoneMap;
        // Secondary body sync installs its complete visual state map atomically.
        bool mDeferActiveGroupReset = false;
        bool mDeferredActiveGroupReset = false;

        const NodeMap& getNodeMap() const;

        /* Sets the appropriate animations on the bone groups based on priority by finding
         * the highest priority AnimationStates and linking the appropriate controllers stored
         * in the AnimationState to the corresponding nodes.
         */
        void resetActiveGroups();

        size_t detectBlendMask(const osg::Node* node, const std::string& controllerName) const;

        /* Updates the position of the accum root node for the given time, and
         * returns the wanted movement vector from the previous time. */
        void updatePosition(float oldtime, float newtime, osg::Vec3f& position);

        /* Resets the animation to the time of the specified start marker, without
         * moving anything, and set the end time to the specified stop marker. If
         * the marker is not found, or if the markers are the same, it returns
         * false.
         */
        static bool reset(AnimState& state, const SceneUtil::TextKeyMap& keys, std::string_view groupname,
            std::string_view start, std::string_view stop, float startpoint, bool loopfallback);

        void handleTextKey(AnimState& state, std::string_view groupname, SceneUtil::TextKeyMap::ConstIterator key,
            const SceneUtil::TextKeyMap& map);
        /// Returns false if a text-key listener removed or replaced the playing state.
        bool handleTextKeys(AnimState& state, SceneUtil::TextKeyMap::ConstIterator& key);
        osg::Vec3f advanceAnimationStates(float duration);

        /** Sets the root model of the object.
         *
         * Note that you must make sure all animation sources are cleared before resetting the object
         * root. All nodes previously retrieved with getNode will also become invalidated.
         * @param forceskeleton Wrap the object root in a Skeleton, even if it contains no skinned parts. Use this if
         * you intend to add skinned parts manually.
         * @param baseonly If true, then any meshes or particle systems in the model are ignored
         *      (useful for NPCs, where only the skeleton is needed for the root, and the actual NPC parts are then
         * assembled from separate files).
         */
        void setObjectRoot(const std::string& model, bool forceskeleton, bool baseonly, bool isCreature);

        void loadAdditionalAnimations(VFS::Path::NormalizedView model, const std::string& baseModel);
        // Lets a subclass leave out single clips of an additional-animation folder.
        virtual bool skipAdditionalAnimation(const VFS::Path::Normalized& kf) const { return false; }

        /** Adds the keyframe controllers in the specified model as a new animation source.
         * @note Later added animation sources have the highest priority when it comes to finding a particular
         * animation.
         * @param kfname The file to add the keyframes for. Note that the .nif file extension will be replaced with .kf.
         * @param baseModel The filename of the mObjectRoot, only used for error messages.
         */
        void addAnimSource(std::string_view model, const std::string& baseModel);
        struct AnimSourceBatch;
        std::shared_ptr<AnimSource> addSingleAnimSource(
            VFS::Path::NormalizedView kfname, const std::string& baseModel, bool bodySyncOnly = false,
            AnimSourceBatch* batch = nullptr);
        void addCreatureSpecial(NpcAnimationClip& clip, const std::string& baseModel, uint8_t cap);
        void loadCreatureSpecials(const std::string& model, Resource::ResourceSystem* resourceSystem,
            const ESM::Creature& base, bool hasWeaponSlot);
        void useIdleShieldArm(const std::shared_ptr<AnimSource>& strikes);

        /** Adds an additional light to the given node using the specified ESM record. */
        void addExtraLight(osg::ref_ptr<osg::Group> parent, const SceneUtil::LightCommon& light);

        void clearAnimSources();

        /**
         * Provided to allow derived classes adding their own controllers. Note, the controllers must be added to
         * mActiveControllers so they get cleaned up properly on the next controller rebuild. A controller rebuild may
         * be necessary to ensure correct ordering.
         */
        virtual void addControllers();

        void removeFromSceneImpl();

        template <typename ControllerType>
        inline osg::Callback* handleBlendTransform(const osg::ref_ptr<osg::Node>& node,
            osg::ref_ptr<SceneUtil::KeyframeController> keyframeController,
            std::map<osg::ref_ptr<osg::Node>, osg::ref_ptr<ControllerType>>& blendControllers,
            const AnimBlendStateData& stateData, const std::shared_ptr<const SceneUtil::AnimBlendRules>& blendRules,
            const AnimState& active);

        void animationEnded(AnimState& state) const;

    public:
        Animation(
            const MWWorld::Ptr& ptr, osg::ref_ptr<osg::Group> parentNode, Resource::ResourceSystem* resourceSystem);

        /// Must be thread safe
        virtual ~Animation();

        MWWorld::ConstPtr getPtr() const { return mPtr; }

        MWWorld::Ptr getPtr() { return mPtr; }

        /// Set active flag on the object skeleton, if one exists.
        /// @see SceneUtil::Skeleton::setActive
        /// 0 = Inactive, 1 = Active in place, 2 = Active
        void setActive(int active);
        virtual bool requiresActiveRagdollBounds() const { return false; }

        osg::Group* getOrCreateObjectRoot();

        osg::Group* getObjectRoot();

        /**
         * @brief Add an effect mesh attached to a bone or the insert scene node
         * @param model
         * @param effectId An ID for this effect by which you can identify it later. If this is not wanted, set to -1.
         * @param loop Loop the effect. If false, it is removed automatically after it finishes playing. If true,
         *              you need to remove it manually using removeEffect when the effect should end.
         * @param bonename Bone to attach to, or empty string to use the scene node instead
         * @param texture override the texture specified in the model's materials - if empty, do not override
         * @param useAmbientLight attach white ambient light to the root VFX node of the scenegraph (Morrowind default)
         * @param autoTransform auto-calculate vfx transform
         * @param transform apply a relative transform
         * @note Will not add an effect twice.
         */
        void addEffect(std::string_view model, std::string_view effectId, bool loop = false,
            std::string_view bonename = {}, std::string_view texture = {}, bool useAmbientLight = true,
            bool autoTransform = true, const std::optional<osg::Matrix>& transform = std::nullopt);

        void removeEffect(std::string_view effectId);
        void removeEffects();
        std::vector<std::string_view> getLoopingEffects() const;

        // Add a spell casting glow to an object. From measuring video taken from the original engine,
        // the glow seems to be about 1.5 seconds except for telekinesis, which is 1 second.
        void addSpellCastGlow(const osg::Vec4f& color, float glowDuration = 1.5);

        virtual void updatePtr(const MWWorld::Ptr& ptr);

        bool hasAnimation(std::string_view anim) const;

        // Dark Messiah's wounded NPC: prefer the wounded clips of the same groups. Ends the
        // playing states those clips redefine; true when that changes the clips in use.
        bool setBrutalWounded(bool wounded);
        bool setNpcCombatWalking(bool inCombat);
        enum CreatureSpecialCap : uint8_t
        {
            CreatureSpecial_None = 0,
            CreatureSpecial_Kick = 1 << 0,
            CreatureSpecial_Jump = 1 << 1,
            CreatureSpecial_Grab = 1 << 2,
            CreatureSpecial_Guard = 1 << 3,
            CreatureSpecial_Bash = 1 << 4,
        };

        bool usesCreatureSpecials() const;
        bool hasCreatureSpecialCap(uint8_t cap) const;
        bool usesCreatureMelee() const { return mCreatureMelee; }
        std::string_view getNpcPairedFamily() const { return mNpcPairedFamily; }
        float getNpcWeaponTip() const { return mNpcWeaponTip; }
        float getNpcWeaponButt() const { return mNpcWeaponButt; }
        virtual float getNpcMeleeWeaponTip(float* baseOut = nullptr) const { return mNpcWeaponTip; }
        virtual bool supportsNpcUnarmedSweep() const { return false; }
        bool hasNpcPairedFamily() const { return !mNpcPairedFamily.empty(); }
        bool hasNpcPairedGroup(std::string_view group) const
        {
            return hasNpcPairedFamily() && mNpcMeleeGroups.contains(group);
        }
        std::string_view getNpcPairedSource(BoneGroup group) const;
        bool isBrutalWounded() const { return mBrutalWounded; }

        bool isLoopingAnimation(std::string_view group) const;

        // Specifies the axis' to accumulate on. Non-accumulated axis will just
        // move visually, but not affect the actual movement. Each x/y/z value
        // should be on the scale of 0 to 1.
        void setAccumulation(const osg::Vec3f& accum);

        /** Plays an animation.
         * Creates or updates AnimationStates to represent and manage animation playback.
         * \param groupname Name of the animation group to play.
         * \param priority Priority of the animation. The animation will play on
         *                 bone groups that don't have another animation set of a
         *                 higher priority.
         * \param blendMask Bone groups to play the animation on.
         * \param autodisable Automatically disable the animation when it stops
         *                    playing.
         * \param speedmult Speed multiplier for the animation.
         * \param start Key marker from which to start.
         * \param stop Key marker to stop at.
         * \param startpoint How far in between the two markers to start. 0 starts
         *                   at the start marker, 1 starts at the stop marker.
         * \param loops How many times to loop the animation. This will use the
         *              "loop start" and "loop stop" markers if they exist,
         *              otherwise it may fall back to "start" and "stop", but only if
         *              the \a loopFallback parameter is true.
         * \param loopFallback Allow looping an animation that has no loop keys, i.e. fall back to use
         *                     the "start" and "stop" keys for looping?
         */
        void play(std::string_view groupname, const AnimPriority& priority, int blendMask, bool autodisable,
            float speedmult, std::string_view start, std::string_view stop, float startpoint, uint32_t loops,
            bool loopfallback = false);

        /** Adjust the speed multiplier of an already playing animation.
         */
        void adjustSpeedMult(const std::string& groupname, float speedmult);

        /** Returns true if the named animation group is playing. */
        bool isPlaying(std::string_view groupname) const;

        /// Returns true if no important animations are currently playing on the upper body.
        bool upperBodyReady() const;

        /// Select the entry phase using the playing gait and the source of the next one.
        float getNpcStrideStart(std::string_view from, std::string_view to) const;

        /** Gets info about the given animation group.
         * \param groupname Animation group to check.
         * \param complete Stores completion amount (0 = at start key, 0.5 = half way between start and stop keys), etc.
         * \param speedmult Stores the animation speed multiplier
         * \return True if the animation is active, false otherwise.
         */
        bool getInfo(std::string_view groupname, float* complete = nullptr, float* speedmult = nullptr,
            uint32_t* loopcount = nullptr) const;

        /// Returns the group name of the animation currently active on that bone group.
        std::string_view getActiveGroup(BoneGroup boneGroup) const;

        /// Get the absolute position in the animation track of the first text key with the given group.
        float getStartTime(const std::string& groupname) const;

        /// Get the absolute position in the animation track of the text key
        float getTextKeyTime(std::string_view textKey) const;
        float getTextKeyTime(std::string_view group, std::string_view action) const;
        // Whether the top source holding `owner` also holds `key`. getTextKeyTime searches every source, so
        // a key missing from the active weapon set would otherwise be found in a set beneath it.
        bool activeSourceHasTextKey(std::string_view owner, std::string_view key) const;

        void getTextKeyMaps(std::vector<const SceneUtil::TextKeyMap*>& out) const;

        /// Camera angles carried by the active first-person attack, on the same clock as its hands.
        std::optional<osg::Vec3f> getAttackView() const;

        /// Get the current absolute position in the animation track for the animation that is currently playing from
        /// the given group.
        float getCurrentTime(std::string_view groupname) const;

        /// Same group names and clocks as getCurrentTime, including stopped groups
        /// that hold their last pose until explicitly disabled.
        template <class Visitor>
        void visitGroupTimes(Visitor&& visit) const
        {
            for (const auto& [name, state] : mStates)
                visit(name, state.getTime());
        }

        /** Disables the specified animation group;
         * \param groupname Animation group to disable.
         */
        void disable(std::string_view groupname);

        /// Defer resetActiveGroups() without flushing on scope exit (e.g. from Lua worker thread
        /// while OSG Cull/Draw is running); caller queues flushDeferredActiveGroupReset() on main thread.
        class ScopedDeferActiveGroupResetOnly
        {
        public:
            explicit ScopedDeferActiveGroupResetOnly(Animation& anim)
                : mAnim(anim)
                , mPrev(anim.mDeferActiveGroupReset)
            {
                mAnim.mDeferActiveGroupReset = true;
            }
            ~ScopedDeferActiveGroupResetOnly()
            {
                mAnim.mDeferActiveGroupReset = mPrev;
            }
            ScopedDeferActiveGroupResetOnly(const ScopedDeferActiveGroupResetOnly&) = delete;
            ScopedDeferActiveGroupResetOnly& operator=(const ScopedDeferActiveGroupResetOnly&) = delete;

        private:
            Animation& mAnim;
            bool mPrev;
        };

        bool hasDeferredActiveGroupReset() const { return mDeferredActiveGroupReset; }
        void flushDeferredActiveGroupReset()
        {
            if (mDeferredActiveGroupReset && !mDeferActiveGroupReset)
                resetActiveGroups();
        }

        /// Defer resetActiveGroups() across remove/play sequences so blend history is not
        /// overwritten by an underlying idle pose between disabling and re-playing a group.
        class ScopedDeferActiveGroupReset
        {
        public:
            explicit ScopedDeferActiveGroupReset(Animation& anim)
                : mAnim(anim)
                , mPrev(anim.mDeferActiveGroupReset)
            {
                mAnim.mDeferActiveGroupReset = true;
            }
            ~ScopedDeferActiveGroupReset()
            {
                mAnim.mDeferActiveGroupReset = mPrev;
                if (!mPrev && mAnim.mDeferredActiveGroupReset)
                    mAnim.resetActiveGroups();
            }
            ScopedDeferActiveGroupReset(const ScopedDeferActiveGroupReset&) = delete;
            ScopedDeferActiveGroupReset& operator=(const ScopedDeferActiveGroupReset&) = delete;

        private:
            Animation& mAnim;
            bool mPrev;
        };

        /** Retrieves the velocity (in units per second) that the animation will move. */
        float getVelocity(std::string_view groupname) const;

        virtual osg::Vec3f runAnimation(float duration);

        virtual int getPartForNodePath(const osg::NodePath&) const { return -1; }
        /// Trace the flight through the visible body, or through the given shield (\a within).
        std::optional<ProjectileContact> findProjectileContact(
            const osg::Vec3f& hitPosition, const osg::Vec3f& direction, osg::Node* within = nullptr) const;
        /// Embed a missile at the visible contact, on the bone nearest the tip.
        /// The stuck missile disappears when its inventory item is taken.
        ProjectileAttachment attachStuckProjectile(VFS::Path::NormalizedView model, const ProjectileContact& contact,
            const osg::Vec3f& direction, const ESM::RefId& item, osg::Node* within = nullptr,
            float embedOverride = -1.f, std::uint64_t attackId = 0);
        bool hasStuckProjectile(const ESM::RefId& item, std::uint64_t attackId) const;
        bool detachStuckProjectile(const ESM::RefId& item, std::uint64_t attackId);
        void removeStuckProjectiles();
        /// Time on the first (original) source's timeline of \a group for a time of the source now playing it,
        /// matched phase by phase through their shared text keys. Weapon models keep their own animation on the
        /// original timeline (a bow's bend and arrow bone), while a replacement may time the phases differently.
        /// With \a relative, both times count from their sources' group starts.
        float mapToOriginalGroupTime(std::string_view group, float time, bool relative = false) const;

        /// The first point where the world-space segment meets what is shown of \a node's subtree.
        std::optional<osg::Vec3f> intersectNode(osg::Node* node, const osg::Vec3f& from, const osg::Vec3f& to) const;
        std::size_t getStuckProjectileCount() const { return mStuckProjectiles.size(); }

        // Remove a rendered-only correction before controllers capture or advance their source pose.
        virtual void restoreTransientPose() {}

        // World transforms are applied parents first after physics moves the actor root.
        std::optional<osg::Matrixf> getBoneWorldMatrix(std::string_view bone) const;
        bool hasNodeMap() const { return mNodeMapCreated.load(std::memory_order_acquire); }
        std::optional<osg::Matrixf> tryGetBoneWorldMatrixReadOnly(std::string_view bone) const;
        osg::MatrixTransform* getBoneTransform(std::string_view bone);
        bool hasBoneController(std::string_view bone) const;
        std::optional<osg::Matrixf> sampleBoneInModelSpace(
            std::string_view group, std::string_view bone, float time) const;
        void setBoneWorldMatrix(std::string_view bone, const osg::Matrixf& world);
        void setRagdollBoneWorldMatrices(const std::vector<std::pair<std::string, osg::Matrixf>>& poses);
        void setBoneLocalMatrix(std::string_view bone, const osg::Matrixf& local);
        void stopAllAnimations();
        // Explicit ownership keeps animation callbacks from replacing the physical pose.
        void beginRagdollPose();
        void endRagdollPose(float recoveryDuration=0.f);
        void setRagdollSleeping(bool sleeping);
        void setCorpseBatcher(CorpseBatcher* batcher) { mCorpseBatcher = batcher; }
        bool isRagdollPose() const { return mRagdollPose; }
        bool isRagdollAsleep() const { return mRagdollAsleep; }
        bool isBakedInCorpseBatch() const { return mCorpseBatchState == CorpseBatchState::Published; }
        bool hasCorpseRegistration() const { return mCorpseBatchState != CorpseBatchState::Unregistered; }
        friend class CorpseBatcher;
        bool isRagdollRecovering() const { return mRagdollRecoveryProgress != nullptr; }
        // Current world-space hand/foot surfaces, including equipped gloves/boots.
        // Called once after beginRagdollPose freezes their descendant transforms.
        using RagdollExtremityVertices = std::map<std::string, std::vector<osg::Vec3f>, std::less<>>;
        using UnsupportedRagdollExtremityBones = std::map<std::string, unsigned, std::less<>>;
        virtual RagdollExtremityVertices getRagdollExtremityVertices(
            UnsupportedRagdollExtremityBones* unsupportedBones = nullptr) const
        {
            if (unsupportedBones)
                unsupportedBones->clear();
            return {};
        }

        void setLoopingEnabled(std::string_view groupname, bool enabled);

        /// This is typically called as part of runAnimation, but may be called manually if needed.
        void updateEffects();

        /// Return a node with the specified name, or nullptr if not existing.
        /// @note The matching is case-insensitive.
        const osg::Node* getNode(std::string_view name) const;

        bool hasNode(std::string_view name) const { return getNode(name) != nullptr; }
        bool hasNodeReadOnly(std::string_view name) const;

        /// Return the world transform of the node with the specified name, or nothing if not existing.
        std::optional<osg::Matrixf> getNodeWorldTransform(std::string_view name) const;

        /// Return the world transform of the head: the "Head" node if there is one, otherwise "Bip01 Head".
        std::optional<osg::Matrixf> getHeadWorldTransform() const;

        MWWorld::MovementDirectionFlags getSupportedMovementDirections(
            std::span<const std::string_view> prefixes) const;

        bool getPlayScriptedOnly() const { return mPlayScriptedOnly; }
        void setPlayScriptedOnly(bool playScriptedOnly) { mPlayScriptedOnly = playScriptedOnly; }

        virtual bool useShieldAnimations() const { return false; }
        virtual bool useBrutalStaffSet() const { return false; }
        virtual bool getWeaponsShown() const { return false; }
        virtual void showWeapons(bool showWeapon) {}
        virtual bool getCarriedLeftShown() const { return false; }
        virtual void showCarriedLeft(bool show) {}
        virtual void setWeaponGroup(const std::string& group, bool relativeDuration) {}
        virtual void setVampire(bool vampire) {}
        void setAlpha(float actorFade, float alpha);
        float getAlpha() const { return std::min(mActorFade, mAlpha); }

        SceneUtil::Skeleton* getSkeleton() const { return mSkeleton; }
        bool hasGlowUpdater() const;
        bool hasAnimSources() const { return !mAnimSources.empty(); }
        virtual void setPitchFactor(float factor) {}
        virtual void attachArrow() {}
        virtual void detachArrow() {}
        virtual void releaseArrow(float attackStrength, float attackWindUp) {}
        virtual void enableHeadAnimation(bool enable) {}
        // TODO: move outside of this class
        /// Makes this object glow, by placing a Light in its center.
        /// @param effect Controls the radius and intensity of the light.
        virtual void setLightEffect(float effect);

        virtual void setHeadPitch(float pitchRadians);
        virtual void setHeadYaw(float yawRadians);
        virtual float getHeadPitch() const;
        virtual float getHeadYaw() const;

        virtual void setUpperBodyYawRadians(float v) { mUpperBodyYawRadians = v; }
        virtual void setLegsYawRadians(float v) { mLegsYawRadians = v; }
        virtual float getUpperBodyYawRadians() const { return mUpperBodyYawRadians; }
        virtual float getLegsYawRadians() const { return mLegsYawRadians; }
        bool hasRootRotationControllerForAudit() const { return mRootController.valid(); }
        virtual void setBodyPitchRadians(float v) { mBodyPitchRadians = v; }
        virtual float getBodyPitchRadians() const { return mBodyPitchRadians; }
        virtual float getBrutalRightDaggerThrowShiftScale() const { return 1.f; }

        virtual void setAccurateAiming(bool enabled) {}
        virtual bool canBeHarvested() const { return false; }
        virtual void harvest(const MWWorld::Ptr& ptr) {}

        virtual void removeFromScene();

    private:
        Animation(const Animation&);
        void operator=(Animation&);
    };

    class ObjectAnimation : public Animation
    {
    public:
        ObjectAnimation(const MWWorld::Ptr& ptr, const std::string& model, Resource::ResourceSystem* resourceSystem,
            bool animated, bool allowLight);

        bool canBeHarvested() const override;
        void harvest(const MWWorld::Ptr& ptr) override;
    };

    class UpdateVfxCallback : public SceneUtil::NodeCallback<UpdateVfxCallback>
    {
    public:
        UpdateVfxCallback(EffectParams& params)
            : mFinished(false)
            , mHasLooped(false)
            , mParams(params)
            , mStartingTime(0)
        {
        }

        bool mFinished;
        bool mHasLooped;
        EffectParams mParams;

        void operator()(osg::Node* node, osg::NodeVisitor* nv);

    private:
        double mStartingTime;
    };
}
#endif
