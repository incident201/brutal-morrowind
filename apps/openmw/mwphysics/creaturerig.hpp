#ifndef OPENMW_MWPHYSICS_CREATURERIG_H
#define OPENMW_MWPHYSICS_CREATURERIG_H
#include "creaturecuts.hpp"
#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>
#include <Jolt/Jolt.h>
#include <Jolt/Core/Reference.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <osg/Matrixf>
#include <osg/Vec3f>
namespace MWWorld
{
    class Ptr;
}
namespace MWRender
{
    class Animation;
}
namespace MWPhysics
{
    // Bone-local scatter axes, ordered by decreasing variance.
    std::array<osg::Vec3f, 3> creaturePrincipalAxes(
        const std::vector<osg::Vec3f>& points, const osg::Vec3f& center);

    inline constexpr float sCreatureMassScaleExponent = 2.25f;

    enum class CreatureHumanoidRole : std::uint8_t
    {
        None,
        Pelvis,
        Spine,
        Head,
        LUpperArm,
        LForearm,
        RUpperArm,
        RForearm,
        LThigh,
        LCalf,
        RThigh,
        RCalf,
    };

    enum class CreatureArchetype
    {
        Biped,     // Upright humanoid or hunched bipedal creature
        Quadruped, // Horizontal spine + limbs (wolf, bear, guar, kagouti, clannfear, rat, nix-hound)
        Arthropod, // Shelled / multi-legged (mudcrab, shalk, scrib, kwama, spider, mechanical chair)
        Flyer,     // Winged flyer (cliff racer, raven)
        Aquatic,   // Swimmer or floating tentacled body (slaughterfish, netch, dreugh)
        Generic    // Everything else (sphere centurion, bonelord, atronachs, custom mods)
    };

    // One convex piece of a creature body part in the part's bone-local bind-pose space.
    struct CreatureHull
    {
        std::vector<osg::Vec3f> mVertices;
        osg::Vec3f mCenter;
        float mVolume = 0.f;
        float mMinThickness = 1.f;

        bool missesConnectingTriangle(const CreatureHull& other, std::span<const osg::Vec3f> points,
            std::span<const std::array<unsigned, 3>> triangles, float minThickness) const;
    };

    struct CreatureHullFit;

    // One rigid body of a creature ragdoll, derived directly from the model's visible geometry
    // and bind-pose skeleton in runtime (cached per model path).
    struct CreatureRigPart
    {
        std::string mBone;
        int mParent = -1; // earlier index in the rig; the first part is the root
        osg::Matrixf mBindWorld; // bind-pose bone matrix in model space
        std::vector<CreatureHull> mHulls; // 1 convex hull, or 2..4 sub-hulls for concave shapes
        osg::Vec3f mCenter; // volume-weighted COM in bone-local bind space
        osg::Vec3f mAxis;   // primary distal axis in bone-local bind space
        float mHalfLength = 0.f, mRadius = 0.f, mVolume = 0.f, mMass = 0.f;
        bool mIsRider = false;
        float mSwing1 = 45.f, mSwing2 = 35.f, mTwist = 20.f;
        osg::Vec3f mBindBendAxisParent; // natural hinge axis in parent bone-local space when mHasBendAxis
        bool mHasBendAxis = false;
        bool mHasGeometry = false; // enough source vertices for a hull, not just a joint pivot
        bool mHasDistalBone = false; // a joint or skinned child defines the end of the segment
        bool mIsWing = false;
        bool mCutMembrane = false; // a continuous skin on a joint that also functions as an arm
        bool mIsTail = false;
        bool mIsAppendage = false; // tail, tentacle, antenna, long thin limb tip
        bool mIsThin = false;      // very high aspect ratio (e.g. netch tentacle, whip tail)
        CreatureHumanoidRole mHumanoidRole = CreatureHumanoidRole::None;

        // A welded child can have its own animation. Only such parts keep
        // their source points, shared by every instance of the model.
        std::shared_ptr<const CreatureHullFit> mHullFit;
        std::vector<CreatureHull> fitCutHulls(std::vector<osg::Vec3f> vertices) const;
        struct HullTransform
        {
            std::size_t mGroup;
            osg::Matrixf mDeform;
        };
        std::vector<HullTransform> captureHullPose(const MWRender::Animation* animation) const;
        std::vector<CreatureHull> fitAnimatedHulls(std::span<const HullTransform> pose, osg::Vec3f& center) const;
    };

    struct CreatureRig
    {
        std::vector<CreatureRigPart> mParts;

        // Only populated when the 0.5.2 pose and current physical skeleton
        // differ. A non-physical animation root has no current body.
        struct SavedBone
        {
            std::string mBone;
            int mParent = -1;
            int mBody = -1;
        };
        std::vector<SavedBone> mLegacyPose;
        // An animated, non-physical bone can carry one or more pieces
        // of a compound collider. Keep its local transform with the pose.
        struct WeldedBone
        {
            std::string mBone;
            int mParent; // physical owner
            osg::Matrixf mBindLocal;
        };
        std::vector<WeldedBone> mWeldedBones;
        // When stationary armor is a sibling of the pelvis, move the
        // shared skin root with it. Never move a holder full of skinned
        // shapes independently of their skin root.
        struct SkinRoot
        {
            std::string mBone;
            osg::Matrixf mInRoot;
        };
        std::optional<SkinRoot> mSkinRoot;
        struct LooseMesh
        {
            std::string mBone;
            CreatureHull mHull;
        };
        std::vector<LooseMesh> mLooseMeshes;
        bool hasScatteredMeshes(const MWRender::Animation& animation) const;
        // Some old rigs saved a rigid mesh under the pivot, or an
        // animation control above it, instead of the torso itself.
        std::string mLegacyRootHolder;
        osg::Matrixf mLegacyRootLocal;
        bool mRebuildRigidPose = false;
        std::size_t mRootPoseIndex = 0; // original position of the physical root in NIF traversal order
        // The size gates still apply per actor, including scaled references.
        // The measurements themselves belong to the unposed model.
        struct HumanoidDimensions
        {
            float mSpine = 0.f;
            float mLeg = 0.f;
            float mShoulders = 0.f;
            float mHeight = 0.f;

            bool fits(float scale) const
            {
                return mSpine * scale >= 5.f && mLeg * scale >= 5.f && mShoulders * scale <= 62.f
                    && mHeight * scale <= 225.f;
            }
        };
        HumanoidDimensions mHumanoid;
        // The entire joined skin, including nonphysical neck, claw and tail
        // links. Shared by all instances using this model.
        struct BindBone
        {
            osg::Matrixf mWorld;
            int mOwner = -1;
        };
        std::map<std::string, BindBone, std::less<>> mBind;

        CreatureCuts mAnimalCuts;
        CreatureSections mSections;
        CreatureArchetype mArchetype = CreatureArchetype::Generic;
        float mTotalMass = 0.f;
        float mBodyExtent = 100.f;
        // A heavy body answers a kick more slowly than a light one.
        // The actor's own scale makes it heavier too.
        float kickScale(float actorScale = 1.f) const;
        // Cached bind-pose parent/child collision exclusion table shared across
        // all instances of this model, avoiding O(N^2) CollideShape per death.
        struct AnatomyCache
        {
            std::mutex mMutex;
            JPH::Ref<JPH::GroupFilterTable> mFilter;
        };
        std::shared_ptr<AnatomyCache> mAnatomyCache = std::make_shared<AnatomyCache>();
    };

    struct DismemberCapabilities
    {
        bool allowed = false;
        bool canDecapitate = false;
        bool canBisect = false;
        bool canSeverArms = false;
        bool canSeverLegs = false;
        float torsoScale = 1.f; // Pelvis..Neck distance normalized to human ~45 units
        const CreatureRig* animal = nullptr;

        unsigned mask() const
        {
            return (canSeverLegs ? 3u : 0u) | (canSeverArms ? 12u : 0u)
                | (canDecapitate ? 16u : 0u) | (canBisect ? 32u : 0u);
        }
    };

    // Candidate bone names matching a canonical Bip01 humanoid bone (exact name first, then known aliases).
    std::vector<std::string> humanoidBoneCandidates(std::string_view canonical);

    // Resolve canonical Bip01 bone name on an animation's skeleton, supporting
    // Frost Giant ("Bip01 Head nolook"), Riekling ("B_Bip01 *"), and TR aliases.
    std::string resolveHumanoidBoneName(
        const MWRender::Animation& animation, std::string_view canonical, bool readOnly = false);

    // Unified native predicate for who can be dismembered (NPCs, humanoids and animals),
    // which cuts are allowed, and the skeleton's torso scale relative to a human (~45 units).
    enum class CutUse { New, Rebuild };
    DismemberCapabilities classifyDismemberment(const MWWorld::Ptr& ptr, const MWRender::Animation* animation,
        CutUse use = CutUse::New, bool computeScale = true, bool readOnly = false);

    enum class CachedCreatureRigStatus
    {
        Uncached,
        Unsupported,
        Ready,
    };

    struct CachedCreatureRigResult
    {
        CachedCreatureRigStatus mStatus = CachedCreatureRigStatus::Unsupported;
        const CreatureRig* mRig = nullptr;
    };

    // Thread-safe read-only lookup into the creature rig cache. Never builds a rig or touches scene-graph state.
    CachedCreatureRigResult tryFindCachedCreatureRig(const MWWorld::Ptr& ptr);

    // Build (and cache per model path) the geometry-driven creature ragdoll blueprint directly from
    // the creature's loaded OSG template (works for vanilla, expansions, Tamriel Rebuilt, and mods).
    // Returns null for NPCs, the player, scripted set pieces, and models with no usable skeleton/geometry.
    const CreatureRig* findCreatureRig(const MWWorld::Ptr& ptr, bool* buildBudget = nullptr);
}
#endif
