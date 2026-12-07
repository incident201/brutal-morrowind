#ifndef OPENMW_MWPHYSICS_CREATURERIG_H
#define OPENMW_MWPHYSICS_CREATURERIG_H
#include <string>
#include <string_view>
#include <vector>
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
    // One rigid part of a creature ragdoll. Its capsule is stored in the bone's own
    // space, so it fits whatever pose the creature is in when it falls.
    struct CreatureRigPart
    {
        std::string mBone;
        int mParent = -1; // earlier index in the rig; the first part is the root
        osg::Vec3f mCenter, mAxis;
        float mHalfLength = 0.f, mRadius = 0.f, mMass = 0.f;
        float mSwing1 = 0.f, mSwing2 = 0.f, mTwist = 0.f;
    };

    struct CreatureRig
    {
        std::vector<CreatureRigPart> mParts;
        float mTotalMass = 0.f;
        // A heavy body answers a kick more slowly than a light one.
        // The actor's own scale makes it heavier too.
        float kickScale(float actorScale = 1.f) const;
    };

    struct DismemberCapabilities
    {
        bool allowed = false;
        bool canDecapitate = false;
        bool canBisect = false;
        bool canSeverArms = false;
        bool canSeverLegs = false;
        float torsoScale = 1.f; // Pelvis..Neck distance normalized to human ~45 units
    };

    // Candidate bone names matching a canonical Bip01 humanoid bone (exact name first, then known aliases).
    std::vector<std::string> humanoidBoneCandidates(std::string_view canonical);

    // Resolve canonical Bip01 bone name on an animation's skeleton, supporting
    // Frost Giant ("Bip01 Head nolook"), Riekling ("B_Bip01 *"), and TR aliases.
    std::string resolveHumanoidBoneName(const MWRender::Animation& animation, std::string_view canonical);

    // Unified native predicate for who can be dismembered (NPCs and upright fleshy humanoid creatures),
    // which cuts are allowed, and the skeleton's torso scale relative to a human (~45 units).
    DismemberCapabilities classifyHumanoidDismemberment(
        const MWWorld::Ptr& ptr, const MWRender::Animation* animation);

    // The rig planned for this creature's model by scripts/creatures/build_rigs.py, or a
    // runtime-synthesized humanoid rig for unknown upright Bip01 models (Tamriel Rebuilt / mods),
    // or null for NPCs, the player, set pieces and non-humanoid models with no rig.
    const CreatureRig* findCreatureRig(const MWWorld::Ptr& ptr);
}
#endif
