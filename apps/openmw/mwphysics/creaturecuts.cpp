#include "creaturecuts.hpp"

#include "creaturerig.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <string_view>
#include <utility>

#include <osg/Vec2f>

#include <components/esm3/loadarmo.hpp>
#include <components/misc/strings/algorithm.hpp>

#include "../mwrender/animation.hpp"

namespace MWPhysics
{
    namespace
    {
        // A named chain starts at the hit zone, separates at a physical
        // joint and follows a visual segment (possibly welded) to its tip.
        // Entries are ordered left/right hind, then left/right fore.
        struct Chain
        {
            std::string_view start, joint, tip;
        };
        struct Quadruped
        {
            std::string_view skull, spine;
            std::array<Chain, 4> limbs;
        };

        // These are skeleton signatures, not actor or model IDs. Several
        // Tamriel Data families share numbered bones with unrelated rigs.
        // Require the whole set of pivots and check the physical hierarchy.
        constexpr Quadruped sQuadrupeds[]{ { "Head", "Back", // mammoth
                                               { { { "Leg_rear_3_L", "Leg_rear_2_L", "Leg_rear_1_L" },
                                                   { "Leg_rear_3_R", "Leg_rear_2_R", "Leg_rear_1_R" },
                                                   { "Leg_front_3_L", "Leg_front_2_L", "Leg_front_1_L" },
                                                   { "Leg_front_3_R", "Leg_front_2_R", "Leg_front_1_R" } } } },
            { "Head", "Back2", // sabre cat, middle hind link welded into the hip
                { { { "Leg_R_3_L", "Leg_R_1_L", "Foot_R_L" }, { "Leg_R_3_R", "Leg_R_1_R", "Foot_R_R" },
                    { "Leg_F_3_L", "Leg_F_2_L", "Leg_F_1_L" }, { "Leg_F_3_R", "Leg_F_2_R", "Leg_F_1_R" } } } },
            { "Head01", {}, // pig
                { { { "BackLeg01.L", "BackLeg02.L", "BackLeg03.L" }, { "BackLeg01.R", "BackLeg02.R", "BackLeg03.R" },
                    { "FrontLeg01.L", "FrontLeg02.L", "FrontLeg03.L" },
                    { "FrontLeg01.R", "FrontLeg02.R", "FrontLeg03.R" } } } },
            { "Head", "Spine03", // deer
                { { { "BackLeg01.L", "BackLeg02.L", "BackLeg03.L" }, { "BackLeg01.R", "BackLeg02.R", "BackLeg03.R" },
                    { "FrontLeg01.L", "FrontLeg02.L", "FrontLeg03.L" },
                    { "FrontLeg01.R", "FrontLeg02.R", "FrontLeg03.R" } } } },
            { "Head", "Body05", // river newt
                { { { "Leg02.L", "Leg03.L", "Leg04.L" }, { "Leg02.R", "Leg03.R", "Leg04.R" },
                    { "Arm1.L", "Arm1.L", "Arm2.L" }, { "Arm1.R", "Arm1.R", "Arm2.R" } } } },
            { "Bone06", "Bone02", // horse
                { { { "Bone38", "Bone40", "Bone41" }, { "Bone10", "Bone12", "Bone13" },
                    { "Bone32", "Bone34", "Bone35" }, { "Bone16", "Bone18", "Bone19" } } } },
            { "Bone04", "Bone02", // elk, antlers below Bone04
                { { { "Bone22", "Bone24", "Bone25" }, { "Bone12", "Bone14", "Bone15" },
                    { "Bone27", "Bone29", "Bone30" }, { "Bone17", "Bone19", "Bone20" } } } },
            { "Bone05", {}, // mule, both pairs attach directly to the root
                { { { "Bone24", "Bone26", "Bone27" }, { "Bone19", "Bone21", "Bone22" },
                    { "Bone14", "Bone16", "Bone17" }, { "Bone09", "Bone11", "Bone12" } } } },
            { "Bone14", {}, // goat
                { { { "Bone17", "Bone19", "Bone20" }, { "Bone01", "Bone03", "Bone04" },
                    { "Bone23", "Bone24", "Bone25" }, { "Bone07", "Bone08", "Bone09" } } } } };

        CreatureCuts namedQuadruped(const CreatureRig& rig, const MWRender::Animation& animation)
        {
            const auto& parts = rig.mParts;
            const auto find = [&](std::string_view name) {
                for (std::size_t i = 0; i < parts.size(); ++i)
                    if (Misc::StringUtils::ciEqual(parts[i].mBone, name))
                        return static_cast<int>(i);
                return -1;
            };
            const auto below = [&](int part, int ancestor) {
                while (part >= 0 && part != ancestor)
                    part = parts[part].mParent;
                return part >= 0;
            };
            for (const auto& model : sQuadrupeds)
            {
                const int head = find(model.skull);
                if (head < 1 || parts[head].mParent < 0)
                    continue;
                const int spine = model.spine.empty() ? -1 : find(model.spine);
                if (!model.spine.empty() && (spine <= 0 || !below(head, spine)))
                    continue;
                CreatureCuts cuts;
                const auto add = [&](unsigned bit, int part, std::string_view next) {
                    if (part <= 0 || parts[part].mParent < 0 || !parts[part].mHasGeometry)
                        return;
                    cuts.mJoints[std::countr_zero(bit)] = { part, parts[parts[part].mParent].mBone, std::string(next) };
                    cuts.mMask |= bit;
                };
                add(16, head, model.skull);
                add(32, spine, model.skull);
                std::array<int, 4> starts{};
                for (unsigned i = 0; i < starts.size(); ++i)
                {
                    const auto& [start, joint, tip] = model.limbs[i];
                    const int part = find(joint);
                    if (part <= 0 || !animation.getNode(std::string(tip)) || !animation.getNode(std::string(start)))
                        continue;
                    // Some exports weld a shoulder into the ribcage.
                    // Never treat that whole ribcage as a limb contact.
                    const int upper = find(start);
                    starts[i] = upper > 0 && below(part, upper) ? upper : part;
                    if (spine > 0 && below(starts[i], spine) != (i >= 2))
                        continue;
                    add(1u << i, part, tip);
                }
                if ((cuts.mMask & 15u) != 15u)
                    continue;
                cuts.mZones.resize(parts.size());
                for (std::size_t i = 0; i < parts.size(); ++i)
                {
                    unsigned bit = i == 0 ? 32u : cuts.mZones[parts[i].mParent];
                    if (int(i) == head)
                        bit = 16;
                    if (parts[i].mIsTail)
                        bit = 0;
                    for (unsigned j = 0; j < starts.size(); ++j)
                        if (int(i) == starts[j])
                            bit = 1u << j;
                    cuts.mZones[i] = bit & cuts.mMask;
                }
                return cuts;
            }
            return {};
        }

        float sectionWidth(
            const CreatureRigPart* parent, const CreatureRigPart& child, const osg::Vec3f& center, osg::Vec3f normal)
        {
            if (normal.normalize() < .001f)
                return 0.f;
            const auto across = std::abs(normal.z()) < .9f ? osg::Vec3f(0, 0, 1) : osg::Vec3f(1, 0, 0);
            auto u = normal ^ across;
            u.normalize();
            const auto v = normal ^ u;
            std::vector<osg::Vec2f> section;
            // Each Jolt hull is convex. Chords between opposite sides
            // include every edge crossing and no points outside the rim.
            // Work on separate pieces: do not bridge the space under a jaw.
            for (const auto* part : { parent, &child })
            {
                if (!part)
                    continue;
                for (const auto& hull : part->mHulls)
                {
                    std::vector<osg::Vec3f> positive, negative;
                    for (const auto& p : hull.mVertices)
                    {
                        const osg::Vec3f local = p * part->mBindWorld - center;
                        const float z = local * normal;
                        (z > 0.f ? positive : negative).emplace_back(local * u, local * v, z);
                    }
                    for (const auto& a : positive)
                        for (const auto& b : negative)
                        {
                            const auto point = a + (b - a) * (a.z() / (a.z() - b.z()));
                            section.emplace_back(point.x(), point.y());
                        }
                }
            }
            if (section.empty())
                return 0.f;
            // A protruding horn or a long, flat fin is not a thick neck.
            float result = std::numeric_limits<float>::max();
            constexpr int samples = 16;
            for (int i = 0; i < samples; ++i)
            {
                const float a = std::numbers::pi_v<float> * i / samples;
                const osg::Vec2f dir(std::cos(a), std::sin(a));
                float lo = section.front() * dir, hi = lo;
                for (auto p : section)
                {
                    lo = std::min(lo, p * dir);
                    hi = std::max(hi, p * dir);
                }
                result = std::min(result, hi - lo);
            }
            return result;
        }

        // A short trunk can put a foreleg almost exactly on the spine
        // joint. Find the free interval between the two pairs of limbs.
        std::optional<CreatureSections::Fit> fitAnimalWaist(
            const CreatureRig& rig, const osg::Vec3f& origin, osg::Vec3f axis)
        {
            const float length = axis.normalize();
            if ((rig.mAnimalCuts.mMask & 15u) != 15u || length < .001f)
                return {};
            std::array<osg::Vec3f, 4> limbs;
            for (unsigned i = 0; i < limbs.size(); ++i)
            {
                const auto part = rig.mAnimalCuts.joint(1u << i).mPart;
                limbs[i] = rig.mParts[part].mBindWorld.getTrans() - origin;
            }
            const auto interval = [&](const osg::Vec3f& normal) {
                return std::pair{ std::max(limbs[0] * normal, limbs[1] * normal) / length,
                    std::min(limbs[2] * normal, limbs[3] * normal) / length };
            };
            const auto [back, front] = interval(axis);
            if (front <= back || front >= .22f)
                return {};

            // Split the angle between the spine and the actual stance.
            // If the joints almost touch (e.g. rats), leave the centre on
            // the authored seam and only reduce the random tilt and travel.
            osg::Vec3f normal = axis;
            auto stance = limbs[2] + limbs[3] - limbs[0] - limbs[1];
            if (stance.normalize() > .001f && stance * axis > .5f)
            {
                normal += stance;
                normal.normalize();
            }
            const auto [lo, hi] = interval(normal);
            if (hi - lo < .28f)
                return CreatureSections::Fit{ axis, 0.f };
            const float fraction = std::clamp(std::max(hi - .24f, (hi + lo) * .5f), -.29f, 0.f);
            return CreatureSections::Fit{ normal, length * fraction };
        }

        std::optional<osg::Vec3f> humanoidPivot(const CreatureRig& rig, std::string_view canonical)
        {
            for (const auto& name : humanoidBoneCandidates(canonical))
                if (const auto it = rig.mBind.find(Misc::StringUtils::lowerCase(name)); it != rig.mBind.end())
                    return it->second.mWorld.getTrans();
            return {};
        }

        // A hunched creature can have a nearly horizontal neck above
        // large shoulders and knees bent forward past the spine. Work in
        // the bind pose so the choice never depends on which cut came first.
        void fitHumanoidTorso(const CreatureRig& rig, const osg::Vec3f& neck, CreatureSections& sections)
        {
            const auto pelvis = humanoidPivot(rig, "Bip01 Pelvis");
            if (!pelvis)
                return;
            osg::Vec3f spine = neck - *pelvis;
            const float spineLength = spine.normalize();
            if (spineLength < .1f)
                return;
            if (const auto head = humanoidPivot(rig, "Bip01 Head"))
            {
                auto skull = *head - neck;
                const float length = skull.normalize();
                if (length > .1f && spine * skull > .4f && spine * skull < .89f)
                {
                    skull += spine * 1.35f;
                    skull.normalize();
                    sections.mNeckFit = CreatureSections::Fit{ skull, .68f * length };
                }
                else if (length > .1f && spine * skull >= .89f)
                {
                    // With very high shoulders (Vermai) the middle of
                    // the neck still passes through both arms. Use the
                    // space between the higher shoulder and the skull.
                    float shoulder = 0.f;
                    for (const auto* name : { "Bip01 L UpperArm", "Bip01 R UpperArm" })
                        if (const auto arm = humanoidPivot(rig, name))
                            shoulder = std::max(shoulder, (*arm - neck) * skull);
                    if (shoulder > .5f * length && shoulder < length)
                        sections.mNeckFit = CreatureSections::Fit{ skull, (shoulder + length) * .5f };
                }
            }
            const auto waist = humanoidPivot(rig, "Bip01 Spine1");
            if (!waist)
                return;
            auto lower = *waist - *pelvis;
            if (lower.normalize() <= .1f || lower * spine <= .45f)
                return;
            for (const auto* bone : { "Bip01 L Calf", "Bip01 R Calf" })
                if (const auto knee = humanoidPivot(rig, bone))
                {
                    auto leg = *knee - *waist;
                    // A short femur can put the knee just below the belt
                    // even when the shin points down. Keep the centre and
                    // limit variation there so a later leg cut fits too.
                    if (leg * spine > -.25f * spineLength)
                        sections.mWaistFit = CreatureSections::Fit{ spine, 0.f };
                    if (leg.normalize() > .1f && leg * spine > -.29f)
                    {
                        spine += lower;
                        spine.normalize();
                        sections.mWaistFit = CreatureSections::Fit{ spine, 0.f };
                        break;
                    }
                }
        }
    }

    CreatureSections CreatureSections::measure(const CreatureRig& rig)
    {
        CreatureSections result;
        const auto& parts = rig.mParts;
        const auto& cuts = rig.mAnimalCuts;
        const auto lookup = [&](std::string_view canonical) {
            for (const auto& name : humanoidBoneCandidates(canonical))
                for (std::size_t i = 0; i < parts.size(); ++i)
                    if (Misc::StringUtils::ciEqual(name, parts[i].mBone))
                        return static_cast<int>(i);
            return -1;
        };
        constexpr std::array<std::string_view, 6> names{ "Bip01 L Calf", "Bip01 R Calf", "Bip01 L UpperArm",
            "Bip01 R UpperArm", "Bip01 Head", "Bip01 Spine1" };
        std::optional<osg::Vec3f> neck;
        if (!cuts.mMask)
            neck = humanoidPivot(rig, "Bip01 Neck");
        if (neck)
            fitHumanoidTorso(rig, *neck, result);
        const int head = cuts.mMask ? cuts.joint(16).mPart : lookup(names[4]);
        for (unsigned i = 0; i < names.size(); ++i)
        {
            const unsigned bit = 1u << i;
            if (cuts.mMask && !(cuts.mMask & bit))
                continue;
            const int part = cuts.mMask ? cuts.joint(bit).mPart : lookup(names[i]);
            if (part <= 0 || parts[part].mParent < 0)
                continue;
            const auto& child = parts[part];
            const auto& parent = parts[child.mParent];
            const auto origin = child.mBindWorld.getTrans();
            const auto base = parent.mBindWorld.getTrans();
            osg::Vec3f point = origin, normal = origin - base;
            if (bit == 32 || bit == 16)
            {
                // A welded pelvis or skull can be several pivots away
                // from the physical joint. Match the visual cut frame.
                if (bit == 32 && head > 0)
                    normal = parts[head].mBindWorld.getTrans() - base;
                if (cuts.mMask)
                {
                    const auto& joint = cuts.joint(bit);
                    const auto from = rig.mBind.find(Misc::StringUtils::lowerCase(joint.mParent));
                    const auto to = rig.mBind.find(Misc::StringUtils::lowerCase(joint.mNext));
                    if (from != rig.mBind.end() && to != rig.mBind.end())
                    {
                        normal = to->second.mWorld.getTrans() - from->second.mWorld.getTrans();
                        if (bit == 16)
                            point = from->second.mWorld.getTrans() + normal * .75f;
                        else
                            result.mWaistFit = fitAnimalWaist(rig, origin, normal);
                    }
                }
                else if (bit == 16)
                    point -= normal * .16f;
                if (bit == 32 && result.mWaistFit)
                {
                    normal = result.mWaistFit->mNormal;
                    point = origin + normal * result.mWaistFit->mOffset;
                }
                else if (bit == 16 && neck && result.mNeckFit)
                {
                    normal = result.mNeckFit->mNormal;
                    point = *neck + normal * result.mNeckFit->mOffset;
                }
            }
            else
            {
                const auto end
                    = std::find_if(parts.begin(), parts.end(), [part](const auto& p) { return p.mParent == part; });
                normal
                    = (end == parts.end() ? child.mCenter * child.mBindWorld : osg::Vec3f(end->mBindWorld.getTrans()))
                    - origin;
                if (cuts.mMask)
                {
                    const auto& joint = cuts.joint(bit);
                    if (const auto it = rig.mBind.find(Misc::StringUtils::lowerCase(joint.mNext));
                        it != rig.mBind.end())
                        normal = it->second.mWorld.getTrans() - origin;
                }
                const bool atFoot = cuts.mMask && Misc::StringUtils::ciEndsWith(child.mBone, " Foot");
                point += normal * ((bit & 3u) ? (atFoot ? .32f : .18f) : cuts.mMask ? .59f : .48f);
            }
            // Some NIFs keep a dummy end bone at the joint itself.
            if (normal.length2() < 1e-6f)
                normal = origin - base;
            auto& width = result.mWidths[i];
            // Do not measure the whole chest behind a small forelimb.
            const auto* neighbour = bit == 32 ? &parent : nullptr;
            width = sectionWidth(neighbour, child, point, normal);
            // A projecting jaw or pair of tusks is a separate shape.
            // Taking their span together with the shoulder includes air
            // and can disallow a normal kagouti's neck.
            if (bit == 16)
                width = std::max(width, sectionWidth(nullptr, parent, point, normal));
            // Modular skins can end on either side of the joint. Sample
            // inside the neighbouring solid when the centre is in the gap.
            if (width < .01f)
                width = sectionWidth(neighbour, child, child.mCenter * child.mBindWorld, normal);
            if (width < .01f)
            {
                // In a compound the centre of mass can lie in empty space
                // between solids. A convex hull always contains the mean of
                // its vertices, even if its pivot is outside the visible skin.
                for (const auto& hull : child.mHulls)
                {
                    if (hull.mVertices.empty())
                        continue;
                    osg::Vec3f mean;
                    for (const auto& p : hull.mVertices)
                        mean += p;
                    mean /= static_cast<float>(hull.mVertices.size());
                    width = std::max(width, sectionWidth(nullptr, child, mean * child.mBindWorld, normal));
                }
            }
        }
        return result;
    }

    unsigned CreatureSections::available(float scale) const
    {
        // World units. The measuring plane follows the local anatomy,
        // independent of the corpse pose, random tilt or overall height.
        constexpr float maxThickness = 72.f;
        unsigned mask = 0;
        for (unsigned i = 0; i < mWidths.size(); ++i)
            if (mWidths[i] * std::abs(scale) <= maxThickness)
                mask |= 1u << i;
        for (unsigned pair : { 3u, 12u })
            if ((mask & pair) != pair)
                mask &= ~pair;
        return mSharedHem ? mask & ~3u : mask;
    }

    CreatureCuts CreatureCuts::build(const CreatureRig& rig, const MWRender::Animation& animation)
    {
        const auto& parts = rig.mParts;
        if (parts.size() < 2 || parts.size() > 64
            || std::any_of(parts.begin(), parts.end(), [](const auto& p) { return p.mIsRider; }))
            return {};

        // Resolve one skeleton prefix for the entire animal. In particular,
        // never mix the rider's Bip01 with a mount's A_Bip01 or BBip01.
        const auto root = Misc::StringUtils::lowerCase(parts.front().mBone);
        const auto prefixEnd = root.find("bip01 ");
        // The bovine skeleton has a BBip01 root and Bip01 limbs. Its
        // skull is welded to Neck2. The two horn branches stay with it.
        const bool bovine = root == "bbip01";
        if (rig.mArchetype == CreatureArchetype::Generic || (!bovine && prefixEnd == std::string::npos))
            return namedQuadruped(rig, animation);
        const auto prefix = bovine ? "Bip01 " : parts.front().mBone.substr(0, prefixEnd + 6);
        const auto index = [&](std::string_view suffix) {
            const std::string name = prefix + std::string(suffix);
            for (std::size_t i = 0; i < parts.size(); ++i)
                if (Misc::StringUtils::ciEqual(parts[i].mBone, name))
                    return static_cast<int>(i);
            return -1;
        };
        const auto below = [&](int part, int ancestor) {
            while (part >= 0 && part != ancestor)
                part = parts[part].mParent;
            return part >= 0;
        };
        const auto visual = [&](std::initializer_list<std::string_view> candidates) {
            for (const auto name : candidates)
                if (auto key = prefix + std::string(name); animation.getNode(key))
                    return key;
            return std::string{};
        };
        int head = index(bovine ? "Neck2" : "Head");
        if (head < 0)
        {
            // The Redoran hound uses an unprefixed skull above a jaw named
            // "Jaw (Bip01 Head)". The jaw must stay attached to the skull.
            for (std::size_t i = 0; i < parts.size(); ++i)
                if (Misc::StringUtils::ciEqual(parts[i].mBone, "Head"))
                    head = static_cast<int>(i);
        }
        if (head < 1)
            return {};
        CreatureCuts cuts;
        const auto add = [&](unsigned bit, int part, const std::string& parent, const std::string& next) {
            if (part <= 0 || parts[part].mParent < 0 || parent.empty() || next.empty())
                return;
            cuts.mJoints[std::countr_zero(bit)] = { part, parent, next };
            cuts.mMask |= bit;
        };
        const std::string neck = bovine ? visual({ "Neck1" }) : visual({ "Neck2", "Neck1", "Neck" });
        // The physical skull may include the last neck segment. Use
        // the actual head pivot for the visible section, clear of the
        // shoulders and forelegs, even when both share one Jolt body.
        const auto skull = bovine ? visual({ "Head", "Head." }) : std::string{};
        add(16, head, neck, skull.empty() ? parts[head].mBone : skull);
        const int spine = index("Spine1") > 0 ? index("Spine1") : index("Spine2");
        const int hip = index("L Thigh");
        const int fore = index("L UpperArm");
        if (spine > 0 && below(head, spine) && below(fore, spine) && below(index("R UpperArm"), spine)
            && !below(hip, spine) && !below(index("R Thigh"), spine))
        {
            // BBip01 is a controller on the ground. Its welded pelvis
            // defines the axis of the trunk.
            const auto pelvis = bovine ? visual({ "Pelvis", "Spine" }) : std::string{};
            const auto& parent = parts[parts[spine].mParent];
            add(32, spine, pelvis.empty() ? parent.mBone : pelvis, parts[head].mBone);
        }

        // Alits and kagouti walk on the two physical UpperArm -> Forearm
        // chains. The unused thigh nodes in their NIFs have no Jolt bodies.
        const bool twoLegged = index("Spine") == 0 && hip < 0 && index("R Thigh") < 0;
        // A short calf (nix-hound) or an ankle that doubles back on
        // itself (rodents) puts the knee plane through the belly and
        // tail. Cut the weight-bearing length below the hock instead.
        const int leftCalf = index("L Calf"), rightCalf = index("R Calf");
        const std::array feet{ index("L Foot"), index("R Foot") };
        const std::array toes{ visual({ "L Toe1", "L Toe0", "L Toe" }), visual({ "R Toe1", "R Toe0", "R Toe" }) };
        const auto hasFoot = [&](unsigned side, int calf) {
            const int foot = feet[side];
            return calf > 0 && foot > 0 && parts[foot].mParent == calf && parts[foot].mHasGeometry && !toes[side].empty();
        };
        const auto useFoot = [&](unsigned side, int calf) {
            const auto& end = parts[feet[side]];
            const osg::Vec3f hock = end.mBindWorld.getTrans();
            const osg::Vec3f shin = hock - parts[calf].mBindWorld.getTrans();
            if (!parts[calf].mHasGeometry || (end.mCenter * end.mBindWorld - hock).length2() > 2.25f * shin.length2())
                return true;
            const auto tip = rig.mBind.find(Misc::StringUtils::lowerCase(toes[side]));
            if (tip == rig.mBind.end())
                return false;
            const osg::Vec3f paw = tip->second.mWorld.getTrans() - hock;
            return shin * paw < 0.f && paw.length2() > .25f * shin.length2();
        };
        // The vanilla rat welds only one paw into the calf. Keep both
        // physical roots at the same anatomical level for paired cuts.
        const bool atFoot = hasFoot(0, leftCalf) && hasFoot(1, rightCalf)
            && (bovine || useFoot(0, leftCalf) || useFoot(1, rightCalf));
        for (const unsigned side : { 0u, 1u })
        {
            const std::string tag = side ? "R " : "L ";
            const int shoulder = index(tag + "UpperArm"), elbow = index(tag + "Forearm");
            if (shoulder > 0 && elbow > 0 && parts[elbow].mParent == shoulder)
            {
                if (twoLegged || bovine)
                    add((twoLegged ? 1u : 4u) << side, elbow, parts[shoulder].mBone, visual({ tag + "Hand" }));
                else if ((parts[elbow].mBindWorld.getTrans() - parts[shoulder].mBindWorld.getTrans()).length()
                    > rig.mBodyExtent * .035f)
                {
                    auto pivot = visual({ tag + "Clavicle" });
                    if (pivot.empty() && parts[shoulder].mParent >= 0)
                        pivot = parts[parts[shoulder].mParent].mBone;
                    add(4u << side, shoulder, pivot, parts[elbow].mBone);
                }
            }
            const int thigh = index(tag + "Thigh"), calf = index(tag + "Calf");
            if (thigh > 0 && calf > 0 && parts[calf].mParent == thigh)
            {
                if (atFoot)
                    add(1u << side, feet[side], parts[calf].mBone, toes[side]);
                else
                    add(1u << side, calf, parts[thigh].mBone, visual({ tag + "Foot" }));
            }
        }
        // Some skeletons (including the horker) drive a single broad
        // fluke with two hind-leg chains. There is no gap through the skin
        // at the knees. Do not cut the same fan twice or leave half a rim.
        if ((cuts.mMask & 3u) == 3u && !twoLegged && !atFoot)
        {
            const auto& left = parts[leftCalf];
            const auto& right = parts[rightCalf];
            auto axis = right.mBindWorld.getTrans() - left.mBindWorld.getTrans();
            const float distance = axis.normalize();
            const auto span = [&](const CreatureRigPart& part) {
                std::pair<float, float> result{ std::numeric_limits<float>::max(),
                    std::numeric_limits<float>::lowest() };
                for (const auto& hull : part.mHulls)
                    for (const auto& v : hull.mVertices)
                    {
                        const float x = (v * part.mBindWorld) * axis;
                        result.first = std::min(result.first, x);
                        result.second = std::max(result.second, x);
                    }
                return result;
            };
            const auto a = span(left), b = span(right);
            if (distance < .01f
                || (b.first - a.second < distance * .3f && a.second - a.first + b.second - b.first > distance * 1.5f))
                cuts.mMask &= ~3u;
        }
        // A mirrored pair is a single gameplay option. Never select its
        // missing side, even when the visible skeleton contains a dummy.
        for (const unsigned pair : { 3u, 12u })
            if ((cuts.mMask & pair) != pair)
                cuts.mMask &= ~pair;
        if (!cuts.mMask)
            return {};

        cuts.mZones.resize(parts.size());
        for (std::size_t i = 0; i < parts.size(); ++i)
        {
            const auto& part = parts[i];
            unsigned zone = i == 0 ? 32u : cuts.mZones[part.mParent];
            // Some models animate the jaw, tusks or horns on Ponytail
            // links under the skull. Only a true tail is a non-cut zone.
            if (below(static_cast<int>(i), head))
                zone = 16;
            else if (part.mIsTail)
                zone = 0;
            for (unsigned side : { 0u, 1u })
            {
                const std::string tag = side ? "R " : "L ";
                if (int(i) == index(tag + "UpperArm"))
                    zone = (twoLegged ? 1u : 4u) << side;
                if (int(i) == index(tag + "Thigh"))
                    zone = 1u << side;
            }
            cuts.mZones[i] = zone & cuts.mMask;
        }
        return cuts;
    }

    namespace
    {
        constexpr std::array<int, 6> sAnimalParts{ ESM::PRT_LKnee, ESM::PRT_RKnee, ESM::PRT_LUpperarm,
            ESM::PRT_RUpperarm, ESM::PRT_Head, ESM::PRT_Cuirass };
    }

    int CreatureCuts::hitPart(const CreatureRig& rig, std::string_view bone) const
    {
        const auto resolve = [&](std::size_t index) -> int {
            if (index >= mZones.size() || index >= rig.mParts.size())
                return -1;
            if (const unsigned zone = mZones[index])
            {
                const unsigned bit = std::countr_zero(zone);
                return bit < sAnimalParts.size() ? sAnimalParts[bit] : -1;
            }
            return rig.mParts[index].mIsTail ? ESM::PRT_Tail : -1;
        };
        for (std::size_t i = 0; i < rig.mParts.size(); ++i)
            if (Misc::StringUtils::ciEqual(rig.mParts[i].mBone, bone))
                return resolve(i);
        for (const auto& welded : rig.mWeldedBones)
            if (welded.mParent >= 0 && static_cast<std::size_t>(welded.mParent) < rig.mParts.size()
                && Misc::StringUtils::ciEqual(welded.mBone, bone))
                return resolve(static_cast<std::size_t>(welded.mParent));
        return -1;
    }

    unsigned CreatureCuts::contact(const CreatureRig& rig, const MWRender::Animation& animation, const osg::Vec3f& point,
        int hit, unsigned allowedMask) const
    {
        if (hit == ESM::PRT_Tail)
            return 0;
        for (unsigned i = 0; i < sAnimalParts.size(); ++i)
            if (hit == sAnimalParts[i])
                return (1u << i) & mMask & allowedMask;
        // Bounds-based combat and unweighted attachments supply no
        // triangle. Use the animated hulls only for these contacts.
        if (mZones.empty())
            return 0;
        float best = std::numeric_limits<float>::max();
        unsigned zone = 0;
        for (std::size_t i = 0; i < rig.mParts.size(); ++i)
        {
            if (i >= mZones.size() || (mZones[i] & allowedMask) == 0u)
                continue;
            const auto& part = rig.mParts[i];
            const auto pose = animation.getBoneWorldMatrix(part.mBone);
            if (!pose)
                continue;
            const auto local = point * osg::Matrixf::inverse(*pose);
            for (const auto& hull : part.mHulls)
            {
                osg::BoundingBoxf bounds;
                for (const auto& v : hull.mVertices)
                    bounds.expandBy(v);
                if (!bounds.valid())
                    continue;
                osg::Vec3f closest;
                for (int j = 0; j < 3; ++j)
                    closest[j] = std::clamp(local[j], bounds._min[j], bounds._max[j]);
                const float score
                    = (closest * *pose - point).length2() + .01f * (hull.mCenter * *pose - point).length2();
                if (score < best)
                {
                    zone = mZones[i];
                    best = score;
                }
            }
        }
        return zone;
    }

    bool CreatureCuts::aimedHeadContact(const CreatureRig& rig, const MWRender::Animation& animation,
        const osg::Vec3f& hitPos, const osg::Vec3f& aimOrigin, const osg::Vec3f& aimDir,
        const osg::Vec3f* sweepFrom, const osg::Vec3f* sweepTo) const
    {
        if (!(mMask & 16u) || mZones.empty())
            return false;
        const auto pointToRayDist = [](const osg::Vec3f& pt, const osg::Vec3f& orig, const osg::Vec3f& dir) -> float {
            const osg::Vec3f d = pt - orig;
            const float along = std::max(0.f, d * dir);
            return (orig + dir * along - pt).length();
        };
        const auto pointToSegDist = [](const osg::Vec3f& pt, const osg::Vec3f& a, const osg::Vec3f& b) -> float {
            const osg::Vec3f ab = b - a;
            const float len2 = ab.length2();
            const float t = len2 > 1e-6f ? std::clamp(((pt - a) * ab) / len2, 0.f, 1.f) : 0.f;
            return (a + ab * t - pt).length();
        };
        for (std::size_t i = 0; i < rig.mParts.size() && i < mZones.size(); ++i)
        {
            if (mZones[i] != 16u)
                continue;
            const auto& part = rig.mParts[i];
            const auto pose = animation.getBoneWorldMatrix(part.mBone);
            if (!pose)
                continue;
            for (const auto& hull : part.mHulls)
            {
                osg::BoundingBoxf worldBounds;
                for (const auto& v : hull.mVertices)
                    worldBounds.expandBy(v * *pose);
                if (!worldBounds.valid())
                    continue;
                const osg::Vec3f centerWorld = worldBounds.center();
                const float radius = std::clamp(worldBounds.radius() * 0.65f, 5.f, 22.f);
                // Keep head aim-assist localized near the head/neck region so a hit on the
                // rump or hind legs cannot be hijacked by an infinite aim ray.
                if ((hitPos - centerWorld).length() > radius + 24.f)
                    continue;
                if (pointToRayDist(centerWorld, aimOrigin, aimDir) <= radius + 5.f)
                    return true;
                if (sweepFrom && sweepTo && pointToSegDist(centerWorld, *sweepFrom, *sweepTo) <= radius + 4.f)
                    return true;
            }
        }
        return false;
    }
}
