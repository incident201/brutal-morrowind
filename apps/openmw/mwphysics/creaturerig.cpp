#include "creaturerig.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <istream>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <components/debug/debuglog.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/misc/strings/algorithm.hpp>
#include <components/misc/strings/lower.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/vfs/manager.hpp>
#include <components/vfs/pathutil.hpp>
#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwrender/actoranimation.hpp"
#include "../mwrender/animation.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/livecellref.hpp"
#include "../mwworld/ptr.hpp"
namespace MWPhysics
{
    namespace
    {
        constexpr VFS::Path::NormalizedView sRigFile("brutal/creature_rigs.txt");
        constexpr float sHumanMass = 64.f; // total mass of the NPC ragdoll

        std::string rigKey(std::string_view model)
        {
            std::string key = Misc::StringUtils::lowerCase(model);
            std::replace(key.begin(), key.end(), '/', '\\');
            return key;
        }

        std::vector<std::string> split(const std::string& line)
        {
            std::vector<std::string> fields;
            std::stringstream stream(line);
            std::string field;
            while (std::getline(stream, field, '\t'))
                fields.push_back(field);
            return fields;
        }

        CreatureRigPart parsePart(const std::vector<std::string>& fields, std::size_t index)
        {
            if (fields.size() != 14)
                throw std::runtime_error("expected 14 fields in a part line");
            CreatureRigPart part;
            part.mBone = fields[0];
            part.mParent = std::stoi(fields[1]);
            part.mCenter = osg::Vec3f(std::stof(fields[2]), std::stof(fields[3]), std::stof(fields[4]));
            part.mAxis = osg::Vec3f(std::stof(fields[5]), std::stof(fields[6]), std::stof(fields[7]));
            part.mHalfLength = std::stof(fields[8]);
            part.mRadius = std::stof(fields[9]);
            part.mMass = std::stof(fields[10]);
            part.mSwing1 = std::stof(fields[11]);
            part.mSwing2 = std::stof(fields[12]);
            part.mTwist = std::stof(fields[13]);
            const auto finiteVector = [](const osg::Vec3f& value) {
                return std::isfinite(value.x()) && std::isfinite(value.y()) && std::isfinite(value.z());
            };
            if (!finiteVector(part.mCenter) || !finiteVector(part.mAxis)
                || !std::isfinite(part.mHalfLength) || !std::isfinite(part.mRadius) || !std::isfinite(part.mMass)
                || !std::isfinite(part.mSwing1) || !std::isfinite(part.mSwing2) || !std::isfinite(part.mTwist)
                || part.mHalfLength < 0.f || !std::isfinite(part.mAxis.length()))
                throw std::runtime_error("non-finite or invalid dimensions for part " + part.mBone);
            if ((index == 0) != (part.mParent < 0) || part.mParent >= static_cast<int>(index) || part.mMass <= 0.f
                || part.mRadius <= 0.f || part.mAxis.normalize() < 1e-3f)
                throw std::runtime_error("invalid part " + part.mBone);
            return part;
        }

        std::map<std::string, CreatureRig> loadRigs()
        {
            std::map<std::string, CreatureRig> rigs;
            const auto* vfs = MWBase::Environment::get().getResourceSystem()->getVFS();
            if (!vfs->exists(sRigFile))
                return rigs;
            const auto stream = vfs->get(sRigFile);
            std::string line, model;
            std::size_t remaining = 0;
            CreatureRig current;
            while (std::getline(*stream, line))
            {
                if (!line.empty() && line.back() == '\r')
                    line.pop_back();
                if (line.empty() || line[0] == '#')
                    continue;
                const auto fields = split(line);
                try
                {
                    if (remaining == 0)
                    {
                        if (fields.size() != 3 || fields[0] != "rig")
                            throw std::runtime_error("expected a rig line");
                        model = fields[1];
                        remaining = std::stoul(fields[2]);
                        current = {};
                        if (remaining == 0)
                            throw std::runtime_error("rig without parts");
                        continue;
                    }
                    CreatureRigPart part = parsePart(fields, current.mParts.size());
                    current.mTotalMass += part.mMass;
                    current.mParts.push_back(std::move(part));
                    if (--remaining == 0)
                        rigs.emplace(rigKey(model), std::move(current));
                }
                catch (const std::exception& error)
                {
                    Log(Debug::Error) << "Creature rig file rejected, creatures keep their death animations: "
                                      << error.what() << " in: " << line;
                    return {};
                }
            }
            Log(Debug::Info) << "Loaded " << rigs.size() << " creature ragdoll rigs";
            return rigs;
        }
    }

    float CreatureRig::kickScale(float actorScale) const
    {
        const float mass = mTotalMass * std::pow(std::max(actorScale, .01f), 2.25f);
        // Never above the NPC's push: its recoil is already a long stagger.
        return std::clamp(std::sqrt(sHumanMass / std::max(mass, 1.f)), .25f, 1.f);
    }

    namespace
    {
        struct KnownModelPolicy
        {
            bool canDecapitate = true;
            bool canBisect = true;
            bool canSeverArms = true;
            bool canSeverLegs = true;
        };

        // Verified upright fleshy humanoid creature models from Morrowind + Tribunal + Bloodmoon.
        const std::map<std::string, KnownModelPolicy, std::less<>>& knownFleshyHumanoids()
        {
            static const std::map<std::string, KnownModelPolicy, std::less<>> models = {
                // Bosses and deities
                { "r\\lordvivec.nif", {} },
                { "r\\almelexia.nif", {} },
                { "r\\almelexia_warrior.nif", {} },
                { "r\\dagothr.nif", {} },
                { "r\\hircine.nif", {} },
                // Humanoid daedra
                { "r\\dremora.nif", {} },
                { "r\\golden saint.nif", {} },
                { "r\\scamp_fetch.nif", {} },
                { "r\\daedroth.nif", {} },
                { "r\\wingedtwilight.nif", {} },
                { "r\\hunger.nif", {} },
                // Sixth House & corprus
                { "r\\ashslave.nif", {} },
                { "r\\ashzombie.nif", {} },
                { "r\\ashghoul.nif", {} },
                { "r\\ascendedsleeper.nif", { true, true, true, false } }, // floating robe, dummy leg bones
                { "r\\ashvampire.nif", {} },
                { "r\\lame_corprus.nif", { false, true, true, true } }, // dummy Bip01 Head bone (0 head-weighted vertices)
                { "r\\corprus_stalker.nif", {} },
                // Fleshy undead & others
                { "r\\bonewalker.nif", {} },
                { "r\\greatbonewalker.nif", {} },
                { "r\\cr_draugr.nif", {} },
                { "r\\draugrlord.nif", {} },
                { "r\\goblin01.nif", {} },
                { "r\\goblin02.nif", {} },
                { "r\\goblin03.nif", {} },
                { "r\\udyrfrykte.nif", {} },
                { "wolf\\skinnpc.nif", {} },
                // Aliased Bip01 humanoids (Stage 3)
                { "r\\iceminion.nif", {} },
                // Verified Tamriel Rebuilt / Project Tamriel fleshy humanoids
                { "pc\\cr\\pc_minotaur_01.nif", {} },
                { "pc\\cr\\pc_minotaur_02.nif", {} },
                { "sky\\r\\sky_draugr_axeman.nif", {} },
                { "sky\\r\\sky_draugrlord.nif", {} },
                { "sky\\r\\sky_giant.nif", {} },
                { "sky\\r\\sky_goblinthr_01.nif", {} },
                { "sky\\r\\sky_hagraven_01.nif", {} },
                { "sky\\r\\sky_wereboar_01.nif", {} },
                { "sky\\r\\sky_werewolf_01.nif", {} },
                { "tr\\cr\\tr_cr_daedroth_mrch.nif", {} },
                { "tr\\cr\\tr_cr_devourer_01.nif", {} },
                { "tr\\cr\\tr_cr_herne_01.nif", {} },
                { "tr\\cr\\tr_cr_morphoid_01.nif", {} },
                { "tr\\cr\\tr_cr_nocturnal_01.nif", {} },
                { "tr\\cr\\tr_cr_nocturnal_02.nif", {} },
                { "tr\\cr\\tr_cr_seducer_01.nif", {} },
                { "tr\\cr\\tr_cr_seducerdark_02.nif", {} },
                { "tr\\cr\\tr_dremora.nif", {} },
                { "tr\\cr\\tr_dremora_archer.nif", {} },
                { "tr\\cr\\tr_dremora_caster.nif", {} },
                { "tr\\cr\\tr_goblin_blind_01.nif", {} },
                { "tr\\cr\\tr_goblin_blind_02.nif", {} },
                { "tr\\cr\\tr_goblin_blind_03.nif", {} },
                { "tr\\cr\\tr_goblin_blind_04.nif", {} },
                { "tr\\cr\\tr_goblinshaman.nif", {} },
                { "tr\\cr\\tr_troll_armor_01.nif", {} },
                { "tr\\cr\\tr_troll_armor_02.nif", {} },
                { "tr\\cr\\tr_troll_armor_03.nif", {} },
                { "tr\\cr\\tr_troll_armor_04.nif", {} },
                { "tr\\cr\\tr_troll_cave01.nif", {} },
                { "tr\\cr\\tr_troll_cave02.nif", {} },
                { "tr\\cr\\tr_troll_cave03.nif", {} },
                { "tr\\cr\\tr_troll_cave04.nif", {} },
                { "tr\\cr\\tr_troll_frost01.nif", {} },
                { "tr\\cr\\tr_troll_frost02.nif", {} },
                { "tr\\cr\\tr_troll_frost03.nif", {} },
                { "tr\\cr\\tr_troll_frost04.nif", {} },
                { "tr\\cr\\tr_vermai.nif", {} },
                { "tr\\cr\\tr_vermai_helmet.nif", {} },
                { "tr\\cr\\tr_vile_dae_c.nif", {} },
                { "tr\\cr\\tr_xivilai.nif", {} },
            };
            return models;
        }

        // Known non-flesh or composite-skeleton models excluded even if an ESM record has bloodType == 0.
        const std::set<std::string, std::less<>>& dismemberBlacklist()
        {
            static const std::set<std::string, std::less<>> blocked = {
                "r\\atronach_fire.nif",
                "r\\atronach_frost.nif",
                "r\\atronach_storm.nif",
                "r\\ancestorghost.nif",
                "r\\dwarvenspecter.nif",
                "r\\skeleton.nif",
                "r\\liche.nif",
                "r\\liche_king.nif",
                "r\\spriggan.nif",
                "r\\steam_centurions.nif",
                "r\\centurion_sphere.nif",
                "r\\centurion_spider.nif",
                "r\\fabricant.nif",
                "r\\fabricant_hulking.nif",
                "r\\fabricant_imperfect.nif",
                "r\\kwama warior.nif",
                "r\\kwama queen.nif",
                "r\\kwama worker.nif",
                "r\\kwama forager.nif",
                "r\\icemraider.nif",
                "r\\bonelord.nif",
                "r\\byagram.nif",
                "r\\heart_akulakhan.nif",
                "r\\hircine_bear_larger.nif",
                "r\\hircinewolf.nif",
                // Very wide / oversized creatures where halving across the torso looks unnatural
                "r\\clannfear_daddy.nif", // Ogrim / Ogrim Titan (waist ~98x85, shoulders ~105)
                "r\\frostgiant.nif", // Frost Giant / Karstaag (height ~270, shoulders ~73)
                "r\\ice troll.nif", // Grahl (height ~202, waist ~62x50, massive torso capsule)
                "pc\\cr\\pc_sload_01.nif", // Sload (bloated torso waist ~86x56)
                // Tamriel Rebuilt / Project Tamriel non-flesh blood=0 models
                "pc\\cr\\pc_spriggan.nif",
                "pc\\cr\\pc_wraith_01.nif",
                "pc\\cr\\pc_wraith_02.nif",
                "tr\\cr\\tr_monarch_flame.nif",
                "tr\\cr\\tr_monarch_frost.nif",
                "tr\\cr\\tr_storm_tyrant.nif",
            };
            return blocked;
        }

        bool isUprightBip01Humanoid(
            const MWWorld::Ptr& ptr, const MWRender::Animation& animation, float& outSpineLength)
        {
            const auto bonePos = [&](std::string_view canonical) -> std::optional<osg::Vec3f> {
                const std::string resolved = resolveHumanoidBoneName(animation, canonical);
                if (resolved.empty()) return std::nullopt;
                if (const auto m = animation.getBoneWorldMatrix(resolved))
                    return m->getTrans();
                return std::nullopt;
            };
            const auto pelvis = bonePos("Bip01 Pelvis");
            const auto spine1 = bonePos("Bip01 Spine1");
            const auto neck = bonePos("Bip01 Neck");
            const auto head = bonePos("Bip01 Head");
            const auto lUpper = bonePos("Bip01 L UpperArm");
            const auto rUpper = bonePos("Bip01 R UpperArm");
            const auto lForearm = bonePos("Bip01 L Forearm");
            const auto rForearm = bonePos("Bip01 R Forearm");
            const auto lHand = bonePos("Bip01 L Hand");
            const auto rHand = bonePos("Bip01 R Hand");
            const auto lThigh = bonePos("Bip01 L Thigh");
            const auto rThigh = bonePos("Bip01 R Thigh");
            const auto lCalf = bonePos("Bip01 L Calf");
            const auto rCalf = bonePos("Bip01 R Calf");
            const auto lFoot = bonePos("Bip01 L Foot");
            const auto rFoot = bonePos("Bip01 R Foot");
            if (!pelvis || !spine1 || !neck || !head || !lUpper || !rUpper || !lForearm || !rForearm
                || !lHand || !rHand || !lThigh || !rThigh || !lCalf || !rCalf || !lFoot || !rFoot)
                return false;

            const osg::Vec3f midThigh = (*lThigh + *rThigh) * 0.5f;
            const osg::Vec3f midFoot = (*lFoot + *rFoot) * 0.5f;
            // Some modded skeletons (e.g. TR Skyrim Draugr / Giant) place Bip01 Pelvis at floor origin
            // while thighs sit at hip height; measure torso from hip level when Pelvis is near feet.
            const osg::Vec3f hipOrigin = ((*pelvis - midFoot).length2() < (midThigh - midFoot).length2() * 0.25f)
                ? midThigh : *pelvis;
            const osg::Vec3f spineVec = *neck - hipOrigin;
            const float spineLen = spineVec.length();
            if (!std::isfinite(spineLen) || spineLen < 5.f)
                return false;
            // Reject overly wide or giant modded creatures (e.g. ogres/giants) in runtime fallback.
            const float shoulderSpan = (*lUpper - *rUpper).length();
            const float bodyHeight = (*head - midFoot).length();
            if (!std::isfinite(shoulderSpan) || !std::isfinite(bodyHeight)
                || shoulderSpan > 62.f || bodyHeight > 225.f)
                return false;
            outSpineLength = spineLen;

            // Evaluate upright posture in actor-root local space while alive & upright,
            // or use pose-invariant spine-to-leg alignment when already ragdolled/dead.
            osg::Vec3f spineDir = spineVec / spineLen;
            osg::Vec3f legVec = midFoot - midThigh;
            const float legLen = legVec.normalize();
            const bool legsBelow = std::isfinite(legLen) && legLen >= 5.f && (spineDir * legVec) <= -0.45f;
            const bool alive = !ptr.getClass().getCreatureStats(ptr).isDead() && !animation.isRagdollPose();
            if (alive)
            {
                osg::Quat invRot;
                if (const auto* root = ptr.getRefData().getBaseNode())
                    invRot = root->getAttitude().inverse();
                const auto toLocal = [&](const osg::Vec3f& p) { return invRot * (p - hipOrigin); };
                const osg::Vec3f lNeck = toLocal(*neck);
                const osg::Vec3f lHead = toLocal(*head);
                const osg::Vec3f lShoulder = (toLocal(*lUpper) + toLocal(*rUpper)) * 0.5f;
                const float spineVert = lNeck.z() / spineLen;
                const float torsoRatio = lShoulder.z() / spineLen;
                return spineVert >= 0.50f && torsoRatio >= 0.45f
                    && lNeck.z() > 0.f && lHead.z() > 0.f && legsBelow;
            }
            return legsBelow;
        }

        std::optional<CreatureRig> synthesizeHumanoidRig(const MWWorld::Ptr& ptr, const MWRender::Animation& animation)
        {
            struct PartSpec
            {
                std::string_view bone;
                std::string_view end;
                float radius;
                float mass;
                int parent;
                float swing1, swing2, twist;
            };
            constexpr std::array<PartSpec, 11> specs = { {
                { "Bip01 Pelvis", "Bip01 Spine1", 11.f, 12.f, -1, 0, 0, 0 },
                { "Bip01 Spine1", "Bip01 Neck", 12.f, 15.f, 0, 35, 35, 25 },
                { "Bip01 Head", "", 8.f, 5.f, 1, 55, 55, 50 },
                { "Bip01 L UpperArm", "Bip01 L Forearm", 4.5f, 3.f, 1, 120, 120, 120 },
                { "Bip01 L Forearm", "Bip01 L Hand", 4.f, 2.f, 3, 105, 90, 90 },
                { "Bip01 R UpperArm", "Bip01 R Forearm", 4.5f, 3.f, 1, 120, 120, 120 },
                { "Bip01 R Forearm", "Bip01 R Hand", 4.f, 2.f, 5, 105, 90, 90 },
                { "Bip01 L Thigh", "Bip01 L Calf", 6.5f, 7.f, 0, 90, 75, 45 },
                { "Bip01 L Calf", "Bip01 L Foot", 5.f, 4.f, 7, 95, 70, 45 },
                { "Bip01 R Thigh", "Bip01 R Calf", 6.5f, 7.f, 0, 90, 75, 45 },
                { "Bip01 R Calf", "Bip01 R Foot", 5.f, 4.f, 9, 95, 70, 45 },
            } };
            const auto boneMat = [&](std::string_view canonical, std::string& resolved) -> std::optional<osg::Matrixf> {
                resolved = resolveHumanoidBoneName(animation, canonical);
                if (resolved.empty()) return std::nullopt;
                return animation.getBoneWorldMatrix(resolved);
            };
            std::string pelvisName, neckName, lThighName, rThighName, lFootName, rFootName;
            const auto pelvisMat = boneMat("Bip01 Pelvis", pelvisName);
            const auto neckMat = boneMat("Bip01 Neck", neckName);
            const auto lThighMat = boneMat("Bip01 L Thigh", lThighName);
            const auto rThighMat = boneMat("Bip01 R Thigh", rThighName);
            const auto lFootMat = boneMat("Bip01 L Foot", lFootName);
            const auto rFootMat = boneMat("Bip01 R Foot", rFootName);
            if (!pelvisMat || !neckMat || !lThighMat || !rThighMat || !lFootMat || !rFootMat)
                return std::nullopt;
            const osg::Vec3f midThigh = (lThighMat->getTrans() + rThighMat->getTrans()) * 0.5f;
            const osg::Vec3f midFoot = (lFootMat->getTrans() + rFootMat->getTrans()) * 0.5f;
            const bool pelvisAtFloor = (pelvisMat->getTrans() - midFoot).length2()
                < (midThigh - midFoot).length2() * 0.25f;
            const osg::Vec3f hipWorld = pelvisAtFloor ? midThigh : osg::Vec3f(pelvisMat->getTrans());
            const float spineLen = (neckMat->getTrans() - hipWorld).length();
            if (!std::isfinite(spineLen) || spineLen < 5.f) return std::nullopt;
            const float actorScale = std::max(ptr.getCellRef().getScale(), 0.01f);
            const float humanScale = std::clamp(spineLen / 45.f, 0.35f, 4.f);
            const float massRatio = std::pow(humanScale, 2.25f);
            const float unscaledMassRatio = massRatio / std::pow(actorScale, 2.25f);
            std::string spine1Name, spine2Name;
            const auto spine1Mat = boneMat("Bip01 Spine1", spine1Name);
            const auto spine2Mat = boneMat("Bip01 Spine2", spine2Name);
            const bool coincidentPelvisSpine1 = spine1Mat && spine2Mat
                && (spine1Mat->getTrans() - hipWorld).length() < 2.f * humanScale
                && (spine2Mat->getTrans() - hipWorld).length() > 4.f * humanScale;

            CreatureRig rig;
            rig.mParts.reserve(specs.size());
            for (const auto& spec : specs)
            {
                std::string resolved;
                const auto startMat = boneMat(spec.bone, resolved);
                if (!startMat) return std::nullopt;
                const osg::Vec3f scaleVec = startMat->getScale();
                const float boneSize = (scaleVec.x() + scaleVec.y() + scaleVec.z()) / 3.f;
                if (!std::isfinite(boneSize) || boneSize <= 1e-3f) return std::nullopt;
                osg::Vec3f endWorld;
                if (coincidentPelvisSpine1 && spec.parent < 0)
                    endWorld = spine2Mat->getTrans();
                else if (!spec.end.empty())
                {
                    std::string endResolved;
                    const auto endMat = boneMat(spec.end, endResolved);
                    if (!endMat) return std::nullopt;
                    endWorld = endMat->getTrans();
                }
                else
                {
                    osg::Vec3f up = startMat->getTrans() - neckMat->getTrans();
                    if (up.normalize() < 1e-3f) up = osg::Vec3f(0, 0, 1);
                    endWorld = startMat->getTrans() + up * (14.f * humanScale);
                }
                const osg::Matrixf invStart = osg::Matrixf::inverse(*startMat);
                const osg::Vec3f localStart = (spec.parent < 0 && pelvisAtFloor)
                    ? osg::Vec3f(hipWorld * invStart)
                    : (coincidentPelvisSpine1 && spec.parent == 0 && spec.bone == "Bip01 Spine1")
                        ? osg::Vec3f(osg::Vec3f(spine2Mat->getTrans()) * invStart)
                        : osg::Vec3f(0.f, 0.f, 0.f);
                const osg::Vec3f localEnd = endWorld * invStart;
                osg::Vec3f axis = localEnd - localStart;
                const float localLen = axis.normalize();
                if (!std::isfinite(localLen) || localLen < 1e-3f)
                    axis = osg::Vec3f(0, 0, 1);
                CreatureRigPart part;
                part.mBone = resolved;
                part.mParent = spec.parent;
                part.mCenter = (localStart + localEnd) * 0.5f;
                part.mAxis = axis;
                part.mRadius = std::max(0.5f, spec.radius * humanScale / boneSize);
                part.mHalfLength = std::max(0.05f, 0.5f * localLen - part.mRadius);
                part.mMass = std::max(0.25f, spec.mass * massRatio / std::pow(boneSize, 2.25f));
                part.mSwing1 = spec.swing1;
                part.mSwing2 = spec.swing2;
                part.mTwist = spec.twist;
                rig.mTotalMass += std::max(0.25f, spec.mass * unscaledMassRatio);
                rig.mParts.push_back(std::move(part));
            }
            return rig;
        }
    }

    std::vector<std::string> humanoidBoneCandidates(std::string_view canonical)
    {
        std::vector<std::string> out;
        out.emplace_back(canonical);
        if (Misc::StringUtils::ciEqual(canonical, "Bip01 Head"))
        {
            out.emplace_back("Bip01 Head nolook");
            out.emplace_back("Bip01 Head1");
            out.emplace_back("Bip01 BoneHead");
            out.emplace_back("Bone Head");
        }
        else if (Misc::StringUtils::ciEqual(canonical, "Bip01 Neck"))
            out.emplace_back("Bip01 Neck1");
        else if (Misc::StringUtils::ciEqual(canonical, "Bip01 Spine1"))
            out.emplace_back("Bip01 Spjne1");
        else if (Misc::StringUtils::ciEqual(canonical, "Bip01 L Forearm"))
            out.emplace_back("Bip01 LA_L");
        out.push_back("B_" + std::string(canonical));
        return out;
    }

    std::string resolveHumanoidBoneName(const MWRender::Animation& animation, std::string_view canonical)
    {
        for (const auto& candidate : humanoidBoneCandidates(canonical))
            if (animation.getBoneWorldMatrix(candidate))
                return candidate;
        return {};
    }

    DismemberCapabilities classifyHumanoidDismemberment(
        const MWWorld::Ptr& ptr, const MWRender::Animation* animation)
    {
        DismemberCapabilities caps;
        if (ptr.isEmpty() || !animation || ptr == MWMechanics::getPlayer())
            return caps;

        const auto computeTorsoScale = [&]() {
            const std::string pName = resolveHumanoidBoneName(*animation, "Bip01 Pelvis");
            const std::string nName = resolveHumanoidBoneName(*animation, "Bip01 Neck");
            if (!pName.empty() && !nName.empty())
            {
                const auto p = animation->getBoneWorldMatrix(pName);
                const auto n = animation->getBoneWorldMatrix(nName);
                if (p && n)
                {
                    const float len = (n->getTrans() - p->getTrans()).length();
                    if (std::isfinite(len) && len > 5.f)
                        return std::clamp(len / 45.f, 0.5f, 3.f);
                }
            }
            return 1.f;
        };

        if (ptr.getClass().isNpc())
        {
            caps.allowed = true;
            caps.canDecapitate = true;
            caps.canBisect = true;
            caps.canSeverArms = true;
            if (const auto* actorAnim = dynamic_cast<const MWRender::ActorAnimation*>(animation))
                caps.canSeverLegs = actorAnim->canSeverLegs();
            else
                caps.canSeverLegs = true;
            caps.torsoScale = computeTorsoScale();
            return caps;
        }

        if (ptr.getType() != ESM::Creature::sRecordId)
            return caps;

        const auto* record = ptr.get<ESM::Creature>()->mBase;
        if (!record)
            return caps;
        // Flesh only (0 = default/flesh; 1 = skeleton/dust; 2 = metal sparks).
        if (record->mBloodType != 0)
            return caps;
        const unsigned flags = record->mFlags;
        if (flags & ESM::Creature::Flies)
            return caps;
        if ((flags & ESM::Creature::Swims) && !(flags & ESM::Creature::Walks) && !(flags & ESM::Creature::Bipedal))
            return caps;

        const std::string key = rigKey(record->mModel);
        if (dismemberBlacklist().contains(key))
            return caps;

        // Ensure this creature has a ragdoll rig (either static or runtime-synthesized humanoid).
        if (!findCreatureRig(ptr))
            return caps;

        if (const auto found = knownFleshyHumanoids().find(key); found != knownFleshyHumanoids().end())
        {
            caps.allowed = true;
            caps.canDecapitate = found->second.canDecapitate;
            caps.canBisect = found->second.canBisect;
            caps.canSeverArms = found->second.canSeverArms;
            caps.canSeverLegs = found->second.canSeverLegs;
            caps.torsoScale = computeTorsoScale();
            return caps;
        }

        // Unknown / modded creature (e.g. Tamriel Rebuilt): cache structural posture check per model.
        static std::mutex cacheMutex;
        static std::map<std::string, bool, std::less<>> humanoidCache;
        float spineLen = 45.f;
        bool isHumanoid = false;
        {
            std::lock_guard lock(cacheMutex);
            if (const auto it = humanoidCache.find(key); it != humanoidCache.end())
                isHumanoid = it->second;
            else
            {
                isHumanoid = isUprightBip01Humanoid(ptr, *animation, spineLen);
                // Only cache when alive/standing so a lying corpse check does not poison the cache.
                if (!ptr.getClass().getCreatureStats(ptr).isDead() && !animation->isRagdollPose())
                    humanoidCache.emplace(key, isHumanoid);
            }
        }
        if (!isHumanoid)
            return caps;

        caps.allowed = true;
        caps.canDecapitate = true;
        caps.canBisect = true;
        caps.canSeverArms = true;
        caps.canSeverLegs = true;
        caps.torsoScale = computeTorsoScale();
        return caps;
    }

    const CreatureRig* findCreatureRig(const MWWorld::Ptr& ptr)
    {
        if (ptr.isEmpty() || ptr.getType() != ESM::Creature::sRecordId)
            return nullptr;
        static const std::map<std::string, CreatureRig> rigs = loadRigs();
        const std::string key = rigKey(ptr.get<ESM::Creature>()->mBase->mModel);
        if (const auto found = rigs.find(key); found != rigs.end())
            return &found->second;

        // Runtime fallback for unknown upright Bip01 humanoid models (Tamriel Rebuilt / mods).
        if (key == "r\\heart_akulakhan.nif")
            return nullptr;
        static std::mutex runtimeMutex;
        static std::map<std::string, std::optional<CreatureRig>, std::less<>> runtimeRigs;
        {
            std::lock_guard lock(runtimeMutex);
            if (const auto it = runtimeRigs.find(key); it != runtimeRigs.end())
                return it->second ? &*it->second : nullptr;
        }
        const auto world = MWBase::Environment::get().getWorld();
        const auto* animation = world->getAnimation(ptr);
        if (!animation)
            return nullptr;
        // Wait until the skeleton is loaded before caching a negative result.
        if (resolveHumanoidBoneName(*animation, "Bip01 Pelvis").empty())
            return nullptr;
        float spineLen = 0.f;
        std::optional<CreatureRig> synthesized;
        if (knownFleshyHumanoids().contains(key) || isUprightBip01Humanoid(ptr, *animation, spineLen))
            synthesized = synthesizeHumanoidRig(ptr, *animation);
        std::lock_guard lock(runtimeMutex);
        auto [it, inserted] = runtimeRigs.emplace(key, std::move(synthesized));
        if (inserted && it->second)
            Log(Debug::Info) << "Synthesized runtime humanoid ragdoll rig for " << key
                             << " (mass=" << it->second->mTotalMass << ")";
        return it->second ? &*it->second : nullptr;
    }
}
