#include "npcanimation.hpp"
#include "playershadow.hpp"
#include "npcweaponpreload.hpp"
#include "projectilemodel.hpp"
#include "griparms.hpp"
#include "npcguardik.hpp"
#include "npcblood.hpp"
#include "decapitation.hpp"
#include "cutplane.hpp"
#include "limbsevering.hpp"
#include "../mwphysics/ragdoll.hpp"
#include "playerviewcollision.hpp"
#include "releasedequipmentcapture.hpp"
#include "decapitationplane.hpp"
#include "renderprewarm.hpp"
#include <components/resource/imagemanager.hpp>
#include <components/sceneutil/morphgeometry.hpp>
#include <components/sceneutil/riggeometry.hpp>
#include <components/sceneutil/texturetype.hpp>
#include <components/sceneutil/statesetupdater.hpp>
#include <osg/BlendFunc>
#include <osg/ColorMaski>
#include <osgParticle/ParticleSystem>
#include <osg/Texture2D>
#include <cmath>
#include <limits>
#include <chrono>
#include <mutex>
#include <set>
#include <tuple>
#include <utility>
#include <atomic>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <stdexcept>
#include <osg/observer_ptr>
#include <osg/FrameStamp>
#include <osg/NodeCallback>
#include <osg/Billboard>
#include <osgUtil/IncrementalCompileOperation>

#include <osg/Depth>
#include <osg/ComputeBoundsVisitor>
#include <osg/MatrixTransform>

#include <osgUtil/CullVisitor>
#include <osgUtil/RenderBin>
#include <osgUtil/UpdateVisitor>

#include <components/debug/debuglog.hpp>
#include <components/nifosg/controller.hpp>

#include <components/misc/rng.hpp>

#include <components/misc/resourcehelpers.hpp>

#include <components/esm3/loadbody.hpp>
#include <components/esm3/loadmgef.hpp>
#include <components/esm3/loadrace.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/keyframe.hpp>
#include <components/sceneutil/bodypartcoverage.hpp>
#include <components/sceneutil/hemcoverage.hpp>
#include <components/sceneutil/lightcommon.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/sceneutil/riggeometryosgaextension.hpp>
#include <components/sceneutil/textkeymap.hpp>
#include <components/sceneutil/userdata.hpp>
#include <components/sceneutil/visitor.hpp>
#include <components/settings/values.hpp>

#include <components/files/istreamptr.hpp>
#include <components/vfs/manager.hpp>

#include "../mwmechanics/brutaloptions.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/inventorystore.hpp"

#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/character.hpp"
#include "../mwmechanics/npcstats.hpp"
#include "../mwmechanics/npcpairedcombat.hpp"
#include "../mwmechanics/weapontype.hpp"
#include "../mwphysics/playerkinetics.hpp"
#include "../mwphysics/raycasting.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/soundmanager.hpp"
#include "../mwbase/world.hpp"

#include "actorutil.hpp"
#include "postprocessor.hpp"
#include "renderbin.hpp"
#include "renderingmanager.hpp"
#include "camera.hpp"
#include "rotatecontroller.hpp"
#include "vismask.hpp"

namespace
{
    constexpr std::string_view sFirstPersonDir = "animations/xbase_anim.1st/";

    // ReAnimation 3.3.2 ships replacement groups even with both Lua plugins
    // unchecked. FBA replaces 89 of the same files. Match both the file list
    // and its winning VFS provider so merged data directories, N'Garde and
    // unrelated first-person packs keep their own animations.
    std::vector<std::string_view> findReAnimationSources(const VFS::Manager& vfs)
    {
        static constexpr std::string_view clips[] = {
            "_xreanimationv1.kf", "x1haltattacks.kf", "x1hidle.kf", "x1hjump.kf", "x1hmovement.kf", "x1hsneakidle.kf",
            "x1hsneakmovement.kf", "x1smovement.kf", "x1tmovement.kf", "x1tsneakmovement.kf", "x1tstarmovement.kf",
            "x1tstarsneakmovement.kf", "x2cchop.kf", "x2cchopalt.kf", "x2cchopkatana.kf", "x2cchopkatanaalt.kf",
            "x2cchopsub.kf", "x2cequneq.kf", "x2cidle.kf", "x2cidlesneak.kf", "x2cjump.kf", "x2cmovement.kf",
            "x2cslash.kf", "x2cslashalt.kf", "x2cslashkatana.kf", "x2csneakmovement.kf", "x2cthrust.kf",
            "x2cthrustalt.kf", "x2hstaffspearguard.kf", "x2hstaffspearrecoil.kf", "x2wchop.kf", "x2wchopalt.kf",
            "x2wequneq.kf", "x2widle.kf", "x2widlesneak.kf", "x2wjump.kf", "x2wmovement.kf", "x2wslash.kf",
            "x2wslashalt.kf", "x2wslashsub.kf", "x2wsneakmovement.kf", "x2wthrust.kf", "x2wthrustsub.kf",
            "x2wthrustsub2.kf", "x2wthrustsub3.kf", "x2wthrustsub4.kf", "xbowidle.kf", "xbowjump.kf",
            "xbowmovement.kf", "xbowshoot.kf", "xbowsneakidle.kf", "xbowsneakmovement.kf", "xbowtensionidle.kf",
            "xcrossbowidle.kf", "xcrossbowjump.kf", "xcrossbowmovement.kf", "xcrossbowshoot.kf",
            "xcrossbowsneakidle.kf", "xcrossbowsneakmovement.kf", "xdaggeridle.kf", "xdaggerjump.kf",
            "xdaggershieldidle.kf", "xdaggershieldrun.kf", "xdaggersneakidle.kf", "xdaggersneakmovement.kf",
            "xdaggertorch.kf", "xh2hchop.kf", "xh2hchopmirrored.kf", "xh2hequneq.kf", "xh2hidle.kf",
            "xh2hidlesneak.kf", "xh2hjump.kf", "xh2hslash.kf", "xh2hslashmirrored.kf", "xh2hthrust.kf",
            "xh2hthrustmirrored.kf", "xhhmovement.kf", "xhhsneakmovement.kf", "xrunbounce.kf", "xrunbouncev2.kf",
            "xshieldrun.kf", "xthrownknifeequneq.kf", "xthrownknifeidle.kf", "xthrownknifeidlesneak.kf",
            "xthrownknifejump.kf", "xthrownknifethrow.kf", "xthrownknifethrowalt.kf", "xthrownshieldidle.kf",
            "xthrownshieldrun.kf", "xthrownstarequneq.kf", "xthrownstaridle.kf", "xthrownstaridlesneak.kf",
            "xthrownstarjump.kf", "xthrownstarthrow.kf", "xthrownstarthrowalt.kf", "xthrowntorch.kf"
        };
        static_assert(std::ranges::is_sorted(clips));
        std::set<std::string> providers;
        for (const char* marker : { "scripts/maxyari/reanimation_v3/animationoverrides.lua",
                 "reanimation_fba_compatibility.txt", "animations/xbase_anim.1st/_xreanimationv1.kf" })
        {
            const VFS::Path::Normalized path(marker);
            if (vfs.exists(path))
                providers.insert(vfs.getArchive(path));
        }
        std::vector<std::string_view> result;
        if (!providers.empty())
        {
            for (const auto clip : clips)
            {
                const VFS::Path::Normalized path(std::string(sFirstPersonDir).append(clip));
                if (vfs.exists(path) && providers.contains(vfs.getArchive(path)))
                    result.push_back(clip);
            }
        }
        return result;
    }

    // The native digitigrade torso leans farther forward than the imported
    // viewmodel's standing eye. Leave room for the chest and its armor.
    constexpr double sBeastBodyRetreat = 14.;

    osg::Vec3d beastBodyOffset(float legsYaw)
    {
        // The extra chest clearance belongs to the lower body. Rotating it
        // with the camera would drag both planted paws across the floor.
        return osg::Quat(legsYaw, osg::Vec3d(0., 0., 1.)) * osg::Vec3d(0., -sBeastBodyRetreat, 0.);
    }

    osg::Matrixd bodyAwarenessMount(bool beast, float legsYaw = 0.f)
    {
        osg::Vec3d offset(0., -Settings::game().mFirstPersonBodyForward.get(), 0.);
        if (beast)
            offset += beastBodyOffset(legsYaw);
        return osg::Matrixd::translate(offset);
    }

    bool decapitationAuditEnabled()
    {
        const auto* directory = std::getenv("OPENMW_DECAPITATION_AUDIT_DIR");
        return directory && *directory;
    }

    // Explicitly enabled private lab output only. Never dump model geometry to a
    // default user directory or include it in the public project artifacts.
    void dumpRejectedDecapitation(const osg::Matrixf& neck, const osg::Matrixf& head,
        const std::vector<osg::Vec3f>& retainedPoints, const std::vector<osg::Vec3f>& neckPoints,
        const std::vector<osg::Vec3f>& headPoints,
        const std::vector<std::array<osg::Vec3f, 3>>& neckTriangles,
        const std::vector<MWRender::DecapitationGeometry::Snapshot>& snapshots,
        const std::vector<ESM::PartReferenceType>& parts,
        const std::vector<osg::ref_ptr<osg::Geometry>>& retainedSurfaces,
        const MWRender::AnatomicalCutSearchDiagnostics& diagnostics)
    {
        const auto* directory = std::getenv("OPENMW_DECAPITATION_AUDIT_DIR");
        if (!directory || !*directory)
            return;
        try
        {
            const std::filesystem::path folder(directory);
            if (!std::filesystem::is_directory(folder))
            {
                Log(Debug::Warning) << "Decapitation audit directory does not exist: " << folder;
                return;
            }
            static std::atomic<unsigned> sequence{ 0 };
            const auto time = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            const auto path = folder / ("decap-rejected-" + std::to_string(time)
                + "-" + std::to_string(++sequence) + ".json");
            std::ofstream out(path);
            if (!out)
                throw std::runtime_error("could not open private output");
            out.imbue(std::locale::classic());
            out << std::setprecision(std::numeric_limits<float>::max_digits10);
            const auto number = [&](float value) {
                if (std::isfinite(value)) out << value;
                else out << "null";
            };
            const auto vector = [&](const osg::Vec3f& value) {
                out << '['; number(value.x()); out << ','; number(value.y()); out << ','; number(value.z()); out << ']';
            };
            const auto points = [&](const std::vector<osg::Vec3f>& values) {
                out << '[';
                for (std::size_t i = 0; i < values.size(); ++i)
                { if (i) out << ','; vector(values[i]); }
                out << ']';
            };
            const auto matrix = [&](const osg::Matrixf& value) {
                out << '[';
                for (int i = 0; i < 16; ++i) { if (i) out << ','; number(value.ptr()[i]); }
                out << ']';
            };
            const auto geometry = [&](const osg::Geometry& value) {
                out << "\"vertices\":[";
                const auto* vertices = dynamic_cast<const osg::Vec3Array*>(value.getVertexArray());
                if (vertices)
                    for (std::size_t i = 0; i < vertices->size(); ++i)
                    { if (i) out << ','; vector((*vertices)[i]); }
                osg::TriangleIndexFunctor<MWRender::DecapitationGeometry::TriangleList> triangles;
                value.accept(triangles);
                out << "],\"triangles\":[";
                for (std::size_t i = 0; i < triangles.triangles.size(); ++i)
                {
                    if (i) out << ',';
                    const auto& t = triangles.triangles[i];
                    out << '[' << t[0] << ',' << t[1] << ',' << t[2] << ']';
                }
                out << ']';
            };
            out << "{\"version\":1,\"space\":\"world native units; OSG row-vector matrices in ptr order\",\n";
            out << "\"neckOrigin\":"; vector(neck.getTrans());
            out << ",\"headOrigin\":"; vector(head.getTrans());
            out << ",\"headUp\":"; vector(osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), head));
            out << ",\"neckUp\":"; vector(osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), neck));
            out << ",\"headSide\":"; vector(osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), head));
            out << ",\"neckMatrix\":"; matrix(neck);
            out << ",\"headMatrix\":"; matrix(head);
            out << ",\n\"retainedPoints\":"; points(retainedPoints);
            out << ",\n\"neckPoints\":"; points(neckPoints);
            out << ",\n\"headPoints\":"; points(headPoints);
            out << ",\n\"neckTriangles\":[";
            for (std::size_t i = 0; i < neckTriangles.size(); ++i)
            {
                if (i) out << ',';
                out << '['; vector(neckTriangles[i][0]); out << ',';
                vector(neckTriangles[i][1]); out << ','; vector(neckTriangles[i][2]); out << ']';
            }
            out << "],\n\"guards\":{\"retainedMargin\":0.15,\"neckMargin\":0.05,"
                "\"headMargin\":0.05,\"boneMargin\":0.05,\"minimumClearance\":0.1,"
                "\"minimumAxisDot\":0.25,\"contourWeldDistance\":0.01,\"minimumContourArea\":0.01,"
                "\"maximumContourRadius\":40},\n\"search\":{\"invalidInput\":" << diagnostics.invalidInput
                << ",\"normalCandidates\":" << diagnostics.normalCandidates
                << ",\"axisRejected\":" << diagnostics.axisRejected
                << ",\"intervalRejected\":" << diagnostics.intervalRejected
                << ",\"scoreSkipped\":" << diagnostics.scoreSkipped
                << ",\"contourTests\":" << diagnostics.contourTests
                << ",\"contourRejected\":" << diagnostics.contourRejected
                << ",\"acceptedCandidates\":" << diagnostics.acceptedCandidates << ",\"bestClearance\":";
            number(diagnostics.bestClearance);
            out << ",\"bestLower\":"; number(diagnostics.bestLower);
            out << ",\"bestUpper\":"; number(diagnostics.bestUpper);
            out << ",\"bestNormal\":"; vector(diagnostics.bestNormal);
            out << ",\"fallbackNormalCandidates\":" << diagnostics.fallbackNormalCandidates
                << ",\"fallbackContourTests\":" << diagnostics.fallbackContourTests
                << ",\"fallbackSlabTests\":" << diagnostics.fallbackSlabTests
                << ",\"fallbackBudgetExhausted\":" << diagnostics.fallbackBudgetExhausted;
            out << "},\n\"headPart\":" << int(ESM::PRT_Head) << ",\"neckPart\":" << int(ESM::PRT_Neck)
                << ",\"snapshots\":[";
            for (std::size_t i = 0; i < snapshots.size(); ++i)
            {
                if (i) out << ',';
                out << "{\"part\":" << int(parts[i]) << ",\"hair\":" << snapshots[i].hair
                    << ",\"helmet\":" << snapshots[i].helmet << ',';
                geometry(*snapshots[i].geometry);
                out << '}';
            }
            out << "],\n\"retainedSurfaces\":[";
            for (std::size_t i = 0; i < retainedSurfaces.size(); ++i)
            {
                if (i) out << ',';
                out << '{'; geometry(*retainedSurfaces[i]); out << '}';
            }
            out << "]}\n";
            out.flush();
            if (!out)
                throw std::runtime_error("could not finish private output");
            Log(Debug::Warning) << "Decapitation private rejection audit: " << path;
        }
        catch (const std::exception& error)
        { Log(Debug::Warning) << "Decapitation audit output failed: " << error.what(); }
    }

    VFS::Path::Normalized getVampireHead(ESM::RefId race, bool female)
    {
        static std::map<std::pair<ESM::RefId, bool>, const ESM::BodyPart*> sVampireMapping;

        const std::pair<ESM::RefId, bool> key(race, female);
        const ESM::BodyPart* vampireHead = nullptr;

        if (const auto it = sVampireMapping.find(key); it == sVampireMapping.end())
        {
            const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();

            for (const ESM::BodyPart& bodyPart : store.get<ESM::BodyPart>())
            {
                if (!bodyPart.mData.mVampire)
                    continue;
                if (bodyPart.mData.mType != ESM::BodyPart::MT_Skin)
                    continue;
                if (bodyPart.mData.mPart != ESM::BodyPart::MP_Head)
                    continue;
                if (female != (bodyPart.mData.mFlags & ESM::BodyPart::BPF_Female))
                    continue;
                if (!(bodyPart.mRace == race))
                    continue;

                vampireHead = &bodyPart;
            }

            sVampireMapping.emplace_hint(it, key, vampireHead);
        }
        else
        {
            vampireHead = it->second;
        }

        if (vampireHead == nullptr)
            return {};

        return Misc::ResourceHelpers::correctMeshPath(vampireHead->mModel.getNormalized());
    }

}

namespace MWRender
{
    class HeadAnimationTime : public SceneUtil::ControllerSource
    {
    private:
        MWWorld::Ptr mReference;
        float mTalkStart;
        float mTalkStop;
        float mBlinkStart;
        float mBlinkStop;

        float mBlinkTimer;

        bool mEnabled;

        float mValue;

    private:
        void resetBlinkTimer();

    public:
        HeadAnimationTime(const MWWorld::Ptr& reference, bool usePrng = true);

        void updatePtr(const MWWorld::Ptr& updated);

        void update(float dt);

        void setEnabled(bool enabled);

        void setTalkStart(float value);
        void setTalkStop(float value);
        void setBlinkStart(float value);
        void setBlinkStop(float value);

        float getValue(osg::NodeVisitor* nv) override;
    };

    // --------------------------------------------------------------------------------------------------------------

    HeadAnimationTime::HeadAnimationTime(const MWWorld::Ptr& reference, bool usePrng)
        : mReference(reference)
        , mTalkStart(0)
        , mTalkStop(0)
        , mBlinkStart(0)
        , mBlinkStop(0)
        , mBlinkTimer(-2.0f)
        , mEnabled(true)
        , mValue(0)
    {
        if (usePrng)
            resetBlinkTimer();
    }

    void HeadAnimationTime::updatePtr(const MWWorld::Ptr& updated)
    {
        mReference = updated;
    }

    void HeadAnimationTime::setEnabled(bool enabled)
    {
        mEnabled = enabled;
    }

    void HeadAnimationTime::resetBlinkTimer()
    {
        auto& prng = MWBase::Environment::get().getWorld()->getPrng();
        mBlinkTimer = -(2.0f + Misc::Rng::rollDice(6, prng));
    }

    void HeadAnimationTime::update(float dt)
    {
        if (!mEnabled)
            return;

        if (dt == 0.f)
            return;

        if (!MWBase::Environment::get().getSoundManager()->sayActive(mReference))
        {
            mBlinkTimer += dt;

            float duration = mBlinkStop - mBlinkStart;

            if (mBlinkTimer >= 0 && mBlinkTimer <= duration)
            {
                mValue = mBlinkStart + mBlinkTimer;
            }
            else
                mValue = mBlinkStop;

            if (mBlinkTimer > duration)
                resetBlinkTimer();
        }
        else
        {
            // FIXME: would be nice to hold on to the SoundPtr so we don't have to retrieve it every frame
            mValue = mTalkStart
                + (mTalkStop - mTalkStart)
                    * std::min(1.f,
                        MWBase::Environment::get().getSoundManager()->getSaySoundLoudness(mReference)
                            * 2); // Rescale a bit (most voices are not very loud)
        }
    }

    float HeadAnimationTime::getValue(osg::NodeVisitor*)
    {
        return mValue;
    }

    void HeadAnimationTime::setTalkStart(float value)
    {
        mTalkStart = value;
    }

    void HeadAnimationTime::setTalkStop(float value)
    {
        mTalkStop = value;
    }

    void HeadAnimationTime::setBlinkStart(float value)
    {
        mBlinkStart = value;
    }

    void HeadAnimationTime::setBlinkStop(float value)
    {
        mBlinkStop = value;
    }

    // ----------------------------------------------------

    NpcAnimation::NpcType NpcAnimation::getNpcType() const
    {
        const MWWorld::Class& cls = mPtr.getClass();
        // Dead vampires should typically stay vampires.
        if (mNpcType == Type_Vampire && cls.getNpcStats(mPtr).isDead() && !cls.getNpcStats(mPtr).isWerewolf())
            return mNpcType;
        return getNpcType(mPtr);
    }

    NpcAnimation::NpcType NpcAnimation::getNpcType(const MWWorld::Ptr& ptr)
    {
        const MWWorld::Class& cls = ptr.getClass();
        NpcAnimation::NpcType curType = Type_Normal;
        if (cls.getCreatureStats(ptr).getMagicEffects().getOrDefault(ESM::MagicEffect::Vampirism).getMagnitude() > 0)
            curType = Type_Vampire;
        if (cls.getNpcStats(ptr).isWerewolf())
            curType = Type_Werewolf;

        return curType;
    }

    static const inline NpcAnimation::PartBoneMap createPartListMap()
    {
        return { { ESM::PRT_Head, "Head" },
            { ESM::PRT_Hair, "Head" }, // note it uses "Head" as attach bone, but "Hair" as filter
            { ESM::PRT_Neck, "Neck" }, { ESM::PRT_Cuirass, "Chest" }, { ESM::PRT_Groin, "Groin" },
            { ESM::PRT_Skirt, "Groin" }, { ESM::PRT_RHand, "Right Hand" }, { ESM::PRT_LHand, "Left Hand" },
            { ESM::PRT_RWrist, "Right Wrist" }, { ESM::PRT_LWrist, "Left Wrist" }, { ESM::PRT_Shield, "Shield Bone" },
            { ESM::PRT_RForearm, "Right Forearm" }, { ESM::PRT_LForearm, "Left Forearm" },
            { ESM::PRT_RUpperarm, "Right Upper Arm" }, { ESM::PRT_LUpperarm, "Left Upper Arm" },
            { ESM::PRT_RFoot, "Right Foot" }, { ESM::PRT_LFoot, "Left Foot" }, { ESM::PRT_RAnkle, "Right Ankle" },
            { ESM::PRT_LAnkle, "Left Ankle" }, { ESM::PRT_RKnee, "Right Knee" }, { ESM::PRT_LKnee, "Left Knee" },
            { ESM::PRT_RLeg, "Right Upper Leg" }, { ESM::PRT_LLeg, "Left Upper Leg" },
            { ESM::PRT_RPauldron, "Right Clavicle" }, { ESM::PRT_LPauldron, "Left Clavicle" },
            { ESM::PRT_Weapon, "Weapon Bone" }, // Fallback. The real node name depends on the current weapon type.
            { ESM::PRT_Tail, "Tail" } };
    }
    const NpcAnimation::PartBoneMap NpcAnimation::sPartList = createPartListMap();

    struct NpcAnimation::GarmentCoverage
    {
        struct Callback : osg::NodeCallback
        {
            osg::observer_ptr<NpcAnimation> owner;
            explicit Callback(NpcAnimation* animation) : owner(animation) {}
            void operator()(osg::Node* node, osg::NodeVisitor* visitor) override
            {
                traverse(node, visitor);
                osg::ref_ptr<NpcAnimation> animation;
                if (visitor && visitor->getVisitorType() == osg::NodeVisitor::UPDATE_VISITOR
                    && owner.lock(animation))
                    animation->evaluateRagdollGarmentCoverage(*visitor);
            }
        };
        struct Surface
        {
            osg::ref_ptr<osg::Group> parent, wrapper;
            osg::ref_ptr<osg::Geometry> source;
            osg::ref_ptr<SceneUtil::BodyPartCoverage> clip;
            osg::NodePath path; // Exact instance path; never a shared Drawable's first parent.
        };
        struct Knee
        {
            ESM::PartReferenceType part;
            osg::NodePath anchorPath;
            osg::Vec3d distalAxis;
            std::vector<Surface> surfaces;
            SceneUtil::HemCoverage::Evaluation evaluation;
        };
        osg::observer_ptr<osg::Group> root;
        osg::ref_ptr<Callback> callback;
        osg::ref_ptr<SceneUtil::RigGeometry> skirt;
        osg::NodePath skirtPath;
        std::map<std::string, osg::NodePath> bonePaths;
        std::unique_ptr<SceneUtil::HemCoverage> hem;
        std::vector<Knee> knees;
        double gain = 0.;
        double lastEvaluatedGain = -1.;
        bool asleepEvaluated = false;
        unsigned lastTraversal = ~0u, lastFrame = ~0u;

        ~GarmentCoverage()
        {
            osg::ref_ptr<osg::Group> node;
            if (root.lock(node) && callback) node->removeUpdateCallback(callback);
            for (auto& knee : knees)
                for (auto& surface : knee.surfaces)
                {
                    if (surface.clip) surface.clip->clearPlane();
                    // Restore before PartHolder detaches the original part.
                    if (surface.wrapper) surface.parent->replaceChild(surface.wrapper, surface.source);
                }
        }
    };

    struct NpcAnimation::GarmentAudit
    {
        struct Callback : osg::NodeCallback
        {
            osg::observer_ptr<NpcAnimation> owner;
            explicit Callback(NpcAnimation* animation) : owner(animation) {}
            void operator()(osg::Node* node, osg::NodeVisitor* visitor) override
            {
                traverse(node, visitor);
                osg::ref_ptr<NpcAnimation> animation;
                if (visitor && visitor->getVisitorType() == osg::NodeVisitor::UPDATE_VISITOR
                    && owner.lock(animation))
                {
                    animation->evaluateRagdollGarmentCoverage(*visitor);
                    animation->dumpRagdollGarmentForAudit(*visitor);
                }
            }
        };

        std::filesystem::path directory;
        osg::observer_ptr<osg::Group> root;
        osg::ref_ptr<Callback> callback;
        double animationElapsed = 0., ragdollStarted = 0.;
        bool livingSampled = false, ragdollSeen = false, disabled = false;
        unsigned nextRagdollSample = 0, samples = 0;
        unsigned lastTraversal = ~0u, lastFrame = ~0u;
        unsigned instance;
        long long session;
        static constexpr std::array<double, 6> targets{ 0., 0.03, 0.2, 0.6, 1.2, 2.5 };

        explicit GarmentAudit(std::filesystem::path path, NpcAnimation* owner)
            : directory(std::move(path)), callback(new Callback(owner))
        {
            static std::atomic<unsigned> sequence{ 0 };
            static const auto run = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            instance = ++sequence;
            session = run;
        }
        ~GarmentAudit()
        {
            osg::ref_ptr<osg::Group> node;
            if (root.lock(node))
                node->removeUpdateCallback(callback);
        }

        static void string(std::ostream& out, std::string_view value)
        {
            constexpr char hex[] = "0123456789abcdef";
            out << '"';
            for (const unsigned char c : value)
            {
                if (c == '"' || c == '\\') out << '\\' << char(c);
                else if (c < 0x20) out << "\\u00" << hex[c >> 4] << hex[c & 15];
                else out << char(c);
            }
            out << '"';
        }
        static void number(std::ostream& out, double value)
        {
            if (std::isfinite(value)) out << value;
            else out << "null";
        }
        static void vector(std::ostream& out, const osg::Vec3f& value)
        {
            out << '['; number(out, value.x()); out << ','; number(out, value.y());
            out << ','; number(out, value.z()); out << ']';
        }
        static void matrix(std::ostream& out, const osg::Matrixf& value)
        {
            out << '[';
            for (unsigned i = 0; i < 16; ++i)
            {
                if (i) out << ',';
                number(out, value.ptr()[i]);
            }
            out << ']';
        }
        static void geometry(std::ostream& out, const osg::Geometry& value)
        {
            out << "\"name\":"; string(out, value.getName());
            out << ",\"vertices\":[";
            const auto* vertices = dynamic_cast<const osg::Vec3Array*>(value.getVertexArray());
            if (vertices)
                for (std::size_t i = 0; i < vertices->size(); ++i)
                {
                    if (i) out << ',';
                    vector(out, (*vertices)[i]);
                }
            out << "],\"triangles\":[";
            osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> triangles;
            value.accept(triangles);
            for (std::size_t i = 0; i < triangles.triangles.size(); ++i)
            {
                if (i) out << ',';
                const auto& t = triangles.triangles[i];
                out << '[' << t[0] << ',' << t[1] << ',' << t[2] << ']';
            }
            out << "],\"normals\":[";
            const auto* normals = dynamic_cast<const osg::Vec3Array*>(value.getNormalArray());
            if (normals)
                for (std::size_t i = 0; i < normals->size(); ++i)
                {
                    if (i) out << ',';
                    vector(out, (*normals)[i]);
                }
            out << ']';
        }
    };

    void NpcAnimation::updateRagdollGarmentAudit(float timepassed)
    {
        // Read once: ordinary runs do not allocate state or add a scene callback.
        static const std::string directory = [] {
            const char* value = std::getenv("OPENMW_RAGDOLL_GARMENT_AUDIT");
            return value ? std::string(value) : std::string();
        }();
        if (directory.empty()) return;
        // Exclude player, inventory previews, and the body-awareness secondary rig.
        if (mBodyAwareness || mViewMode != VM_Normal || !mPtr.isInCell()
            || mPtr == MWMechanics::getPlayer() || mInsert.get() != mPtr.getRefData().getBaseNode())
            return;
        if (!mGarmentAudit)
        {
            if (!mObjectParts[ESM::PRT_Skirt]) return;
            mGarmentAudit = std::make_unique<GarmentAudit>(directory, this);
        }
        auto& audit = *mGarmentAudit;
        if (std::isfinite(timepassed) && timepassed > 0.f)
            audit.animationElapsed += timepassed;
        if (audit.disabled || audit.nextRagdollSample == audit.targets.size())
        {
            osg::ref_ptr<osg::Group> old;
            if (audit.root.lock(old)) old->removeUpdateCallback(audit.callback);
            audit.root = nullptr;
            return;
        }
        if (audit.root.get() != mObjectRoot.get())
        {
            osg::ref_ptr<osg::Group> old;
            if (audit.root.lock(old)) old->removeUpdateCallback(audit.callback);
            audit.root = mObjectRoot;
            if (mObjectRoot) mObjectRoot->addUpdateCallback(audit.callback);
        }
    }

    void NpcAnimation::dumpRagdollGarmentForAudit(osg::NodeVisitor& visitor)
    {
        if (!mGarmentAudit || mGarmentAudit->disabled) return;
        auto& audit = *mGarmentAudit;
        const auto* stamp = visitor.getFrameStamp();
        const unsigned frame = stamp ? stamp->getFrameNumber() : ~0u;
        if (audit.lastTraversal == visitor.getTraversalNumber() && audit.lastFrame == frame) return;
        audit.lastTraversal = visitor.getTraversalNumber();
        audit.lastFrame = frame;
        const bool ragdoll = isRagdollPose();
        if (!ragdoll && (audit.livingSampled || mPtr.getClass().getNpcStats(mPtr).isDead())) return;
        if (ragdoll && !audit.ragdollSeen)
        {
            audit.ragdollSeen = true;
            audit.ragdollStarted = audit.animationElapsed;
        }
        const double age = ragdoll ? audit.animationElapsed - audit.ragdollStarted : 0.;
        if (ragdoll && (audit.nextRagdollSample >= audit.targets.size()
                || age + 1e-7 < audit.targets[audit.nextRagdollSample])) return;
        const double target = ragdoll ? audit.targets[audit.nextRagdollSample] : 0.;
        try
        {
            if (!std::filesystem::is_directory(audit.directory))
                throw std::runtime_error("private audit directory does not exist");
            const auto path = audit.directory / ("garment-" + std::to_string(audit.session)
                + "-" + std::to_string(audit.instance)
                + "-sample-" + std::to_string(audit.samples) + "-frame-" + std::to_string(frame) + ".json");
            // Both selected parts and the matrix list use these exact evaluated
            // world matrices, rather than a physics pose or the cull-buffer cache.
            const std::function<std::optional<osg::Matrixf>(std::string_view)> bones
                = [this](std::string_view name) { return getBoneWorldMatrix(name); };
            std::ofstream out(path);
            if (!out) throw std::runtime_error("could not open private output");
            out.imbue(std::locale::classic());
            out << std::setprecision(std::numeric_limits<double>::max_digits10) << std::boolalpha;
            out << "{\"schema\":\"openmw-ragdoll-garment-audit\",\"version\":1,"
                "\"space\":\"world native units\",\"matrixConvention\":\"OSG row-vector; row-major ptr order\","
                "\"sampling\":\"post whole-object UPDATE traversal; same bones feed subsequent same-frame cull\","
                "\"session\":" << audit.session << ",\"instance\":" << audit.instance << ",\"sample\":" << audit.samples
                << ",\"frame\":" << frame << ",\"traversal\":" << visitor.getTraversalNumber()
                << ",\"frameStampSimulationTime\":";
            GarmentAudit::number(out, stamp ? stamp->getSimulationTime() : 0.);
            out << ",\"simulationTime\":";
            GarmentAudit::number(out, MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime());
            out << ",\"animationElapsed\":"; GarmentAudit::number(out, audit.animationElapsed);
            out << ",\"ragdoll\":" << ragdoll << ",\"ragdollElapsed\":"; GarmentAudit::number(out, age);
            out << ",\"targetElapsed\":"; GarmentAudit::number(out, target);
            out << ",\"actorRecordId\":"; GarmentAudit::string(out, mPtr.getCellRef().getRefId().toString());
            out << ",\"actorRefNum\":"; GarmentAudit::string(out, mPtr.getCellRef().getRefNum().toString());
            out << ",\"actorScale\":"; GarmentAudit::number(out, mPtr.getCellRef().getScale());

            struct BoneNames : osg::NodeVisitor
            {
                std::set<std::string> names;
                BoneNames() : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN) { setNodeMaskOverride(~0u); }
                void apply(osg::MatrixTransform& node) override
                {
                    if (node.getName().size() >= 5 && Misc::StringUtils::ciEqual(node.getName().substr(0, 5), "Bip01"))
                        names.insert(node.getName());
                    traverse(node);
                }
            } boneNames;
            mObjectRoot->accept(boneNames);
            out << ",\"bones\":[";
            bool firstBone = true;
            for (const auto& name : boneNames.names)
                if (const auto world = bones(name))
                {
                    if (!firstBone) out << ',';
                    firstBone = false;
                    out << "{\"name\":"; GarmentAudit::string(out, name);
                    out << ",\"worldMatrix\":"; GarmentAudit::matrix(out, *world); out << '}';
                }
            out << "],\"parts\":[";
            constexpr std::array selected{ ESM::PRT_Skirt, ESM::PRT_LKnee, ESM::PRT_RKnee };
            for (std::size_t i = 0; i < selected.size(); ++i)
            {
                const auto part = selected[i];
                if (i) out << ',';
                out << "{\"part\":" << int(part) << ",\"name\":";
                GarmentAudit::string(out, part == ESM::PRT_Skirt ? "skirt" : part == ESM::PRT_LKnee ? "leftKnee" : "rightKnee");
                out << ",\"model\":"; GarmentAudit::string(out, mPartModels[part]);
                out << ",\"equipmentSlot\":" << mPartslots[part] << ",\"equipmentRecordId\":";
                std::string equipped;
                auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
                if (mPartslots[part] >= 0 && mPartslots[part] < MWWorld::InventoryStore::Slots)
                {
                    const auto item = inventory.getSlot(mPartslots[part]);
                    if (item != inventory.end()) equipped = item->getCellRef().getRefId().toString();
                }
                GarmentAudit::string(out, equipped);
                out << ",\"coverage\":";
                const GarmentCoverage::Knee* coveredKnee = nullptr;
                if (mGarmentCoverage)
                    for (const auto& knee : mGarmentCoverage->knees)
                        if (knee.part == part) coveredKnee = &knee;
                if (coveredKnee)
                {
                    const auto& value = coveredKnee->evaluation;
                    out << "{\"valid\":" << value.valid << ",\"worldPlane\":[";
                    for (unsigned k = 0; k < 4; ++k)
                    { if (k) out << ','; GarmentAudit::number(out, value.worldPlane[k]); }
                    out << "],\"appliedGain\":"; GarmentAudit::number(out, value.appliedGain);
                    out << ",\"footprintGain\":"; GarmentAudit::number(out, value.footprintGain);
                    out << ",\"hemClearance\":"; GarmentAudit::number(out, value.hemClearance);
                    out << ",\"visibleFraction\":"; GarmentAudit::number(out, value.visibleFraction);
                    out << '}';
                }
                else out << "null";
                std::vector<DecapitationGeometry::Snapshot> snapshots;
                DecapitationGeometry::SnapshotVisitor snapshot(snapshots, bones, osg::Matrixf::identity(), false);
                const osg::ref_ptr<osg::Node> root = mObjectParts[part] ? mObjectParts[part]->getNode() : nullptr;
                if (root) snapshot.snapshot(root);
                out << ",\"present\":" << bool(root) << ",\"nodeMask\":" << (root ? root->getNodeMask() : 0u)
                    << ",\"snapshotFailed\":" << snapshot.failed << ",\"geometries\":[";
                for (std::size_t j = 0; j < snapshots.size(); ++j)
                {
                    if (j) out << ',';
                    out << '{'; GarmentAudit::geometry(out, *snapshots[j].geometry); out << '}';
                }
                out << "]}";
            }
            out << "]}\n";
            out.flush();
            if (!out) throw std::runtime_error("could not finish private output");
            Log(Debug::Info) << "Ragdoll garment private audit: " << path;
            ++audit.samples;
            if (ragdoll) ++audit.nextRagdollSample;
            else audit.livingSampled = true;
        }
        catch (const std::exception& error)
        {
            audit.disabled = true;
            Log(Debug::Warning) << "Ragdoll garment audit output failed: " << error.what();
        }
    }

    void NpcAnimation::clearRagdollGarmentCoverage()
    {
        mGarmentCoverage.reset();
        mGarmentCoveragePrepared = false;
    }

    void NpcAnimation::prepareRagdollGarmentCoverage()
    {
        mGarmentCoveragePrepared = true;
        if (!mObjectParts[ESM::PRT_Skirt]
            || mPartslots[ESM::PRT_Skirt] != MWWorld::InventoryStore::Slot_Skirt)
            return;
        try
        {
            auto* actorRoot = mPtr.getRefData().getBaseNode();
            auto skirtRoot = mObjectParts[ESM::PRT_Skirt]->getNode();
            const auto skirtPath = releasedEquipmentPath(skirtRoot, actorRoot);
            DecapitationGeometry::RetainedRigVisitor garments;
            for (std::size_t i = 0; i + 1 < skirtPath.size(); ++i) garments.pushOntoNodePath(skirtPath[i]);
            skirtRoot->accept(garments);
            // Ambiguous/multipart hems retain their original rendering.
            if (garments.rigs.size() != 1) return;
            const auto& [rig, path] = garments.rigs.front();
            const auto source = rig->getSourceGeometry();
            if (!source || !source->getVertexArray()) return;
            std::set<unsigned> legVertices;
            for (const auto* name : { "Bip01 L Thigh", "Bip01 R Thigh", "Bip01 L Calf", "Bip01 R Calf" })
                for (const auto vertex : rig->getVerticesInfluencedBy(name)) legVertices.insert(vertex);
            std::vector<unsigned> waist;
            for (unsigned i = 0; i < source->getVertexArray()->getNumElements(); ++i)
                if (!legVertices.count(i)) waist.push_back(i);
            auto prepared = std::make_unique<GarmentCoverage>();
            prepared->hem = SceneUtil::HemCoverage::create(*source, waist);
            if (!prepared->hem) return;
            prepared->skirt = rig;
            prepared->skirtPath = path;
            for (const auto& name : rig->getInfluencingBoneNames())
            {
                const auto* node = getNode(name);
                if (!node) return;
                // The path helper validates equivalent shadow/view DAG paths and
                // rejects foreign/ambiguous actor transforms. It never mutates nodes.
                prepared->bonePaths.emplace(name, releasedEquipmentPath(const_cast<osg::Node*>(node), actorRoot));
            }

            struct RigidSurfaces : osg::NodeVisitor
            {
                std::vector<GarmentCoverage::Surface> surfaces;
                bool failed = false;
                RigidSurfaces() : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN) { setNodeMaskOverride(~0u); }
                void apply(osg::Drawable& drawable) override
                {
                    auto* geometry = drawable.asGeometry();
                    const auto& path = getNodePath();
                    // Weighted/morphed/custom bodies require a different coverage mapping.
                    if (!geometry || (typeid(*geometry) != typeid(osg::Geometry) && !isRigidBloodSurface(geometry)) || path.size() < 2
                        || !dynamic_cast<const osg::Vec3Array*>(geometry->getVertexArray()))
                    { failed = true; return; }
                    auto* parent = path[path.size() - 2]->asGroup();
                    if (!parent || dynamic_cast<const osg::Billboard*>(parent)) { failed = true; return; }
                    GarmentCoverage::Surface surface;
                    surface.parent = parent;
                    surface.source = geometry;
                    surface.path = path;
                    surfaces.push_back(std::move(surface));
                }
            };
            for (const auto& [part, anchor, foot] : {
                     std::tuple{ ESM::PRT_LKnee, "Bip01 L Calf", "Bip01 L Foot" },
                     std::tuple{ ESM::PRT_RKnee, "Bip01 R Calf", "Bip01 R Foot" } })
            {
                if (!mObjectParts[part] || !mObjectParts[part]->getNode()->getNodeMask()) continue;
                auto* anchorNode = getNode(anchor);
                auto* footNode = getNode(foot);
                if (!anchorNode || !footNode) continue;
                auto partRoot = mObjectParts[part]->getNode();
                const auto ownPath = releasedEquipmentPath(partRoot, actorRoot);
                RigidSurfaces visitor;
                for (std::size_t i = 0; i + 1 < ownPath.size(); ++i) visitor.pushOntoNodePath(ownPath[i]);
                partRoot->accept(visitor);
                if (visitor.failed || visitor.surfaces.empty()) continue;
                std::vector<osg::Vec3d> localPoints;
                bool supported = true;
                for (const auto& surface : visitor.surfaces)
                {
                    const auto begin = std::find(surface.path.begin(), surface.path.end(), anchorNode);
                    if (begin == surface.path.end()) { supported = false; break; }
                    const osg::Matrixd matrix = osg::computeLocalToWorld(osg::NodePath(begin + 1, surface.path.end()));
                    const auto* vertices = static_cast<const osg::Vec3Array*>(surface.source->getVertexArray());
                    for (const auto& point : *vertices) localPoints.push_back(osg::Vec3d(point) * matrix);
                }
                const auto axis = SceneUtil::HemCoverage::principalAxis(localPoints);
                if (!supported || !axis) continue;
                const auto anchorPath = releasedEquipmentPath(const_cast<osg::Node*>(anchorNode), actorRoot);
                const auto footPath = releasedEquipmentPath(const_cast<osg::Node*>(footNode), actorRoot);
                const osg::Matrixd anchorWorld = osg::computeLocalToWorld(anchorPath);
                const osg::Matrixd footWorld = osg::computeLocalToWorld(footPath);
                auto distalAxis = *axis;
                if (osg::Matrixd::transform3x3(distalAxis, anchorWorld) * (footWorld.getTrans() - anchorWorld.getTrans()) < 0.)
                    distalAxis = -distalAxis;
                prepared->knees.push_back({part, anchorPath, distalAxis, std::move(visitor.surfaces), {}});
            }
            if (prepared->knees.empty()) return;
            for (auto& knee : prepared->knees)
                for (auto& surface : knee.surfaces)
                {
                    surface.wrapper = new osg::Group;
                    surface.wrapper->setName("Ragdoll garment knee coverage");
                    surface.clip = new SceneUtil::BodyPartCoverage;
                    surface.wrapper->addCullCallback(surface.clip);
                    surface.wrapper->addChild(surface.source);
                    if (!surface.parent->replaceChild(surface.source, surface.wrapper)) return;
                }
            prepared->root = mObjectRoot;
            prepared->callback = new GarmentCoverage::Callback(this);
            mObjectRoot->addUpdateCallback(prepared->callback);
            mGarmentCoverage = std::move(prepared);
        }
        catch (const std::runtime_error& error)
        {
            Log(Debug::Verbose) << "Ragdoll garment coverage uses original rendering: " << error.what();
        }
    }

    void NpcAnimation::updateRagdollGarmentCoverage(float timepassed)
    {
        // Private comparison control; ordinary runs use the enabled default.
        static const bool enabled = [] {
            const auto* value = std::getenv("OPENMW_RAGDOLL_GARMENT_COVERAGE");
            return !value || std::string_view(value) != "0";
        }();
        if (!enabled || !Settings::game().mRagdollEnhancement || mLimbSevering || mBodyAwareness || mViewMode != VM_Normal
            || !mPtr.isInCell() || mPtr == MWMechanics::getPlayer()
            || mInsert.get() != mPtr.getRefData().getBaseNode() || (!mRagdollPose && !mRagdollRecoveryProgress))
        {
            clearRagdollGarmentCoverage();
            mGarmentRagdollAge = 0.;
            mGarmentWasRagdoll = false;
            return;
        }
        if (mRagdollPose)
        {
            if (!mGarmentWasRagdoll) mGarmentRagdollAge = 0.;
            if (std::isfinite(timepassed)) mGarmentRagdollAge += std::max(0.f, timepassed);
        }
        mGarmentWasRagdoll = mRagdollPose;
        if (!mGarmentCoveragePrepared) prepareRagdollGarmentCoverage();
        if (!mGarmentCoverage) return;
        const auto smooth = [](double t) { t = std::clamp(t, 0., 1.); return t * t * (3. - 2. * t); };
        mGarmentCoverage->gain = smooth(mGarmentRagdollAge / .1)
            * (mRagdollRecoveryProgress ? 1. - smooth(*mRagdollRecoveryProgress) : 1.);
    }

    void NpcAnimation::evaluateRagdollGarmentCoverage(osg::NodeVisitor& visitor)
    {
        if (!mGarmentCoverage) return;
        auto& coverage = *mGarmentCoverage;
        const unsigned frame = visitor.getFrameStamp() ? visitor.getFrameStamp()->getFrameNumber() : ~0u;
        if (coverage.lastTraversal == visitor.getTraversalNumber() && coverage.lastFrame == frame) return;
        if (mRagdollAsleep && coverage.asleepEvaluated && std::abs(coverage.gain - coverage.lastEvaluatedGain) < 1e-4)
            return;
        coverage.lastTraversal = visitor.getTraversalNumber();
        coverage.lastFrame = frame;
        coverage.asleepEvaluated = mRagdollAsleep;
        coverage.lastEvaluatedGain = coverage.gain;
        for (auto& knee : coverage.knees)
        {
            knee.evaluation = {};
            for (auto& surface : knee.surfaces) surface.clip->clearPlane();
        }
        const std::function<std::optional<osg::Matrixf>(std::string_view)> bones
            = [&coverage](std::string_view name) -> std::optional<osg::Matrixf> {
                const auto found = coverage.bonePaths.find(std::string(name));
                if (found == coverage.bonePaths.end()) return std::nullopt;
                return osg::Matrixf(osg::computeLocalToWorld(found->second));
            };
        const auto skirt = coverage.skirt->snapshotWorldGeometry(coverage.skirtPath, bones, true);
        const auto* vertices = skirt ? dynamic_cast<const osg::Vec3Array*>(skirt->getVertexArray()) : nullptr;
        if (!vertices || vertices->size() != coverage.hem->getSourceVertexCount()) return;
        std::vector<osg::Vec3d> hemWorld;
        for (const auto& aliases : coverage.hem->getHemVertices())
        {
            if (aliases.empty() || aliases.front() >= vertices->size()) return;
            const osg::Vec3d position((*vertices)[aliases.front()]);
            for (unsigned index : aliases)
                if (index >= vertices->size() || (osg::Vec3d((*vertices)[index]) - position).length2() > 1e-6)
                    return;
            hemWorld.push_back(position);
        }
        for (auto& knee : coverage.knees)
        {
            std::vector<osg::Vec3d> points;
            std::vector<osg::Matrixd> matrices;
            for (const auto& surface : knee.surfaces)
            {
                const osg::Matrixd matrix = osg::computeLocalToWorld(surface.path);
                matrices.push_back(matrix);
                for (const auto& point : *static_cast<const osg::Vec3Array*>(surface.source->getVertexArray()))
                    points.push_back(osg::Vec3d(point) * matrix);
            }
            const osg::Matrixd anchorWorld = osg::computeLocalToWorld(knee.anchorPath);
            knee.evaluation = coverage.hem->evaluate(hemWorld, points,
                osg::Matrixd::transform3x3(knee.distalAxis, anchorWorld), coverage.gain);
            if (!knee.evaluation.valid || knee.evaluation.appliedGain <= 0.) continue;
            for (std::size_t s = 0; s < knee.surfaces.size(); ++s)
            {
                osg::Vec4d localPlane;
                // OSG uses row-vector points. Transform the plane column by M,
                // retaining the keep-positive halfspace even for reflected parts.
                for (unsigned i = 0; i < 4; ++i)
                    for (unsigned j = 0; j < 4; ++j)
                        localPlane[i] += matrices[s](i, j) * knee.evaluation.worldPlane[j];
                knee.surfaces[s].clip->setPlane(localPlane);
            }
        }
    }

    NpcAnimation::~NpcAnimation()
    {
        restoreTransientPose();
        clearNpcGuardPose();
        clearNpcTwoHandGuardPose();
        clearCutBloodFlow();
        mDecapitation.reset();
        mLimbSevering.reset();
        clearRagdollGarmentCoverage();
        mGarmentAudit.reset();
        resetBodyAwareness();
        resetPlayerShadow();
        clearBrutalThrownDagger();
        mAmmunition.reset();
    }

    NpcAnimation::NpcAnimation(const MWWorld::Ptr& ptr, osg::ref_ptr<osg::Group> parentNode,
        Resource::ResourceSystem* resourceSystem, bool disableSounds, ViewMode viewMode, float firstPersonFieldOfView,
        FirstPersonBody body)
        : WeaponActorAnimation(ptr, std::move(parentNode), resourceSystem)
        , mViewMode(viewMode)
        , mShowWeapons(false)
        , mShowCarriedLeft(true)
        , mNpcType(getNpcType(ptr))
        , mFirstPersonFieldOfView(firstPersonFieldOfView)
        , mSoundsDisabled(disableSounds)
        , mBodyAwareness(body != FirstPersonBody::None)
        , mShadowOnly(body == FirstPersonBody::Shadow)
        , mAccurateAiming(false)
        , mAimingFactor(0.f)
    {
        mNpc = mPtr.get<ESM::NPC>()->mBase;

        mHeadAnimationTime = std::make_shared<HeadAnimationTime>(mPtr, !mSoundsDisabled);
        mWeaponAnimationTime = std::make_shared<WeaponAnimationTime>(this);

        for (size_t i = 0; i < ESM::PRT_Count; i++)
        {
            mPartslots[i] = -1; // each slot is empty
            mPartPriorities[i] = 0;
        }

        updateNpcBase();
        updateCullSnapshot();
    }

    bool NpcAnimation::useFullBodyFirstPerson() const
    {
        return mViewMode == VM_FirstPerson && Settings::game().mFirstPersonFullBody
            && mPtr == MWMechanics::getPlayer();
    }

    // Match Dark Messiah brutal_fp's standing eye (0, 6.12, 124.02) and neck pitch pivot
    // (0, 2.35, 107.26) so looking down arcs the eye forward clear of the visible chest/collar,
    // and weapon swaps between sword, bow and crossbow have no camera offset jump.
    const osg::Vec3f sDmEyeXY(0.f, 6.12f, 0.f);
    const osg::Vec3f sCrossbowDmPivotDelta(0.f, 3.775f, 16.755f);

    osg::Vec3f NpcAnimation::getStandUpEyeOffset() const
    {
        if (!mPlayerDeathView || mPlayerDeathView->mPrevious != VM_FirstPerson)
            return {};
        if (Settings::game().mFirstPersonFullBody)
            return { 0.f, Settings::game().mFirstPersonBodyForward.get(), 0.f };
        // The standing first-person rig returns only after the blend ends.
        // Match the horizontal eye offset used when changing viewmodels.
        if (!MWMechanics::brutalDmFirstPerson())
            return {};
        ESM::RefId weaponTypeId;
        MWMechanics::getActiveWeapon(mPtr, &weaponTypeId);
        // The native hand-to-hand idle keeps its eye at the actor origin.
        // Sheathed hands, like equipped weapons, use the DM camera offset.
        return weaponTypeId == ESM::WeaponType::HandToHand ? osg::Vec3f() : sDmEyeXY;
    }

    bool NpcAnimation::useStableCrossbowCamera() const
    {
        return mViewMode == VM_FirstPerson && mNpcType != Type_Werewolf && !useFullBodyFirstPerson()
            && !mBodyAwareness && !mShadowOnly && mViewmodelSet == BrutalViewmodel_Crossbow
            && mPtr == MWMechanics::getPlayer() && MWMechanics::brutalDmFirstPerson();
    }

    std::optional<osg::Vec3d> NpcAnimation::getStableFirstPersonEyeWorld() const
    {
        if (!useStableCrossbowCamera() || !mObjectRoot)
            return std::nullopt;
        const auto paths = mObjectRoot->getParentalNodePaths();
        if (paths.empty())
            return std::nullopt;
        const osg::Vec3f pivot = mStableCrossbowEyeLocal - sCrossbowDmPivotDelta;
        const float pitch = mGroundFinisherPitch.value_or(mPtr.getRefData().getPosition().rot[0]);
        const osg::Quat rot(pitch, osg::Vec3f(-1, 0, 0));
        const osg::Vec3f rotatedEye = (mStableCrossbowEyeLocal - pivot) * osg::Matrixf::rotate(rot) + pivot;
        const osg::Vec3f eyeDelta = rotatedEye - mStableCrossbowEyeLocal;
        const float w = mSwimCameraPivotBlend * mSwimCameraPivotBlend * (3.f - 2.f * mSwimCameraPivotBlend);
        const float slideLock = (mSlideCameraPivotBlend > 0.f && eyeDelta.y() > 0.f) ? mSlideCameraPivotBlend : 0.f;
        const float swimLift = (w > 0.f && eyeDelta.z() < 0.f)
            ? (-eyeDelta.z() * w * std::max(0.f, 1.f - slideLock))
            : 0.f;
        osg::Vec3f offset = mFirstPersonOffset + liveBodyEyeOffset();
        offset -= eyeDelta * slideLock;
        offset.x() += sDmEyeXY.x() - mStableCrossbowEyeLocal.x();
        offset.y() += sDmEyeXY.y() - mStableCrossbowEyeLocal.y();
        const auto& eyeStats = mPtr.getClass().getCreatureStats(mPtr);
        offset.z() += swimLift + eyeStats.mBrutalBackstabEyeLift + eyeStats.mBrutalAdrenalineFinisherEyeLift
            - mGroundFinisherLowering;
        const osg::Vec3f local = rotatedEye + offset;
        return osg::Vec3d(local) * osg::computeLocalToWorld(paths.front());
    }

    void NpcAnimation::setViewMode(NpcAnimation::ViewMode viewMode)
    {
        assert(viewMode != VM_HeadOnly);
        if (mPlayerDeathView && viewMode != VM_Normal)
        {
            // Scaling refreshes the camera synchronously. Keep its requested
            // view for resurrection while the full death rig is being built.
            mPlayerDeathView->mPrevious = viewMode;
            return;
        }
        if (mViewMode == viewMode)
            return;
        // FIXME: sheathing state must be consistent if the third person skeleton doesn't have the necessary node, but
        // third person skeleton is unavailable in first person view. This is a hack to avoid cosmetic issues.
        bool viewChange = mViewMode == VM_FirstPerson || viewMode == VM_FirstPerson;
        mViewMode = viewMode;
        MWBase::Environment::get().getWorld()->scaleObject(
            mPtr, mPtr.getCellRef().getScale(), true); // apply race height after view change

        mAmmunition.reset();
        rebuild();
        setRenderBin();

        if (viewChange && Settings::game().mShieldSheathing)
        {
            ESM::RefId weaponTypeId;
            MWMechanics::getActiveWeapon(mPtr, &weaponTypeId);
            showCarriedLeft(updateCarriedLeftVisible(weaponTypeId));
        }
        updateCullSnapshot();
    }

    std::optional<osg::Matrixf> NpcAnimation::getLeftWeaponGrip() const
    {
        const auto hand = getBoneWorldMatrix("Bip01 L Hand");
        const auto mount = getBoneWorldMatrix(sBrutalLeftWeaponBone);
        if (hand && mount)
            return *mount * osg::Matrixf::inverse(*hand);
        return std::nullopt;
    }

    void NpcAnimation::attachLeftWeaponMount(const osg::Matrixf& grip)
    {
        osg::ref_ptr<osg::MatrixTransform> existingMount;
        {
            std::lock_guard lock(mNodeMapMutex);
            if (auto existing = mNodeMap.find(sBrutalLeftWeaponBone); existing != mNodeMap.end())
                existingMount = existing->second;
        }
        if (existingMount)
        {
            existingMount->setMatrix(grip);
            return;
        }
        getNodeMap();
        osg::ref_ptr<osg::MatrixTransform> hand;
        {
            std::lock_guard lock(mNodeMapMutex);
            if (auto it = mNodeMap.find("Bip01 L Hand"); it != mNodeMap.end())
                hand = it->second;
        }
        if (hand)
        {
            osg::ref_ptr<osg::MatrixTransform> mount = new osg::MatrixTransform(grip);
            mount->setName(std::string(sBrutalLeftWeaponBone));
            hand->addChild(mount);
            std::lock_guard lock(mNodeMapMutex);
            mNodeMap.emplace(mount->getName(), mount);
        }
    }

    void NpcAnimation::preparePlayerDeathPose()
    {
        if (mPlayerDeathView)
            return;
        auto view = std::make_unique<PlayerDeathView>();
        view->mPrevious = mViewMode;
        if (mViewMode == VM_Normal)
        {
            mPlayerDeathView = std::move(view);
            for (auto part : { ESM::PRT_Head, ESM::PRT_Hair })
                removeIndividualPart(part);
            updateParts();
            return;
        }

        // Arms projected with their own field of view and the separate body
        // have different shoulder anchors. Copy the world body's local pose,
        // then pose the two full-length arm chains along the visible directions.
        constexpr std::array<std::array<std::string_view, 3>, 2> arms{
            std::array<std::string_view, 3>{ "Bip01 L UpperArm", "Bip01 L Forearm", "Bip01 L Hand" },
            std::array<std::string_view, 3>{ "Bip01 R UpperArm", "Bip01 R Forearm", "Bip01 R Hand" },
        };
        const bool fullBody = useFullBodyFirstPerson();
        const auto* body = fullBody ? this : mBodyAwarenessAnimation.get();
        std::optional<osg::Matrixf> leftWeaponGrip;
        if (mShowCarriedLeft && carriesLeftWeapon())
            leftWeaponGrip = getLeftWeaponGrip();
        std::map<std::string, osg::Matrixf, std::less<>> localPose;
        if (body)
            for (const auto& [bone, node] : body->getNodeMap())
                localPose.emplace(bone, node->getMatrix());

        std::array<std::array<osg::Vec3f, 2>, 2> armDirections{};
        std::array<std::optional<osg::Quat>, 2> handWorldRotations{};
        if (!fullBody)
            for (std::size_t side = 0; side < arms.size(); ++side)
            {
                for (std::size_t joint = 0; joint < armDirections[side].size(); ++joint)
                {
                    const auto start = getBoneWorldMatrix(arms[side][joint]);
                    const auto end = getBoneWorldMatrix(arms[side][joint + 1]);
                    if (start && end)
                        armDirections[side][joint] = end->getTrans() - start->getTrans();
                }
                if (const auto hand = getBoneWorldMatrix(arms[side][2]))
                    handWorldRotations[side] = hand->getRotate();
            }

        // The resource cache may expire while the full rig replaces the
        // first-person rigs. Keep only the clips, never their bound controllers.
        appendKeyframes(view->mKeyframes);
        if (mBodyAwarenessAnimation)
            mBodyAwarenessAnimation->appendKeyframes(view->mKeyframes);
        if (mPlayerShadowAnimation)
            mPlayerShadowAnimation->appendKeyframes(view->mKeyframes);
        mPlayerDeathView = std::move(view);
        setViewMode(VM_Normal);
        if (localPose.empty())
        {
            // The body can be hidden altogether in first person. Evaluate an
            // idle once to seed the exposed torso and legs in that mode.
            play("idle", AnimPriority(0), BlendMask_All, false, 0.f, "start", "stop", 0.f, 0, false);
            runAnimation(0.f);
            osgUtil::UpdateVisitor update;
            update.setFrameStamp(new osg::FrameStamp);
            update.setNodeMaskOverride(~0u);
            mObjectRoot->accept(update);
        }
        else
            for (const auto& [bone, node] : getNodeMap())
                if (const auto found = localPose.find(bone); found != localPose.end())
                    node->setMatrix(found->second);

        for (std::size_t side = 0; side < arms.size(); ++side)
        {
            for (std::size_t joint = 0; joint < armDirections[side].size(); ++joint)
            {
                const osg::Vec3f direction = armDirections[side][joint];
                if (!(direction.length2() > .001f))
                    continue;
                const auto start = getBoneWorldMatrix(arms[side][joint]);
                const auto end = getBoneWorldMatrix(arms[side][joint + 1]);
                if (!start || !end)
                    continue;
                const auto pivot = start->getTrans();
                const osg::Vec3f along(end->getTrans() - pivot);
                if (!(along.length2() > .001f))
                    continue;
                osg::Quat swing;
                swing.makeRotate(along, direction);
                setBoneWorldMatrix(arms[side][joint], *start * osg::Matrixf::translate(-pivot)
                    * osg::Matrixf::rotate(swing) * osg::Matrixf::translate(pivot));
            }
            if (handWorldRotations[side])
            {
                if (const auto hand = getBoneWorldMatrix(arms[side][2]))
                {
                    osg::Matrixf oriented;
                    oriented.makeRotate(*handWorldRotations[side]);
                    oriented.preMultScale(hand->getScale());
                    oriented.setTrans(hand->getTrans());
                    setBoneWorldMatrix(arms[side][2], oriented);
                }
            }
        }

        // Keep NifOsg::MatrixTransform's decomposed mRotationScale/mTranslation in sync
        // with the seeded matrices so NifAnimBlendController captures the raised first-person
        // arms and weapon pose when blending smoothly into brutal_player_held.
        for (const auto& [bone, node] : getNodeMap())
        {
            if (auto* nif = dynamic_cast<NifOsg::MatrixTransform*>(node.get()))
            {
                const osg::Matrix savedMat = nif->getMatrix();
                nif->setRotation(savedMat.getRotate());
                nif->setTranslation(savedMat.getTrans());
                nif->setMatrix(savedMat);
            }
        }

        // The imported dagger rig owns an off-hand attachment that is absent
        // from the regular body. Carry its grip to the physical left hand so
        // the drop starts at the palm with the arm's linear and angular motion.
        if (leftWeaponGrip)
        {
            attachLeftWeaponMount(*leftWeaponGrip);
            showCarriedLeft(true);
        }
    }

    void NpcAnimation::restorePlayerDeathView(bool stoodUp)
    {
        if (mViewCollision)
            mViewCollision->resetPose();
        // Keep the clips alive through the rebuild, including on cancellation.
        if (const auto view = std::move(mPlayerDeathView))
        {
            const ViewMode previous = view->mPrevious;
            if (previous == mViewMode)
                updateParts();
            else
                setViewMode(previous);
            if (stoodUp && previous == VM_FirstPerson && !useFullBodyFirstPerson())
                mStandUpArmLowering = 1.f;
            // Standing up already blended to the normal eye. Rebase the
            // reconstructed visible body on the first standing pose. Beast
            // races in particular have a different neck in idle and idle1h.
            // A crouch, swim or step still uses the normal settling interval.
            if (previous == VM_FirstPerson && hasBodyEyeFollow())
                mBodyEyeStandingSettled = true;
        }
    }

    /// @brief A RenderBin callback to clear the depth buffer before rendering.
    /// Switches depth attachments to a proxy renderbuffer, reattaches original depth then redraws first person root.
    /// This gives a complete depth buffer which can be used for postprocessing, buffer resolves as if depth was never
    /// cleared.
    class DepthClearCallback : public osgUtil::RenderBin::DrawCallback
    {
    public:
        DepthClearCallback()
        {
            mDepth = new SceneUtil::AutoDepth;
            mDepth->setWriteMask(true);

            mStateSet = new osg::StateSet;
            mStateSet->setAttributeAndModes(new osg::ColorMask(false, false, false, false), osg::StateAttribute::ON);
        }

        void drawImplementation(
            osgUtil::RenderBin* bin, osg::RenderInfo& renderInfo, osgUtil::RenderLeaf*& previous) override
        {
            osg::State* state = renderInfo.getState();
            osg::Camera* camera = renderInfo.getCurrentCamera();
            PostProcessor* postProcessor
                = camera ? dynamic_cast<PostProcessor*>(camera->getUserData()) : nullptr;

            unsigned int frameId = state->getFrameStamp()->getFrameNumber() % 2;
            if (!postProcessor)
            {
                bin->drawImplementation(renderInfo, previous);
                return;
            }

            auto primaryFBO = postProcessor->getPrimaryFbo(frameId);
            auto firstPersonFBO = postProcessor->getFbo(PostProcessor::FBO_FirstPerson, frameId);
            auto opaqueDepthFBO = postProcessor->getFbo(PostProcessor::FBO_OpaqueDepth, frameId);
            if (!primaryFBO || !firstPersonFBO || !opaqueDepthFBO
                || bin->getStage()->getFrameBufferObject() != primaryFBO)
            {
                bin->drawImplementation(renderInfo, previous);
                return;
            }

            state->applyAttribute(mDepth);

            firstPersonFBO->apply(*state);
            glClear(GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
            // color accumulation pass
            bin->drawImplementation(renderInfo, previous);

            primaryFBO->apply(*state);

            opaqueDepthFBO->apply(*state);

            // depth accumulation pass
            osg::ref_ptr<osg::StateSet> restore = bin->getStateSet();
            bin->setStateSet(mStateSet);
            bin->drawImplementation(renderInfo, previous);
            bin->setStateSet(restore);

            primaryFBO->apply(*state);

            state->checkGLErrors("after DepthClearCallback::drawImplementation");
        }

        osg::ref_ptr<osg::Depth> mDepth;
        osg::ref_ptr<osg::StateSet> mStateSet;
    };

    class FirstPersonBodyCullCallback : public osg::NodeCallback
    {
        osg::observer_ptr<NpcAnimation> mOwner;
        bool mBodyAwareness;
    public:
        FirstPersonBodyCullCallback(NpcAnimation* owner, bool bodyAwareness)
            : mOwner(owner), mBodyAwareness(bodyAwareness) {}
        void operator()(osg::Node* node, osg::NodeVisitor* visitor) override
        {
            osg::ref_ptr<NpcAnimation> owner;
            if (mOwner.lock(owner) && ((mBodyAwareness
                    && (owner->isBodyAwarenessHiddenForClinch() || owner->getCullSnapshot().mPlayingGroundFinisher))
                    || (owner->hasPlayerShadowBody() && (visitor->getTraversalMask() & Mask_PlayerShadow))))
                return;
            if (auto* cull = dynamic_cast<osgUtil::CullVisitor*>(visitor))
                if (const osg::Camera* cam = cull->getCurrentCamera(); cam && cam->getName() == "RefractionCamera")
                    if (!mBodyAwareness)
                        return;
            if (mBodyAwareness && owner && MWMechanics::brutalDmFirstPerson())
                if (auto* cull = dynamic_cast<osgUtil::CullVisitor*>(visitor))
                {
                    // This secondary body may use arbitrary worn meshes. Keep
                    // its near-eye surfaces outside the view without moving the
                    // authored camera or the independent arms and held items.
                    // Positioned attributes are already in eye space; only this
                    // subtree enables the reserved plane (reflection uses 0,
                    // garment coverage uses 1).
                    const auto& modelView = *cull->getModelViewMatrix();
                    auto forward = osg::Matrixd::transform3x3(
                        osg::Vec3d(0., 0., -1.), osg::Matrixd::inverse(modelView));
                    forward.normalize();
                    // Looking down exposes the intended chest/robe exterior.
                    // Smoothly release the guard by 30 degrees below the torso's
                    // horizon, preserving close body detail in that view.
                    double weight = std::clamp(1. + forward.z() / .5, 0., 1.);
                    weight = weight * weight * (3. - 2. * weight);
                    if (weight == 0.)
                    {
                        traverse(node, visitor);
                        return;
                    }
                    const auto scale = modelView.getScale();
                    const double clearance = 20. * std::max({ scale.x(), scale.y(), scale.z() }) * weight;
                    osg::ref_ptr<osg::ClipPlane> plane = new osg::ClipPlane(2, 0., 0., -1., -clearance);
                    cull->addPositionedAttribute(nullptr, plane);
                    osg::ref_ptr<osg::StateSet> state = new osg::StateSet;
                    state->setMode(GL_CLIP_PLANE2, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
                    cull->pushStateSet(state);
                    traverse(node, visitor);
                    cull->popStateSet();
                    return;
                }
            traverse(node, visitor);
        }
    };

    // Per-cull-visitor StateSets keep fading independent of animation/update
    // traversal and of the previous frame's draw thread.
    class HeldGripFadeCallback : public SceneUtil::StateSetUpdater
    {
    public:
        HeldGripFadeCallback(NpcAnimation* actor, bool normalsRT) : mActor(actor), mNormalsRT(normalsRT) {}
        void setDefaults(osg::StateSet* state) override
        {
            state->addUniform(new osg::Uniform("heldGripFade", 0.f),
                osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
        }
        void apply(osg::StateSet* state, osg::NodeVisitor* visitor) override
        {
            osg::ref_ptr<NpcAnimation> actor;
            const float opacity = (visitor->getTraversalMask() & Mask_FirstPerson) && mActor.lock(actor)
                ? actor->getHeldGripOpacity() : 1.f;
            state->getUniform("heldGripFade")->set(1.f - opacity);
            if (opacity < 1.f)
            {
                constexpr auto flags = osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE;
                state->setAttributeAndModes(mBlend, flags);
                state->setAttributeAndModes(mDepth, flags);
                if (mNormalsRT)
                    state->setAttributeAndModes(mNormalsMask, flags);
            }
            else
            {
                state->removeAttribute(osg::StateAttribute::BLENDFUNC);
                state->removeMode(GL_BLEND);
                state->removeAttribute(osg::StateAttribute::DEPTH);
                state->removeAttribute(mNormalsMask->getType(), mNormalsMask->getMember());
            }
        }
    private:
        osg::observer_ptr<NpcAnimation> mActor;
        bool mNormalsRT;
        osg::ref_ptr<osg::ColorMaski> mNormalsMask = new osg::ColorMaski(1, false, false, false, false);
        osg::ref_ptr<osg::BlendFunc> mBlend = new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        osg::ref_ptr<osg::Depth> mDepth = new SceneUtil::AutoDepth(osg::Depth::LEQUAL, 0., 1., false);
    };

    /// Overrides Field of View to given value for rendering the subgraph.
    /// Must be added as cull callback.
    class OverrideFieldOfViewCallback : public osg::NodeCallback
    {
    public:
        OverrideFieldOfViewCallback(float fov, RenderingManager* renderingManager, bool heldObject = false,
            NpcAnimation* actor = nullptr)
            : mFov(fov)
            , mRenderingManager(renderingManager)
            , mActor(actor)
        {
            if (heldObject)
            {
                mHeldState = new osg::StateSet;
                mHeldState->setRenderBinDetails(
                    RenderBin_FirstPerson, "DepthClear", osg::StateSet::OVERRIDE_RENDERBIN_DETAILS);
            }
        }

        void operator()(osg::Node* node, osg::NodeVisitor* nv) override
        {
            osgUtil::CullVisitor* cv = static_cast<osgUtil::CullVisitor*>(nv);
            if (mHeldState && !(cv->getTraversalMask() & Mask_FirstPerson))
                return;
            osg::ref_ptr<NpcAnimation> actor;
            const bool hasActor = mActor.lock(actor);
            const NpcAnimation::CullSnapshot snapshot = hasActor ? actor->getCullSnapshot() : NpcAnimation::CullSnapshot{};
            if (!mHeldState && hasActor && snapshot.mFirstPersonIdleHandsHidden)
                return;
            const bool swimArms = hasActor && snapshot.mPlayingSwimArms;
            if (const osg::Camera* cam = cv->getCurrentCamera(); cam && cam->getName() == "RefractionCamera")
            {
                if (mHeldState || !swimArms)
                    return;
                traverse(node, nv);
                return;
            }
            if (mHeldState)
                cv->pushStateSet(mHeldState);
            float fov, aspect, zNear, zFar;
            const bool perspective = cv->getProjectionMatrix()->getPerspective(fov, aspect, zNear, zFar);
            float targetFov = swimArms ? fov : mFov;
            if (perspective && hasActor && !swimArms && snapshot.mExecutionFovBlend > 0.f)
            {
                targetFov = std::lerp(mFov, fov, snapshot.mExecutionFovBlend);
            }
            if (const auto* vp = cv->getViewport();
                perspective && vp && vp->width() > 0 && vp->height() > 0 && std::abs(fov - targetFov) > 0.001)
            {
                osg::ref_ptr<osg::RefMatrix> newProjectionMatrix = new osg::RefMatrix();
                newProjectionMatrix->makePerspective(targetFov, aspect, zNear, zFar);

                osg::Vec2f offset = mRenderingManager->getProjectionOffset();

                double offsetX = (offset.x() / vp->width()) * 2.0;
                double offsetY = (offset.y() / vp->height()) * 2.0;

                const osg::Matrix translation = osg::Matrix::translate(offsetX, offsetY, 0.0);
                newProjectionMatrix->postMult(translation);

                osg::ref_ptr<osg::RefMatrix> invertedOldMatrix = cv->getProjectionMatrix();
                invertedOldMatrix = new osg::RefMatrix(osg::RefMatrix::inverse(*invertedOldMatrix));
                osg::ref_ptr<osg::RefMatrix> viewMatrix = new osg::RefMatrix(*cv->getModelViewMatrix());
                viewMatrix->postMult(*newProjectionMatrix);
                viewMatrix->postMult(*invertedOldMatrix);
                cv->pushModelViewMatrix(viewMatrix, osg::Transform::ReferenceFrame::ABSOLUTE_RF);
                traverse(node, nv);
                cv->popModelViewMatrix();
            }
            else
                traverse(node, nv);
            if (mHeldState)
                cv->popStateSet();
        }

    private:
        float mFov;
        RenderingManager* mRenderingManager;
        osg::ref_ptr<osg::StateSet> mHeldState;
        osg::observer_ptr<NpcAnimation> mActor;
    };

    NpcAnimation::HeldObjectCullCallbacks NpcAnimation::makeHeldObjectCullCallback() const
    {
        return {
            new OverrideFieldOfViewCallback(mFirstPersonFieldOfView,
                MWBase::Environment::get().getWorld()->getRenderingManager(), !useFullBodyFirstPerson()),
            new HeldGripFadeCallback(
                const_cast<NpcAnimation*>(this), mResourceSystem->getSceneManager()->getSupportsNormalsRT()),
        };
    }

    bool NpcAnimation::isPlayingSwimArms() const
    {
        if (mBodyAwareness || mViewMode != VM_FirstPerson || useFullBodyFirstPerson()
            || mNpcType == Type_Werewolf || mPtr != MWMechanics::getPlayer() || !MWMechanics::brutalDmFirstPerson())
            return false;
        const std::string_view lower = getActiveGroup(BoneGroup_LowerBody);
        return lower == "idleswim" || lower.starts_with("swimwalk") || lower.starts_with("swimrun");
    }

    bool NpcAnimation::isFirstPersonIdleHandsHidden() const
    {
        if (mBodyAwareness || mShadowOnly || mViewMode != VM_FirstPerson || useFullBodyFirstPerson()
            || mNpcType == Type_Werewolf || mPtr != MWMechanics::getPlayer() || !MWMechanics::brutalDmFirstPerson())
            return false;

        const auto& game = Settings::game();
        if (game.mBrutalFirstPersonBody && game.mBrutalFirstPersonIdleHands)
            return false;

        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        if (stats.isDead() || stats.getKnockedDown() || stats.mBrutalClinchActive
            || stats.mBrutalClinchBlendOut > 0.f || stats.mBrutalCarryingObject
            || stats.mBrutalSlidePhase != 0 || stats.mBrutalSlideBlocked || stats.mBrutalSlideBlend > 0.f
            || mGroundFinisherPitch.has_value() || isPlayingGroundFinisher()
            || isPlaying("brutal_impale_sword") || isPlaying("brutal_dagger_throw"))
            return false;

        if (stats.getDrawState() != MWMechanics::DrawState::Nothing)
            return false;

        if (mShowWeapons || isPlayingSwimArms())
            return false;

        const MWBase::World* world = MWBase::Environment::get().getWorld();
        if (world && world->isSwimming(mPtr) && !world->isFlying(mPtr))
            return false;

        if (mShowCarriedLeft && mPtr.getClass().hasInventoryStore(mPtr))
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            if (left != inv.end() && left->getType() == ESM::Light::sRecordId)
                return false;
        }

        const auto isIdleUnarmedArmGroup = [](std::string_view group) {
            if (group.empty())
                return true;
            if (group == "idle" || group == "idlesneak" || group == "jump"
                || group == "turnleft" || group == "turnright")
                return true;
            for (std::string_view base : { "walk", "run", "sneak" })
            {
                if (!group.starts_with(base))
                    continue;
                const std::string_view dir = group.substr(base.size());
                if (dir == "forward" || dir == "back" || dir == "left" || dir == "right"
                    || dir == "forwardleft" || dir == "forwardright"
                    || dir == "backleft" || dir == "backright")
                    return true;
            }
            return false;
        };

        const std::string_view right = getActiveGroup(BoneGroup_RightArm);
        const std::string_view left = getActiveGroup(BoneGroup_LeftArm);
        const std::string_view torso = getActiveGroup(BoneGroup_Torso);

        if (!isIdleUnarmedArmGroup(right) || !isIdleUnarmedArmGroup(left))
            return false;
        if (!isIdleUnarmedArmGroup(torso) && !torso.starts_with("brutal_kick"))
            return false;

        return true;
    }

    void NpcAnimation::updateCullSnapshot()
    {
        CullSnapshot snap;
        snap.mFirstPersonIdleHandsHidden = isFirstPersonIdleHandsHidden();
        snap.mPlayingSwimArms = isPlayingSwimArms();
        snap.mPlayingGroundFinisher = isPlayingGroundFinisher();
        if (!snap.mPlayingSwimArms)
        {
            const std::string_view execution = snap.mPlayingGroundFinisher ? "brutal_ground_finisher"
                : isPlaying("brutal_impale_sword")                         ? "brutal_impale_sword"
                                                                           : "brutal_backstab_out";
            if (isPlaying(execution))
            {
                const float time = getCurrentTime(execution);
                const float end = getTextKeyTime(std::string(execution) + ": stop");
                const float progress = std::clamp(std::min(time, end - time) / .22f, 0.f, 1.f);
                snap.mExecutionFovBlend = progress * progress * (3.f - 2.f * progress);
            }
        }
        mCullSnapshot = snap;
    }

    void NpcAnimation::setRenderBin()
    {
        if (mViewMode == VM_FirstPerson && !useFullBodyFirstPerson() && !isPlaying("brutal_backstab_out")
            && !isPlaying("brutal_impale_sword") && !isPlayingGroundFinisher() && !isPlayingSwimArms())
        {
            [[maybe_unused]] static const bool prototypeAdded = [&] {
                osg::ref_ptr<osgUtil::RenderBin> depthClearBin(new osgUtil::RenderBin);
                depthClearBin->setDrawCallback(new DepthClearCallback());
                osgUtil::RenderBin::addRenderBinPrototype("DepthClear", depthClearBin);
                return true;
            }();
            mObjectRoot->getOrCreateStateSet()->setRenderBinDetails(
                RenderBin_FirstPerson, "DepthClear", osg::StateSet::OVERRIDE_RENDERBIN_DETAILS);
        }
        else if (osg::StateSet* stateset = mObjectRoot->getStateSet())
            stateset->setRenderBinToInherit();
    }

    void NpcAnimation::rebuild()
    {
        setRagdollSleeping(false);
        clearBrutalThrownDagger();
        mScabbard.reset();
        mHolsteredShield.reset();
        updateNpcBase();

        if (!mBodyAwareness)
            MWBase::Environment::get().getMechanicsManager()->forceStateUpdate(mPtr);
        updateCullSnapshot();
    }

    int NpcAnimation::getSlot(const osg::NodePath& path) const
    {
        for (int i = 0; i < ESM::PRT_Count; ++i)
        {
            const PartHolder* const part = mObjectParts[i].get();
            if (part == nullptr)
                continue;
            if (std::find(path.begin(), path.end(), part->getNode().get()) != path.end())
            {
                return mPartslots[i];
            }
        }
        return -1;
    }

    void NpcAnimation::updateNpcBase()
    {
        mAttachedOutfit.reset();
        mHeldGripDisplayPose.clear();
        mHeldGripSimulationTime = -1.;
        mHeldGripPocketStowed = false;
        mHeldGripPocketStowDone = false;
        clearNpcGuardPose();
        clearNpcTwoHandGuardPose();
        clearHitPose();
        const bool hadDetachedVis = hasDetachedVisibility();
        float savedTorsoAlpha = 1.f;
        MWWorld::DetachedFragmentValues savedFragmentAlphas;
        if (hadDetachedVis)
        {
            savedTorsoAlpha = getTorsoVisibilityAlpha();
            const auto prevAlphas = getDetachedVisibilityAlphas();
            savedFragmentAlphas.reserve(prevAlphas.size());
            for (const auto& [fragment, alpha] : prevAlphas)
                savedFragmentAlphas.push_back({ fragment, alpha });
            clearDetachedVisibility();
        }
        clearRagdollGarmentCoverage();
        resetBodyAwareness();
        resetPlayerShadow();
        clearAnimSources();
        for (size_t i = 0; i < ESM::PRT_Count; i++)
            removeIndividualPart((ESM::PartReferenceType)i);

        const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();
        const ESM::Race* race = store.get<ESM::Race>().find(mNpc->mRace);
        NpcType curType = getNpcType();
        mNpcType = curType;
        bool isWerewolf = (curType == Type_Werewolf);
        bool isVampire = (curType == Type_Vampire);
        bool isFemale = !mNpc->isMale();

        mHeadModel.clear();
        mHairModel.clear();

        const ESM::RefId headName = isWerewolf ? ESM::RefId::stringRefId("WerewolfHead") : mNpc->mHead;
        const ESM::RefId hairName = isWerewolf ? ESM::RefId::stringRefId("WerewolfHair") : mNpc->mHair;

        if (!headName.empty())
        {
            const ESM::BodyPart* bp = store.get<ESM::BodyPart>().search(headName);
            if (bp)
                mHeadModel = Misc::ResourceHelpers::correctMeshPath(bp->mModel.getNormalized());
            else
                Log(Debug::Warning) << "Warning: Failed to load body part '" << headName << "'";
        }

        if (!hairName.empty())
        {
            const ESM::BodyPart* bp = store.get<ESM::BodyPart>().search(hairName);
            if (bp)
                mHairModel = Misc::ResourceHelpers::correctMeshPath(bp->mModel.getNormalized());
            else
                Log(Debug::Warning) << "Warning: Failed to load body part '" << hairName << "'";
        }

        if (!isWerewolf && isVampire)
            if (VFS::Path::Normalized vampireHead = getVampireHead(mNpc->mRace, isFemale); !vampireHead.empty())
                mHeadModel = std::move(vampireHead);

        mBeastRace = (race->mData.mFlags & ESM::Race::Beast) && !isWerewolf;
        loadNpcAnimations(true);
        if (hadDetachedVis)
            setDetachedVisibility(savedTorsoAlpha, savedFragmentAlphas);
        updateBodyAwareness();
        updatePlayerShadow();
    }

    void NpcAnimation::loadNpcAnimations(bool rebuildSkeleton)
    {
        const bool is1stPerson = mViewMode == VM_FirstPerson && !useFullBodyFirstPerson();
        const bool isWerewolf = mNpcType == Type_Werewolf;
        const bool isFemale = !mNpc->isMale();
        const bool isBeast = mBeastRace;
        std::string_view base;
        if (!isWerewolf)
        {
            if (!is1stPerson)
                base = Settings::models().mXbaseanim.get().value();
            else
                base = Settings::models().mXbaseanim1st.get().value();
        }

        const std::string defaultSkeleton = Misc::ResourceHelpers::correctActorModelPath(
            VFS::Path::toNormalized(getActorSkeleton(is1stPerson, isFemale, isBeast, isWerewolf)),
            mResourceSystem->getVFS());

        // The Dark Messiah viewmodel rig and clips live under their own paths, so that
        // classic mode reaches the original first-person skeleton and animations.
        const bool brutalPlayerArms = is1stPerson && !isWerewolf && !mBodyAwareness
            && mPtr == MWMechanics::getPlayer() && MWMechanics::brutalDmFirstPerson();
        mViewmodelSet = brutalPlayerArms ? brutalViewmodelSet() : BrutalViewmodel_Default;
        mNpcPairedModel.clear();
        mWeaponPreloads.clear();
        mArrowMount.reset();
        mNpcBowEquipped = false;
        mStandUpArmLowering = 0.f;
        mShieldHeight = mShieldAttackBlend = mShieldRestBlend = 0.f;
        constexpr VFS::Path::NormalizedView brutalSkeleton("meshes/brutal_fp/xbase_anim.1st.nif");
        // Crossbows keep vanilla first-person animations; running them on the Dark Messiah
        // viewmodel skeleton mixes DM lower-body pelvis motion with vanilla upper-body tracks.
        const bool brutalRig = brutalPlayerArms && mViewmodelSet != BrutalViewmodel_Crossbow
            && mResourceSystem->getVFS()->exists(brutalSkeleton);
        std::string smodel = brutalRig ? std::string(brutalSkeleton.value()) : defaultSkeleton;
        bool isCustomModel = false;
        if (!is1stPerson && !isWerewolf && !mNpc->mModel.empty())
        {
            const VFS::Path::Normalized model = Misc::ResourceHelpers::correctMeshPath(mNpc->mModel.getNormalized());
            isCustomModel = !isDefaultActorSkeleton(model);
            smodel = Misc::ResourceHelpers::correctActorModelPath(model, mResourceSystem->getVFS());
        }

        if (rebuildSkeleton)
        {
            setObjectRoot(smodel, true, true, false);

            mStableCrossbowEyeLocal = osg::Vec3f(0.f, 0.f, 124.37f);
            if (mViewmodelSet == BrutalViewmodel_Crossbow && mObjectRoot)
            {
                const osg::Node* cam = getNode("Camera");
                if (!cam)
                    cam = getNode("Head");
                if (cam)
                {
                    osg::Matrixf local;
                    const osg::Node* cur = cam;
                    while (cur && cur != mObjectRoot.get())
                    {
                        if (const auto* mt = dynamic_cast<const osg::MatrixTransform*>(cur))
                            local = local * mt->getMatrix();
                        cur = cur->getNumParents() > 0 ? cur->getParent(0) : nullptr;
                    }
                    if (cur == mObjectRoot.get())
                        mStableCrossbowEyeLocal = local.getTrans();
                }
            }
            updateParts();
        }

        // The VFS stays fixed across equipment changes and master toggles.
        if (is1stPerson && !mReAnimationSources)
            mReAnimationSources = std::make_unique<std::vector<std::string_view>>(
                findReAnimationSources(*mResourceSystem->getVFS()));

        if (!base.empty())
            addAnimSource(base, smodel);

        if (defaultSkeleton != base)
            addAnimSource(defaultSkeleton, smodel);

        if (isCustomModel)
            addAnimSource(smodel, smodel);

        const bool customArgonianSwim = !is1stPerson && !isWerewolf && isBeast && mNpc->mRace.contains("argonian");
        if (customArgonianSwim)
            addAnimSource(Settings::models().mXargonianswimkna.get().value(), smodel);

        if (brutalRig)
        {
            loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_fp.nif"), smodel);
            if (hasShieldViewmodel())
                loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_fp_shield.nif"), smodel);
            else if (hasPolearmViewmodel())
            {
                loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_fp_staff.nif"), smodel);
                if (mViewmodelSet == BrutalViewmodel_Halberd)
                {
                    addSingleAnimSource(VFS::Path::NormalizedView("animations/brutal_strikes/halberd_carry.kf"), smodel);
                    addSingleAnimSource(VFS::Path::NormalizedView("animations/brutal_strikes/halberd.kf"), smodel);
                }
                else if (mViewmodelSet == BrutalViewmodel_Spear)
                    loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_fp_spear.nif"), smodel);
            }
            else if (mViewmodelSet == BrutalViewmodel_Dagger)
                loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_fp_dagger.nif"), smodel);
            else if (mViewmodelSet == BrutalViewmodel_Paired)
                loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_fp_paired.nif"), smodel);
            else if (hasPairedViewmodel())
                loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_fp_paired_blunt.nif"), smodel);
            else if (mViewmodelSet == BrutalViewmodel_Bow)
            {
                loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_fp_bow.nif"), smodel);
                loadArrowMount();
            }
            // Override only the attack sections. Drawing, sheathing, blocking, locomotion
            // and special actions remain on the equipment set loaded above.
            if (hasPairedViewmodel())
            {
                const VFS::Path::NormalizedView file(mViewmodelSet == BrutalViewmodel_Paired
                        ? "animations/brutal_strikes/claymore.kf"
                        : mViewmodelSet == BrutalViewmodel_BattleAxe ? "animations/brutal_strikes/axe.kf"
                                                                    : "animations/brutal_strikes/hammer.kf");
                addSingleAnimSource(file, smodel);
            }
            else if (hasShortBladeViewmodel())
            {
                const auto strikes = addSingleAnimSource(
                    VFS::Path::NormalizedView("animations/brutal_strikes/shortblade.kf"), smodel);
                if (hasShieldViewmodel())
                    useIdleShieldArm(strikes);
            }
            loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_fp_thrown.nif"), smodel);
        }
        else if (brutalPlayerArms && mViewmodelSet == BrutalViewmodel_Crossbow)
        {
            // Keep vanilla first-person crossbow arms untouched while exposing DM kick and slide
            // groups/timings so Lua/C++ gameplay and mirrored visible-body animations work normally.
            for (const char* kf : { "animations/brutal_firstperson/brutal_slide.kf",
                     "animations/brutal_firstperson/brutal_kick1h.kf",
                     "animations/brutal_firstperson/brutal_kick1h_low.kf" })
                addSingleAnimSource(VFS::Path::NormalizedView(kf), smodel, true);
        }

        if (mViewMode == VM_FirstPerson)
            mObjectRoot->addCullCallback(new HeldGripFadeCallback(this, mResourceSystem->getSceneManager()->getSupportsNormalsRT()));
        if (is1stPerson)
        {
            mObjectRoot->setNodeMask(Mask_FirstPerson);
            mObjectRoot->addCullCallback(new OverrideFieldOfViewCallback(
                mFirstPersonFieldOfView, MWBase::Environment::get().getWorld()->getRenderingManager(), false, this));
        }

        // Separate player and NPC paths keep their last-priority overrides isolated.
        // The helper maps this virtual model path to animations/brutal_firstperson/*.kf.
        if (!isWerewolf && (useFullBodyFirstPerson() || mBodyAwareness) && MWMechanics::brutalDmFirstPerson())
        {
            loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_firstperson.nif"), smodel);
            if (mBodyAwareness && mBeastRace)
                loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_beast_body.nif"), smodel);
        }
        else if (!isWerewolf && mPtr != MWMechanics::getPlayer() && Settings::game().mUseAdditionalAnimSources
            && !Settings::game().mBrutalClassicNpcAnimations)
        {
            loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_npc.nif"), smodel);
            if (mBeastRace)
                loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_npc_beast.nif"), smodel);
            // Dark Messiah's wounded guard: used only while the NPC is wounded.
            loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_npc_wounded.nif"), smodel);
            // Load grip and clips together. Older imports and custom skeletons
            // without a compatible hand must keep their original bow attachment.
            if (getNode("Bip01 L Hand") && getNode("Bip01 R Hand")
                && mResourceSystem->getVFS()->exists(VFS::Path::NormalizedView("animations/brutal_npc_bow/bowandarrow.kf"))
                && mResourceSystem->getVFS()->exists(VFS::Path::NormalizedView("animations/brutal_npc_bow/idlebow.kf")))
            {
                loadArrowMount(true);
                if (mArrowMount)
                {
                    loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_npc_bow.nif"), smodel);
                    if (mNpc->mRace == ESM::RefId::stringRefId("orc"))
                        loadAdditionalAnimations(VFS::Path::NormalizedView("meshes/brutal_npc_bow_orc.nif"), smodel);
                }
            }
            // The NPC animation selector is independent of AI tactics.
            if (Settings::game().mBrutalEnabled)
            {
                mNpcPairedModel = smodel;
                updateNpcPairedFamily();
                refreshWeaponPreloads();
            }
        }
        else if (!isWerewolf && mPtr == MWMechanics::getPlayer() && mViewMode == VM_Normal
            && Settings::game().mUseAdditionalAnimSources && !Settings::game().mBrutalClassicNpcAnimations)
        {
            addSingleAnimSource(VFS::Path::NormalizedView("animations/brutal_npc/brutal_player_held.kf"), smodel);
            // This is the visible full-body rig. Body-sync-only sources would play
            // the text keys for the entire get-up without driving any bones.
            addSingleAnimSource(VFS::Path::NormalizedView("animations/brutal_npc/brutal_standup_front.kf"), smodel);
            addSingleAnimSource(VFS::Path::NormalizedView("animations/brutal_npc/brutal_standup_back.kf"), smodel);
        }

        mWeaponAnimationTime->updateStartTime();
    }

    void NpcAnimation::setWeaponPreloader(const std::shared_ptr<NpcWeaponPreloader>& preloader)
    {
        mWeaponPreloader = preloader;
        refreshWeaponPreloads();
    }

    void NpcAnimation::removeFromScene()
    {
        // Release requests, stop looping part sounds, and clean up live scene/cross-actor state
        // on the main thread before deferred destruction in UnrefQueue.
        stopPartSounds();
        mAmmunition.reset();
        mScabbard.reset();
        mHolsteredShield.reset();
        mKickPose = {};
        mCachedKickElevRad.store(0.1623f, std::memory_order_relaxed);
        {
            std::lock_guard<std::mutex> lock(mCachedKickMutex);
            mCachedKickBootWorld.reset();
        }
        {
            std::lock_guard<std::mutex> lock(mCachedClinchContactMutex);
            mCachedClinchContactId = 0;
            mCachedClinchContact.reset();
        }
        mWeaponPreloads.clear();
        mWeaponPreloader.reset();
        mDecapitationRenderPrewarm.reset();
        clearBrutalThrownDagger();
        restoreTransientPose();
        clearRagdollGarmentCoverage();
        mGarmentAudit.reset();
        resetBodyAwareness();
        resetPlayerShadow();
        WeaponActorAnimation::removeFromScene();
    }

    void NpcAnimation::refreshWeaponPreloads()
    {
        if (mNpcPairedModel.empty() || mWeaponPreloader.expired())
            return;
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        for (auto it = inventory.begin(MWWorld::ContainerStore::Type_Weapon); it != inventory.end(); ++it)
            preloadWeapon(*it);
    }

    void NpcAnimation::preloadWeapon(const MWWorld::ConstPtr& item)
    {
        // The equipped family is already bound. Family names are string
        // literals. No inventory or actor reference goes to the worker.
        const auto family = MWMechanics::NpcPairedCombat::family(item.get<ESM::Weapon>()->mBase->mData.mType);
        if (family.empty() || family == getNpcPairedFamily() || mWeaponPreloads.contains(family)
            || mPtr.getClass().getNpcStats(mPtr).isDead())
            return;
        if (auto preloader = mWeaponPreloader.lock())
            mWeaponPreloads.emplace(family, preloader->request(family, mBeastRace));
    }

    void NpcAnimation::itemAdded(const MWWorld::ConstPtr& item, int count)
    {
        ActorAnimation::itemAdded(item, count);
        if (!mNpcPairedModel.empty() && item.getType() == ESM::Weapon::sRecordId && count > 0)
            preloadWeapon(item);
    }

    void NpcAnimation::itemRemoved(const MWWorld::ConstPtr& item, int count)
    {
        ActorAnimation::itemRemoved(item, count);
        if (mWeaponPreloads.empty() || item.getType() != ESM::Weapon::sRecordId || item.getCellRef().getCount())
            return;
        const auto family = MWMechanics::NpcPairedCombat::family(item.get<ESM::Weapon>()->mBase->mData.mType);
        const auto request = mWeaponPreloads.find(family);
        if (request == mWeaponPreloads.end())
            return;
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        for (auto it = inventory.begin(MWWorld::ContainerStore::Type_Weapon); it != inventory.end(); ++it)
            if (MWMechanics::NpcPairedCombat::family(it->get<ESM::Weapon>()->mBase->mData.mType) == family)
                return;
        mWeaponPreloads.erase(request);
    }

    bool NpcAnimation::skipAdditionalAnimation(const VFS::Path::Normalized& kf) const
    {
        // The player loads this reaction explicitly on the full-body rig.
        // Do not bind a second, unused set of controllers on every NPC.
        if (kf.value() == "animations/brutal_npc/brutal_player_held.kf")
            return true;
        // Beast NPCs retain their native gait. The visible first-person body loads
        // the digitigrade versions separately from brutal_beast_body.
        // A wounded beast likewise keeps its stance and walk and fights with the wounded attacks.
        const std::string_view path = kf.value();
        if (mReAnimationSources && !mReAnimationSources->empty() && Settings::game().mBrutalEnabled
            && path.starts_with(sFirstPersonDir))
            return std::ranges::binary_search(*mReAnimationSources, path.substr(sFirstPersonDir.size()));
        if (path.starts_with("animations/brutal_paired/"))
            return !NpcAnimationClip::matchesPairedSkeleton(path, mBeastRace);
        if (!mBeastRace)
            return false;
        if (path.starts_with("animations/brutal_npc_bow/walk") || path.starts_with("animations/brutal_npc_bow/run"))
            return true;
        const bool dmBody = path.starts_with("animations/brutal_npc/") || path.starts_with("animations/brutal_npc_wounded/")
            || path.starts_with("animations/brutal_firstperson/");
        if (!dmBody)
            return false;
        const std::string_view stem = path.substr(path.find_last_of('/') + 1);
        for (std::string_view prefix : { "idle", "walk", "run", "sneak", "brutal_sprint", "brutal_idle", "brutal_turn" })
            if (stem.starts_with(prefix))
                return true;
        return false;
    }

    void NpcAnimation::resetBodyAwareness()
    {
        resetPlayerShadow();
        resetBodyEyeFollow();
        mBodyAwarenessHiddenForClinch = false;
        mSwimBodyLegsActive = false;
        mSwimBodyLegTime = 0.f;
        mSwimBodyEnterBlend = 0.f;
        mSwimBodyTrailBlend = 0.f;
        mSwimBodyHasPrevOrigin = false;
        if (mBodyAwarenessAnimation)
            mBodyAwarenessAnimation->removeFromScene();
        mBodyAwarenessAnimation = nullptr;
        if (mBodyAwarenessRoot)
            mInsert->removeChild(mBodyAwarenessRoot);
        mBodyAwarenessRoot = nullptr;
        mBodyGroundNormal = mBodyGroundUp = osg::Vec3f(0.f, 0.f, 1.f);
        mBodyGroundOffset = mBodyGroundLift = mBodyGroundBlend = 0.f;
        mBodyGroundAnchor = osg::Vec3f();
    }

    void NpcAnimation::updateBodyAwareness()
    {
        const bool enabled = !mBodyAwareness && mViewMode == VM_FirstPerson && !useFullBodyFirstPerson()
            && mNpcType != Type_Werewolf && Settings::game().mBrutalEnabled
            && Settings::game().mBrutalFirstPersonBody && mPtr == MWMechanics::getPlayer();
        if (!enabled)
        {
            resetBodyAwareness();
            return;
        }
        if (mBodyAwarenessAnimation)
            return;

        mBodyAwarenessRoot = new osg::MatrixTransform;
        mBodyAwarenessRoot->setName("First Person Body Awareness");
        // This torso-only model belongs to the primary first-person camera.
        mBodyAwarenessRoot->setNodeMask(Mask_FirstPerson);
        mBodyAwarenessRoot->addCullCallback(new FirstPersonBodyCullCallback(this, true));
        // Traversed before the arm rig, so the eye can read this frame's torso pose.
        mInsert->insertChild(0, mBodyAwarenessRoot);
        mBodyAwarenessAnimation = new NpcAnimation(mPtr, mBodyAwarenessRoot, mResourceSystem,
            true, VM_Normal, mFirstPersonFieldOfView, FirstPersonBody::Visible);
        mBodyAwarenessAnimation->enableHeadAnimation(false);
        mBodyAwarenessAnimation->setActive(2);
        if (MWMechanics::brutalDmFirstPerson() && mBodyAwarenessAnimation->hasAnimation("idle"))
        {
            // Sample a standing pose before mirroring the player's state. A body
            // created while already crouching cannot wait for a standing idle
            // to establish where its eye belongs.
            mBodyAwarenessRoot->setMatrix(bodyAwarenessMount(mBeastRace));
            auto& body = *mBodyAwarenessAnimation;
            body.play("idle", Animation::AnimPriority(0), BlendMask_All, false, 0.f, "start", "stop", 0.f, 0);
            body.runAnimation(0.f);
            osgUtil::UpdateVisitor update;
            update.setFrameStamp(new osg::FrameStamp);
            update.setNodeMaskOverride(~0u);
            mBodyAwarenessRoot->accept(update);
            if (body.getActiveGroup(BoneGroup_Torso) == "idle")
                if (const auto reference = bodyNeckLocal())
                {
                    mBodyEyeReference = *reference;
                    mBodyEyeReferenceValid = true;
                }
            body.stopAllAnimations();
        }
    }

    void NpcAnimation::resetPlayerShadow()
    {
        mPlayerShadowPose.reset();
        if (mPlayerShadowCullCallback)
        {
            if (mObjectRoot)
                mObjectRoot->removeCullCallback(mPlayerShadowCullCallback);
            mPlayerShadowCullCallback = nullptr;
        }
        if (mPlayerShadowAnimation)
            mPlayerShadowAnimation->removeFromScene();
        mPlayerShadowAnimation = nullptr;
        if (mPlayerShadowRoot)
            mInsert->removeChild(mPlayerShadowRoot);
        mPlayerShadowRoot = nullptr;
    }

    void NpcAnimation::updatePlayerShadow()
    {
        const auto& shadows = Settings::shadows();
        if (mBodyAwareness || mViewMode != VM_FirstPerson || mPtr != MWMechanics::getPlayer())
            return;
        if (!shadows.mEnableShadows || !shadows.mPlayerShadows)
        {
            resetPlayerShadow();
            return;
        }
        if (mPlayerShadowAnimation)
        {
            const bool viewmodelChanged = mPlayerShadowAnimation->mViewmodelSet != mViewmodelSet;
            mPlayerShadowAnimation->mViewmodelSet = mViewmodelSet;
            if (const auto grip = getLeftWeaponGrip();
                grip && (carriesLeftWeapon() || mViewmodelSet == BrutalViewmodel_Bow))
                mPlayerShadowAnimation->attachLeftWeaponMount(*grip);
            if (viewmodelChanged)
                mPlayerShadowAnimation->updateParts();
            return;
        }

        mPlayerShadowRoot = new osg::MatrixTransform;
        mPlayerShadowRoot->setName("First Person Player Shadow");
        mPlayerShadowRoot->setNodeMask(Mask_PlayerShadow);
        mInsert->addChild(mPlayerShadowRoot);
        mPlayerShadowAnimation = new NpcAnimation(mPtr, mPlayerShadowRoot, mResourceSystem, true, VM_Normal,
            mFirstPersonFieldOfView, FirstPersonBody::Shadow);
        mPlayerShadowAnimation->enableHeadAnimation(false);
        mPlayerShadowAnimation->setActive(2);
        mPlayerShadowAnimation->mViewmodelSet = mViewmodelSet;
        if (const auto grip = getLeftWeaponGrip(); grip && (carriesLeftWeapon() || mViewmodelSet == BrutalViewmodel_Bow))
            mPlayerShadowAnimation->attachLeftWeaponMount(*grip);
        mPlayerShadowAnimation->showWeapons(mShowWeapons);
        mPlayerShadowAnimation->showCarriedLeft(mShowCarriedLeft);
        if (mBodyAwarenessAnimation && MWMechanics::brutalDmFirstPerson())
        {
            auto pose = std::make_unique<PlayerShadowPose>();
            if (pose->bind(mBodyAwarenessAnimation->getNodeMap(), getNodeMap(), mPlayerShadowAnimation->getNodeMap()))
                mPlayerShadowPose = std::move(pose);
        }
        if (useFullBodyFirstPerson() && mObjectRoot)
        {
            mPlayerShadowCullCallback = new FirstPersonBodyCullCallback(this, false);
            mObjectRoot->addCullCallback(mPlayerShadowCullCallback);
        }
    }

    void NpcAnimation::applyPlayerShadowPose()
    {
        if (!mPlayerShadowPose || !mBodyAwarenessRoot || !mPlayerShadowRoot || !mPlayerShadowAnimation)
            return;
        mPlayerShadowRoot->setMatrix(mBodyAwarenessRoot->getMatrix());
        mPlayerShadowPose->apply(*mInsert, *this, *mPlayerShadowAnimation);
        if (auto* skeleton = mPlayerShadowAnimation->getSkeleton())
            skeleton->bumpPoseVersion();
    }

    void NpcAnimation::alignBodyAwareness(float duration)
    {
        const osg::Matrixd mount
            = bodyAwarenessMount(mBeastRace && MWMechanics::brutalDmFirstPerson(), mDmBody.legsYawOffset);
        mBodyAwarenessRoot->setMatrix(mount);
        const auto paths = mInsert->getParentalNodePaths();
        if (paths.empty())
            return;
        const osg::Matrixd parentWorld = osg::computeLocalToWorld(paths.front());
        const osg::Vec3d origin = parentWorld.getTrans();
        float swimSpeed = 0.f;
        if (mSwimBodyHasPrevOrigin && duration > 1e-4f)
        {
            const osg::Vec3d delta = origin - mSwimBodyPrevOrigin;
            if (delta.length() < 100.0)
            {
                const double horizSpeed = std::hypot(delta.x(), delta.y()) / duration;
                const double vertSpeed = std::abs(delta.z()) / duration;
                swimSpeed = static_cast<float>(std::hypot(horizSpeed, std::max(0.0, vertSpeed - 15.0)));
            }
        }
        mSwimBodyPrevOrigin = origin;
        mSwimBodyHasPrevOrigin = true;

        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        // Headroom can retain the camera's low blend after the authored slide has
        // ended. Never carry its ground tilt into an unrelated crouch/idle pose.
        const bool slidePose = !stats.isDead() && stats.mBrutalSlideLow && stats.mBrutalSlidePhase != 0;
        float blend = slidePose ? std::clamp(stats.mBrutalSlideBlend, 0.f, 1.f) : 0.f;
        // Match the authored body's leading smoothstep, including its zero-velocity
        // endpoints. Camera lowering has its own linear blend and stays independent.
        blend = blend * blend * (3.f - 2.f * blend);
        mBodyGroundBlend = 1.f - (1.f - blend) * (1.f - blend) * (1.f - blend);
        if (mBodyGroundBlend == 0.f)
        {
            mBodyGroundNormal = mBodyGroundUp = osg::Vec3f(0.f, 0.f, 1.f);
            mBodyGroundOffset = mBodyGroundLift = 0.f;
            mBodyGroundAnchor = osg::Vec3f(origin);

            // Smoothly step the visible body slightly back on water entry so looking
            // down around the eye-centered swim pivot clears the chest and reveals the
            // dangling legs; as swim speed rises, smoothly trail the legs behind the
            // player and glide them back vertically underneath on stop.
            const float enterTarget = mSwimBodyLegsActive ? 1.f : 0.f;
            const float enterAlpha = duration > 0.f ? 1.f - std::exp(-duration / 0.22f) : 1.f;
            mSwimBodyEnterBlend += (enterTarget - mSwimBodyEnterBlend) * enterAlpha;
            if (mSwimBodyEnterBlend < 1e-4f)
                mSwimBodyEnterBlend = 0.f;

            const float targetTrail = mSwimBodyLegsActive
                ? std::clamp((swimSpeed - 18.f) / 90.f, 0.f, 1.f)
                : 0.f;
            const float tau = !mSwimBodyLegsActive ? 0.18f
                : (targetTrail > mSwimBodyTrailBlend ? 0.24f : 0.34f);
            const float alpha = duration > 0.f ? 1.f - std::exp(-duration / tau) : 1.f;
            mSwimBodyTrailBlend += (targetTrail - mSwimBodyTrailBlend) * alpha;
            if (mSwimBodyTrailBlend < 1e-4f)
                mSwimBodyTrailBlend = 0.f;

            if (mSwimBodyEnterBlend > 0.f || mSwimBodyTrailBlend > 0.f)
            {
                const float e = mSwimBodyEnterBlend * mSwimBodyEnterBlend * (3.f - 2.f * mSwimBodyEnterBlend);
                const float w = mSwimBodyTrailBlend * mSwimBodyTrailBlend * (3.f - 2.f * mSwimBodyTrailBlend);
                const double idleRetreat = mBeastRace ? 2.0 : 4.0;
                const osg::Vec3d pivot(0., -4., 104.);
                const double pitchBack = -osg::DegreesToRadians(76.0) * w;
                const osg::Vec3d shift(0., -idleRetreat * e - 14.0 * w, -6.0 * w);
                const osg::Matrixd swimMatrix = osg::Matrixd::translate(-pivot)
                    * osg::Matrixd::rotate(pitchBack, osg::X_AXIS)
                    * osg::Matrixd::translate(pivot + shift);
                mBodyAwarenessRoot->setMatrix(swimMatrix * mount);
            }
            return;
        }
        mSwimBodyEnterBlend = 0.f;
        mSwimBodyTrailBlend = 0.f;

        const float response = 1.f - std::exp(-std::max(duration, 0.f) / .055f);
        std::optional<osg::Vec3d> footSupport, middleSupport;
        const osg::Vec3f support = stats.mBrutalSlideGroundNormal;
        const bool groundedLow = stats.mBrutalSlideLow && support.length2() > .9f && support.z() > .65f;
        const auto* rays = MWBase::Environment::get().getWorld()->getRayCasting();
        MWPhysics::RayCastingResult center{};
        if (groundedLow)
            center = rays->castRay(osg::Vec3f(origin + osg::Vec3d(0., 0., 16.)),
                osg::Vec3f(origin - osg::Vec3d(0., 0., 48.)), MWPhysics::Layers::WORLD
                    | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR);
        bool supportedLow = groundedLow && center.mHit && center.mHitNormal.z() > .694f;
        if (supportedLow && support * center.mHitNormal > .999f)
        {
            const osg::Vec3d contact(stats.mBrutalSlideGroundPoint);
            const double hullPlaneZ = contact.z()
                - (support.x() * (origin.x() - contact.x()) + support.y() * (origin.y() - contact.y())) / support.z();
            // A parallel lower floor is a step/drop, not a continuation of the
            // accepted support. Do not move the visual body onto it prematurely.
            supportedLow = std::abs(center.mHitPos.z() - hullPlaneZ) < 2.;
        }
        if (supportedLow)
        {
            osg::Vec3f normal = center.mHitNormal;
            normal.normalize();
            // The hull's rear edge can still touch the old plane after its center
            // crosses a join. Accepted hull support proves grounding; the short
            // center ray supplies the VISUAL plane, never a movement correction.
            // Recompute the relative offset exactly: filtering it independently
            // of the moving hull would bury/raise the world-space body anchor.
            const double planeZ = center.mHitPos.z();
            mBodyGroundOffset = std::clamp(static_cast<float>(planeZ + 1. - origin.z()), -48.f, 48.f);

            // The extended foot reaches a slope/flat join before the hull. Fit a
            // secant along the visible leg's reach, retaining the cross-slope grade.
            // These short read-only rays use the physics scheduler's lock; actors
            // are excluded and no movement state is read or changed here.
            osg::Vec3d reach;
            for (const auto bone : { "Bip01 L Foot", "Bip01 R Foot" })
                if (const auto foot = mBodyAwarenessAnimation->getBoneWorldMatrix(bone))
                {
                    osg::Vec3d distance = osg::Vec3d(foot->getTrans()) - origin;
                    distance.z() = 0.;
                    if (distance.length2() > reach.length2())
                        reach = distance;
                }
            if (reach.length2() > 20. * 20.)
            {
                reach *= std::min(reach.length() + 12., 140.) / reach.length(); // Include the toe beyond the ankle.
                const osg::Vec3d grade(normal.x() / normal.z(), normal.y() / normal.z(), 0.);
                const auto floorAt = [&](double fraction) {
                    const osg::Vec3d xy = origin + reach * fraction;
                    const double z = planeZ - grade * reach * fraction;
                    return rays->castRay(osg::Vec3f(xy.x(), xy.y(), z + 48.),
                        osg::Vec3f(xy.x(), xy.y(), z - 48.), MWPhysics::Layers::WORLD
                            | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR);
                };
                const auto foot = floorAt(1.);
                if (foot.mHit && foot.mHitNormal.z() > .694f)
                {
                    const double difference = foot.mHitPos.z() - (planeZ - grade * reach);
                    if (std::abs(difference) < .5)
                        footSupport = osg::Vec3d(foot.mHitPos);
                    else
                    {
                        const osg::Vec3d otherGrade(foot.mHitNormal.x() / foot.mHitNormal.z(),
                            foot.mHitNormal.y() / foot.mHitNormal.z(), 0.);
                        const double denominator = (grade - otherGrade) * reach;
                        const double join = std::abs(denominator) > .01
                            ? (planeZ - foot.mHitPos.z() - otherGrade * reach) / denominator : -1.;
                        // Parallel surfaces at different heights are a step/drop,
                        // not a ramp. A real join must lie between the supports,
                        // with a walkable midpoint on one of the measured planes.
                        if (join >= 0. && join <= 1.)
                        {
                            const auto middle = floorAt(.5);
                            const double centerPlane = planeZ - grade * reach * .5;
                            const double footPlane = foot.mHitPos.z() + otherGrade * reach * .5;
                            if (middle.mHit && middle.mHitNormal.z() > .694f
                                && std::min(std::abs(middle.mHitPos.z() - centerPlane),
                                       std::abs(middle.mHitPos.z() - footPlane)) < 2.)
                            {
                                const osg::Vec3d secant = grade - reach * (difference / reach.length2());
                                osg::Vec3f target(secant.x(), secant.y(), 1.f);
                                target.normalize();
                                if (target.z() > .694f)
                                {
                                    normal = target;
                                    footSupport = osg::Vec3d(foot.mHitPos);
                                    middleSupport = osg::Vec3d(middle.mHitPos);
                                }
                            }
                        }
                    }
                }
            }
            mBodyGroundNormal += (normal - mBodyGroundNormal) * response;
            mBodyGroundNormal.normalize();
            for (int sampleIndex = 0; sampleIndex < 2; ++sampleIndex)
            {
                const auto& sample = sampleIndex == 0 ? footSupport : middleSupport;
                if (!sample || mBodyGroundBlend <= .999f)
                    continue;
                // Bound filter lag at a concave join. At most six units of visual
                // lift remain; larger clearance needs advance the secant tilt.
                // Bound excess toe height too when descending off a convex crest.
                // The midpoint protects knees but may sit below a bridging body.
                osg::Vec3d span = *sample - origin;
                span.z() = 0.;
                osg::Vec3d grade(mBodyGroundNormal.x() / mBodyGroundNormal.z(),
                    mBodyGroundNormal.y() / mBodyGroundNormal.z(), 0.);
                const double deficit = sample->z() + 1.
                    - (origin.z() + mBodyGroundOffset - grade * span);
                const double bounded = sampleIndex == 0 ? std::clamp(deficit, -6., 6.) : std::min(deficit, 6.);
                if (deficit != bounded)
                {
                    grade -= span * ((deficit - bounded) / span.length2());
                    mBodyGroundNormal = osg::Vec3f(grade.x(), grade.y(), 1.f);
                    mBodyGroundNormal.normalize();
                }
            }
        }
        // When support is missing, keep only the relative tilt and offset. OUT
        // still follows fresh support; an airborne body never follows an old plane.
        osg::Quat tilt;
        tilt.makeRotate(osg::Vec3f(0.f, 0.f, 1.f), mBodyGroundNormal);
        osg::Quat rotation;
        rotation.slerp(mBodyGroundBlend, osg::Quat(), tilt);
        mBodyGroundUp = rotation * osg::Vec3f(0.f, 0.f, 1.f);
        float lift = 0.f;
        for (const auto& sample : { footSupport, middleSupport })
        {
            if (!sample || mBodyGroundBlend <= .999f)
                continue;
            osg::Vec3d reach = *sample - origin;
            reach.z() = 0.;
            const osg::Vec3d grade(mBodyGroundUp.x() / mBodyGroundUp.z(), mBodyGroundUp.y() / mBodyGroundUp.z(), 0.);
            lift = std::max(lift, std::clamp(static_cast<float>(sample->z() + 1.
                - (origin.z() + mBodyGroundOffset * mBodyGroundBlend - grade * reach)), 0.f, 6.f));
        }
        if (supportedLow)
            mBodyGroundLift = lift > mBodyGroundLift ? lift : mBodyGroundLift + (lift - mBodyGroundLift) * response;
        const osg::Vec3d anchor = origin
            + osg::Vec3d(0., 0., (mBodyGroundOffset + mBodyGroundLift) * mBodyGroundBlend);
        mBodyGroundAnchor = osg::Vec3f(anchor);
        const osg::Matrixd delta = osg::Matrixd::translate(-origin) * osg::Matrixd::rotate(rotation)
            * osg::Matrixd::translate(anchor);
        osg::Matrixd inverse;
        if (inverse.invert(parentWorld))
            // Conjugate the WORLD rotation through actor yaw/race scale. Rotating
            // in local space before nonuniform scale would distort the pose and
            // fail to make its plane parallel when the player looks sideways.
            mBodyAwarenessRoot->setMatrix(mount * parentWorld * delta * inverse);
    }

    void NpcAnimation::updateBodyAwarenessClinchVisibility()
    {
        mBodyAwarenessHiddenForClinch = false;
        if (!mBodyAwarenessRoot || mBodyAwareness || mViewMode != VM_FirstPerson || mPtr.isEmpty())
            return;
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        // DM supplies an independent first-person arms/camera performance, not
        // a matching full-body versus clip. Keep this secondary body out of the
        // view until the normal pose transition has finished. Cull-only gating
        // preserves all visibility masks and continues updating the hidden pose.
        mBodyAwarenessHiddenForClinch = stats.mBrutalClinchActive || stats.mBrutalClinchBlendOut > 0.f;
    }

    bool NpcAnimation::usePrimaryCrouchTransitions() const
    {
        return !mBodyAwareness && mViewMode == VM_FirstPerson && !useFullBodyFirstPerson()
            && mPtr == MWMechanics::getPlayer() && MWMechanics::brutalDmFirstPerson();
    }

    bool NpcAnimation::consumeSkipHeldGripBlend()
    {
        if (!mHeldGripPocketStowed)
            return false;
        if (isPlaying("brutal_grab_solo") || isPlaying("brutal_grab_dual") || isPlaying("brutal_grab_weapon")
            || isPlaying("brutal_throw_solo") || isPlaying("brutal_throw_dual") || isPlaying("brutal_throw_weapon"))
            return false;
        mHeldGripPocketStowed = false;
        return true;
    }

    bool NpcAnimation::useBodyCrouchTransitions() const
    {
        return mBodyAwareness && mPtr == MWMechanics::getPlayer() && MWMechanics::brutalDmFirstPerson()
            && MWBase::Environment::get().getWorld()->isFirstPerson();
    }

    std::string NpcAnimation::bodyAwarenessGroup(
        const NpcAnimation& body, const std::string& group, bool sneaking, bool sprinting) const
    {
        // A first-person replacement may provide an extended weapon stance (for
        // example ReAnimation's 1s dagger gait) without a third-person equivalent.
        // Resolve its native body fallback independently of the arm rig, otherwise
        // the mirror removes the old state and leaves the last leg pose frozen.
        if (!body.hasAnimation(group))
        {
            for (std::string_view base : { "idleswim", "idlesneak", "idle", "jump", "turnleft", "turnright",
                     "walkforward", "walkback", "walkleft", "walkright", "runforward", "runback", "runleft",
                     "runright", "sneakforward", "sneakback", "sneakleft", "sneakright", "swimwalkforward",
                     "swimwalkback", "swimwalkleft", "swimwalkright", "swimrunforward", "swimrunback",
                     "swimrunleft", "swimrunright", "swimturnleft", "swimturnright", "brutal_sprint" })
            {
                if (!group.starts_with(base))
                    continue;
                const std::string_view suffix = std::string_view(group).substr(base.size());
                std::string_view nativeSuffix;
                if (suffix == "1s" || suffix == "1b" || suffix == "1t" || suffix == "bow" || suffix == "crossbow")
                    nativeSuffix = "1h";
                else if (suffix == "2b")
                    nativeSuffix = "2c";
                else
                    break;
                const std::string native = std::string(base) + std::string(nativeSuffix);
                if (body.hasAnimation(native))
                    return bodyAwarenessGroup(body, native, sneaking, sprinting);
                if (body.hasAnimation(base))
                    return bodyAwarenessGroup(body, std::string(base), sneaking, sprinting);
                break;
            }
        }
        constexpr std::string_view sprintPrefix = "brutal_sprint";
        constexpr std::string_view runPrefix = "runforward";
        const bool sprintGroup = group.starts_with(sprintPrefix);
        if (body.mBeastRace && (sprintGroup || (sprinting && group.starts_with(runPrefix))))
        {
            const std::string suffix = group.substr(sprintGroup ? sprintPrefix.size() : runPrefix.size());
            const std::string sprint = "brutal_sprint" + suffix;
            if (body.hasAnimation(sprint))
                return sprint;
            if (!suffix.empty() && body.hasAnimation("brutal_sprint1h"))
                return "brutal_sprint1h";
            const std::string run = "runforward" + suffix;
            return body.hasAnimation(run) ? run : "runforward";
        }
        // The paired arms reuse the matching sword clock. The visible body has
        // no arms or weapon, so it can use the same imported lower-body motion.
        if (hasPairedViewmodel())
        {
            if (group == "weapontwohand" || group == "blunttwohand")
                return "weapononehand";
            if (group.ends_with("2b") || group.ends_with("2c"))
            {
                const std::string mapped = group.substr(0, group.size() - 2) + "1h";
                if (body.hasAnimation(mapped))
                    return mapped;
            }
        }
        // The arms keep their own stance (stock spell, fist, bow or probe arms have no
        // imported crouch), but the visible legs and torso must crouch whenever the
        // player sneaks. The body has no arms, head or items, so the imported crouch
        // and sneak walk fit every stance; armed stances use the armed variant.
        if (!sneaking || group.starts_with("idleswim"))
            return group;
        if (group.starts_with("idlesneak"))
            return body.hasAnimation(group) || !body.hasAnimation("idlesneak") ? group : "idlesneak";
        std::string base;
        std::string_view suffix;
        if (group.starts_with("idle"))
        {
            base = "idlesneak";
            suffix = std::string_view(group).substr(4);
        }
        else
        {
            for (std::string_view direction : { "sneakforward", "sneakback", "sneakleft", "sneakright" })
                if (group.starts_with(direction))
                {
                    base = direction;
                    suffix = std::string_view(group).substr(direction.size());
                    break;
                }
        }
        if (base.empty())
            return group;
        const bool armed = !suffix.empty() && suffix != "hh" && suffix != "spell";
        if (armed && body.hasAnimation(base + "1h"))
            return base + "1h";
        if (body.hasAnimation(base))
            return base;
        return group;
    }

    void NpcAnimation::resetBodyEyeFollow()
    {
        mBodyEyeReference = mBodyEyeHeld = mBodyEyeOutput = mBodyEyeBlendFrom = osg::Vec3f();
        mBodyEyeStandingTime = 0.f;
        mBodyEyeBlendTime = -1.f;
        mBodyEyeReferenceValid = false;
        mBodyEyeStandingSettled = false;
        mBodyEyePassive = true;
        mBodyEyeLive = false;
    }

    std::optional<osg::Vec3f> NpcAnimation::bodyNeckLocal() const
    {
        if (!mBodyAwarenessAnimation)
            return std::nullopt;
        const auto neck = mBodyAwarenessAnimation->getBoneWorldMatrix("Bip01 Neck");
        const auto paths = mInsert->getParentalNodePaths();
        if (!neck || paths.empty())
            return std::nullopt;
        return osg::Vec3f(neck->getTrans() * osg::Matrixf::inverse(osg::computeLocalToWorld(paths.front())));
    }

    osg::Vec3f NpcAnimation::liveBodyEyeOffset() const
    {
        // Called by the arm rig's neck controller during the update traversal. The body
        // rig is traversed first, so its neck is already in this frame's pose: the eye
        // and arms move with the torso in the same frame.
        if (!hasBodyEyeFollow())
            return osg::Vec3f();
        const float weight = std::clamp(mBodyEyeWeight, 0.f, 1.f);
        if (mBodyEyeLive)
            if (const auto local = bodyNeckLocal())
                return (*local - mBodyEyeReference) * weight;
        return mBodyEyeOutput * weight;
    }

    bool NpcAnimation::hasBodyEyeFollow() const
    {
        return mBodyAwarenessAnimation && mBodyEyeReferenceValid && mViewMode == VM_FirstPerson
            && !useFullBodyFirstPerson() && MWMechanics::brutalDmFirstPerson();
    }

    std::optional<osg::Vec3f> NpcAnimation::getBodyNeckPositionForAudit() const
    {
        if (!mBodyAwarenessAnimation)
            return std::nullopt;
        const auto neck = mBodyAwarenessAnimation->tryGetBoneWorldMatrixReadOnly("Bip01 Neck");
        if (!neck)
            return std::nullopt;
        return osg::Vec3f(neck->getTrans());
    }

    void NpcAnimation::updateBodyEyeFollow(float duration)
    {
        // Dark Messiah's eye is its body's eye attachment. The imported arm rig keeps a
        // fixed eye, so without this the view stays standing over a crouched torso and
        // floats over the visible body while it walks, runs or sprints.
        const auto neckLocal = bodyNeckLocal();
        if (!neckLocal)
            return;
        const osg::Vec3f local = *neckLocal;

        // Only stance and locomotion move the eye with the torso. Actions already carry
        // their authored eye motion in the arm rig's camera carrier, so the body's action
        // pose is held rather than added a second time. Crossbows use the vanilla arm rig
        // without a camera carrier, so let kicks follow the visible body's authored lean.
        const bool crossbowBodyKick = useStableCrossbowCamera();
        const auto isBodyEquipOrUnequip = [this](std::string_view group) {
            if (group.empty())
                return false;
            const float t = mBodyAwarenessAnimation->getCurrentTime(group);
            if (t < 0.f)
                return false;
            const float eqStart = mBodyAwarenessAnimation->getTextKeyTime(group, "equip start");
            const float eqStop = mBodyAwarenessAnimation->getTextKeyTime(group, "equip stop");
            if (eqStart >= 0.f && eqStop >= eqStart && t >= eqStart && t <= eqStop)
                return true;
            const float unStart = mBodyAwarenessAnimation->getTextKeyTime(group, "unequip start");
            const float unStop = mBodyAwarenessAnimation->getTextKeyTime(group, "unequip stop");
            return unStart >= 0.f && unStop >= unStart && t >= unStart && t <= unStop;
        };
        const auto passive = [crossbowBodyKick, &isBodyEquipOrUnequip](std::string_view group) {
            if (group.empty())
                return true;
            for (std::string_view prefix : { "idle", "brutal_idle", "walk", "run", "sneak", "brutal_sprint", "jump",
                     "turn", "brutal_turn", "swim" })
                if (group.starts_with(prefix))
                    return true;
            if (isBodyEquipOrUnequip(group))
                return true;
            if (crossbowBodyKick && group.starts_with("brutal_kick"))
                return true;
            return false;
        };
        const std::string_view lower = mBodyAwarenessAnimation->getActiveGroup(BoneGroup_LowerBody);
        const std::string_view torso = mBodyAwarenessAnimation->getActiveGroup(BoneGroup_Torso);
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const bool sliding = stats.mBrutalSlidePhase != 0 || stats.mBrutalSlideBlocked || stats.mBrutalSlideBlend > 0.f;
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        if (world->isSwimming(mPtr) && !world->isFlying(mPtr))
        {
            // Swimming has no matching upright DM body eye. Neither an armed run
            // fallback nor a native horizontal swim pose may pull the eye down.
            // Preserve the standing reference for the eventual return to land,
            // and ease any running/crouch eye offset smoothly to zero on entry.
            if (mBodyEyeLive || mBodyEyePassive || mBodyEyeHeld.length2() > 1e-6f)
            {
                mBodyEyeBlendFrom = mBodyEyeOutput;
                mBodyEyeHeld = osg::Vec3f();
                mBodyEyeBlendTime = mBodyEyeOutput.length2() > 1e-6f ? 0.f : -1.f;
                mBodyEyePassive = mBodyEyeLive = false;
            }
            mBodyEyeStandingTime = 0.f;
            mBodyEyeStandingSettled = false;
            if (mBodyEyeBlendTime >= 0.f)
            {
                mBodyEyeBlendTime += duration;
                float w = std::clamp(mBodyEyeBlendTime / .2f, 0.f, 1.f);
                w = w * w * (3.f - 2.f * w);
                mBodyEyeOutput = mBodyEyeBlendFrom * (1.f - w);
                if (mBodyEyeBlendTime >= .2f)
                {
                    mBodyEyeBlendTime = -1.f;
                    mBodyEyeOutput = osg::Vec3f();
                }
            }
            else
                mBodyEyeOutput = osg::Vec3f();
            return;
        }
        const bool isPassive = passive(lower) && passive(torso) && !sliding && !stats.isDead();

        // The reference is the settled standing pose of whatever the player holds, so
        // standing still keeps exactly the authored eye. A stance change must settle
        // for longer than any crouch blend before it may become the new reference.
        bool lowerIsStandingIdle = (lower.starts_with("idle") || lower.starts_with("brutal_idle"))
            && !lower.starts_with("idlesneak") && !lower.starts_with("idleswim");
        if (!lowerIsStandingIdle && isBodyEquipOrUnequip(lower))
        {
            lowerIsStandingIdle = true;
            for (const auto& [group, state] : mBodyAwarenessAnimation->mStates)
                if (state.blendMaskContains(BoneGroup_LowerBody) && group != lower
                    && (!(group.starts_with("idle") || group.starts_with("brutal_idle"))
                        || group.starts_with("idlesneak") || group.starts_with("idleswim")))
                {
                    lowerIsStandingIdle = false;
                    break;
                }
        }
        const bool standing = isPassive && lowerIsStandingIdle && !mDmBody.turningInPlace
            && std::abs(mDmBody.legsYawOffset) < 0.05f
            && !stats.getStance(MWMechanics::CreatureStats::Stance_Sneak)
            && MWBase::Environment::get().getWorld()->isOnGround(mPtr);
        mBodyEyeStandingTime = standing ? mBodyEyeStandingTime + duration : 0.f;
        if (!standing)
            mBodyEyeStandingSettled = false;
        if (mBodyEyeStandingSettled || mBodyEyeStandingTime > .6f)
        {
            if (!mBodyEyeReferenceValid || mBodyEyeStandingSettled)
            {
                mBodyEyeReference = local;
                mBodyEyeStandingSettled = true;
            }
            else
            {
                mBodyEyeReference += (local - mBodyEyeReference) * (1.f - std::exp(-duration / .3f));
                if ((local - mBodyEyeReference).length2() < 0.05f * 0.05f)
                    mBodyEyeStandingSettled = true;
            }
            mBodyEyeReferenceValid = true;
        }
        if (!mBodyEyeReferenceValid)
            return;

        if (isPassive)
            mBodyEyeHeld = local - mBodyEyeReference;
        if (isPassive != mBodyEyePassive)
        {
            // Entering or leaving an action: ease between the held and live torso.
            mBodyEyeBlendFrom = mBodyEyeOutput;
            mBodyEyeBlendTime = 0.f;
            mBodyEyePassive = isPassive;
        }
        osg::Vec3f target = mBodyEyeHeld;
        if (mBodyEyeBlendTime >= 0.f)
        {
            mBodyEyeBlendTime += duration;
            float w = std::clamp(mBodyEyeBlendTime / .2f, 0.f, 1.f);
            w = w * w * (3.f - 2.f * w);
            target = mBodyEyeBlendFrom + (target - mBodyEyeBlendFrom) * w;
            if (mBodyEyeBlendTime >= .2f)
                mBodyEyeBlendTime = -1.f;
        }
        mBodyEyeOutput = target;
        mBodyEyeLive = isPassive && mBodyEyeBlendTime < 0.f && !(standing && mBodyEyeStandingSettled);
    }

    void NpcAnimation::syncBodyAwareness(float duration)
    {
        updateBodyAwarenessClinchVisibility();
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        const bool levitating = mViewMode == VM_FirstPerson && !stats.isDead() && !stats.getKnockedDown()
            && !stats.mBrutalClinchActive
            && stats.getMagicEffects().getOrDefault(ESM::MagicEffect::Levitate).getMagnitude() > 0.f
            && world->isFlying(mPtr);
        if (levitating != mLevitationLegsActive)
        {
            mLevitationLegsActive = levitating;
            mLevitationLegTime = 0.f;
        }
        mLevitationLegTime += std::max(0.f, duration);
        if (levitating)
            mLevitationSwayTime += std::max(0.f, duration);
        const bool swimming = MWMechanics::brutalDmFirstPerson() && mViewMode == VM_FirstPerson
            && !stats.isDead() && !stats.getKnockedDown() && !stats.mBrutalClinchActive
            && world->isSwimming(mPtr) && !world->isFlying(mPtr);
        if (swimming != mSwimBodyLegsActive)
        {
            mSwimBodyLegsActive = swimming;
            if (swimming)
                mSwimBodyLegTime = 0.f;
        }
        if (mBodyAwarenessAnimation)
        {
            alignBodyAwareness(duration);
            if (mSwimBodyLegsActive)
                mSwimBodyLegTime += std::max(0.f, duration) * (1.f + 0.35f * mSwimBodyTrailBlend);
            syncFirstPersonBodyPose(*mBodyAwarenessAnimation, duration);
            updateBodyEyeFollow(duration);
        }
        // A bound caster gets this frame's bones after the update traversal.
        // Keep clip playback only for views without a compatible pair of rigs.
        if (mPlayerShadowPose)
            mPlayerShadowAnimation->setAlpha(mActorFade, mAlpha);
        else if (mPlayerShadowAnimation)
        {
            if (mBodyAwarenessRoot)
            {
                auto mount = (mSwimBodyEnterBlend > 0.f || mSwimBodyTrailBlend > 0.f)
                    ? bodyAwarenessMount(false)
                    : mBodyAwarenessRoot->getMatrix();
                if (mSwimBodyEnterBlend <= 0.f && mSwimBodyTrailBlend <= 0.f
                    && mBeastRace && MWMechanics::brutalDmFirstPerson())
                    mount.preMultTranslate(-beastBodyOffset(mDmBody.legsYawOffset));
                mPlayerShadowRoot->setMatrix(mount);
            }
            mPlayerShadowAnimation->setPitchFactor(mPitchFactor);
            syncFirstPersonBodyPose(*mPlayerShadowAnimation, duration);
        }
    }

    namespace
    {
        float wrapAnglePi(float angle)
        {
            angle = std::fmod(angle + osg::PIf, 2.f * osg::PIf);
            if (angle < 0.f)
                angle += 2.f * osg::PIf;
            return angle - osg::PIf;
        }

        std::string resolveDmLocomotionGroup(const NpcAnimation& body, int gait, int sector, bool armed)
        {
            static constexpr std::array<std::string_view, 8> dirs = {
                "forward", "forwardleft", "left", "backleft", "back", "backright", "right", "forwardright"
            };
            const int s = sector & 7;
            const auto tryClip = [&](const std::string& base) -> std::string {
                if (armed && body.hasAnimation(base + "1h"))
                    return base + "1h";
                if (body.hasAnimation(base))
                    return base;
                return {};
            };
            if (gait == 2) // Sprint (N, NW, NE; other sectors fall back to Run)
            {
                std::string sprintBase;
                if (s == 0)
                    sprintBase = "brutal_sprint";
                else if (s == 1)
                    sprintBase = "brutal_sprintforwardleft";
                else if (s == 7)
                    sprintBase = "brutal_sprintforwardright";
                if (!sprintBase.empty())
                {
                    if (auto found = tryClip(sprintBase); !found.empty())
                        return found;
                }
                gait = 1;
            }
            const std::string_view prefix = gait == 0 ? "walk" : (gait == 3 ? "sneak" : "run");
            if (auto found = tryClip(std::string(prefix) + std::string(dirs[s])); !found.empty())
                return found;
            // Graceful fallback for older asset packs without diagonal clips.
            const std::string_view fallbackDir = (s == 1 || s == 7) ? "forward"
                : (s == 3 || s == 5)                                ? "back"
                                                                    : dirs[s];
            return tryClip(std::string(prefix) + std::string(fallbackDir));
        }

        bool isBaseLocomotionOrIdleGroup(std::string_view group)
        {
            if (group.starts_with("idleswim") || group.starts_with("swim"))
                return false;
            for (std::string_view prefix : { "idle", "brutal_idle", "walk", "run", "sneak", "brutal_sprint", "turn",
                     "brutal_turn" })
                if (group.starts_with(prefix))
                    return true;
            return false;
        }
    }

    void NpcAnimation::syncFirstPersonBodyPose(NpcAnimation& body, float duration)
    {
        body.setAlpha(mActorFade, mAlpha);
        if (mDmBody.active)
        {
            // Keep legs at world feetYaw while the spine tracks the camera.
            // Matching upper yaw disables Animation::mSpineController.
            body.mLegsYawRadians = mDmBody.legsYawOffset;
            body.mUpperBodyYawRadians = mDmBody.legsYawOffset;
        }
        else
        {
            body.mLegsYawRadians = mLegsYawRadians;
            body.mUpperBodyYawRadians = mUpperBodyYawRadians;
        }
        body.mBodyPitchRadians = mBodyPitchRadians;

        bool reset = false;
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const bool kicking = isPlaying("brutal_kick") || isPlaying("brutal_kick1h") || isPlaying("brutal_kick1h_low");
        const bool sneaking = !kicking && MWMechanics::brutalDmFirstPerson()
            && stats.getStance(MWMechanics::CreatureStats::Stance_Sneak)
            && !world->isSwimming(mPtr) && !world->isFlying(mPtr);
        const bool sprinting = MWMechanics::brutalDmFirstPerson()
            && stats.mBrutalGait == MWPhysics::PlayerKinetics::Gait_Sprint;
        std::string levitationGroup;
        if (mLevitationLegsActive)
        {
            const bool armed = stats.getDrawState() == MWMechanics::DrawState::Weapon;
            levitationGroup = armed && body.hasAnimation("jump1h") ? "jump1h" : "jump";
            if (!body.hasAnimation(levitationGroup))
                levitationGroup.clear();
        }
        std::string swimBodyGroup;
        bool beastSwimPose = false;
        if (!body.mShadowOnly && mSwimBodyLegsActive)
        {
            if (!body.mBeastRace && body.hasAnimation("idleswim"))
                swimBodyGroup = "idleswim";
            else if (body.mBeastRace)
            {
                const bool armed = stats.getDrawState() == MWMechanics::DrawState::Weapon;
                swimBodyGroup = armed && body.hasAnimation("jump1h") ? "jump1h" : "jump";
                if (body.hasAnimation(swimBodyGroup))
                    beastSwimPose = true;
                else
                    swimBodyGroup.clear();
            }
        }
        std::string dmGroup;
        const bool dmLowerOverride = !levitationGroup.empty() || !swimBodyGroup.empty() || kicking
            || !mDmInput.mGrounded || stats.mBrutalSlidePhase != 0 || stats.mBrutalSlideBlocked
            || stats.mBrutalSlideBlend > 0.f || stats.mBrutalClinchActive || stats.mBrutalClinchBlendOut > 0.f
            || stats.isDead() || stats.getKnockedDown()
            || isPlaying("brutal_backstab_in") || isPlaying("brutal_backstab_idle")
            || isPlaying("brutal_backstab_out") || isPlaying("brutal_backstab_cancel")
            || isPlaying("brutal_impale_sword") || isPlaying("brutal_dagger_throw")
            || isPlayingGroundFinisher();
        std::string impaleKickGroup;
        float impaleKickElapsed = 0.f;
        if (isPlaying("brutal_impale_sword"))
        {
            const float curTime = getCurrentTime("brutal_impale_sword");
            if (body.hasAnimation("brutal_impale_kick"))
            {
                const float holdStart = getTextKeyTime("brutal_impale_sword: hold start");
                const float kickHit = getTextKeyTime("brutal_impale_sword: kick hit");
                const float bodyHit = body.getTextKeyTime("brutal_impale_kick: hit");
                const float bodyStart = body.getStartTime("brutal_impale_kick");
                if (kickHit >= 0.f && bodyHit > bodyStart && bodyStart >= 0.f)
                {
                    const float elapsed = (bodyHit - bodyStart) - (kickHit - curTime);
                    if (elapsed >= 0.f)
                    {
                        impaleKickGroup = "brutal_impale_kick";
                        impaleKickElapsed = elapsed;
                    }
                }
                else if (holdStart >= 0.f && curTime >= holdStart)
                {
                    impaleKickGroup = "brutal_impale_kick";
                    impaleKickElapsed = curTime - holdStart;
                }
            }
            else
            {
                const float kickStart = getTextKeyTime("brutal_impale_sword: kick start");
                if (kickStart >= 0.f && curTime >= kickStart)
                {
                    if (body.hasAnimation("brutal_kick1h"))
                        impaleKickGroup = "brutal_kick1h";
                    else if (body.hasAnimation("brutal_kick"))
                        impaleKickGroup = "brutal_kick";
                    impaleKickElapsed = curTime - kickStart;
                }
            }
            if (!impaleKickGroup.empty())
            {
                const float k0 = body.getStartTime(impaleKickGroup);
                const float k1 = body.getTextKeyTime(impaleKickGroup + ": stop");
                if (k0 >= 0.f && k1 > k0 && impaleKickElapsed > (k1 - k0))
                    impaleKickGroup.clear();
            }
        }
        if (mDmBody.active && body.mNpcType != Type_Werewolf && !dmLowerOverride)
        {
            const bool armed = stats.getDrawState() == MWMechanics::DrawState::Weapon;
            if (mDmBody.moving)
                dmGroup = resolveDmLocomotionGroup(body, mDmBody.lastGait, mDmBody.lastSector, armed);
            else if (mDmBody.turningInPlace)
            {
                const std::string turnClip = mDmBody.turnRight ? "brutal_turnright" : "brutal_turnleft";
                if (body.hasAnimation(turnClip))
                    dmGroup = turnClip;
            }
            if (dmGroup.empty())
            {
                if (sneaking)
                    dmGroup = (armed && body.hasAnimation("idlesneak1h")) ? "idlesneak1h"
                                                                         : (body.hasAnimation("idlesneak") ? "idlesneak" : "");
                else
                {
                    const char* idleClip = "brutal_idle_leftfoot";
                    switch (mDmBody.idleFoot)
                    {
                        case DmIdleFoot::RightFoot:
                            idleClip = "brutal_idle_rightfoot";
                            break;
                        case DmIdleFoot::Middle:
                            idleClip = "brutal_idle_middle";
                            break;
                        case DmIdleFoot::MiddleToLeft:
                            idleClip = "brutal_idle_middle_to_leftfoot";
                            break;
                        case DmIdleFoot::LeftFoot:
                        default:
                            idleClip = "brutal_idle_leftfoot";
                            break;
                    }
                    if (body.hasAnimation(idleClip))
                        dmGroup = idleClip;
                    else if (body.hasAnimation("brutal_idle_leftfoot"))
                        dmGroup = "brutal_idle_leftfoot";
                }
            }
            if (!body.mShadowOnly)
                mDmBody.chosenGroup = dmGroup;
        }
        else if (!body.mShadowOnly)
            mDmBody.chosenGroup.clear();

        std::vector<std::pair<std::string, const AnimState*>> sources;
        std::set<std::string, std::less<>> wanted;
        if (!levitationGroup.empty())
            wanted.insert(levitationGroup);
        if (!swimBodyGroup.empty())
            wanted.insert(swimBodyGroup);
        if (!impaleKickGroup.empty())
            wanted.insert(impaleKickGroup);
        if (!dmGroup.empty())
            wanted.insert(dmGroup);
        for (const auto& [group, source] : mStates)
        {
            if (!dmGroup.empty() && isBaseLocomotionOrIdleGroup(group))
                continue; // Driven directly by Dark Messiah locomotion/turn/foot-stance state machine.
            if (!body.mShadowOnly && (group == "crossbow" || group == "bowandarrow" || group == "throwweapon"))
                continue; // Keep visible legs/crouch/locomotion stance instead of overlaying vanilla 3rd-person ranged poses.
            const bool isEquipOrUnequip = source.mStartKey == "equip start" || source.mStartKey == "unequip start";
            if (!body.mShadowOnly && isEquipOrUnequip)
                continue; // Keep visible legs/torso planted instead of overlaying vanilla 3rd-person sheath/draw leg steps.
            if (mViewmodelSet == BrutalViewmodel_Spear && group == "weapononehand"
                && source.mStartKey.starts_with("faststrafe"))
                continue; // Keep the lateral step instead of overlaying forward thrust footwork.
            const bool spearStep = mViewmodelSet == BrutalViewmodel_Spear && group == "weapononehand"
                && (source.mStartKey.starts_with("fast") || source.mStartKey.starts_with("thrust "))
                && body.hasAnimation("brutal_spear_step");
            std::string target = spearStep ? "brutal_spear_step" : bodyAwarenessGroup(body, group, sneaking, sprinting);
            if (wanted.insert(target).second)
                sources.emplace_back(std::move(target), &source);
        }
        std::vector<std::string> obsolete;
        for (const auto& [group, state] : body.mStates)
            if (!wanted.contains(group))
                obsolete.push_back(group);
        for (const std::string& group : obsolete)
        {
            body.mStates.erase(group);
            reset = true;
        }
        // A play() call normally rewires controllers immediately. Mirroring idle
        // and movement in the same frame must not expose an intermediate idle to
        // blend-rule history: only the final priority winners become visible.
        body.mDeferActiveGroupReset = true;
        try
        {
            for (const auto& [group, sourceState] : sources)
            {
                const AnimState& source = *sourceState;
                if (!body.hasAnimation(group))
                    continue;
                int targetMask = source.mBlendMask;
                if (body.mShadowOnly && !dmGroup.empty()
                    && (source.mStartKey == "equip start" || source.mStartKey == "unequip start"))
                    targetMask &= ~BlendMask_LowerBody;
                if (targetMask == 0)
                    continue;
                auto found = body.mStates.find(group);
                if (found == body.mStates.end() || found->second.mStartKey != source.mStartKey
                    || found->second.mStopKey != source.mStopKey)
                {
                    const auto previousSize = body.mStates.size();
                    // Secondary visuals must never send animationEnded events for the player.
                    // play() removes equal-priority states with notifications; remove those
                    // locally before invoking it, and leave the real controller authoritative.
                    for (auto it = body.mStates.begin(); it != body.mStates.end();)
                        if (it->first == group || it->second.mPriority == source.mPriority)
                            it = body.mStates.erase(it);
                        else
                            ++it;
                    // First-person attacks may have no matching start key on the body or shadow.
                    // A failed play would rebind all controllers every frame. Keep normal playback
                    // after removals and for "loop start", which can fall back to "start".
                    if (body.mStates.size() == previousSize && source.mStartKey != "loop start"
                        && !body.findTextKeyTime(group + ": " + source.mStartKey))
                        continue;
                    body.play(group, source.mPriority, targetMask, false, 0.f,
                        source.mStartKey, source.mStopKey, 0.f, 0, false);
                    found = body.mStates.find(group);
                    if (found == body.mStates.end())
                        continue;
                }
                AnimState& target = found->second;
                if (!(target.mPriority == source.mPriority) || target.mBlendMask != targetMask)
                {
                    target.mPriority = source.mPriority;
                    target.mBlendMask = targetMask;
                    reset = true;
                }
                // Body and arms use different rigs and clip lengths. Map each marker segment of the
                // controller (lead-in, loop, lead-out) onto the same segment of the body clip. Loop
                // markers come from the clips' text keys: the body never plays, so it never reaches
                // its own loop stop at run time.
                const auto [sourceLoopStart, sourceLoopStop] = getLoopRange(source);
                const auto [targetLoopStart, targetLoopStop] = body.getLoopRange(target);
                const auto mapSegment = [](float time, float from0, float from1, float to0, float to1) {
                    return from1 > from0 ? to0 + std::clamp((time - from0) / (from1 - from0), 0.f, 1.f) * (to1 - to0)
                                         : to1;
                };
                const float time = source.getTime();
                if (time < sourceLoopStart)
                    target.setTime(mapSegment(time, source.mStartTime, sourceLoopStart, target.mStartTime, targetLoopStart));
                else if (time <= sourceLoopStop)
                {
                    // A controller loop of another length (stock arms over imported legs) must not
                    // stretch the body cycle: the body loop then keeps its own authored rate.
                    const float targetLoopLength = targetLoopStop - targetLoopStart;
                    const float current = target.getTime();
                    if (targetLoopLength > 0.f && std::abs((sourceLoopStop - sourceLoopStart) - targetLoopLength) > 0.001f
                        && current >= targetLoopStart && current <= targetLoopStop)
                    {
                        float next = current + std::max(duration, 0.f);
                        if (next > targetLoopStop)
                            next = targetLoopStart + std::fmod(next - targetLoopStart, targetLoopLength);
                        target.setTime(next);
                    }
                    else
                        target.setTime(mapSegment(time, sourceLoopStart, sourceLoopStop, targetLoopStart, targetLoopStop));
                }
                else
                    target.setTime(mapSegment(time, sourceLoopStop, source.mStopTime, targetLoopStop, target.mStopTime));
                target.mSpeedMult = 0.f;
                target.mLoopCount = 0;
                target.mPlaying = false;
                target.mAutoDisable = false;
            }
            if (!dmGroup.empty() && body.hasAnimation(dmGroup))
            {
                AnimPriority priority(mDmBody.moving || mDmBody.turningInPlace
                    ? static_cast<int>(MWMechanics::Priority_Movement)
                    : static_cast<int>(MWMechanics::Priority_Default));
                if (!mDmBody.moving && !mDmBody.turningInPlace && sneaking)
                    priority[BoneGroup_LowerBody] = MWMechanics::Priority_SneakIdleLowerBody;
                auto found = body.mStates.find(dmGroup);
                if (found == body.mStates.end() || found->second.mStartKey != "start"
                    || found->second.mStopKey != "stop")
                {
                    for (auto it = body.mStates.begin(); it != body.mStates.end();)
                        if (it->first == dmGroup || it->second.mPriority == priority)
                            it = body.mStates.erase(it);
                        else
                            ++it;
                    body.play(dmGroup, priority, BlendMask_All, false, 0.f, "start", "stop", 0.f, 0, false);
                    found = body.mStates.find(dmGroup);
                }
                if (found != body.mStates.end())
                {
                    auto& pose = found->second;
                    if (!(pose.mPriority == priority) || pose.mBlendMask != BlendMask_All)
                    {
                        pose.mPriority = priority;
                        pose.mBlendMask = BlendMask_All;
                        reset = true;
                    }
                    const auto [loopStart, loopStop] = body.getLoopRange(pose);
                    const float loopLen = loopStop > loopStart ? (loopStop - loopStart) : (pose.mStopTime - pose.mStartTime);
                    const float baseStart = loopStop > loopStart ? loopStart : pose.mStartTime;
                    if (mDmBody.moving)
                        pose.setTime(baseStart + std::clamp(mDmBody.cycle, 0.f, 0.9999f) * std::max(loopLen, 0.f));
                    else if (mDmBody.turningInPlace && (dmGroup == "brutal_turnleft" || dmGroup == "brutal_turnright"))
                        pose.setTime(pose.mStartTime
                            + std::clamp(mDmBody.turnAnimCycle, 0.f, 1.f) * std::max(pose.mStopTime - pose.mStartTime, 0.f));
                    else if (!sneaking && mDmBody.idleFoot == DmIdleFoot::MiddleToLeft
                        && dmGroup == "brutal_idle_middle_to_leftfoot")
                        pose.setTime(std::clamp(pose.mStartTime + mDmBody.middleToLeftTime, pose.mStartTime, pose.mStopTime));
                    else
                        pose.setTime(loopLen > 0.f ? baseStart + std::fmod(std::max(0.f, mDmBody.idleLoopTime), loopLen)
                                                   : pose.mStartTime);
                    pose.mSpeedMult = 0.f;
                    pose.mLoopCount = 0;
                    pose.mPlaying = false;
                    pose.mAutoDisable = false;
                }
            }
            if (!levitationGroup.empty())
            {
                AnimPriority priority(-1);
                int lowerPriority = 0;
                for (const auto& [group, state] : body.mStates)
                    if (group != levitationGroup && state.blendMaskContains(BoneGroup_LowerBody))
                        lowerPriority = std::max(lowerPriority, state.mPriority[BoneGroup_LowerBody]);
                priority[BoneGroup_LowerBody] = lowerPriority < std::numeric_limits<int>::max()
                    ? lowerPriority + 1 : lowerPriority;
                auto found = body.mStates.find(levitationGroup);
                if (found == body.mStates.end() || found->second.mStartKey != "start"
                    || found->second.mStopKey != "stop")
                {
                    // A reused jump may still own only the landing segment.
                    // Replace it locally without notifying the real controller.
                    if (found != body.mStates.end())
                        body.mStates.erase(found);
                    body.play(levitationGroup, priority, BlendMask_LowerBody, false, 0.f, "start", "stop", 0.f, 0, false);
                    found = body.mStates.find(levitationGroup);
                }
                if (found != body.mStates.end())
                {
                    auto& pose = found->second;
                    if (!(pose.mPriority == priority) || pose.mBlendMask != BlendMask_LowerBody)
                    {
                        pose.mPriority = priority;
                        pose.mBlendMask = BlendMask_LowerBody;
                        reset = true;
                    }
                    const float loopStart = body.getLoopRange(pose).first;
                    // Play the authored takeoff once and hold its airborne pose.
                    // After expiry the real controller owns falling and landing.
                    pose.setTime(std::min(pose.mStartTime + mLevitationLegTime, loopStart));
                    pose.mSpeedMult = 0.f;
                    pose.mLoopCount = 0;
                    pose.mPlaying = false;
                    pose.mAutoDisable = false;
                }
            }
            if (!impaleKickGroup.empty())
            {
                int maxPriority = 0;
                for (const auto& [group, state] : body.mStates)
                    if (group != impaleKickGroup)
                        for (size_t i = 0; i < sNumBlendMasks; ++i)
                            maxPriority = std::max(maxPriority, state.mPriority[static_cast<BoneGroup>(i)]);
                const int kickPriority = maxPriority < std::numeric_limits<int>::max()
                    ? maxPriority + 1 : maxPriority;
                const AnimPriority priority(kickPriority);
                auto found = body.mStates.find(impaleKickGroup);
                if (found == body.mStates.end() || found->second.mStartKey != "start"
                    || found->second.mStopKey != "stop")
                {
                    if (found != body.mStates.end())
                        body.mStates.erase(found);
                    body.play(impaleKickGroup, priority, BlendMask_All, false, 0.f, "start", "stop", 0.f, 0, false);
                    found = body.mStates.find(impaleKickGroup);
                }
                if (found != body.mStates.end())
                {
                    auto& pose = found->second;
                    if (!(pose.mPriority == priority) || pose.mBlendMask != BlendMask_All)
                    {
                        pose.mPriority = priority;
                        pose.mBlendMask = BlendMask_All;
                        reset = true;
                    }
                    pose.setTime(std::clamp(pose.mStartTime + impaleKickElapsed, pose.mStartTime, pose.mStopTime));
                    pose.mSpeedMult = 0.f;
                    pose.mLoopCount = 0;
                    pose.mPlaying = false;
                    pose.mAutoDisable = false;
                }
            }
            if (!swimBodyGroup.empty())
            {
                int maxPriority = 0;
                for (const auto& [group, state] : body.mStates)
                    if (group != swimBodyGroup)
                        for (size_t i = 0; i < sNumBlendMasks; ++i)
                            maxPriority = std::max(maxPriority, state.mPriority[static_cast<BoneGroup>(i)]);
                const int swimPriority = maxPriority < std::numeric_limits<int>::max()
                    ? maxPriority + 1 : maxPriority;
                const AnimPriority priority(swimPriority);
                auto found = body.mStates.find(swimBodyGroup);
                if (found == body.mStates.end() || found->second.mStartKey != "start"
                    || found->second.mStopKey != "stop")
                {
                    if (found != body.mStates.end())
                        body.mStates.erase(found);
                    body.play(swimBodyGroup, priority, BlendMask_All, false, 0.f, "start", "stop", 0.f, 0, false);
                    found = body.mStates.find(swimBodyGroup);
                }
                if (found != body.mStates.end())
                {
                    auto& pose = found->second;
                    if (!(pose.mPriority == priority) || pose.mBlendMask != BlendMask_All)
                    {
                        pose.mPriority = priority;
                        pose.mBlendMask = BlendMask_All;
                        reset = true;
                    }
                    const auto [loopStart, loopStop] = body.getLoopRange(pose);
                    if (beastSwimPose)
                    {
                        // Adapt the upright levitation takeoff pose for digitigrade beast
                        // swimming; the thigh RotateControllers add the water-treading kick.
                        pose.setTime(std::min(pose.mStartTime + mSwimBodyLegTime, loopStart));
                    }
                    else
                    {
                        const float loopLen = loopStop - loopStart;
                        pose.setTime(loopLen > 0.f ? loopStart + std::fmod(mSwimBodyLegTime, loopLen) : pose.mStartTime);
                    }
                    pose.mSpeedMult = 0.f;
                    pose.mLoopCount = 0;
                    pose.mPlaying = false;
                    pose.mAutoDisable = false;
                }
            }
        }
        catch (...)
        {
            body.mDeferActiveGroupReset = false;
            throw;
        }
        body.mDeferActiveGroupReset = false;
        if (reset || body.mDeferredActiveGroupReset)
            body.resetActiveGroups();
        body.runAnimation(0.f); // Updates pose controllers only; no text-key listener or root motion consumer.
        {
            // KNA thighs and tail branch from Spine. Twist only the two
            // joints above them so the support foot stays in world space.
            const std::array<float, 3> spineWeights = { body.mBeastRace ? 0.f : 1.f, 2.f, 3.f };
            const float squeezeYaw = (!dmLowerOverride && stats.getDrawState() == MWMechanics::DrawState::Nothing
                && !isPlaying("idlestorm"))
                ? std::clamp(stats.mBrutalSqueezeYaw, -osg::DegreesToRadians(16.f), osg::DegreesToRadians(16.f))
                : 0.f;
            const float totalSpineYaw = (mDmBody.active ? -mDmBody.bodyYaw : 0.f) + squeezeYaw;
            const bool twistActive = std::abs(totalSpineYaw) > 0.001f;
            float weightSum = 0.f;
            if (twistActive)
                for (size_t i = 0; i < body.mBodyTwistControllers.size(); ++i)
                    if (body.mBodyTwistControllers[i])
                        weightSum += spineWeights[i];
            for (size_t i = 0; i < body.mBodyTwistControllers.size(); ++i)
                if (auto& controller = body.mBodyTwistControllers[i])
                {
                    const bool enabled = twistActive && spineWeights[i] > 0.f && weightSum > 0.f;
                    controller->setEnabled(enabled);
                    if (enabled)
                        controller->setRotate(
                            osg::Quat(totalSpineYaw * (spineWeights[i] / weightSum), osg::Vec3f(0.f, 0.f, 1.f)));
                }
        }
        float swayWeight = mLevitationLegsActive ? std::min(mLevitationLegTime / .4f, 1.f)
            : std::max(0.f, 1.f - mLevitationLegTime / .25f);
        swayWeight = swayWeight * swayWeight * (3.f - 2.f * swayWeight);
        const bool beastSwimSway = !body.mShadowOnly && body.mBeastRace && mSwimBodyEnterBlend > 0.f;
        const float swimWeight = beastSwimSway
            ? mSwimBodyEnterBlend * mSwimBodyEnterBlend * (3.f - 2.f * mSwimBodyEnterBlend)
            : 0.f;
        for (size_t i = 0; i < body.mLevitationLegControllers.size(); ++i)
            if (auto& controller = body.mLevitationLegControllers[i])
            {
                float angle = 0.f;
                if (mLevitationLegsActive || mLevitationSwayTime != 0.)
                {
                    const double period = i == 0 ? 3.2 : 3.7;
                    const double phase = i == 0 ? 0. : 1.3;
                    angle += osg::DegreesToRadians(2.5f) * swayWeight
                        * std::sin(mLevitationSwayTime * 2. * osg::PI / period + phase);
                }
                if (swimWeight > 0.f)
                {
                    const double period = i == 0 ? 1.9 : 2.3;
                    const double phase = i == 0 ? 0. : 2.4;
                    angle += osg::DegreesToRadians(6.5f) * swimWeight
                        * std::sin(mSwimBodyLegTime * 2. * osg::PI / period + phase);
                }
                controller->setEnabled(angle != 0.f);
                controller->setRotate(osg::Quat(angle, osg::Vec3f(1.f, 0.f, 0.f)));
            }
    }

    void NpcAnimation::setFirstPersonGeometryVisibleForAudit(bool visible)
    {
        const unsigned int mask = mViewMode == VM_FirstPerson && !useFullBodyFirstPerson()
            ? Mask_FirstPerson : ~0u;
        mObjectRoot->setNodeMask(visible ? mask : 0u);
        if (mBodyAwarenessRoot)
            mBodyAwarenessRoot->setNodeMask(visible ? Mask_FirstPerson : 0u);
        if (mPlayerShadowRoot)
            mPlayerShadowRoot->setNodeMask(visible ? Mask_PlayerShadow : 0u);
    }

    std::string NpcAnimation::getSheathedShieldMesh(const MWWorld::ConstPtr& shield) const
    {
        std::string mesh = getShieldMesh(shield, !mNpc->isMale());

        if (mesh.empty())
            return std::string();

        const VFS::Path::Normalized holsteredName(addSuffixBeforeExtension(mesh, "_sh"));
        if (mResourceSystem->getVFS()->exists(holsteredName))
        {
            osg::ref_ptr<osg::Node> shieldTemplate = mResourceSystem->getSceneManager()->getInstance(holsteredName);
            SceneUtil::FindByNameVisitor findVisitor("Bip01 Sheath");
            shieldTemplate->accept(findVisitor);
            osg::ref_ptr<osg::Node> sheathNode = findVisitor.mFoundNode;
            if (!sheathNode)
                return std::string();
        }

        return mesh;
    }

    NpcAnimation::BrutalViewmodel NpcAnimation::brutalViewmodelSet() const
    {
        if (!mPtr.getClass().hasInventoryStore(mPtr))
            return BrutalViewmodel_Default;
        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        const auto type = weapon != inv.end() && weapon->getType() == ESM::Weapon::sRecordId
            ? weapon->get<ESM::Weapon>()->mBase->mData.mType : ESM::RefId{};
        // OpenMW keeps a shield equipped while a two-handed weapon hides it. Its
        // inventory slot must not override the weapon's animation set.
        if (type == ESM::WeaponType::SpearTwoWide)
        {
            // Enchanted variants such as Stormforge share the halberd mesh.
            // Damage ranges also overlap ordinary spears and names are localised.
            const auto& base = *weapon->get<ESM::Weapon>()->mBase;
            const auto& vfs = *mResourceSystem->getVFS();
            if ((base.mModel.getNormalized().value().find("halberd") != std::string_view::npos
                    || base.mId.contains("halberd"))
                && vfs.exists(VFS::Path::NormalizedView("animations/brutal_strikes/halberd.kf"))
                && vfs.exists(VFS::Path::NormalizedView("animations/brutal_strikes/halberd_carry.kf")))
                return BrutalViewmodel_Halberd;
            if (vfs.exists(VFS::Path::NormalizedView("animations/brutal_fp_spear/weapononehand.kf")))
                return BrutalViewmodel_Spear;
        }
        if (MWMechanics::brutalStaffWeapon(type))
            return BrutalViewmodel_Staff;
        if (MWMechanics::brutalPairedWeapon(type))
        {
            const bool sword = type == ESM::WeaponType::LongBladeTwoHand;
            const VFS::Path::NormalizedView clips(sword ? "animations/brutal_fp_paired/weapontwohand.kf"
                                                        : "animations/brutal_fp_paired_blunt/blunttwohand.kf");
            if (mResourceSystem->getVFS()->exists(clips))
                return sword ? BrutalViewmodel_Paired
                    : type == ESM::WeaponType::AxeTwoHand ? BrutalViewmodel_BattleAxe
                                                         : BrutalViewmodel_Warhammer;
        }
        if (type == ESM::WeaponType::MarksmanBow
            && mResourceSystem->getVFS()->exists(VFS::Path::NormalizedView("animations/brutal_fp_bow/bowandarrow.kf")))
            return BrutalViewmodel_Bow;
        if (type == ESM::WeaponType::MarksmanCrossbow)
            return BrutalViewmodel_Crossbow;
        if (MWMechanics::getWeaponType(type)->mFlags & ESM::WeaponType::TwoHanded)
            return BrutalViewmodel_Default;
        if (type != ESM::WeaponType::ShortBladeOneHand)
            return carriesShield() ? BrutalViewmodel_Shield : BrutalViewmodel_Default;
        if (carriesShield())
            return BrutalViewmodel_ShortBladeShield;
        const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        const bool twoDaggers = MWMechanics::brutalDualWield() && left != inv.end()
            && left->getType() == ESM::Weapon::sRecordId
            && left->get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::ShortBladeOneHand;
        return twoDaggers ? BrutalViewmodel_Dagger : BrutalViewmodel_ShortBlade;
    }

    bool NpcAnimation::useBrutalStaffSet() const
    {
        return mViewMode == VM_FirstPerson && !mBodyAwareness && hasPolearmViewmodel()
            && getNode(sBrutalLeftWeaponBone) != nullptr;
    }

    bool NpcAnimation::carriesLeftWeapon() const
    {
        if (!MWMechanics::brutalDualWield() || !mPtr.getClass().hasInventoryStore(mPtr))
            return false;
        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto left = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        return left != inv.end() && left->getType() == ESM::Weapon::sRecordId;
    }

    void NpcAnimation::reloadBrutalAnimations()
    {
        if (isRagdollPose() && mPtr != MWMechanics::getPlayer())
        {
            // NPC animation packs share the skeleton. The physics pose already
            // stopped its clips. Replace only the sources for the next recovery
            // or resurrection, keeping the live bones, equipment and cuts.
            clearAnimSources();
            loadNpcAnimations(false);
            return;
        }
        rebuild();
        if (MWRender::Camera* camera = MWBase::Environment::get().getWorld()->getCamera();
            camera && camera->getTrackingPtr() == mPtr)
            camera->setAnimation(this);
        MWBase::Environment::get().getMechanicsManager()->forceStateUpdate(mPtr);
    }

    bool NpcAnimation::carriesShield() const
    {
        if (!mPtr.getClass().hasInventoryStore(mPtr))
            return false;
        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        const auto shield = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        return shield != inv.end() && shield->getType() == ESM::Armor::sRecordId;
    }

    void NpcAnimation::updateParts()
    {
        setRagdollSleeping(false);
        clearRagdollGarmentCoverage();
        if (!mObjectRoot.get())
            return;

        NpcType curType = getNpcType();
        if (curType != mNpcType)
        {
            mNpcType = curType;
            rebuild();
            return;
        }

        if (mViewMode == VM_FirstPerson && mNpcType != Type_Werewolf && !useFullBodyFirstPerson()
            && mPtr == MWMechanics::getPlayer() && MWMechanics::brutalDmFirstPerson()
            && brutalViewmodelSet() != mViewmodelSet)
        {
            rebuild(); // Reloads the first-person sources with the matching equipment set.
            // The old skeleton's Camera node is gone: let the camera resolve the new one.
            if (MWRender::Camera* camera = MWBase::Environment::get().getWorld()->getCamera();
                camera && camera->getTrackingPtr() == mPtr)
                camera->setAnimation(this);
            MWBase::Environment::get().getMechanicsManager()->forceStateUpdate(mPtr);
            return;
        }

        static const struct
        {
            int mSlot;
            int mBasePriority;
        } slotlist[] = { // FIXME: Priority is based on the number of reserved slots. There should be a better way.
            { MWWorld::InventoryStore::Slot_Robe, 11 }, { MWWorld::InventoryStore::Slot_Skirt, 3 },
            { MWWorld::InventoryStore::Slot_Helmet, 0 }, { MWWorld::InventoryStore::Slot_Cuirass, 0 },
            { MWWorld::InventoryStore::Slot_Greaves, 0 }, { MWWorld::InventoryStore::Slot_LeftPauldron, 0 },
            { MWWorld::InventoryStore::Slot_RightPauldron, 0 }, { MWWorld::InventoryStore::Slot_Boots, 0 },
            { MWWorld::InventoryStore::Slot_LeftGauntlet, 0 }, { MWWorld::InventoryStore::Slot_RightGauntlet, 0 },
            { MWWorld::InventoryStore::Slot_Shirt, 0 }, { MWWorld::InventoryStore::Slot_Pants, 0 },
            { MWWorld::InventoryStore::Slot_CarriedLeft, 0 }, { MWWorld::InventoryStore::Slot_CarriedRight, 0 }
        };
        static const size_t slotlistsize = sizeof(slotlist) / sizeof(slotlist[0]);

        bool wasArrowAttached = isArrowAttached();
        mAmmunition.reset();

        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        // Changing a weapon or ammunition also notifies the equipment listener.
        // Leave the existing clothing nodes on this skeleton when the *entire*
        // outfit matches. A single change can uncover several lower-priority slots.
        bool keepOutfit = false;
        if (mViewMode == VM_Normal && mPtr != MWMechanics::getPlayer() && mNpcType != Type_Werewolf && !mBodyAwareness
            && !mShadowOnly && !mDecapitation && !mLimbSevering && !hasDetachedVisibility())
        {
            Outfit outfit{};
            for (std::size_t slot = 0; slot < outfit.size(); ++slot)
            {
                const auto item = inv.getSlot(static_cast<int>(slot));
                if (item != inv.end())
                    outfit[slot] = item->getCellRef().getRefId();
            }
            keepOutfit = mAttachedOutfit && *mAttachedOutfit == outfit;
            mAttachedOutfit = std::move(outfit);
        }
        else
            mAttachedOutfit.reset();

        for (size_t i = 0; i < slotlistsize && mViewMode != VM_HeadOnly; i++)
        {
            if (keepOutfit && slotlist[i].mSlot <= MWWorld::InventoryStore::Slot_Robe)
                continue;
            MWWorld::ConstContainerStoreIterator store = inv.getSlot(slotlist[i].mSlot);

            removePartGroup(slotlist[i].mSlot);

            if (store == inv.end())
                continue;

            if (slotlist[i].mSlot == MWWorld::InventoryStore::Slot_Helmet)
                removeIndividualPart(ESM::PRT_Hair);

            int prio = 1;
            const bool enchantedGlow = !store->getClass().getEnchantment(*store).empty();
            osg::Vec4f glowColor;
            if (enchantedGlow)
            {
                // A spell can temporarily change the active glow updater.
                if (slotlist[i].mSlot <= MWWorld::InventoryStore::Slot_Robe)
                    mAttachedOutfit.reset();
                glowColor = store->getClass().getEnchantmentColor(*store);
            }
            if (store->getType() == ESM::Clothing::sRecordId)
            {
                prio = ((slotlist[i].mBasePriority + 1) << 1) + 0;
                const ESM::Clothing* clothes = store->get<ESM::Clothing>()->mBase;
                addPartGroup(slotlist[i].mSlot, prio, clothes->mParts.mParts, enchantedGlow, &glowColor);
            }
            else if (store->getType() == ESM::Armor::sRecordId)
            {
                prio = ((slotlist[i].mBasePriority + 1) << 1) + 1;
                const ESM::Armor* armor = store->get<ESM::Armor>()->mBase;
                addPartGroup(slotlist[i].mSlot, prio, armor->mParts.mParts, enchantedGlow, &glowColor);
            }

            if (slotlist[i].mSlot == MWWorld::InventoryStore::Slot_Robe)
            {
                ESM::PartReferenceType parts[] = { ESM::PRT_Groin, ESM::PRT_Skirt, ESM::PRT_RLeg, ESM::PRT_LLeg,
                    ESM::PRT_RUpperarm, ESM::PRT_LUpperarm, ESM::PRT_RKnee, ESM::PRT_LKnee, ESM::PRT_RForearm,
                    ESM::PRT_LForearm, ESM::PRT_Cuirass };
                const size_t partsSize = sizeof(parts) / sizeof(parts[0]);
                for (size_t p = 0; p < partsSize; ++p)
                    reserveIndividualPart(parts[p], slotlist[i].mSlot, prio);
            }
            else if (slotlist[i].mSlot == MWWorld::InventoryStore::Slot_Skirt)
            {
                reserveIndividualPart(ESM::PRT_Groin, slotlist[i].mSlot, prio);
                reserveIndividualPart(ESM::PRT_RLeg, slotlist[i].mSlot, prio);
                reserveIndividualPart(ESM::PRT_LLeg, slotlist[i].mSlot, prio);
            }
        }

        if (mViewMode != VM_FirstPerson)
        {
            if (mPartPriorities[ESM::PRT_Head] < 1 && !mHeadModel.empty())
                addOrReplaceIndividualPart(ESM::PRT_Head, -1, 1, mHeadModel);
            if (mPartPriorities[ESM::PRT_Hair] < 1 && mPartPriorities[ESM::PRT_Head] <= 1 && !mHairModel.empty())
                addOrReplaceIndividualPart(ESM::PRT_Hair, -1, 1, mHairModel);
        }
        if (mViewMode == VM_HeadOnly)
            return;

        if (mPartPriorities[ESM::PRT_Shield] < 1)
        {
            MWWorld::ConstContainerStoreIterator store = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
            MWWorld::ConstPtr part;
            if (store != inv.end() && (part = *store).getType() == ESM::Light::sRecordId)
            {
                const ESM::Light* light = part.get<ESM::Light>()->mBase;
                addOrReplaceIndividualPart(ESM::PRT_Shield, MWWorld::InventoryStore::Slot_CarriedLeft, 1,
                    Misc::ResourceHelpers::correctMeshPath(light->mModel.getNormalized()), false, nullptr, true);
                if (!mShadowOnly && mObjectParts[ESM::PRT_Shield])
                    if (osg::Group* group = mObjectParts[ESM::PRT_Shield]->getNode()->asGroup())
                        addExtraLight(group, SceneUtil::LightCommon(*light));
            }
        }

        showWeapons(mShowWeapons);
        showCarriedLeft(mShowCarriedLeft);

        bool isWerewolf = (getNpcType() == Type_Werewolf);
        ESM::RefId race = (isWerewolf ? ESM::RefId::stringRefId("werewolf") : mNpc->mRace);

        const std::vector<const ESM::BodyPart*>& parts
            = getBodyParts(race, !mNpc->isMale(), mViewMode == VM_FirstPerson && !useFullBodyFirstPerson(), isWerewolf);
        const bool fittedRobe = mPtr == MWMechanics::getPlayer() && mViewMode == VM_FirstPerson
            && !useFullBodyFirstPerson() && !mBodyAwareness
            && mObjectParts[ESM::PRT_Cuirass] && mPartslots[ESM::PRT_Cuirass] == MWWorld::InventoryStore::Slot_Robe;
        for (const auto& [wrist, forearm] : { std::pair{ESM::PRT_LWrist, ESM::PRT_LForearm},
                 std::pair{ESM::PRT_RWrist, ESM::PRT_RForearm} })
        {
            const std::string wanted = fittedRobe && mPartslots[forearm] == MWWorld::InventoryStore::Slot_Robe
                ? mPartModels[ESM::PRT_Cuirass] : std::string{};
            if (mPartslots[wrist] == -1 && mFirstPersonWristCoverage[wrist] != wanted)
                removeIndividualPart(wrist);
        }
        for (int part = ESM::PRT_Neck; part < ESM::PRT_Count; ++part)
        {
            if (mPartPriorities[part] < 1)
            {
                if (const ESM::BodyPart* bodypart = parts[part])
                    addOrReplaceIndividualPart(static_cast<ESM::PartReferenceType>(part), -1, 1,
                        Misc::ResourceHelpers::correctMeshPath(bodypart->mModel.getNormalized()));
            }
        }

        if (fittedRobe)
            fitFirstPersonWrists();

        if (wasArrowAttached)
            attachArrow();
        if (mBodyAwarenessAnimation)
            mBodyAwarenessAnimation->updateParts();
        if (mPlayerShadowAnimation)
        {
            mPlayerShadowAnimation->mViewmodelSet = mViewmodelSet;
            if (const auto grip = getLeftWeaponGrip();
                grip && (carriesLeftWeapon() || mViewmodelSet == BrutalViewmodel_Bow))
                mPlayerShadowAnimation->attachLeftWeaponMount(*grip);
            mPlayerShadowAnimation->updateParts();
        }
        prewarmBloodDecals();
        rebuildBloodDecals();
        mFailedCutMask = 0;
        mFailedFixedCutMask = 0;
        mFailedLegCutMask = 0;
        mFailedLegPoseHash = 0;
        const auto& game = Settings::game();
        if (game.mBrutalEnabled && game.mBrutalRagdoll && game.mBrutalDismemberment
            && !mDecapitation && !mLimbSevering && prewarmDecapitationMaterial())
        {
            // Deduplicate GPU decapitation pipeline prewarm by visible head/hair/neck/cuirass
            // mesh signature so spawning many identical NPCs (e.g. guards or PlaceRagdoll)
            // warms the shader/material path once instead of N times.
            std::string prewarmKey;
            prewarmKey.reserve(128);
            for (int p : { ESM::PRT_Head, ESM::PRT_Hair, ESM::PRT_Neck, ESM::PRT_Cuirass })
            {
                prewarmKey.append(mPartModels[p]);
                prewarmKey.push_back('|');
            }
            static const Resource::ResourceSystem* sWarmedDecapSystem = nullptr;
            static std::unordered_set<std::string> sWarmedDecapSignatures;
            if (sWarmedDecapSystem != mResourceSystem)
            {
                sWarmedDecapSignatures.clear();
                sWarmedDecapSystem = mResourceSystem;
            }
            if (!sWarmedDecapSignatures.contains(prewarmKey))
            {
                // Compile the actual split exterior/cap layouts and material paths during
                // scene/equipment setup; preparation performs no visible scene mutation.
                const int failure = mDecapitationFailure;
                if (rebuildStandaloneHead(true))
                {
                    if (sWarmedDecapSignatures.size() >= 256)
                        sWarmedDecapSignatures.clear();
                    sWarmedDecapSignatures.insert(std::move(prewarmKey));
                }
                mDecapitationFailure = failure;
            }
        }
        // Removing a helmet or cuirass can uncover a skin which crosses
        // the saved seam. Partition that skin instead of relocating the
        // cut or keeping the unequipped item on the old fragment.
        const bool refreshPartition = mLimbSevering != nullptr;
        if (mDecapitation && !rebuildStandaloneHead() && !rebuildCuts(CutLayout::Head))
        {
            // Keep the previous closed fragment rather than expose a rebuilt intact head
            // or a newly uncovered body-part mesh stretching to the detached head.
            const auto& nodes = getNodeMap();
            const auto neck = getBoneWorldMatrix("Bip01 Neck"), actualHead = getBoneWorldMatrix("Bip01 Head");
            const osg::Matrixf head = neck ? mDecapitation->headInNeck * *neck : osg::Matrixf();
            const osg::Matrixf correction = actualHead && neck ? osg::Matrixf::inverse(*actualHead) * head : osg::Matrixf();
            const osg::Matrixf neckInv = neck ? osg::Matrixf::inverse(*neck) : osg::Matrixf();
            for (int part = 0; part < ESM::PRT_Count; ++part)
            {
                if (!mObjectParts[part])
                    continue;
                auto node = mObjectParts[part]->getNode();
                if (part == ESM::PRT_Head || part == ESM::PRT_Hair || part == ESM::PRT_Neck || mDecapitationReplacedParts[part])
                {
                    const bool recorded = std::any_of(mDecapitation->originals.begin(), mDecapitation->originals.end(),
                        [&](const auto& entry) { return entry.first == node; });
                    if (!recorded) mDecapitation->originals.emplace_back(node, node->getNodeMask());
                    node->setNodeMask(0);
                }
                else if (neck && actualHead)
                {
                    DecapitationGeometry::RetainedRigVisitor rigs;
                    rigs.setNodeMaskOverride(~0u);
                    rigs.snapshot(node);
                    for (const auto& [rig, path] : rigs.rigs)
                    {
                        SceneUtil::RigGeometry::BonePoseOverrides overrides;
                        for (const auto& name : rig->getInfluencingBoneNames())
                        {
                            auto bone = nodes.find(name);
                            if (bone == nodes.end()) continue;
                            auto paths = bone->second->getParentalNodePaths();
                            if (paths.empty()) continue;
                            const bool followsHead = std::any_of(paths.front().begin(), paths.front().end(),
                                [](const osg::Node* n) { return Misc::StringUtils::ciEqual(n->getName(), "Bip01 Head"); });
                            if (!followsHead || rig->getVerticesInfluencedBy(name).empty()) continue;
                            if (auto world = getBoneWorldMatrix(name))
                                overrides.emplace(name, SceneUtil::RigGeometry::BonePoseOverride{ "Bip01 Neck", (*world * correction) * neckInv, nullptr });
                        }
                        if (!overrides.empty())
                        {
                            rig->setBonePoseOverrides( overrides );
                            mDecapitation->retainedRigs.push_back({ rig, std::move(overrides) });
                        }
                    }
                }
            }
            Log(Debug::Warning) << "Decapitation equipment rebuild rejected unsupported geometry";
        }
        if (refreshPartition && !rebuildCuts(mLimbSevering->mask))
        {
            const auto& nodes = getNodeMap();
            const auto touchesSeveredChild = [&](osg::Node* root) {
                DecapitationGeometry::RetainedRigVisitor rigs;
                rigs.setNodeMaskOverride(~0u);
                rigs.snapshot(root);
                for (const auto& [rig, path] : rigs.rigs)
                    for (const auto& name : rig->getInfluencingBoneNames())
                        if (!rig->getVerticesInfluencedBy(name).empty())
                            if (auto found = nodes.find(name); found != nodes.end())
                            {
                                const auto paths = found->second->getParentalNodePaths();
                                if (paths.empty()) continue;
                                for (const auto& cut : mLimbSevering->cuts)
                                    if (std::any_of(paths.front().begin(), paths.front().end(),
                                            [&](const osg::Node* n) { return Misc::StringUtils::ciEqual(n->getName(), cut.child); }))
                                        return true;
                            }
                return false;
            };
            for (int part = 0; part < ESM::PRT_Count; ++part)
                if (mObjectParts[part] && part != ESM::PRT_Weapon && part != ESM::PRT_Shield
                    && (mLimbReplacedParts[part] || touchesSeveredChild(mObjectParts[part]->getNode())))
                {
                    auto node = mObjectParts[part]->getNode();
                    const bool recorded = std::any_of(mLimbSevering->originals.begin(), mLimbSevering->originals.end(),
                        [&](const auto& entry) { return entry.first == node; });
                    if (!recorded) mLimbSevering->originals.emplace_back(node, node->getNodeMask());
                    node->setNodeMask(0);
                }
            Log(Debug::Warning) << "Equipment change retained the previous closed cut surfaces";
        }
        updateCullSnapshot();
    }

    static osg::Matrixf computeBowMountAdjust(osg::Node& bowRoot, bool npc)
    {
        // Model-independent bow grip fitter (mirrors the runtime shield-strap and melee-hilt
        // fitters below): slice the actual bow mesh across its handle region (excluding morphed
        // string vertices) to locate the true grip center and resting brace height, seat the
        // grip squarely inside the closed left fist (+0.5, +3.6, -0.10), and cant the bow plane
        // outward around that seated grip pivot just enough for the resting and drawing bowstring
        // to clear Morrowind's longer left wrist and forearm.
        struct BowMeshCollector final : osg::NodeVisitor
        {
            struct Tri
            {
                osg::Vec3f a, b, c;
            };
            std::vector<Tri> tris;
            osg::Matrixf matrix;
            float restStringXSum = 0.f;
            std::size_t restStringCount = 0;

            BowMeshCollector()
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
            {
                setNodeMaskOverride(~0u);
            }
            void apply(osg::Transform& node) override
            {
                const osg::Matrixf prev = matrix;
                osg::Matrixd local;
                node.computeLocalToWorldMatrix(local, this);
                matrix = osg::Matrixf(local) * matrix;
                traverse(node);
                matrix = prev;
            }
            void collectGeometry(const osg::Geometry& geom, const osg::Vec3Array* verts,
                const std::vector<bool>* isStringVert)
            {
                if (!verts || verts->empty())
                    return;
                osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> faces;
                const_cast<osg::Geometry&>(geom).accept(faces);
                tris.reserve(tris.size() + faces.triangles.size());
                for (const auto& f : faces.triangles)
                {
                    if (f[0] >= verts->size() || f[1] >= verts->size() || f[2] >= verts->size())
                        continue;
                    if (isStringVert && ((*isStringVert)[f[0]] || (*isStringVert)[f[1]] || (*isStringVert)[f[2]]))
                        continue;
                    tris.push_back({ (*verts)[f[0]] * matrix, (*verts)[f[1]] * matrix, (*verts)[f[2]] * matrix });
                }
            }
            void apply(osg::Drawable& drawable) override
            {
                if (auto* morph = dynamic_cast<SceneUtil::MorphGeometry*>(&drawable))
                {
                    osg::ref_ptr<osg::Geometry> src = morph->getSourceGeometry();
                    if (!src)
                        return;
                    const osg::Vec3Array* baseVerts = morph->getMorphTargetList().size() >= 1
                        ? morph->getMorphTarget(0).getOffsets()
                        : dynamic_cast<const osg::Vec3Array*>(src->getVertexArray());
                    if (!baseVerts || baseVerts->empty())
                        return;
                    std::vector<bool> isStringVert(baseVerts->size(), false);
                    if (morph->getMorphTargetList().size() >= 2)
                    {
                        if (const osg::Vec3Array* offsets = morph->getMorphTarget(1).getOffsets();
                            offsets && offsets->size() == baseVerts->size())
                        {
                            float maxDelta = 0.f;
                            for (const osg::Vec3f& d : *offsets)
                                maxDelta = std::max(maxDelta, d.length());
                            if (maxDelta >= 15.f)
                            {
                                const float thr = maxDelta * 0.50f;
                                for (std::size_t i = 0; i < offsets->size(); ++i)
                                {
                                    if ((*offsets)[i].length() > thr)
                                    {
                                        isStringVert[i] = true;
                                        restStringXSum += ((*baseVerts)[i] * matrix).x();
                                        ++restStringCount;
                                    }
                                }
                            }
                        }
                    }
                    collectGeometry(*src, baseVerts, &isStringVert);
                }
                else if (auto* geom = drawable.asGeometry())
                {
                    const auto* verts = dynamic_cast<const osg::Vec3Array*>(geom->getVertexArray());
                    collectGeometry(*geom, verts, nullptr);
                }
            }
        };

        BowMeshCollector collector;
        bowRoot.accept(collector);

        float gripCx = 0.f;
        float gripCz = 0.f;
        if (collector.tris.size() >= 4)
        {
            struct Slice
            {
                float backCx = 0.f;
                float cz = 0.f;
                float spanX = 0.f;
            };
            std::vector<Slice> slices;
            float minSpanX = std::numeric_limits<float>::max();
            for (float y0 = 0.f; y0 <= 5.51f; y0 += 0.5f)
            {
                float minX = std::numeric_limits<float>::max();
                float maxX = std::numeric_limits<float>::lowest();
                float minZ = std::numeric_limits<float>::max();
                float maxZ = std::numeric_limits<float>::lowest();
                unsigned hits = 0;
                const auto testEdge = [&](const osg::Vec3f& p0, const osg::Vec3f& p1) {
                    if ((p0.y() <= y0 && p1.y() >= y0) || (p1.y() <= y0 && p0.y() >= y0))
                    {
                        const float dy = p1.y() - p0.y();
                        const float u = std::abs(dy) > 1e-6f ? std::clamp((y0 - p0.y()) / dy, 0.f, 1.f) : 0.5f;
                        const float x = p0.x() + u * (p1.x() - p0.x());
                        const float z = p0.z() + u * (p1.z() - p0.z());
                        minX = std::min(minX, x);
                        maxX = std::max(maxX, x);
                        minZ = std::min(minZ, z);
                        maxZ = std::max(maxZ, z);
                        ++hits;
                    }
                };
                for (const auto& tri : collector.tris)
                {
                    if (std::max({ tri.a.y(), tri.b.y(), tri.c.y() }) < y0
                        || std::min({ tri.a.y(), tri.b.y(), tri.c.y() }) > y0)
                        continue;
                    testEdge(tri.a, tri.b);
                    testEdge(tri.b, tri.c);
                    testEdge(tri.c, tri.a);
                }
                if (hits >= 3 && maxX > minX)
                {
                    const float spanX = maxX - minX;
                    const float backCx = minX + std::min(0.5f * spanX, 1.4f);
                    slices.push_back({ backCx, 0.5f * (minZ + maxZ), spanX });
                    minSpanX = std::min(minSpanX, spanX);
                }
            }
            if (!slices.empty())
            {
                // Average the narrowest handle slices so ornate forward spikes or arrow-rest
                // protrusions (such as on the Daedric Long Bow) do not pull the grip off-center.
                float sumX = 0.f, sumZ = 0.f;
                unsigned count = 0;
                const float spanLimit = minSpanX + 0.75f;
                for (const Slice& s : slices)
                {
                    if (s.spanX <= spanLimit)
                    {
                        sumX += s.backCx;
                        sumZ += s.cz;
                        ++count;
                    }
                }
                if (count > 0)
                {
                    gripCx = std::clamp(sumX / static_cast<float>(count), -3.5f, 3.5f);
                    gripCz = std::clamp(sumZ / static_cast<float>(count), -3.5f, 3.5f);
                }
            }
        }

        const float restStringX
            = collector.restStringCount > 0 ? collector.restStringXSum / static_cast<float>(collector.restStringCount) : -8.5f;
        const float brace = std::max(gripCx - restStringX, 4.f);
        // Cant around the seated grip pivot just enough to keep the resting/drawing bowstring
        // outside the left wrist and forearm without detaching the grip from the closed fist.
        const float roll = npc ? 0.f : std::asin(std::clamp(3.3f / brace, 0.26f, 0.40f));

        return osg::Matrixf::translate(-gripCx, -3.6f, -gripCz)
            * osg::Matrixf::rotate(roll, osg::Y_AXIS)
            * osg::Matrixf::translate(0.5f, 3.6f, -0.10f);
    }

    PartHolderPtr NpcAnimation::insertBoundedPart(VFS::Path::NormalizedView model, std::string_view bonename,
        std::string_view bonefilter, bool enchantedGlow, osg::Vec4f* glowColor, bool isLight)
    {
        // Dark Messiah's bow mount ("Brutal Left Weapon") already orients the bow in its true
        // forward (+X) / string (-X) frame; SceneUtil's "Left" X-mirror would flip the bow
        // backwards so it bends away from the player and pulls the string forward out of view.
        const bool isFirstPersonBow = bonename == sBrutalLeftWeaponBone && mViewmodelSet == BrutalViewmodel_Bow;
        const bool npcBow = bonename == "Brutal Archer Grip";
        const bool allowLeftMirror = !isFirstPersonBow && !npcBow;
        osg::ref_ptr<osg::Node> attached = attach(model, bonename, bonefilter, isLight, allowLeftMirror);
        if (npcBow || (isFirstPersonBow && !isLight && mViewMode == VM_FirstPerson && !useFullBodyFirstPerson()
            && !mBodyAwareness && !mShadowOnly && mPtr == MWMechanics::getPlayer()))
        {
            if (osg::Group* parent = attached->getNumParents() > 0 ? attached->getParent(0) : nullptr)
            {
                mBowMountAdjust = computeBowMountAdjust(*attached, npcBow);
                osg::ref_ptr<osg::MatrixTransform> wrapper = new osg::MatrixTransform(mBowMountAdjust);
                wrapper->addChild(attached);
                parent->replaceChild(attached, wrapper);
                attached = wrapper;
            }
        }
        if (bonename == "Weapon Bone" && !isLight && !mBodyAwareness && attached->getNumParents() > 0
            && Settings::game().mBrutalEnabled && (mPtr == MWMechanics::getPlayer() || hasAnimation("brutal_throw_search")))
        {
            const auto* modelInfo = getThrownWeaponModel(model);
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto item = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (modelInfo && item != inv.end() && item->getType() == ESM::Weapon::sRecordId
                && item->get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::MarksmanThrown)
            {
                osg::ComputeBoundsVisitor bounds;
                attached->accept(bounds);
                const auto& box = bounds.getBoundingBox();
                // Replacers sometimes reuse a stock path with unrelated geometry.
                if (box.valid() && box.contains(modelInfo->mGrip) && std::abs(box.yMin() - modelInfo->mMinY) < 2.f
                    && std::abs(box.yMax() - modelInfo->mMaxY) < 2.f)
                {
                    using Rig = ThrownWeaponMount::Rig;
                    const Rig rig = mPtr != MWMechanics::getPlayer() ? Rig::Thrower
                        : mViewMode == VM_FirstPerson && !useFullBodyFirstPerson()
                            && getTextKeyTime("throwweapon: brutal continuous release") >= 0.f
                        ? Rig::FirstPerson : Rig::Native;
                    auto* parent = attached->getParent(0);
                    osg::ref_ptr<ThrownWeaponMount> wrapper = new ThrownWeaponMount(*modelInfo, rig, *this);
                    wrapper->addChild(attached);
                    parent->replaceChild(attached, wrapper);
                    attached = wrapper;
                }
            }
        }
        // The TR chitin stock has an extra, reversed Bone0. Its geometry
        // compensates for that frame, but its animated bolt still uses the
        // original steel crossbow tracks. Undo only that ancestor on the
        // bolt branch, keeping the string and slide controllers intact.
        if (bonename == "Weapon Bone" && model.value() == "meshes/tr/w/tr_w_chitin_crossbow.nif"
            && mPtr != MWMechanics::getPlayer() && hasAnimation("brutal_crossbow_search"))
        {
            SceneUtil::FindByNameVisitor find("ArrowBone");
            attached->accept(find);
            auto* bolt = find.mFoundNode;
            auto* rail = bolt && bolt->getNumParents() == 1
                ? dynamic_cast<osg::MatrixTransform*>(bolt->getParent(0)) : nullptr;
            auto* extra = rail && rail->getNumParents() == 1
                ? dynamic_cast<osg::MatrixTransform*>(rail->getParent(0)) : nullptr;
            // Leave replacers and already corrected models alone.
            if (extra && extra->getName() == "Bone0" && rail->getName() == "Bone01"
                && extra->getMatrix()(1, 1) < -.9 && std::abs(rail->getMatrix()(1, 1) - .92) < .02)
            {
                osg::ref_ptr<osg::MatrixTransform> correction = new osg::MatrixTransform(
                    rail->getMatrix() * osg::Matrix::inverse(rail->getMatrix() * extra->getMatrix()));
                correction->addChild(bolt);
                rail->replaceChild(bolt, correction);
            }
        }
        const bool pairedNpcWeapon = bonename == "Weapon Bone" && !isLight && mViewMode == VM_Normal
            && hasNpcPairedFamily();
        if (bonename == "Shield Bone" && !isLight && mViewMode == VM_FirstPerson && !useFullBodyFirstPerson()
            && !mBodyAwareness && !mShadowOnly && mPtr == MWMechanics::getPlayer() && MWMechanics::brutalDmFirstPerson()
            && hasShieldViewmodel()
            && mResourceSystem->getVFS()->exists(VFS::Path::NormalizedView("meshes/brutal_fp/xbase_anim.1st.nif")))
        {
            // Dark Messiah first-person shield clips orient Shield Bone with +Y downward
            // and +X rightward relative to Morrowind's vanilla Shield Bone convention (+Y up, +Z front).
            // Rotate every shield 180 deg around local Z so it faces upright and the Morrowind
            // hand/forearm straps align with the player's fist and forearm. When the shield mesh
            // carries Morrowind's dedicated grip/strap geometry, align directly to its hand strap
            // and gently arch the cloned strap loops outward so they wrap cleanly around the fist
            // and forearm instead of clipping through the arm.
            struct ShieldStrapFinder : osg::NodeVisitor
            {
                struct Entry
                {
                    osg::Geometry* geom;
                    osg::Group* parent;
                    osg::Matrixf toRoot;
                };
                std::vector<Entry> straps;
                osg::Matrixf matrix;
                bool inStrapState = false;
                ShieldStrapFinder()
                    : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                {
                }
                static bool stateSetHasStrapTexture(const osg::StateSet* ss)
                {
                    if (!ss)
                        return false;
                    for (unsigned unit = 0; unit < 4; ++unit)
                    {
                        const auto* attr = ss->getTextureAttribute(unit, osg::StateAttribute::TEXTURE);
                        const auto* tex = dynamic_cast<const osg::Texture*>(attr);
                        if (!tex)
                            continue;
                        std::string name = Misc::StringUtils::lowerCase(tex->getName());
                        if (name.find("grip") != std::string::npos || name.find("strap") != std::string::npos)
                            return true;
                        if (const auto* img = tex->getNumImages() > 0 ? tex->getImage(0) : nullptr)
                        {
                            name = Misc::StringUtils::lowerCase(img->getFileName());
                            if (name.find("grip") != std::string::npos || name.find("strap") != std::string::npos)
                                return true;
                        }
                    }
                    return false;
                }
                void apply(osg::Node& node) override
                {
                    const bool prevStrap = inStrapState;
                    if (!inStrapState && stateSetHasStrapTexture(node.getStateSet()))
                        inStrapState = true;
                    traverse(node);
                    inStrapState = prevStrap;
                }
                void apply(osg::Transform& node) override
                {
                    const bool prevStrap = inStrapState;
                    if (!inStrapState && stateSetHasStrapTexture(node.getStateSet()))
                        inStrapState = true;
                    const osg::Matrixf prev = matrix;
                    osg::Matrixd local;
                    node.computeLocalToWorldMatrix(local, this);
                    matrix = osg::Matrixf(local) * matrix;
                    traverse(node);
                    matrix = prev;
                    inStrapState = prevStrap;
                }
                void apply(osg::Geometry& geom) override
                {
                    if (dynamic_cast<const SceneUtil::RigGeometry*>(&geom)
                        || dynamic_cast<const SceneUtil::MorphGeometry*>(&geom))
                        return;
                    if (inStrapState || stateSetHasStrapTexture(geom.getStateSet()))
                    {
                        osg::Group* directParent = nullptr;
                        const auto& path = getNodePath();
                        if (path.size() >= 2)
                            directParent = path[path.size() - 2]->asGroup();
                        straps.push_back({ &geom, directParent, matrix });
                    }
                }
            };

            ShieldStrapFinder finder;
            attached->accept(finder);

            osg::Vec3f handRawSum(0.f, 0.f, 0.f);
            unsigned handRawCount = 0;
            for (const auto& entry : finder.straps)
            {
                const auto* verts = dynamic_cast<const osg::Vec3Array*>(entry.geom->getVertexArray());
                if (!verts)
                    continue;
                for (const auto& v : *verts)
                {
                    const osg::Vec3f p = v * entry.toRoot;
                    if (p.x() < -5.f && p.z() < -0.5f)
                    {
                        handRawSum += p;
                        ++handRawCount;
                    }
                }
            }

            osg::ComputeBoundsVisitor bounds;
            attached->accept(bounds);
            const osg::BoundingBox bb = bounds.getBoundingBox();
            // The upper corners of a tall shield can obscure a close thrust.
            // Make space with the entire arm, leaving the strap transform intact.
            mShieldHeight = bb.valid() ? bb.yMax() - bb.yMin() : 0.f;
            osg::Matrixf align;
            bool hasAlign = false;
            if (handRawCount > 0)
            {
                const osg::Vec3f pHandRaw = handRawSum / static_cast<float>(handRawCount);
                // Seat the hand-strap arch at canonical (0.25, -4.48) inside the curled fist,
                // preserving the shield framing in the viewport while keeping the shield plate's
                // Z depth unchanged.
                align = osg::Matrixf::translate(-pHandRaw.x(), -pHandRaw.y(), 0.f)
                    * osg::Matrixf::rotate(osg::PIf, osg::Z_AXIS)
                    * osg::Matrixf::translate(0.25f, -4.48f, 0.f);
                hasAlign = true;

                // Clone strap vertex arrays onto fresh VBO-backed Vec3Arrays and replace the
                // geometry inside THIS attached instance's direct parent (leaving cached NPC /
                // world shield templates untouched).
                // Keep the original arch and rivet positions. Only the upper
                // shoulder of the loop needs extra clearance over the wrist.
                const float yForeRaw = pHandRaw.y() - 2.45f;
                const bool bracer = mPartslots[ESM::PRT_LWrist] == MWWorld::InventoryStore::Slot_LeftGauntlet;
                for (const auto& entry : finder.straps)
                {
                    auto* geom = entry.geom;
                    const auto* srcVerts = dynamic_cast<const osg::Vec3Array*>(geom->getVertexArray());
                    if (!srcVerts)
                        continue;
                    osg::Matrixf fromRoot;
                    if (!fromRoot.invert(entry.toRoot))
                        continue;
                    osg::ref_ptr<osg::Vec3Array> dstVerts = new osg::Vec3Array(srcVerts->begin(), srcVerts->end());
                    for (auto& v : *dstVerts)
                    {
                        osg::Vec3f p = v * entry.toRoot;
                        if (p.x() < -5.f)
                        {
                            // Hand-grip strap: arch the leather grip bar out into the hollow
                            // between palm (z=-3.6) and curled fingertips (z=-5.3), keeping
                            // rivet ends (z >= 0.7) pinned flush to the shield plate.
                            const float dy = (p.y() - pHandRaw.y()) / 9.0f;
                            const float bell = dy * dy < 1.f ? (1.f - dy * dy) * (1.f - dy * dy) : 0.f;
                            const float depth = std::clamp((0.7f - p.z()) / 1.8f, 0.f, 1.f);
                            p.z() -= 2.3f * bell * depth;
                            p.x() += (pHandRaw.x() - p.x()) * (0.65f * bell * depth);
                        }
                        else if (p.x() > 0.f)
                        {
                            const float dy = std::abs(p.y() - yForeRaw) / 12.5f;
                            const float d2 = dy * dy;
                            const float bell = dy < 1.f ? (1.f - d2 * d2) : 0.f;
                            const float depth = std::clamp((3.2f - p.z()) / 3.0f, 0.f, 1.f);
                            // Positive mesh Y is up after alignment. Round the inner
                            // edge over the forearm while keeping the rivets (raw
                            // Z >= 2.7) and the lower half of the loop in place.
                            const float upper = std::clamp((p.y() - yForeRaw + 1.5f) / 5.f, 0.f, 1.f)
                                * std::clamp(2.7f - p.z(), 0.f, 1.f);
                            p.z() -= 3.4f * bell * depth;
                            const float inner = std::clamp(.6f * (p.z() + 7.3f), 0.f, 1.25f);
                            p.y() += (bracer ? 3.4f : 2.5f) * upper;
                            p.z() -= (inner + (bracer ? 1.45f : 0.f)) * upper;
                        }
                        v = p * fromRoot;
                    }
                    dstVerts->dirty();
                    osg::ref_ptr<osg::Geometry> cloned
                        = static_cast<osg::Geometry*>(geom->clone(osg::CopyOp::SHALLOW_COPY));
                    cloned->setUseDisplayList(false);
                    cloned->setUseVertexBufferObjects(true);
                    cloned->setVertexArray(dstVerts);
                    cloned->dirtyBound();
                    cloned->dirtyGLObjects();
                    if (entry.parent)
                        entry.parent->replaceChild(geom, cloned);
                }
                Log(Debug::Verbose) << "First-person shield strap fit: straps=" << finder.straps.size()
                                    << " handVerts=" << handRawCount << " pHandRaw=(" << pHandRaw.x() << ","
                                    << pHandRaw.y() << "," << pHandRaw.z() << ")";
            }
            else
            {
                if (bb.valid())
                {
                    const osg::Vec3f center = bb.center();
                    const float halfHeight = (bb.yMax() - bb.yMin()) * 0.5f;
                    const float halfDepth = (bb.zMax() - bb.zMin()) * 0.5f;
                    const osg::Vec3f refCenter(-5.76f, -1.72f, 0.96f);
                    const float extraDrop = std::max(0.f, halfHeight - 26.f)
                        + std::max(0.f, halfDepth - 8.f) * 0.35f;
                    align = osg::Matrixf::translate(-center)
                        * osg::Matrixf::rotate(osg::PIf, osg::Z_AXIS)
                        * osg::Matrixf::translate(refCenter + osg::Vec3f(0.f, extraDrop, 0.f));
                    hasAlign = true;
                }
            }
            if (hasAlign)
            {
                if (osg::Group* parent = attached->getNumParents() > 0 ? attached->getParent(0) : nullptr)
                {
                    osg::ref_ptr<osg::MatrixTransform> wrapper = new osg::MatrixTransform(align);
                    wrapper->addChild(attached);
                    parent->replaceChild(attached, wrapper);
                    attached = wrapper;
                }
            }
        }
        else if (pairedNpcWeapon || ((bonename == "Weapon Bone" || bonename == sBrutalLeftWeaponBone) && !isLight
            && mViewMode == VM_FirstPerson && !useFullBodyFirstPerson() && !mBodyAwareness && !mShadowOnly
            && mPtr == MWMechanics::getPlayer() && MWMechanics::brutalDmFirstPerson()
            && (mViewmodelSet == BrutalViewmodel_Default || hasShieldViewmodel()
                || mViewmodelSet == BrutalViewmodel_ShortBlade || mViewmodelSet == BrutalViewmodel_Dagger
                || hasPairedViewmodel())
            && mPtr.getClass().hasInventoryStore(mPtr)
            && mResourceSystem->getVFS()->exists(VFS::Path::NormalizedView("meshes/brutal_fp/xbase_anim.1st.nif"))))
        {
            const Grip grip = pairedNpcWeapon ? Grip::PairedNpc
                : hasPairedViewmodel()          ? Grip::Paired
                : hasShortBladeViewmodel()      ? Grip::ShortBlade
                : mViewmodelSet == BrutalViewmodel_Dagger ? Grip::Dagger
                                                          : Grip::Ordinary;
            fitMeleeHandle(attached, model, bonename, grip, bonename == sBrutalLeftWeaponBone);
        }
        if (enchantedGlow)
            registerEquipmentGlow(SceneUtil::addEnchantedGlow(attached, mResourceSystem, *glowColor));

        return std::make_unique<PartHolder>(std::move(attached), model);
    }

    void NpcAnimation::fitBackstabPose(osg::NodeVisitor& visitor)
    {
        mBackstabBlade.reset();
        if (mViewMode != VM_FirstPerson || useFullBodyFirstPerson() || mBodyAwareness
            || mViewmodelSet != BrutalViewmodel_Dagger || !visitor.getFrameStamp())
            return;

        constexpr std::string_view execution = "brutal_backstab_out";
        const auto blend = [](float t) {
            t = std::clamp(t, 0.f, 1.f);
            return t * t * (3.f - 2.f * t);
        };
        const auto setPose = [this](osg::MatrixTransform* bone, const osg::Matrixf& pose) {
            mBackstabSourcePose.emplace_back(bone, bone->getMatrix());
            bone->setMatrix(pose);
        };
        const auto updateBounds = [&](Animation& actor) {
            if (!actor.getSkeleton() || !actor.getObjectRoot())
                return;
            actor.getSkeleton()->bumpPoseVersion();
            NpcGuardIk::refreshBoundsAfterPose(actor.getObjectRoot(), visitor);
        };
        const auto applyArm = [&](const GripArm& arm) {
            if (arm.clavicle)
                setPose(arm.clavicle, arm.clavicleResult);
            for (unsigned joint = 0; joint < arm.bones.size(); ++joint)
                setPose(arm.bones[joint], arm.result[joint]);
        };
        const auto shiftLeftClavicle = [&](const osg::Vec3f& delta) {
            const auto found = getNodeMap().find("Bip01 L Clavicle");
            if (found == getNodeMap().end())
                return false;
            auto* clavicle = found->second.get();
            const auto paths = clavicle->getParentalNodePaths();
            if (paths.empty())
                return false;
            auto parent = paths.front();
            parent.pop_back();
            auto pose = osg::Matrixf(clavicle->getMatrix());
            pose.setTrans(pose.getTrans() + osg::Matrixf::transform3x3(delta,
                osg::Matrixf::inverse(osg::computeLocalToWorld(parent))));
            setPose(clavicle, pose);
            return true;
        };
        const auto dipOffhand = [&](std::string_view group, std::string_view event) {
            if (!isPlaying(group))
                return;
            const float marker = getTextKeyTime(event);
            if (marker < 0.f)
                return;
            const float relative = getCurrentTime(group) - marker;
            const float dip = blend((relative + .16f) / .13f) * (1.f - blend((relative - .025f) / .17f));
            if (dip > 0.f)
                shiftLeftClavicle({ 0.f, 0.f, -72.f * dip });
        };
        const auto lowerVictimWeapon = [&](Animation& victim, const osg::Vec3f& shoulder,
                                           const osg::Vec3f& side, const osg::Vec3f& forward, const osg::Vec3f& up,
                                           float weight) {
            const MWWorld::Ptr vPtr = victim.getPtr();
            if (weight <= 0.f || !vPtr.getClass().hasInventoryStore(vPtr)
                || !vPtr.getClass().getCreatureStats(vPtr).mBrutalBackstabVictim)
                return;
            const auto& inventory = vPtr.getClass().getInventoryStore(vPtr);
            const auto item = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (item == inventory.end() || item->getType() != ESM::Weapon::sRecordId)
                return;
            const auto* type = MWMechanics::getWeaponType(item->get<ESM::Weapon>()->mBase->mData.mType);
            if (type->mWeaponClass != ESM::WeaponType::Melee || !(type->mFlags & ESM::WeaponType::TwoHanded))
                return;
            osg::Vec3f weaponAxis;
            if (auto* victimNpc = dynamic_cast<NpcAnimation*>(&victim))
            {
                const auto weapon = victimNpc->getWeaponBladeForBlood();
                if (!weapon || (weapon->second - weapon->first).length2() < 1.f)
                    return;
                weaponAxis = weapon->second - weapon->first;
            }
            else
            {
                const auto weaponBone = victim.getBoneWorldMatrix("Weapon Bone");
                if (!weaponBone)
                    return;
                weaponAxis = weaponBone->getRotate() * osg::Vec3f(0.f, 1.f, 0.f);
            }
            const auto hand = victim.getBoneWorldMatrix("Bip01 R Hand");
            if (!hand)
                return;
            // Let the victim's weapon arm sag out to their right as they recoil.
            const osg::Vec3f grip = shoulder + side * 9.f + forward * 6.f - up * 13.f;
            const osg::Vec3f wrist = hand->getTrans();
            osg::Quat lower, turn;
            lower.makeRotate(weaponAxis, forward * .8f + side * .45f - up * .65f);
            turn.slerp(weight, osg::Quat(), lower);
            const osg::Matrixf correction = osg::Matrixf::translate(-wrist) * osg::Matrixf::rotate(turn)
                * osg::Matrixf::translate(wrist + (grip - wrist) * weight);
            std::array<GripArm, 2> arms;
            float clamp = 0.f;
            if (solveGripArms(victim.getNodeMap(), correction,
                    [](osg::MatrixTransform* bone) { return bone->getMatrix(); }, arms, clamp, {}, nullptr, 1))
            {
                mBackstabVictimSkeleton = victim.getSkeleton();
                applyArm(arms[0]);
                updateBounds(victim);
            }
        };
        dipOffhand("brutal_backstab_in", "brutal_backstab_in: hide offhand");
        dipOffhand("brutal_backstab_cancel", "brutal_backstab_cancel: show offhand");
        dipOffhand(execution, "brutal_backstab_out: show offhand");

        const float t = getCurrentTime(execution);
        if (isPlaying(execution))
        {
            const float align = getTextKeyTime("brutal_backstab_out: align");
            const float first = getTextKeyTime("brutal_backstab_out: stab1");
            const float second = getTextKeyTime("brutal_backstab_out: stab2");
            const float rightWeight = blend((t - align) / std::max(first - align - .025f, .05f))
                * (1.f - blend((t - second - .09f) / .22f));
            const float leftWeight = blend((t - align + .045f) / .14f) * (1.f - blend((t - 1.30f) / .26f));
            const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
            if (!stats.mBrutalBackstabTarget.ptrOrEmpty().isEmpty())
            {
                auto* victim
                    = MWBase::Environment::get().getWorld()->getAnimation(stats.mBrutalBackstabTarget.ptrOrEmpty());
                const auto neck = victim ? victim->getBoneWorldMatrix("Bip01 Neck") : std::nullopt;
                const auto leftShoulder = victim ? victim->getBoneWorldMatrix("Bip01 L UpperArm") : std::nullopt;
                const auto rightShoulder = victim ? victim->getBoneWorldMatrix("Bip01 R UpperArm") : std::nullopt;
                const auto waist = victim ? victim->getBoneWorldMatrix("Bip01 Spine1") : std::nullopt;
                const auto palm = getBoneWorldMatrix("Bip01 L Hand");
                const auto knuckle = getBoneWorldMatrix("Bip01 L Finger2");
                if (neck && leftShoulder && rightShoulder && waist)
                {
                    const osg::Vec3f throat = neck->getTrans();
                    osg::Vec3f up = throat - waist->getTrans();
                    osg::Vec3f side = rightShoulder->getTrans() - leftShoulder->getTrans();
                    up.normalize();
                    side -= up * (side * up);
                    const float shoulderWidth = side.normalize();
                    const osg::Vec3f forward = up ^ side;
                    if (shoulderWidth > 1.f)
                        lowerVictimWeapon(*victim, rightShoulder->getTrans(), side, forward, up,
                            blend((t - align + .055f) / .16f));
                    const auto blade = leftWeight > 0.f ? getWeaponBladeForBlood() : std::nullopt;
                    if (palm && knuckle && blade)
                    {
                        const float collar = std::clamp(shoulderWidth * .45f, 9.5f, 14.f);
                        // Clear the top of the left shoulder before turning the hand in toward the neck.
                        const float wrap = blend((t - first + .015f) / .25f);
                        const float back = std::clamp(shoulderWidth * .54f, 11.f, 16.f);
                        const float around = std::sin(osg::PIf * wrap);
                        const osg::Vec3f knuckles = knuckle->getTrans();
                        const osg::Vec3f leftGrip = throat
                            - side * (std::lerp(.60f, 1.f, wrap) + .50f * around) * collar
                            + forward * std::lerp(-back, 4.f, wrap) + up * (std::lerp(4.f, 6.f, wrap) + 3.f * around);
                        osg::Vec3f fingers = forward * (.30f + .38f * wrap) + side * .82f - up * .15f;
                        fingers.normalize();
                        osg::Quat gripTurn, gripAlign;
                        gripAlign.makeRotate(knuckles - osg::Vec3f(palm->getTrans()), fingers);
                        gripTurn.slerp(.80f * leftWeight, osg::Quat(), gripAlign);

                        osg::Vec3f bladeAxis = blade->second - blade->first;
                        const float length = bladeAxis.normalize();
                        const float cut = blend((t - first - .11f) / std::max(second - first - .15f, .05f));
                        osg::Vec3f direction = -side * (.72f + .20f * cut)
                            - up * (.52f - .26f * cut) + forward * (.46f - .28f * cut);
                        direction.normalize();
                        osg::Quat alignBlade, turn;
                        alignBlade.makeRotate(bladeAxis, direction);
                        turn.slerp(rightWeight, osg::Quat(), alignBlade);
                        const osg::Vec3f entry = throat + forward * 2.5f - up * 1.5f;
                        const osg::Vec3f hilt = entry - direction * std::max(3.f, length - 5.f);
                        std::array<osg::Matrixf, 2> correction{
                            osg::Matrixf::translate(-blade->first) * osg::Matrixf::rotate(turn)
                                * osg::Matrixf::translate(blade->first + (hilt - blade->first) * rightWeight),
                            osg::Matrixf::translate(-knuckles) * osg::Matrixf::rotate(gripTurn)
                                * osg::Matrixf::translate(knuckles + (leftGrip - knuckles) * leftWeight),
                        };
                        const auto upperArm = getBoneWorldMatrix("Bip01 L UpperArm");
                        const auto forearm = getBoneWorldMatrix("Bip01 L Forearm");
                        if (upperArm && forearm)
                        {
                            const osg::Vec3f wrist = palm->getTrans();
                            const float reach = (upperArm->getTrans() - forearm->getTrans()).length()
                                + (forearm->getTrans() - wrist).length();
                            osg::Vec3f towardGrip = wrist * correction[1] - upperArm->getTrans();
                            const float distance = towardGrip.normalize();
                            // Lean into broad-shouldered targets so the reaching arm retains an elbow bend.
                            const osg::Vec3f lean = towardGrip * (leftWeight * std::clamp(distance - reach + 3.f, 0.f, 12.f));
                            if (lean.length2() > .001f && shiftLeftClavicle(lean))
                                correction[1] = osg::Matrixf::translate(-lean) * correction[1];
                        }
                        std::array<GripArm, 2> arms;
                        GripArmLimits limits;
                        limits.clavicleTurn = .4f;
                        limits.minElbowBend = .12f;
                        limits.elbows[1] = { -side - forward * .35f + up * .55f, 2.6f * leftWeight };
                        float clamp = 0.f;
                        if (shoulderWidth > 1.f && length > 3.f
                            && solveGripArms(getNodeMap(), osg::Matrixf(),
                                [](osg::MatrixTransform* bone) { return bone->getMatrix(); }, arms, clamp, limits, &correction))
                        {
                            for (const auto& arm : arms)
                                applyArm(arm);
                            const auto& right = arms[0];
                            const osg::Matrixf fit = osg::Matrixf::inverse(right.world[2])
                                * right.result[2] * right.result[1] * right.result[0] * right.parent;
                            mBackstabBlade = std::pair{ blade->first * fit, blade->second * fit };
                        }
                    }
                }
            }
        }

        if (!mBackstabSourcePose.empty())
            updateBounds(*this);
    }

    namespace
    {
        float kickSmoothstep(float x)
        {
            x = std::clamp(x, 0.f, 1.f);
            return x * x * (3.f - 2.f * x);
        }
    }

    void NpcAnimation::fitImpaleKick(osg::NodeVisitor& visitor, const NpcAnimation* victim, float elapsed, bool leftLeg)
    {
        if (elapsed < 0.f)
        {
            mImpaleKickTarget.set(leftLeg ? -8.f : 5.f, 62.f, -8.f);
            return;
        }
        const float weight = leftLeg
            ? kickSmoothstep((elapsed - .08f) / .14f) * (1.f - kickSmoothstep((elapsed - .74f) / .20f))
            : kickSmoothstep((elapsed - .06f) / .09f) * (1.f - kickSmoothstep((elapsed - .56f) / .18f));
        if (!mBodyAwarenessAnimation || weight <= .001f)
            return;

        auto& body = *mBodyAwarenessAnimation;
        const auto& nodes = body.getNodeMap();
        const char* thighName = leftLeg ? "Bip01 L Thigh" : "Bip01 R Thigh";
        const char* calfName = leftLeg ? "Bip01 L Calf" : "Bip01 R Calf";
        const char* footName = leftLeg ? "Bip01 L Foot" : "Bip01 R Foot";
        const auto thigh = nodes.find(thighName);
        const auto calf = nodes.find(calfName);
        const auto foot = nodes.find(footName);
        const auto hipWorld = body.getBoneWorldMatrix(thighName);
        const auto kneeWorld = body.getBoneWorldMatrix(calfName);
        const auto footWorld = body.getBoneWorldMatrix(footName);
        if (thigh == nodes.end() || calf == nodes.end() || foot == nodes.end() || !hipWorld || !kneeWorld || !footWorld
            || !calf->second->getNumParents() || calf->second->getParent(0) != thigh->second.get()
            || !foot->second->getNumParents() || foot->second->getParent(0) != calf->second.get())
            return;

        const osg::Vec3f hip = hipWorld->getTrans();
        const osg::Vec3f leg = footWorld->getTrans() - hip;
        const osg::Vec3f thighAxis = kneeWorld->getTrans() - hip;
        const float yaw = mPtr.getRefData().getPosition().rot[2];
        const osg::Vec3f forward(std::sin(yaw), std::cos(yaw), 0.f);
        const osg::Vec3f right(forward.y(), -forward.x(), 0.f);

        // The victim faces us. With the left-leg kick, plant the boot onto the victim's
        // right shoulder / upper-left chest so the leg stays completely clear of the right sword arm.
        if (victim)
        {
            const char* shoulderBone = leftLeg ? "Bip01 R UpperArm" : "Bip01 L UpperArm";
            if (const auto shoulder = victim->getBoneWorldMatrix(shoulderBone))
            {
                osg::Vec3f point = shoulder->getTrans();
                if (leftLeg)
                {
                    if (const auto chest = victim->getBoneWorldMatrix("Bip01 Spine2"))
                        point = point * .72f + chest->getTrans() * .28f;
                }
                const osg::Vec3f aim = point - hip;
                if (aim * forward > 16.f)
                    mImpaleKickTarget.set(aim * right, aim * forward - 9.f, aim.z() - 5.f);
            }
        }

        // Follow the authored lift until the ankle reaches chest/shoulder height.
        const auto& target = mImpaleKickTarget;
        const float bearing = leftLeg
            ? std::clamp(std::atan2(target.x(), target.y()), -.26f, -.04f)
            : std::clamp(std::atan2(target.x(), target.y()), 0.f, .2f);
        const float elevation = std::atan2(leg.z(), std::hypot(leg.x(), leg.y()));
        const float limit = leftLeg
            ? std::clamp(std::atan2(target.z(), target.y()), -.48f, .10f)
            : std::clamp(std::atan2(target.z(), target.y()), -.24f, .05f);
        const float pitch = elevation - std::clamp(elevation - limit, 0.f, leftLeg ? .88f : .72f);
        const osg::Vec3f direction = forward * std::cos(bearing) + right * std::sin(bearing);
        const osg::Vec3f goal = direction * std::cos(pitch) + osg::Z_AXIS * std::sin(pitch);
        const osg::Vec3f up = osg::Z_AXIS * std::cos(pitch) - direction * std::sin(pitch);
        const osg::Vec3f side = goal ^ up;

        const osg::Vec3f shin = leg - thighAxis;
        const float length = leg.length();
        const float full = thighAxis.length() + shin.length();
        if (length < 1.f || thighAxis.length2() < 1.f || shin.length2() < 1.f)
            return;
        const float extension = leftLeg
            ? kickSmoothstep((length / full - .55f) / .35f)
            : kickSmoothstep((length / full - .70f) / .29f);
        const float reach = leftLeg
            ? std::lerp(length, std::clamp(target.length(), full * .68f, full * .985f), extension)
            : length * std::lerp(1.f, std::clamp(target.length() / full, .75f, 1.f), extension);
        const float along = .5f * (reach + (thighAxis.length2() - shin.length2()) / reach);
        const float bend = std::sqrt(std::max(0.f, thighAxis.length2() - along * along));
        const float kneeOut = leftLeg ? -.09f : .09f;
        const osg::Vec3f knee = goal * along + (up * std::cos(kneeOut) + side * std::sin(kneeOut)) * bend;

        // Guide the knee forward instead of crossing the sword. Near full
        // extension the bend plane is ill-defined, so keep the boot's roll
        // steady and present the sole instead of stabbing with the toe.
        osg::Quat swing;
        swing.makeRotate(leg, goal);
        const osg::Vec3f lifted = swing * thighAxis;
        const float swivel = std::atan2(-(lifted * side), std::max(lifted * up, 5.f)) + kneeOut;
        const float extSwivel = leftLeg ? -.45f : .82f;
        const osg::Quat guide = swing * osg::Quat(std::lerp(swivel, extSwivel, extension), goal);
        osg::Quat upper, lower;
        upper.makeRotate(guide * thighAxis, knee);
        lower.makeRotate(guide * shin, goal * reach - knee);

        auto paths = thigh->second->getParentalNodePaths();
        if (paths.empty())
            return;
        paths.front().pop_back();
        osg::Matrixf parent = osg::computeLocalToWorld(paths.front());
        const auto apply = [&](osg::MatrixTransform* node, const osg::Matrixf& world, const osg::Quat& turn) {
            osg::Quat rotation;
            rotation.slerp(weight, osg::Quat(), turn);
            const osg::Matrixf pose = world * osg::Matrixf::rotate(rotation);
            osg::Matrixf local = pose * osg::Matrixf::inverse(parent);
            local.setTrans(node->getMatrix().getTrans());
            mBackstabSourcePose.emplace_back(node, node->getMatrix());
            node->setMatrix(local);
            parent = pose;
        };
        apply(thigh->second.get(), *hipWorld, guide * upper);
        apply(calf->second.get(), *kneeWorld, guide * lower);
        apply(foot->second.get(), *footWorld, guide * osg::Quat((leftLeg ? .55f : .62f) * extension, side));
        if (body.mSkeleton && body.mObjectRoot)
        {
            body.mSkeleton->bumpPoseVersion();
            NpcGuardIk::refreshBoundsAfterPose(body.mObjectRoot.get(), visitor);
        }
    }

    void NpcAnimation::fitAdrenalineFinisherPose(osg::NodeVisitor& visitor)
    {
        if (mViewMode != VM_FirstPerson || useFullBodyFirstPerson() || mBodyAwareness
            || !isPlaying("brutal_impale_sword") || !visitor.getFrameStamp())
        {
            mImpaleEntry.reset();
            return;
        }

        const float t = getCurrentTime("brutal_impale_sword");
        const float impale = getTextKeyTime("brutal_impale_sword: impale");
        const float kickStart = getTextKeyTime("brutal_impale_sword: kick start");
        const float kickHit = getTextKeyTime("brutal_impale_sword: kick hit");
        if (impale < 0.f || kickHit <= impale)
        {
            mImpaleEntry.reset();
            return;
        }

        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const MWWorld::Ptr target = stats.mBrutalAdrenalineFinisherTarget.ptrOrEmpty();
        auto* victim = (!target.isEmpty() && target.getClass().isNpc())
            ? dynamic_cast<NpcAnimation*>(MWBase::Environment::get().getWorld()->getAnimation(target))
            : nullptr;

        if (victim && !target.getClass().getCreatureStats(target).mBrutalAdrenalineFinisherVictim)
            victim = nullptr;
        const bool leftLegKick = mBodyAwarenessAnimation && mBodyAwarenessAnimation->hasAnimation("brutal_impale_kick");
        if (kickStart >= 0.f)
            fitImpaleKick(visitor, victim, t - kickStart, leftLegKick);
        const float release = 1.f - kickSmoothstep((t - kickHit) / .2f);
        const float weight = kickSmoothstep((t - impale + .08f) / .14f) * release;
        if (weight <= .001f || (!victim && t < kickHit))
        {
            mImpaleEntry.reset();
            return;
        }

        const auto blade = getWeaponBladeForBlood();
        if (!blade)
            return;
        osg::Vec3f bladeAxis = blade->second - blade->first;
        const float bladeLen = bladeAxis.normalize();
        if (bladeLen < 4.f)
            return;

        const float yaw = mPtr.getRefData().getPosition().rot[2];
        const osg::Vec3f forward(std::sin(yaw), std::cos(yaw), 0.f);
        osg::Vec3f entry;
        if (victim)
        {
            const auto spine = victim->getBoneWorldMatrix("Bip01 Spine1");
            if (!spine)
                return;
            entry = spine->getTrans() - forward * 2.f;
            mImpaleEntry = entry;
        }
        else if (mImpaleEntry)
            entry = *mImpaleEntry;
        else
            entry = blade->first + forward * 32.f;

        osg::Vec3f desiredDir = entry - blade->first;
        if (desiredDir.normalize() < 1e-3f)
            desiredDir = forward;
        const float buried = std::clamp(bladeLen * .55f, 10.f, 24.f);
        const osg::Vec3f desiredHilt = entry - desiredDir * (bladeLen - buried);
        osg::Vec3f shift = (desiredHilt - blade->first) * (weight * .55f);
        shift.z() = std::min(shift.z(), 2.f);
        const float shiftLen = shift.length();
        if (shiftLen > 14.f)
            shift *= 14.f / shiftLen;

        osg::Quat alignBlade;
        alignBlade.makeRotate(bladeAxis, desiredDir);
        osg::Quat turn;
        turn.slerp(.60f * weight, osg::Quat(), alignBlade);

        // With the legacy right-leg fallback kick, pivot at the wound as the right knee rises.
        // With the authentic left-leg kick, the right arm stays steady through the wound.
        const float clear = (!leftLegKick && kickStart >= 0.f)
            ? kickSmoothstep((t - kickStart + .20f) / .34f) * release : 0.f;
        const osg::Quat pivot(-.21f * clear, osg::Z_AXIS);
        const osg::Matrixf correction = osg::Matrixf::translate(-blade->first) * osg::Matrixf::rotate(turn * pivot)
            * osg::Matrixf::translate(entry + pivot * (blade->first + shift - entry));
        std::array<GripArm, 2> arms;
        GripArmLimits limits;
        limits.clavicleTurn = .35f;
        limits.minElbowBend = .12f;
        float clamp = 0.f;
        // The authored arm is nearly straight. At exterior coordinates
        // rounding can flip its elbow plane while the hilt stays still.
        const float outward = leftLegKick ? .55f : std::lerp(.55f, -.55f, clear);
        limits.elbows[0].guide = osg::Vec3f(forward.y() * outward, -forward.x() * outward, -1.f);
        limits.elbows[0].turn = osg::PI * weight;
        if (solveGripArms(getNodeMap(), correction,
                [](osg::MatrixTransform* bone) { return bone->getMatrix(); }, arms, clamp, limits, nullptr, 1))
        {
            const auto setPose = [this](osg::MatrixTransform* bone, const osg::Matrixf& pose) {
                mBackstabSourcePose.emplace_back(bone, bone->getMatrix());
                bone->setMatrix(pose);
            };
            const auto& arm = arms[0];
            if (arm.clavicle)
                setPose(arm.clavicle, arm.clavicleResult);
            for (unsigned joint = 0; joint < arm.bones.size(); ++joint)
                setPose(arm.bones[joint], arm.result[joint]);
            if (mSkeleton && mObjectRoot)
            {
                mSkeleton->bumpPoseVersion();
                NpcGuardIk::refreshBoundsAfterPose(mObjectRoot.get(), visitor);
            }
        }
    }

    void NpcAnimation::setBrutalThrownDagger(VFS::Path::NormalizedView model, const osg::Matrixf& worldMatrix)
    {
        if (!mInsert || mInsert->getNumParents() == 0)
            return;
        osg::Group* worldRoot = mInsert->getParent(0)->asGroup();
        if (!worldRoot)
            return;
        if (!mThrownDaggerVisual || mThrownDaggerModel != model.value())
        {
            clearBrutalThrownDagger();
            try
            {
                osg::ref_ptr<osg::Node> mesh = mResourceSystem->getSceneManager()->getInstance(model);
                mThrownDaggerVisual = new osg::MatrixTransform(worldMatrix);
                mThrownDaggerVisual->setName("Brutal Thrown Dagger Visual");
                mThrownDaggerVisual->setNodeMask(Mask_Effect);
                mThrownDaggerVisual->addChild(mesh);
                worldRoot->addChild(mThrownDaggerVisual);
                mThrownDaggerModel = std::string(model.value());
            }
            catch (const std::exception& error)
            {
                Log(Debug::Warning) << "Could not spawn thrown dagger visual " << model.value() << ": " << error.what();
                clearBrutalThrownDagger();
            }
        }
        else
        {
            mThrownDaggerVisual->setMatrix(worldMatrix);
        }
    }

    void NpcAnimation::clearBrutalThrownDagger()
    {
        if (mThrownDaggerVisual)
        {
            while (mThrownDaggerVisual->getNumParents() > 0)
                if (auto* parent = mThrownDaggerVisual->getParent(0)->asGroup())
                    parent->removeChild(mThrownDaggerVisual);
                else
                    break;
            mThrownDaggerVisual = nullptr;
        }
        mThrownDaggerModel.clear();
    }

    float NpcAnimation::getBrutalRightDaggerThrowShiftScale() const
    {
        if (!mObjectParts[ESM::PRT_Weapon])
            return 1.f;
        osg::Node* weaponNode = mObjectParts[ESM::PRT_Weapon]->getNode();
        if (!weaponNode)
            return 1.f;
        osg::ComputeBoundsVisitor cbv;
        weaponNode->accept(cbv);
        const osg::BoundingBox& bb = cbv.getBoundingBox();
        if (!bb.valid() || bb.yMax() <= 6.f)
            return 1.f;
        // Pinch ~3.5 MW units back from the actual blade tip so the point protrudes
        // cleanly past the fingers across Iron/Daedric/Glass daggers, tantos, and wakizashi.
        constexpr float hiltY = -3.25f;
        constexpr float tipBackoff = 3.5f;
        constexpr float refShift = 19.0f;
        const float desiredShift = std::max(8.f, bb.yMax() - tipBackoff - hiltY);
        return std::clamp(desiredShift / refShift, 0.70f, 1.85f);
    }

    float NpcAnimation::targetFirstPersonArmPitchFactor(float pitch, bool& restShield) const
    {
        restShield = false;
        if (mBodyAwareness || mViewMode != VM_FirstPerson || useFullBodyFirstPerson()
            || mNpcType == Type_Werewolf || mPtr != MWMechanics::getPlayer() || !MWMechanics::brutalDmFirstPerson()
            || mGroundFinisherPitch.has_value())
            return 1.f;

        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        if (stats.isDead() || stats.getKnockedDown() || stats.mBrutalClinchActive
            || stats.mBrutalCarryingObject || stats.mBrutalSlidePhase != 0 || stats.mBrutalSlideBlocked
            || stats.mBrutalSlideBlend > 0.f
            || isPlaying("brutal_impale_sword") || isPlaying("brutal_dagger_throw")
            || (world->isSwimming(mPtr) && !world->isFlying(mPtr)))
            return 1.f;

        const auto isPassiveArmGroup = [](std::string_view group) {
            if (group.empty())
                return true;
            for (std::string_view prefix : { "idle", "walk", "run", "sneak", "brutal_sprint", "jump", "turn", "torch" })
                if (group.starts_with(prefix))
                    return true;
            return false;
        };
        const auto isBlockGroup = [](std::string_view group) {
            return group == "brutal_block" || group.starts_with("brutal_blockhit");
        };
        std::array<std::pair<std::string_view, bool>, 3> equipChecks;
        std::size_t equipCheckCount = 0;
        const auto isEquipOrUnequip = [this, &equipChecks, &equipCheckCount](std::string_view group) {
            if (group.empty())
                return false;
            const float t = getCurrentTime(group);
            if (t < 0.f)
                return false;
            for (std::size_t i = 0; i < equipCheckCount; ++i)
                if (equipChecks[i].first == group)
                    return equipChecks[i].second;
            const float eqStart = getTextKeyTime(group, "equip start");
            const float eqStop = getTextKeyTime(group, "equip stop");
            bool result = eqStart >= 0.f && eqStop >= eqStart && t >= eqStart && t <= eqStop;
            if (!result)
            {
                const float unStart = getTextKeyTime(group, "unequip start");
                const float unStop = getTextKeyTime(group, "unequip stop");
                result = unStart >= 0.f && unStop >= unStart && t >= unStart && t <= unStop;
            }
            if (equipCheckCount < equipChecks.size())
                equipChecks[equipCheckCount++] = { group, result };
            return result;
        };

        const std::string_view right = getActiveGroup(BoneGroup_RightArm);
        const std::string_view left = getActiveGroup(BoneGroup_LeftArm);
        const std::string_view torso = getActiveGroup(BoneGroup_Torso);

        // Dark Messiah viewmodel pitch attenuation (client.dll):
        // FirstturnPitchParry = 0.8; FirstturnPitchParryShieldDown = 0.3, Up = 0.8.
        if (isBlockGroup(right) || isBlockGroup(left) || isBlockGroup(torso))
        {
            if (hasShieldViewmodel())
                return pitch > 0.f ? 0.3f : 0.8f;
            return 0.8f;
        }

        const bool passiveOrEquip = (isPassiveArmGroup(right) || isEquipOrUnequip(right))
            && (isPassiveArmGroup(left) || isEquipOrUnequip(left))
            && (isPassiveArmGroup(torso) || isEquipOrUnequip(torso) || torso.starts_with("brutal_kick"));
        if (!passiveOrEquip)
            return 1.f;

        const auto drawState = stats.getDrawState();
        if (drawState == MWMechanics::DrawState::Spell)
            return 1.f;

        if (drawState == MWMechanics::DrawState::Nothing)
        {
            // Dark Messiah FirstturnPitchIdle = 0 keeps unarmed hands hanging
            // naturally beside the torso/thighs (matching player_animations/@idle_leftfoot)
            // when looking down or up. Unarmed sprint (@Megasprint) and weapon
            // sheath/draw transitions use FirstturnPitch = 0.4. Storm cover tracks
            // look pitch with a subtle lag so the shielding forearm stays aligned
            // with the eyes without obscuring the view when looking down.
            if (right == "idlestorm" || torso == "idlestorm")
                return 0.85f;
            if (right.starts_with("brutal_sprint") || left.starts_with("brutal_sprint")
                || torso.starts_with("brutal_sprint") || isEquipOrUnequip(right)
                || isEquipOrUnequip(left) || isEquipOrUnequip(torso))
                return 0.4f;
            return 0.f;
        }

        if (mPtr.getClass().hasInventoryStore(mPtr))
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (weapon == inv.end() || weapon->getType() != ESM::Weapon::sRecordId)
                return 1.f; // Hand-to-hand fists or lockpick/probe aim directly at crosshair.
            const auto type = weapon->get<ESM::Weapon>()->mBase->mData.mType;
            if (type == ESM::WeaponType::MarksmanBow || type == ESM::WeaponType::MarksmanCrossbow
                || type == ESM::WeaponType::MarksmanThrown)
                return 1.f;
        }

        // Only a drawn, resting shield is free to move aside. Block and
        // block-hit groups above keep the authored protective pose.
        restShield = mShieldElbowController && mShowCarriedLeft && !mDmInput.mBlocking;
        // Both hands share the same pivot. Let a paired grip follow a
        // steep downward look so the near forearm stays in front of the eye.
        if (hasPairedViewmodel() && pitch > 0.f)
            return .4f + .5f * std::clamp(pitch / osg::DegreesToRadians(75.f), 0.f, 1.f);
        // Dark Messiah FirstturnPitch = 0.4 for armed melee and draw/sheath.
        return 0.4f;
    }

    void NpcAnimation::resetDmBodyState()
    {
        mDmBody = DmBodyState{};
    }

    bool NpcAnimation::getDmBodyStepAdvance(int& gait, float& fromCycle, float& toCycle, bool& leftFirst) const
    {
        if (!mDmBody.active || !mDmBody.stepAdvanced)
            return false;
        gait = mDmBody.lastGait;
        fromCycle = mDmBody.stepPrevCycle;
        toCycle = mDmBody.stepNextCycle;
        // The native KNA backward gait lands left first. Keep paw prints
        // and sounds on the supporting side after a phase reversal.
        leftFirst = mBeastRace && mDmBody.lastSector >= 3 && mDmBody.lastSector <= 5;
        return true;
    }

    bool NpcAnimation::getDmBodyArmMoveState(int& gait, int& sector) const
    {
        if (!mDmBody.active || !mDmBody.moving)
            return false;
        gait = mDmBody.lastGait;
        sector = mDmBody.lastSector;
        return true;
    }

    NpcAnimation::DmBodyAudit NpcAnimation::getDmBodyAudit() const
    {
        DmBodyAudit audit;
        audit.active = mDmBody.active;
        audit.moving = mDmBody.moving;
        audit.halfStepTail = mDmBody.halfStepTail;
        audit.turningInPlace = mDmBody.turningInPlace;
        audit.turnRight = mDmBody.turnRight;
        audit.gait = mDmBody.lastGait;
        audit.sector = mDmBody.lastSector;
        audit.idleFoot = static_cast<int>(mDmBody.idleFoot);
        audit.cycle = mDmBody.cycle;
        audit.savedCycle = mDmBody.savedCycle;
        audit.stopTargetCycle = mDmBody.stopTargetCycle;
        audit.moveYawDeg = mDmBody.moveYawDeg;
        audit.legsYawDeg = osg::RadiansToDegrees(mDmBody.legsYawOffset);
        audit.bodyYawDeg = osg::RadiansToDegrees(mDmBody.bodyYaw);
        audit.armYawDeg = osg::RadiansToDegrees(mDmBody.armYawOffset);
        audit.turnCycle = mDmBody.turnAnimCycle;
        audit.chosenGroup = mDmBody.chosenGroup;
        return audit;
    }

    float NpcAnimation::targetFirstPersonArmYawFactor() const
    {
        if (mBodyAwareness || mViewMode != VM_FirstPerson || useFullBodyFirstPerson()
            || mNpcType == Type_Werewolf || mPtr != MWMechanics::getPlayer() || !MWMechanics::brutalDmFirstPerson()
            || mGroundFinisherPitch.has_value())
            return 1.f;

        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        if (stats.isDead() || stats.getKnockedDown()
            || stats.mBrutalClinchActive || stats.mBrutalClinchBlendOut > 0.f
            || stats.mBrutalCarryingObject || stats.mBrutalSlidePhase != 0 || stats.mBrutalSlideBlocked
            || stats.mBrutalSlideBlend > 0.f || !mDmInput.mGrounded || mDmInput.mActionBlocked
            || (world->isSwimming(mPtr) && !world->isFlying(mPtr)) || world->isFlying(mPtr))
            return 1.f;

        if (mDmBody.moving)
            return 1.f;

        const auto isPassiveArmGroup = [](std::string_view group) {
            if (group.empty())
                return true;
            for (std::string_view prefix : { "idle", "walk", "run", "sneak", "brutal_sprint", "jump", "turn", "torch" })
                if (group.starts_with(prefix))
                    return true;
            return false;
        };
        const auto isBlockGroup = [](std::string_view group) {
            return group == "brutal_block" || group.starts_with("brutal_blockhit");
        };

        const std::string_view right = getActiveGroup(BoneGroup_RightArm);
        const std::string_view left = getActiveGroup(BoneGroup_LeftArm);
        const std::string_view torso = getActiveGroup(BoneGroup_Torso);

        // Dark Messiah server.dll FUN_223dc520:
        // player_interp_FirstturnYawParry = 0.8
        if (mDmInput.mBlocking || isBlockGroup(right) || isBlockGroup(left) || isBlockGroup(torso))
            return 0.8f;

        if (!isPassiveArmGroup(right) || !isPassiveArmGroup(left) || !isPassiveArmGroup(torso))
            return 1.f;

        const auto drawState = stats.getDrawState();
        if (drawState == MWMechanics::DrawState::Spell)
            return 1.f;

        // player_interp_FirstturnYawIdle = 0.4.
        // Storm cover keeps a small static yaw offset (0.95) so the raised arm never
        // drifts across the crosshair when turning in place, while updateDmBodyMechanics
        // uses a softer spring rate to give it natural rotational lag on camera turns.
        if (drawState == MWMechanics::DrawState::Nothing)
        {
            if (right == "idlestorm" || torso == "idlestorm")
                return 0.95f;
            return 0.4f;
        }

        if (mPtr.getClass().hasInventoryStore(mPtr))
        {
            const auto& inv = mPtr.getClass().getInventoryStore(mPtr);
            const auto weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (weapon == inv.end() || weapon->getType() != ESM::Weapon::sRecordId)
                return 1.f;
            const auto type = weapon->get<ESM::Weapon>()->mBase->mData.mType;
            if (type == ESM::WeaponType::MarksmanBow || type == ESM::WeaponType::MarksmanCrossbow
                || type == ESM::WeaponType::MarksmanThrown)
                return 1.f;
        }

        // player_interp_FirstturnYaw = 0.707
        return 0.707f;
    }

    void NpcAnimation::fitSprintStride()
    {
        if (!mDmBody.active || !mDmBody.moving || mDmBody.stride <= 1.001f)
            return;

        // Work in model space after the source clips have blended. Extend the
        // ankle track along the direction of travel without scaling any bone.
        for (auto* body : { mBodyAwarenessAnimation.get(), mPlayerShadowAnimation.get() })
        {
            if (!body)
                continue;
            // Keep fading the extra reach when transitioning back to a run.
            const auto group = body->getActiveGroup(BoneGroup_LowerBody);
            if (!group.starts_with("brutal_sprint") && !group.starts_with("runforward"))
                continue;
            const auto& nodes = body->getNodeMap();
            for (const char* name : { "Bip01 L Foot", "Bip01 R Foot" })
            {
                const auto it = nodes.find(name);
                if (it == nodes.end())
                    continue;
                auto* foot = it->second.get();
                auto paths = foot->getParentalNodePaths(body->mObjectRoot.get());
                if (paths.empty() || paths.front().size() < 4)
                    continue;
                auto& path = paths.front();
                path.pop_back();
                auto* calf = dynamic_cast<osg::MatrixTransform*>(path.back());
                path.pop_back();
                auto* thigh = dynamic_cast<osg::MatrixTransform*>(path.back());
                path.pop_back();
                if (!thigh || !calf || !Misc::StringUtils::ciEndsWith(thigh->getName(), " thigh")
                    || !Misc::StringUtils::ciEndsWith(calf->getName(), " calf"))
                    continue;

                const osg::Matrixf parent = osg::computeLocalToWorld(path);
                const osg::Matrixf upper = osg::Matrixf(thigh->getMatrix()) * parent;
                const osg::Matrixf lower = osg::Matrixf(calf->getMatrix()) * upper;
                const osg::Matrixf ankle = osg::Matrixf(foot->getMatrix()) * lower;
                const osg::Vec3f a = lower.getTrans() - upper.getTrans();
                const osg::Vec3f b = ankle.getTrans() - lower.getTrans();
                osg::Vec3f axis = a + b;
                osg::Vec3f target = axis;
                target.y() *= mDmBody.stride;
                const float length = axis.normalize();
                const float extra = target.normalize() - length;
                osg::Vec3f bend = a - axis * (a * axis);
                if (length < .001f || extra < .0001f || a.length2() < .001f || b.length2() < .001f)
                    continue;
                if (bend.normalize() < .001f)
                    bend = {};

                // Approach full extension smoothly. Keep the animated knee
                // plane and the original foot orientation through toe-off.
                const float slack = .75f * std::max(0.f, a.length() + b.length() - length);
                const float reach = length + extra * slack / (extra + slack);
                const float along = .5f * (reach + (a.length2() - b.length2()) / reach);
                const float height = std::sqrt(std::max(0.f, a.length2() - along * along));
                osg::Quat swing, hipTurn, kneeTurn;
                swing.makeRotate(axis, target);
                const osg::Vec3f knee = target * along + (swing * bend) * height;
                hipTurn.makeRotate(a, knee);
                kneeTurn.makeRotate(b, target * reach - knee);
                const osg::Matrixf newUpper = upper * osg::Matrixf::rotate(hipTurn);
                const osg::Matrixf newLower = lower * osg::Matrixf::rotate(kneeTurn);
                const auto apply = [&](osg::MatrixTransform* node, const osg::Matrixf& pose, const osg::Matrixf& base) {
                    mSprintSourcePose.emplace_back(node, node->getMatrix());
                    osg::Matrixf local = pose * osg::Matrixf::inverse(base);
                    local.setTrans(node->getMatrix().getTrans());
                    node->setMatrix(local);
                };
                apply(thigh, newUpper, parent);
                apply(calf, newLower, newUpper);
                apply(foot, ankle, newLower);
            }
            if (body->mSkeleton)
                body->mSkeleton->bumpPoseVersion();
        }
    }

    namespace
    {
        float lowKickWeight(float elevation)
        {
            return kickSmoothstep((osg::DegreesToRadians(9.3f) - elevation) / osg::DegreesToRadians(22.f));
        }

        const float levelKickElevation = osg::DegreesToRadians(11.f);

        float computeKickElevationFromPitch(float camPitch)
        {
            // Leave room for the toe below the crosshair at level aim.
            // Looking up still brings the heel up to head height.
            if (camPitch <= 0.f)
                return std::lerp(levelKickElevation, osg::DegreesToRadians(39.f),
                    kickSmoothstep(-camPitch / osg::DegreesToRadians(30.f)));

            // Once the heel reaches floor height, keep driving it forward
            // even if the player looks straight down.
            const float chest = levelKickElevation - camPitch * .05f;
            const float low = std::max(osg::DegreesToRadians(-67.f), osg::DegreesToRadians(9.3f) - camPitch * 1.12f);
            const float blend = kickSmoothstep((camPitch - osg::DegreesToRadians(22.f)) / osg::DegreesToRadians(20.f));
            return std::lerp(chest, low, blend);
        }

        struct KickPosePlan
        {
            bool valid = false;
            float pelvisYawFix = 0.f;
            osg::Vec3f pelvisShift{ 0.f, 0.f, 0.f };
            float pelvisDrop = 0.f;
            float spineLean = 0.f;
            float footPitch = 0.f;
            float straighten = 0.f;
            osg::Vec3f hip1{ 0.f, 0.f, 0.f };
            osg::Vec3f knee1{ 0.f, 0.f, 0.f };
            osg::Vec3f foot1{ 0.f, 0.f, 0.f };
            osg::Vec3f newKnee{ 0.f, 0.f, 0.f };
            osg::Vec3f newFoot{ 0.f, 0.f, 0.f };
            osg::Matrixf thighRot;
            osg::Matrixf calfRot;
            float heelWeight = 0.f;
            osg::Vec3f bootLocal{ 0.f, 0.f, 0.f };
        };

        // Build row-vector rotation matrix mapping orthonormal frame (u0, n0, v0) -> (u1, n1, v1).
        osg::Matrixf makeFrameAlignMatrix(const osg::Vec3f& u0, const osg::Vec3f& n0,
            const osg::Vec3f& u1, const osg::Vec3f& n1)
        {
            osg::Vec3f v0 = n0 ^ u0;
            osg::Vec3f v1 = n1 ^ u1;
            if (v0.normalize() < 1e-4f || v1.normalize() < 1e-4f)
                return osg::Matrixf::identity();
            // For row vectors: r_new = r_old * (F0^T * F1) where rows of F0 are u0, n0, v0.
            // So entry (i, j) = u0[i]*u1[j] + n0[i]*n1[j] + v0[i]*v1[j].
            osg::Matrixf m = osg::Matrixf::identity();
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    m(i, j) = u0[i] * u1[j] + n0[i] * n1[j] + v0[i] * v1[j];
            return m;
        }

        osg::Vec3f computeKickPelvisShift(std::string_view group, float kickTime, float currentElevRad, float heightScale)
        {
            if (group != "brutal_kick1h" && group != "brutal_kick")
                return osg::Vec3f();

            const float peakBaseElev = (group == "brutal_kick")
                ? osg::DegreesToRadians(19.5f)
                : osg::DegreesToRadians(9.3f);
            const float restFootElev = osg::DegreesToRadians(-92.f);
            const float footSpan = std::max(peakBaseElev - restFootElev, 0.1f);
            const float sFoot = std::clamp((currentElevRad - restFootElev) / footSpan, 0.10f, 1.4f);
            const float down = -osg::RadiansToDegrees(currentElevRad);
            const float deep = kickSmoothstep((down - 40.f) / 20.f);
            const float ground = kickSmoothstep((down - 40.f) / 12.f);
            const float dropEnv = kickSmoothstep((kickTime - 0.06f) / 0.16f)
                * (1.f - kickSmoothstep((kickTime - 0.48f) / 0.24f));
            const float pelvisDrop
                = (kickSmoothstep((0.68f - sFoot) / 0.45f) * 4.5f + deep * 3.5f) * heightScale * dropEnv;
            // Modest forward shift with the heel so the extended leg stays close to
            // the floor without over-lunging the pelvis or breaking anatomy.
            const float lowAdvance = ground * 7.f * heightScale * kickSmoothstep((kickTime - 0.22f) / 0.10f)
                * (1.f - kickSmoothstep((kickTime - 0.39f) / 0.14f));
            // Let the pelvis follow the drive across chest and crate height too,
            // bridging the trough between -26 and -40 degrees where lowAdvance starts.
            const float drive = kickSmoothstep((currentElevRad + osg::DegreesToRadians(42.f))
                / osg::DegreesToRadians(51.f));
            const float advance = (drive * 7.f - deep * 5.f) * heightScale * dropEnv;
            return osg::Vec3f(0.f, advance + lowAdvance, -pelvisDrop);
        }

        KickPosePlan computeKickPosePlan(std::string_view group, float kickTime, float currentElevRad,
            const osg::Vec3f& pelvis, const osg::Vec3f& lHip,
            const osg::Vec3f& rHip, const osg::Vec3f& rKnee, const osg::Vec3f& rFoot,
            const std::optional<osg::Vec3f>& rToe, float heightScale, bool recessedBody)
        {
            KickPosePlan out;
            if (group != "brutal_kick1h" && group != "brutal_kick")
                return out;

            const float peakBaseElev = (group == "brutal_kick")
                ? osg::DegreesToRadians(19.5f)
                : osg::DegreesToRadians(9.3f);
            const float restFootElev = osg::DegreesToRadians(-92.f);
            const float footSpan = std::max(peakBaseElev - restFootElev, 0.1f);
            const float sFoot = std::clamp((currentElevRad - restFootElev) / footSpan, 0.10f, 1.4f);
            const float down = -osg::RadiansToDegrees(currentElevRad);
            const float deep = kickSmoothstep((down - 40.f) / 20.f);
            const float ground = kickSmoothstep((down - 40.f) / 12.f);
            // Smoothly straighten pelvis twist & crooked roundhouse chamber as the kick aims downward.
            const float straighten = lowKickWeight(currentElevRad)
                * kickSmoothstep(kickTime / 0.12f) * (1.f - kickSmoothstep((kickTime - 0.64f) / 0.19f));
            out.straighten = straighten;

            const float dropEnv = kickSmoothstep((kickTime - 0.06f) / 0.16f)
                * (1.f - kickSmoothstep((kickTime - 0.48f) / 0.24f));
            const float highStart = osg::DegreesToRadians(9.3f);
            const float high = kickSmoothstep((currentElevRad - highStart) / (levelKickElevation - highStart));
            out.pelvisShift = computeKickPelvisShift(group, kickTime, currentElevRad, heightScale);
            out.pelvisDrop = -out.pelvisShift.z();

            // Counter-rotate authored pelvis yaw twist on low kicks so hips stay squarely forward.
            const osg::Vec3f hipLR = rHip - lHip;
            const float pelYaw = std::atan2(hipLR.y(), std::max(1.f, hipLR.x()));
            out.pelvisYawFix = -pelYaw * 0.85f * straighten;

            const osg::Quat qPel(out.pelvisYawFix, osg::Z_AXIS);
            const auto xformPel = [&](const osg::Vec3f& p) {
                return pelvis + out.pelvisShift + qPel * (p - pelvis);
            };
            const osg::Vec3f hip1 = xformPel(rHip);
            const osg::Vec3f knee1 = xformPel(rKnee);
            const osg::Vec3f foot1 = xformPel(rFoot);
            out.hip1 = hip1;
            out.knee1 = knee1;
            out.foot1 = foot1;

            const float L1 = (knee1 - hip1).length();
            const float L2 = (foot1 - knee1).length();
            if (L1 < 1.f || L2 < 1.f)
                return out;

            const osg::Vec3f fv = foot1 - hip1;
            const float D = fv.length();
            const float baseFootElev = std::atan2(fv.z(), fv.y());
            const float swing = std::max(0.f, baseFootElev - restFootElev);

            // Tuck the knee to clear the floor during the windup, but damp the
            // high knee lift on floor kicks so the shin stays below the camera.
            const float cock = deep * (1.f - 0.65f * ground) * kickSmoothstep((kickTime - 0.07f) / 0.11f)
                * (1.f - kickSmoothstep((kickTime - 0.25f) / 0.09f));
            const float sT = sFoot + cock * std::max(0.f, 0.50f - sFoot);
            const float targetFootElev = restFootElev + sT * swing;

            float dUse = D * (1.f - 0.08f * cock);
            dUse = std::clamp(dUse, std::abs(L1 - L2) + 2.f, L1 + L2 - 0.5f);

            // Extend from the right hip with a small natural outward stance. Use the
            // skeleton's hip width so this stays independent of the camera and target.
            const float hipWidth = hipLR.length();
            const float wantX = hip1.x() + hipWidth * 0.20f;
            const float footX = (foot1.x() + (wantX - foot1.x()) * straighten) * (1.f - high * dropEnv);
            const float dx = footX - hip1.x();
            const float remYZ = std::sqrt(std::max(1.f, dUse * dUse - dx * dx));
            float footY = hip1.y() + remYZ * std::cos(targetFootElev);
            float footZ = hip1.z() + remYZ * std::sin(targetFootElev);

            // Enforce floor clearance for both ankle and toe so the boot never sinks below ground.
            const float toeMargin = rToe ? std::max(0.f, foot1.z() - xformPel(*rToe).z()) : 0.f;
            const float minAnkleZ = (5.5f + std::min(toeMargin, 2.5f)) * heightScale;
            if (footZ < minAnkleZ)
            {
                footZ = minAnkleZ;
                const float dz = footZ - hip1.z();
                const float dy = std::sqrt(std::max(1.f, remYZ * remYZ - dz * dz));
                footY = hip1.y() + (std::cos(targetFootElev) >= 0.f ? dy : -dy);
            }

            // Fold the leg under the knee before driving the heel forward.
            // A rising arc catches lower shelves before the intended strike.
            const float chamberHigh = high * kickSmoothstep((kickTime - .055f) / .12f)
                * (1.f - kickSmoothstep((kickTime - .38f) / .18f));
            const float extendHigh = kickSmoothstep((kickTime - .175f) / .13f);
            const float ankleHeight = hip1.z() + (L1 + L2) * std::sin(currentElevRad) + 5.f * heightScale;
            const float chamberY = 16.f * heightScale;
            footZ += (ankleHeight - footZ) * chamberHigh;
            footY += (chamberY - footY) * chamberHigh * (1.f - extendHigh);

            // A low thrust has to come down *before* it extends and stay down
            // through the entire forward stride so it neither clips the camera
            // on windup nor lifts over a prone body at full extension.
            const float skim = kickSmoothstep((down - 36.f) / 14.f);
            const float chamber = kickSmoothstep((kickTime - 0.12f) / 0.115f)
                * (1.f - kickSmoothstep((kickTime - 0.24f) / 0.095f));
            const float descend = kickSmoothstep((kickTime - 0.15f) / 0.09f)
                * (1.f - kickSmoothstep((kickTime - 0.39f) / 0.14f));
            const float lowZ = std::max(minAnkleZ + 3.f * heightScale,
                hip1.z() + (L1 + L2) * std::sin(currentElevRad));
            footZ += (lowZ - footZ) * skim * descend;

            // Draw the heel under the knee, then drive it forward along the floor
            // only after descend has brought the boot down to ground height.
            const float stride = ground * kickSmoothstep((kickTime - 0.235f) / 0.09f)
                * (1.f - kickSmoothstep((kickTime - 0.40f) / 0.14f));
            const float lowReach = (L1 + L2) * 0.66f;
            footY += (hip1.y() + lowReach - footY) * stride;
            footY -= (L1 + L2) * skim * 0.30f * chamber;

            // Fade the high-arc chamber out before floor skimming takes over
            // so the shin never rises into the downward camera at 45-65 deg.
            const float arc = kickSmoothstep(down / 23.f)
                * (1.f - kickSmoothstep((down - 30.f) / 12.f));
            const float steep = kickSmoothstep((down - 43.f) / 10.f);
            const float chamberWeight = arc * kickSmoothstep((kickTime - 0.06f) / 0.13f)
                * (1.f - kickSmoothstep((kickTime - (0.32f - 0.13f * steep)) / (0.13f - 0.07f * steep)));
            const float drive = kickSmoothstep((kickTime - 0.15f + 0.04f * steep) / (0.14f - 0.06f * steep));
            const float reach = (L1 + L2) * (0.46f + (0.51f - 0.39f * steep) * drive);
            out.heelWeight = chamberWeight;
            footY += (reach - footY) * chamberWeight;
            footZ += (hip1.z() - 10.f * heightScale - footZ) * chamberWeight;

            // The first-person beast torso is mounted behind the eye. Bring the
            // raised foot clear of the camera in the pose itself. The leg solver
            // limits reach, so both rendering and contact use the same ankle.
            if (recessedBody)
                footY += static_cast<float>(sBeastBodyRetreat) * dropEnv;

            const osg::Vec3f wantFoot(footX, footY, footZ);
            osg::Vec3f axis = wantFoot - hip1;
            float dist = axis.normalize();
            dist = std::clamp(dist, std::abs(L1 - L2) + 1.f, L1 + L2 - 0.2f);

            // Tuck the raised knee a little closer to the body on deep kicks.
            // Seen from above it is much nearer the eye than the ankle.
            const float kneeTuck = 0.12f * kickSmoothstep((down - 58.f) / 12.f);
            osg::Vec3f sagBend(-0.085f - 0.10f * chamberWeight - kneeTuck, -axis.z(), axis.y());
            sagBend -= axis * (sagBend * axis);
            if (sagBend.normalize() < 1e-3f)
                return out;

            osg::Vec3f authAxis = foot1 - hip1;
            osg::Vec3f authBend = sagBend;
            if (authAxis.normalize() > 1e-3f)
            {
                osg::Vec3f ab = (knee1 - hip1) - authAxis * ((knee1 - hip1) * authAxis);
                if (ab.normalize() > 0.05f)
                    authBend = ab;
            }
            osg::Vec3f useBend = authBend * (1.f - straighten) + sagBend * straighten;
            useBend = useBend - axis * (useBend * axis);
            if (useBend.normalize() < 1e-3f)
                useBend = sagBend;

            const float along = 0.5f * (dist + (L1 * L1 - L2 * L2) / dist);
            const float h = std::sqrt(std::max(0.f, L1 * L1 - along * along));
            out.newKnee = hip1 + axis * along + useBend * h;
            out.newFoot = hip1 + axis * dist;

            // Compute exact frame-aligned thigh & calf rotations (removing axial roll tilt as straighten -> 1).
            osg::Vec3f oldA = knee1 - hip1;
            osg::Vec3f oldB = foot1 - knee1;
            osg::Vec3f newA = out.newKnee - hip1;
            osg::Vec3f newB = out.newFoot - out.newKnee;
            oldA.normalize();
            oldB.normalize();
            newA.normalize();
            newB.normalize();

            osg::Vec3f oldN = oldA ^ oldB;
            osg::Vec3f newN = newA ^ newB;
            if (oldN.normalize() > 0.05f && newN.normalize() > 0.05f)
            {
                if (oldN * newN < 0.f)
                    newN = -newN;
                out.thighRot = makeFrameAlignMatrix(oldA, oldN, newA, newN);
                out.calfRot = makeFrameAlignMatrix(oldB, oldN, newB, newN);
            }
            else
            {
                osg::Quat qT, qC;
                qT.makeRotate(oldA, newA);
                qC.makeRotate(oldB, newB);
                out.thighRot = osg::Matrixf::rotate(qT);
                out.calfRot = osg::Matrixf::rotate(qC);
            }

            const float liftFrac = std::clamp(swing / footSpan, 0.f, 1.f);
            out.spineLean = std::clamp((currentElevRad - peakBaseElev) * 0.14f,
                0.f, osg::DegreesToRadians(6.f)) * liftFrac;

            const float strikeEnv = kickSmoothstep((kickTime - 0.16f) / 0.10f)
                * (1.f - kickSmoothstep((kickTime - 0.44f) / 0.18f));
            out.footPitch = deep * osg::DegreesToRadians(26.f) * strikeEnv;

            // Exact boot center (midpoint of ankle & toe) matching fitProceduralKickPose().
            out.bootLocal = out.newFoot;
            if (rToe)
            {
                const osg::Vec3f toe1 = xformPel(*rToe);
                const osg::Vec3f relToe = (toe1 - foot1) * out.calfRot;
                const osg::Vec3f newToe = out.newFoot + osg::Quat(out.footPitch, osg::X_AXIS) * relToe;
                out.bootLocal = (out.newFoot + newToe) * 0.5f;
            }
            out.valid = true;
            return out;
        }
    }

    void NpcAnimation::updateProceduralKickState(float duration)
    {
        if (mBodyAwareness || mShadowOnly || mPtr != MWMechanics::getPlayer())
        {
            mKickPose.active = false;
            std::lock_guard<std::mutex> lock(mCachedKickMutex);
            mCachedKickBootWorld.reset();
            return;
        }
        std::string activeGroup;
        if (isPlaying("brutal_kick1h"))
            activeGroup = "brutal_kick1h";
        else if (isPlaying("brutal_kick"))
            activeGroup = "brutal_kick";
        else if (isPlaying("brutal_kick1h_low"))
            activeGroup = "brutal_kick1h_low";

        if (activeGroup.empty())
        {
            mKickPose.active = false;
            mKickPose.locked = false;
            mKickPose.hasStartFoot = false;
            mKickPose.group.clear();
            std::lock_guard<std::mutex> lock(mCachedKickMutex);
            mCachedKickBootWorld.reset();
            return;
        }

        const bool justStarted = !mKickPose.active || mKickPose.group != activeGroup;
        const float startTime = getStartTime(activeGroup);
        const float curTime = getCurrentTime(activeGroup);
        const float elapsed = (startTime >= 0.f && curTime >= startTime) ? (curTime - startTime) : 0.f;
        const float camPitch = mPtr.getRefData().getPosition().rot[0];

        if (justStarted)
        {
            mKickPose.active = true;
            mKickPose.locked = false;
            mKickPose.group = activeGroup;
            mKickPose.hasStartFoot = false;
            const NpcAnimation* body = (mViewMode == VM_FirstPerson && mBodyAwarenessAnimation)
                ? mBodyAwarenessAnimation.get() : this;
            if (body)
            {
                if (const auto foot = body->getBoneWorldMatrix("Bip01 R Foot"))
                {
                    const auto rootPaths = body->mObjectRoot->getParentalNodePaths();
                    if (!rootPaths.empty())
                    {
                        const osg::Matrixf rootWorld = SceneUtil::computeLocalToWorldUnmasked(rootPaths.front());
                        const osg::Vec3f footWorld = foot->getTrans();
                        osg::Vec3f bootWorld = footWorld;
                        if (const auto toe = body->getBoneWorldMatrix("Bip01 R Toe0"))
                            bootWorld = (footWorld + osg::Vec3f(toe->getTrans())) * 0.5f;
                        mKickPose.startFootLocal = bootWorld * osg::Matrixf::inverse(rootWorld);
                        mKickPose.hasStartFoot = true;
                    }
                }
            }
        }

        mKickPose.kickTime = elapsed;

        // The look angle alone sets the height. Crossing a target edge during
        // the windup must not redirect either the visible leg or its sweep.
        const float wantElev = activeGroup == "brutal_kick1h_low"
            ? osg::DegreesToRadians(-45.f) : computeKickElevationFromPitch(camPitch);
        if (justStarted)
            mKickPose.currentElevRad = wantElev;
        else if (!mKickPose.locked && elapsed < 0.34f)
        {
            const float dt = std::clamp(duration, 0.f, 0.1f);
            const float alpha = 1.f - std::exp(-22.f * dt);
            mKickPose.currentElevRad += (wantElev - mKickPose.currentElevRad) * alpha;
        }
        if (elapsed >= 0.34f)
            mKickPose.locked = true;
        mCachedKickElevRad.store(mKickPose.currentElevRad, std::memory_order_relaxed);
        updateCachedProceduralKickBoot();
    }

    void NpcAnimation::notifyKickContact()
    {
        if (mKickPose.active)
            mKickPose.locked = true;
    }

    void NpcAnimation::fitProceduralKickPose()
    {
        if (!mKickPose.active)
            return;
        if (mKickPose.group == "brutal_kick1h_low")
        {
            updateCachedProceduralKickBoot();
            return;
        }

        const auto* baseNode = mPtr.getRefData().getBaseNode();
        const float heightScale = baseNode ? std::clamp(baseNode->getScale().z(), 0.7f, 1.4f) : 1.f;

        std::array<NpcAnimation*, 3> bodies{};
        if (mViewMode == VM_FirstPerson && !useFullBodyFirstPerson())
            bodies = { mBodyAwarenessAnimation.get(), mPlayerShadowAnimation.get(), nullptr };
        else
            bodies = { this, nullptr, nullptr };

        for (auto* body : bodies)
        {
            if (!body || !body->mObjectRoot)
                continue;
            const auto group = body->getActiveGroup(BoneGroup_LowerBody);
            if (group != "brutal_kick1h" && group != "brutal_kick")
                continue;
            const auto& nodes = body->getNodeMap();
            const auto findNode = [&](const char* name) -> osg::MatrixTransform* {
                const auto it = nodes.find(name);
                return it != nodes.end() ? it->second.get() : nullptr;
            };
            auto* foot = findNode("Bip01 R Foot");
            auto* calf = findNode("Bip01 R Calf");
            auto* thigh = findNode("Bip01 R Thigh");
            if (!foot || !calf || !thigh)
                continue;
            auto* toe = findNode("Bip01 R Toe0");
            auto* pelvis = findNode("Bip01 Pelvis");
            auto* spine1 = findNode("Bip01 Spine1");
            auto* lFoot = findNode("Bip01 L Foot");
            auto* lCalf = findNode("Bip01 L Calf");
            auto* lThigh = findNode("Bip01 L Thigh");

            const auto modelMat = [&](osg::MatrixTransform* node) -> std::optional<osg::Matrixf> {
                auto paths = node->getParentalNodePaths(body->mObjectRoot.get());
                if (paths.empty())
                    return std::nullopt;
                return osg::computeLocalToWorld(paths.front());
            };
            const auto parentMat = [&](osg::MatrixTransform* node) -> std::optional<osg::Matrixf> {
                auto paths = node->getParentalNodePaths(body->mObjectRoot.get());
                if (paths.empty() || paths.front().size() < 2)
                    return std::nullopt;
                auto p = paths.front();
                p.pop_back();
                return osg::computeLocalToWorld(p);
            };

            const auto thighM = modelMat(thigh);
            const auto calfM = modelMat(calf);
            const auto footM = modelMat(foot);
            if (!thighM || !calfM || !footM)
                continue;
            const auto pelvisM = pelvis ? modelMat(pelvis) : std::nullopt;
            const auto lThighM = lThigh ? modelMat(lThigh) : std::nullopt;
            const osg::Vec3f pelPos = pelvisM ? pelvisM->getTrans() : thighM->getTrans();
            const osg::Vec3f lHipPos = lThighM
                ? lThighM->getTrans()
                : (thighM->getTrans() - osg::Vec3f(13.f * heightScale, 0.f, 0.f));
            std::optional<osg::Vec3f> toePos;
            if (toe)
                if (const auto toeM = modelMat(toe))
                    toePos = toeM->getTrans();

            const KickPosePlan plan = computeKickPosePlan(group, mKickPose.kickTime, mKickPose.currentElevRad,
                pelPos, lHipPos, thighM->getTrans(), calfM->getTrans(), footM->getTrans(), toePos, heightScale,
                body == mBodyAwarenessAnimation.get() && mBeastRace && MWMechanics::brutalDmFirstPerson());
            if (!plan.valid)
                continue;

            const bool hasPelvisAdj = pelvis
                && (plan.pelvisShift.length2() > 1e-5f || std::abs(plan.pelvisYawFix) > 1e-4f);
            const bool hasLegAdj = (plan.newKnee - plan.knee1).length2() > 1e-4f
                || (plan.newFoot - plan.foot1).length2() > 1e-4f || plan.straighten > 1e-3f;
            if (!hasPelvisAdj && !hasLegAdj && std::abs(plan.spineLean) < 1e-4f && std::abs(plan.footPitch) < 1e-4f)
                continue;

            const auto recordAndSet = [&](osg::MatrixTransform* node, const osg::Matrixf& local) {
                mKickSourcePose.emplace_back(node, node->getMatrix());
                node->setMatrix(local);
            };

            // 1. Pelvis un-twist + drop/back shift on low kicks + 2-bone IK to keep the left support foot planted.
            if (hasPelvisAdj)
            {
                std::optional<osg::Vec3f> lAnkleTarget;
                if (lFoot && lCalf && lThigh)
                    if (const auto lfM = modelMat(lFoot))
                        lAnkleTarget = lfM->getTrans();

                if (const auto pParent = parentMat(pelvis); pParent)
                {
                    const osg::Matrixf pModel = osg::Matrixf(pelvis->getMatrix()) * (*pParent);
                    const osg::Vec3f pOrigin = pModel.getTrans();
                    osg::Matrixf shifted = pModel
                        * osg::Matrixf::translate(-pOrigin)
                        * osg::Matrixf::rotate(osg::Quat(plan.pelvisYawFix, osg::Z_AXIS))
                        * osg::Matrixf::translate(pOrigin + plan.pelvisShift);
                    recordAndSet(pelvis, shifted * osg::Matrixf::inverse(*pParent));

                    if (lAnkleTarget)
                    {
                        const auto ltParent = parentMat(lThigh);
                        const auto ltM = modelMat(lThigh);
                        const auto lcM = modelMat(lCalf);
                        const auto lfM = modelMat(lFoot);
                        if (ltParent && ltM && lcM && lfM)
                        {
                            const osg::Vec3f a = lcM->getTrans() - ltM->getTrans();
                            const osg::Vec3f b = lfM->getTrans() - lcM->getTrans();
                            osg::Vec3f curAxis = a + b;
                            osg::Vec3f wantAxis = *lAnkleTarget - ltM->getTrans();
                            const float curLen = curAxis.normalize();
                            const float aLen = a.length();
                            const float bLen = b.length();
                            const float minWant = std::abs(aLen - bLen) + 0.5f;
                            const float maxWant = aLen + bLen - 0.1f;
                            const float rawWant = wantAxis.normalize();
                            const float wantLen = maxWant > minWant ? std::clamp(rawWant, minWant, maxWant) : maxWant;
                            osg::Vec3f bend = a - curAxis * (a * curAxis);
                            if (maxWant > minWant && curLen > 0.1f && aLen > 0.1f && bLen > 0.1f && bend.normalize() > 0.01f)
                            {
                                const float along = 0.5f * (wantLen + (a.length2() - b.length2()) / wantLen);
                                const float h = std::sqrt(std::max(0.f, a.length2() - along * along));
                                osg::Quat swing, hipTurn, kneeTurn;
                                swing.makeRotate(curAxis, wantAxis);
                                const osg::Vec3f newKnee = wantAxis * along + (swing * bend) * h;
                                hipTurn.makeRotate(a, newKnee);
                                kneeTurn.makeRotate(b, wantAxis * wantLen - newKnee);
                                osg::Matrixf newUpper = (*ltM) * osg::Matrixf::rotate(hipTurn);
                                newUpper.setTrans(ltM->getTrans());
                                osg::Matrixf newLower = (*lcM) * osg::Matrixf::rotate(kneeTurn);
                                newLower.setTrans(ltM->getTrans() + newKnee);
                                osg::Matrixf uLocal = newUpper * osg::Matrixf::inverse(*ltParent);
                                uLocal.setTrans(lThigh->getMatrix().getTrans());
                                osg::Matrixf lLocal = newLower * osg::Matrixf::inverse(newUpper);
                                lLocal.setTrans(lCalf->getMatrix().getTrans());
                                osg::Matrixf fLocal = (*lfM) * osg::Matrixf::inverse(newLower);
                                fLocal.setTrans(lFoot->getMatrix().getTrans());
                                recordAndSet(lThigh, uLocal);
                                recordAndSet(lCalf, lLocal);
                                recordAndSet(lFoot, fLocal);
                            }
                        }
                    }
                }
            }

            // 2. Subtle backward spine counter-lean on high kicks only.
            if (spine1 && std::abs(plan.spineLean) > 1e-4f)
            {
                if (const auto sParent = parentMat(spine1); sParent)
                {
                    const osg::Matrixf sModel = osg::Matrixf(spine1->getMatrix()) * (*sParent);
                    osg::Matrixf newSpine = sModel * osg::Matrixf::rotate(osg::Quat(plan.spineLean, osg::X_AXIS));
                    newSpine.setTrans(sModel.getTrans());
                    osg::Matrixf sLocal = newSpine * osg::Matrixf::inverse(*sParent);
                    sLocal.setTrans(spine1->getMatrix().getTrans());
                    recordAndSet(spine1, sLocal);
                }
            }

            // 3. Exact 2-bone sagittal-plane right-leg IK (straight forward knee & foot, zero leftward crook).
            if (hasLegAdj)
            {
                const auto tParent = parentMat(thigh);
                const auto curUpperM = modelMat(thigh);
                const auto curLowerM = modelMat(calf);
                if (tParent && curUpperM && curLowerM)
                {
                    osg::Matrixf newUpper = (*curUpperM) * plan.thighRot;
                    newUpper.setTrans(curUpperM->getTrans());
                    osg::Matrixf newLower = (*curLowerM) * plan.calfRot;
                    newLower.setTrans(plan.newKnee);

                    osg::Matrixf uLocal = newUpper * osg::Matrixf::inverse(*tParent);
                    uLocal.setTrans(thigh->getMatrix().getTrans());
                    osg::Matrixf lLocal = newLower * osg::Matrixf::inverse(newUpper);
                    lLocal.setTrans(calf->getMatrix().getTrans());
                    recordAndSet(thigh, uLocal);
                    recordAndSet(calf, lLocal);
                }
            }

            // 4. Lift the toe to clear the ground on a low kick.
            if (std::abs(plan.footPitch) > 1e-4f)
            {
                if (const auto fParent = parentMat(foot); fParent)
                {
                    const osg::Matrixf curFoot = osg::Matrixf(foot->getMatrix()) * (*fParent);
                    osg::Matrixf newFoot = curFoot * osg::Matrixf::rotate(osg::Quat(plan.footPitch, osg::X_AXIS));
                    newFoot.setTrans(curFoot.getTrans());
                    osg::Matrixf fLocal = newFoot * osg::Matrixf::inverse(*fParent);
                    fLocal.setTrans(foot->getMatrix().getTrans());
                    recordAndSet(foot, fLocal);
                }
            }

            if (body->mSkeleton)
                body->mSkeleton->bumpPoseVersion();
        }
        updateCachedProceduralKickBoot();
    }

    void NpcAnimation::updateCachedProceduralKickBoot()
    {
        std::optional<osg::Vec3f> cached;
        if (mKickPose.active && !mKickPose.group.empty())
        {
            osg::Vec3f bootWorld, hipWorld;
            float kickTime = 0.f, elevRad = 0.f;
            if (sampleProceduralKickBoot(bootWorld, hipWorld, kickTime, elevRad))
                cached = bootWorld;
        }
        std::lock_guard<std::mutex> lock(mCachedKickMutex);
        mCachedKickBootWorld = cached;
    }

    std::optional<osg::Vec3f> NpcAnimation::getCachedProceduralKickBoot() const
    {
        std::lock_guard<std::mutex> lock(mCachedKickMutex);
        return mCachedKickBootWorld;
    }

    bool NpcAnimation::sampleProceduralKickBoot(
        osg::Vec3f& outBootWorld, osg::Vec3f& outHipWorld, float& outKickTime, float& outElevRad) const
    {
        if (!mKickPose.active || mKickPose.group.empty())
            return false;
        const NpcAnimation* body = (mViewMode == VM_FirstPerson && !useFullBodyFirstPerson() && mBodyAwarenessAnimation)
            ? mBodyAwarenessAnimation.get() : this;
        if (!body || !body->mObjectRoot)
            return false;
        const auto rootPaths = body->mObjectRoot->getParentalNodePaths();
        if (rootPaths.empty())
            return false;
        const osg::Matrixf rootWorld = SceneUtil::computeLocalToWorldUnmasked(rootPaths.front());

        const std::string& group = mKickPose.group;
        const float time = body->getCurrentTime(group);
        if (time < 0.f)
            return false;

        const auto thighM = body->sampleBoneInModelSpace(group, "Bip01 R Thigh", time);
        const auto calfM = body->sampleBoneInModelSpace(group, "Bip01 R Calf", time);
        const auto footM = body->sampleBoneInModelSpace(group, "Bip01 R Foot", time);
        if (!thighM || !calfM || !footM)
            return false;
        std::optional<osg::Vec3f> toePos;
        if (const auto toeM = body->sampleBoneInModelSpace(group, "Bip01 R Toe0", time))
            toePos = toeM->getTrans();

        const auto* baseNode = mPtr.getRefData().getBaseNode();
        const float heightScale = baseNode ? std::clamp(baseNode->getScale().z(), 0.7f, 1.4f) : 1.f;
        const osg::Vec3f hip = thighM->getTrans();
        const osg::Vec3f knee = calfM->getTrans();
        const osg::Vec3f foot = footM->getTrans();
        const auto pelvisM = body->sampleBoneInModelSpace(group, "Bip01 Pelvis", time);
        const auto lThighM = body->sampleBoneInModelSpace(group, "Bip01 L Thigh", time);
        const osg::Vec3f pelPos = pelvisM ? osg::Vec3f(pelvisM->getTrans()) : hip;
        const osg::Vec3f lHipPos = lThighM ? osg::Vec3f(lThighM->getTrans()) : (hip - osg::Vec3f(13.f * heightScale, 0.f, 0.f));

        const KickPosePlan plan = computeKickPosePlan(
            group, mKickPose.kickTime, mKickPose.currentElevRad, pelPos, lHipPos, hip, knee, foot, toePos, heightScale,
            body == mBodyAwarenessAnimation.get() && mBeastRace && MWMechanics::brutalDmFirstPerson());

        const osg::Vec3f hipLocal = plan.valid ? plan.hip1 : hip;
        osg::Vec3f bootLocal = plan.valid ? plan.bootLocal : (toePos ? (foot + *toePos) * 0.5f : foot);

        // Match the 0.25s sineOut animation entry blend when smooth transitions are enabled.
        if (Settings::game().mSmoothAnimTransitions && mKickPose.hasStartFoot && mKickPose.kickTime < 0.25f)
        {
            const float u = std::clamp(mKickPose.kickTime / 0.25f, 0.f, 1.f);
            // The procedural heel path is applied after the authored pose
            // blend. Only blend the part that still follows that animation.
            const float w = std::lerp(std::sin(u * osg::PI_2f), 1.f, plan.heelWeight);
            bootLocal = mKickPose.startFootLocal * (1.f - w) + bootLocal * w;
        }

        outHipWorld = hipLocal * rootWorld;
        outBootWorld = bootLocal * rootWorld;
        outKickTime = mKickPose.kickTime;
        outElevRad = mKickPose.currentElevRad;
        return true;
    }

    void NpcAnimation::updateDmBodyMechanics(float duration)
    {
        mDmBody.stepAdvanced = false;
        const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
        const MWBase::World* world = MWBase::Environment::get().getWorld();
        const bool eligible = !mBodyAwareness && mViewMode == VM_FirstPerson && !useFullBodyFirstPerson()
            && mPtr == MWMechanics::getPlayer() && MWMechanics::brutalDmFirstPerson()
            && mNpcType != Type_Werewolf && mDmInput.mValid && !stats.isDead() && !stats.getKnockedDown();
        if (!eligible)
        {
            resetDmBodyState();
            return;
        }

        const float dt = std::clamp(duration, 0.f, 0.25f);
        mDmBody.active = true;
        mDmBody.idleLoopTime += dt;

        const osg::Vec3f curWorldPos = mPtr.getRefData().getPosition().asVec3();
        bool teleported = false;
        if (mDmBody.hasPrevWorldPos && dt > 1e-4f)
        {
            const osg::Vec3f delta = curWorldPos - mDmBody.prevWorldPos;
            if (delta.length() >= 100.f)
                teleported = true;
        }
        mDmBody.prevWorldPos = curWorldPos;
        mDmBody.hasPrevWorldPos = true;

        const float cameraYaw = mPtr.getRefData().getPosition().rot[2];
        const float cameraPitch = mPtr.getRefData().getPosition().rot[0];
        if (teleported)
        {
            mDmBody.yawInitialized = false;
            mDmBody.moving = false;
            mDmBody.halfStepTail = false;
            mDmBody.releaseGraceTimer = 0.f;
        }
        const bool swimming = world->isSwimming(mPtr) && !world->isFlying(mPtr);
        const bool flying = world->isFlying(mPtr);
        const bool kicking = isPlaying("brutal_kick") || isPlaying("brutal_kick1h") || isPlaying("brutal_kick1h_low");
        const bool lowerOverride = !mDmInput.mGrounded || swimming || flying || kicking
            || stats.mBrutalSlidePhase != 0 || stats.mBrutalSlideBlocked || stats.mBrutalSlideBlend > 0.f
            || stats.mBrutalClinchActive || stats.mBrutalClinchBlendOut > 0.f
            || isPlaying("brutal_backstab_in") || isPlaying("brutal_backstab_idle")
            || isPlaying("brutal_backstab_out") || isPlaying("brutal_backstab_cancel")
            || isPlaying("brutal_impale_sword") || isPlaying("brutal_dagger_throw")
            || isPlayingGroundFinisher();
        const bool sneaking = !kicking && stats.getStance(MWMechanics::CreatureStats::Stance_Sneak)
            && !swimming && !flying;

        // 1. Half-step, alternating foot phase, and 8-way direction state machine
        //    (Dark Messiah server.dll FUN_224362c0 & FUN_2240fbb0)
        const auto clipDurationFor = [&](int gait, int sector) -> float {
            if (mBodyAwarenessAnimation)
            {
                const bool armed = stats.getDrawState() == MWMechanics::DrawState::Weapon;
                const std::string group = resolveDmLocomotionGroup(*mBodyAwarenessAnimation, gait, sector, armed);
                if (!group.empty())
                {
                    const float l0 = mBodyAwarenessAnimation->getTextKeyTime(group, "loop start");
                    const float l1 = mBodyAwarenessAnimation->getTextKeyTime(group, "loop stop");
                    if (l0 >= 0.f && l1 > l0 + 0.05f)
                        return l1 - l0;
                    const float s0 = mBodyAwarenessAnimation->getStartTime(group);
                    const float s1 = mBodyAwarenessAnimation->getTextKeyTime(group, "stop");
                    if (s0 >= 0.f && s1 > s0 + 0.05f)
                        return s1 - s0;
                }
            }
            if (gait == 0)
                return 23.f / 24.f;
            if (gait == 3)
                return 25.f / 24.f;
            return 20.f / 24.f;
        };

        const auto updateStopTarget = [&](float cyc, int gait, bool isBack) {
            // Exact bucket logic from server.dll FUN_224362c0 lines 152-185:
            // Walk lands on Middle at 0.50/1.00 with 2.0s revert timer; Run/Sprint/Sneak
            // land on RightFoot/LeftFoot at 0.25/0.75 (inverted when moving backward).
            mDmBody.pendingRevertTimer = -1.f;
            if (cyc < 0.25f)
            {
                mDmBody.stopTargetCycle = 0.25f;
                mDmBody.pendingIdleFoot = isBack ? DmIdleFoot::LeftFoot : DmIdleFoot::RightFoot;
            }
            else if (cyc < 0.50f)
            {
                if (gait == 0)
                {
                    mDmBody.stopTargetCycle = 0.50f;
                    mDmBody.pendingIdleFoot = DmIdleFoot::Middle;
                    mDmBody.pendingRevertTimer = 2.0f;
                }
                else
                {
                    mDmBody.stopTargetCycle = 0.75f;
                    mDmBody.pendingIdleFoot = isBack ? DmIdleFoot::RightFoot : DmIdleFoot::LeftFoot;
                }
            }
            else if (cyc < 0.75f)
            {
                mDmBody.stopTargetCycle = 0.75f;
                mDmBody.pendingIdleFoot = isBack ? DmIdleFoot::RightFoot : DmIdleFoot::LeftFoot;
            }
            else
            {
                if (gait == 0)
                {
                    mDmBody.stopTargetCycle = 1.0f;
                    mDmBody.pendingIdleFoot = DmIdleFoot::Middle;
                    mDmBody.pendingRevertTimer = 2.0f;
                }
                else
                {
                    mDmBody.stopTargetCycle = 0.25f;
                    mDmBody.pendingIdleFoot = isBack ? DmIdleFoot::LeftFoot : DmIdleFoot::RightFoot;
                }
            }
        };

        // Ease the change in reach when gaining or losing Fortify Speed mid-step.
        const float stride = mDmInput.mHasMoveInput ? mDmInput.mStride : 1.f;
        if (mDmBody.stride != stride)
            mDmBody.stride += (stride - mDmBody.stride) * (1.f - std::exp(-20.f * dt));
        if (lowerOverride)
        {
            mDmBody.stride = 1.f;
            mDmBody.moving = false;
            mDmBody.halfStepTail = false;
            mDmBody.halfStepTailAge = 0.f;
            mDmBody.releaseGraceTimer = 0.f;
            mDmBody.stopTargetCycle = -1.f;
            mDmBody.revertIdleTimer = -1.f;
            mDmBody.middleToLeftTime = 0.f;
            mDmBody.turningInPlace = false;
            mDmBody.turnDelta = 0.f;
            mDmBody.turnProgress = 0.f;
            mDmBody.turnAnimCycle = 0.f;
            if (kicking)
            {
                // Right-leg kicks plant back into left-foot-forward stance; sync
                // idleFoot so finishing a kick never swaps legs back to RightFoot.
                mDmBody.idleFoot = DmIdleFoot::LeftFoot;
                mDmBody.savedCycle = 0.75f;
            }
        }
        else if (mDmInput.mHasMoveInput)
        {
            mDmBody.releaseGraceTimer = 0.11f;
            const float targetMoveYawDeg
                = osg::RadiansToDegrees(std::atan2(-mDmInput.mMoveX, mDmInput.mMoveY));
            const int curDirY = mDmInput.mMoveY > 0.1f ? 1 : (mDmInput.mMoveY < -0.1f ? -1 : 0);
            const float wrapped = std::fmod(targetMoveYawDeg + 360.f + 22.5f, 360.f);
            const int curSector = static_cast<int>(wrapped / 45.f) & 7;
            const bool isBack = curDirY < 0;

            if (!mDmBody.moving)
            {
                // Starting from idle: restore savedCycle and flip +0.5 on Forward<->Backward reversal
                // (server.dll FUN_2240fbb0 lines 501-509).
                float startCycle = mDmBody.savedCycle;
                if (mDmBody.lastMoveDirY != 0 && curDirY != 0 && mDmBody.lastMoveDirY * curDirY < 0)
                {
                    startCycle += 0.5f;
                    if (startCycle >= 1.0f)
                        startCycle -= 1.0f;
                }
                mDmBody.cycle = std::clamp(startCycle, 0.f, 0.9999f);
                mDmBody.moveYawDeg = targetMoveYawDeg;
                mDmBody.moving = true;
                mDmBody.halfStepTail = false;
                mDmBody.halfStepTailAge = 0.f;
                mDmBody.revertIdleTimer = -1.f;
                mDmBody.middleToLeftTime = 0.f;
            }
            else
            {
                // Mid-stride reversal between forward and backward hemispheres keeps foot phase continuous.
                if (mDmBody.lastMoveDirY != 0 && curDirY != 0 && mDmBody.lastMoveDirY * curDirY < 0)
                {
                    mDmBody.cycle += 0.5f;
                    if (mDmBody.cycle >= 1.0f)
                        mDmBody.cycle -= 1.0f;
                }
                mDmBody.moveYawDeg = targetMoveYawDeg;
                mDmBody.halfStepTail = false;
                mDmBody.halfStepTailAge = 0.f;
            }

            if (curDirY != 0)
                mDmBody.lastMoveDirY = curDirY;
            // Keep the cadence through release grace and the final planted half-step.
            mDmBody.cadence = mDmInput.mCadence;
            mDmBody.lastGait = mDmInput.mGait;
            mDmBody.lastSector = curSector;

            const float prevCycle = mDmBody.cycle;
            const float clipDur = std::max(clipDurationFor(mDmBody.lastGait, mDmBody.lastSector), 0.1f);
            const float deltaCycle = dt * mDmBody.cadence / clipDur;
            const float rawNext = prevCycle + deltaCycle;
            mDmBody.cycle = std::fmod(rawNext, 1.0f);
            if (deltaCycle > 0.f)
            {
                mDmBody.stepAdvanced = true;
                mDmBody.stepPrevCycle = prevCycle;
                mDmBody.stepNextCycle = rawNext;
            }
            updateStopTarget(mDmBody.cycle, mDmBody.lastGait, isBack);
        }
        else if (mDmBody.moving)
        {
            // While horizontal momentum is still decelerating (PlayerKinetics / smooth movement)
            // or within the brief key-spam grace window, keep running continuously (matching
            // Dark Messiah's velocity-driven PLAYER_WALK -> PLAYER_IDLE handoff). Once momentum
            // drops below the stop threshold, finish the half-step cleanly to stopTargetCycle.
            if (mDmBody.releaseGraceTimer > 0.f)
                mDmBody.releaseGraceTimer = std::max(0.f, mDmBody.releaseGraceTimer - dt);
            const bool coasting = mDmBody.releaseGraceTimer > 0.f;
            if (coasting)
            {
                mDmBody.halfStepTail = false;
                mDmBody.halfStepTailAge = 0.f;
                const float prevCycle = mDmBody.cycle;
                const float clipDur = std::max(clipDurationFor(mDmBody.lastGait, mDmBody.lastSector), 0.1f);
                const float deltaCycle = dt * mDmBody.cadence / clipDur;
                const float rawNext = prevCycle + deltaCycle;
                mDmBody.cycle = std::fmod(rawNext, 1.0f);
                if (deltaCycle > 0.f)
                {
                    mDmBody.stepAdvanced = true;
                    mDmBody.stepPrevCycle = prevCycle;
                    mDmBody.stepNextCycle = rawNext;
                }
                updateStopTarget(mDmBody.cycle, mDmBody.lastGait, mDmBody.lastMoveDirY < 0);
            }
            else
            {
                mDmBody.halfStepTail = true;
                mDmBody.halfStepTailAge += dt;

                const float prevCycle = mDmBody.cycle;
                const float clipDur = std::max(clipDurationFor(mDmBody.lastGait, mDmBody.lastSector), 0.1f);
                const float deltaCycle = dt * mDmBody.cadence / clipDur;
                const float rawNext = prevCycle + deltaCycle;
                const float target = mDmBody.stopTargetCycle;
                bool finished = (target < 0.f) || (mDmBody.halfStepTailAge >= 0.65f);
                if (!finished)
                {
                    const float requiredRaw = target > prevCycle ? target : (target + 1.0f);
                    if (rawNext >= requiredRaw)
                        finished = true;
                }

                if (deltaCycle > 0.f)
                {
                    mDmBody.stepAdvanced = true;
                    mDmBody.stepPrevCycle = prevCycle;
                    mDmBody.stepNextCycle = finished && target >= 0.f
                        ? (target > prevCycle ? target : (target + 1.0f))
                        : rawNext;
                }

                if (finished)
                {
                    mDmBody.moving = false;
                    mDmBody.halfStepTail = false;
                    mDmBody.halfStepTailAge = 0.f;
                    const float landed = (target >= 0.999f || target < 0.f) ? 0.f : target;
                    mDmBody.savedCycle = landed;
                    mDmBody.cycle = landed;
                    mDmBody.stopTargetCycle = -1.f;
                    mDmBody.idleFoot = mDmBody.pendingIdleFoot;
                    mDmBody.revertIdleTimer = mDmBody.pendingRevertTimer;
                    mDmBody.pendingRevertTimer = -1.f;
                    mDmBody.middleToLeftTime = 0.f;
                    mDmBody.idleLoopTime = 0.f;
                }
                else
                {
                    mDmBody.cycle = std::fmod(rawNext, 1.0f);
                }
            }
        }
        else
        {
            // Standing idle: handle 2.0s Middle -> MiddleToLeft -> LeftFoot revert
            // (server.dll FUN_224362c0 lines 101-118).
            if (sneaking)
            {
                mDmBody.revertIdleTimer = -1.f;
                if (mDmBody.idleFoot == DmIdleFoot::MiddleToLeft)
                {
                    mDmBody.idleFoot = DmIdleFoot::LeftFoot;
                    mDmBody.savedCycle = 0.75f;
                    mDmBody.middleToLeftTime = 0.f;
                }
            }
            else if (mDmBody.idleFoot == DmIdleFoot::Middle && mDmBody.revertIdleTimer >= 0.f)
            {
                mDmBody.revertIdleTimer -= dt;
                if (mDmBody.revertIdleTimer <= 0.f)
                {
                    mDmBody.revertIdleTimer = -1.f;
                    mDmBody.idleFoot = DmIdleFoot::MiddleToLeft;
                    mDmBody.middleToLeftTime = 0.f;
                }
            }
            else if (mDmBody.idleFoot == DmIdleFoot::MiddleToLeft)
            {
                mDmBody.middleToLeftTime += dt;
                float transDur = 0.5f;
                if (mBodyAwarenessAnimation && mBodyAwarenessAnimation->hasAnimation("brutal_idle_middle_to_leftfoot"))
                {
                    const float s0 = mBodyAwarenessAnimation->getStartTime("brutal_idle_middle_to_leftfoot");
                    const float s1 = mBodyAwarenessAnimation->getTextKeyTime("brutal_idle_middle_to_leftfoot", "stop");
                    if (s1 > s0 + 0.05f)
                        transDur = s1 - s0;
                }
                if (mDmBody.middleToLeftTime >= transDur)
                {
                    mDmBody.idleFoot = DmIdleFoot::LeftFoot;
                    mDmBody.savedCycle = 0.75f;
                    mDmBody.middleToLeftTime = 0.f;
                    mDmBody.idleLoopTime = 0.f;
                }
            }
        }

        // 2. Body & camera yaw separation (Dark Messiah server.dll FUN_22436e10)
        //    Legs stay planted while standing idle until angle threshold (90 deg normal,
        //    45 deg when looking down > 60 deg) or movement/action begins.
        if (!mDmBody.yawInitialized)
        {
            mDmBody.yawInitialized = true;
            mDmBody.feetYaw = cameraYaw;
            mDmBody.currentArmWorldYaw = cameraYaw;
            mDmBody.plantedGuardYaw = 0.f;
            mDmBody.turnDelta = 0.f;
            mDmBody.turnProgress = 0.f;
            mDmBody.turningInPlace = false;
            mDmBody.turnAnimCycle = 0.f;
            mDmBody.legsYawOffset = 0.f;
            mDmBody.bodyYaw = 0.f;
            mDmBody.armYawOffset = 0.f;
        }

        const bool canLockLegs = !lowerOverride && !mDmBody.moving && !sneaking && !mDmInput.mActionBlocked;
        if (!canLockLegs)
        {
            // Player started moving, sneaking, attacking, kicking, or left ground:
            // legs catch up quickly to camera yaw.
            const float currentLegsWorld = wrapAnglePi(mDmBody.feetYaw + mDmBody.turnProgress);
            mDmBody.turnDelta = 0.f;
            mDmBody.turnProgress = 0.f;
            mDmBody.turningInPlace = false;
            mDmBody.turnAnimCycle = 0.f;
            if (lowerOverride || dt <= 0.f)
                mDmBody.feetYaw = cameraYaw;
            else
            {
                const float diff = wrapAnglePi(cameraYaw - currentLegsWorld);
                const float alpha = 1.f - std::exp(-18.f * dt);
                mDmBody.feetYaw = wrapAnglePi(currentLegsWorld + diff * alpha);
                if (std::abs(wrapAnglePi(cameraYaw - mDmBody.feetYaw)) < 0.002f)
                    mDmBody.feetYaw = cameraYaw;
            }
        }
        else
        {
            const float normalTurnThresh = osg::DegreesToRadians(90.f);     // mm_player_angle_for_turn
            const float specialPitchThresh = osg::DegreesToRadians(60.f);   // mm_player_pitch_for_special_turn
            const float specialTurnThresh = osg::DegreesToRadians(45.f);    // mm_player_angle_for_special_turn
            const float maxAngleNoTurn = osg::DegreesToRadians(100.f);      // mm_player_max_angle_no_turn
            constexpr float timeToTurn = 0.5f;                                  // mm_player_time_to_turn
            constexpr float timeToTurnFast = 0.1f;                              // mm_player_time_to_turn_fast

            float angleDiff = wrapAnglePi(cameraYaw - mDmBody.feetYaw);
            const float absDiff = std::abs(angleDiff);
            if (!mDmBody.turningInPlace)
            {
                const float thresh = cameraPitch > specialPitchThresh ? specialTurnThresh : normalTurnThresh;
                if (absDiff >= thresh)
                {
                    mDmBody.turnDelta = angleDiff;
                    mDmBody.turnProgress = 0.f;
                    mDmBody.turnAnimCycle = 0.f;
                    mDmBody.turningInPlace = true;
                    mDmBody.turnRight = angleDiff > 0.f;
                }
            }
            else
            {
                // Keep tracking further camera rotation in the same turn direction (FUN_22436e10 lines 129-165).
                const bool reversed = angleDiff * mDmBody.turnDelta < 0.f;
                const bool caughtUp = reversed || std::abs(angleDiff) < std::abs(mDmBody.turnProgress);
                if (caughtUp)
                    mDmBody.turnDelta = mDmBody.turnProgress;
                else
                    mDmBody.turnDelta = angleDiff;

                const float turnDur = absDiff < maxAngleNoTurn ? timeToTurn : timeToTurnFast;
                if (!caughtUp)
                {
                    mDmBody.turnProgress += (dt / turnDur) * mDmBody.turnDelta;
                    if (std::abs(mDmBody.turnProgress) > std::abs(mDmBody.turnDelta))
                        mDmBody.turnProgress = mDmBody.turnDelta;
                }

                const float ratio = std::abs(mDmBody.turnDelta) > 1e-4f
                    ? std::clamp(mDmBody.turnProgress / mDmBody.turnDelta, 0.f, 1.f)
                    : 1.f;
                if (ratio > mDmBody.turnAnimCycle)
                    mDmBody.turnAnimCycle = ratio;

                if (std::abs(mDmBody.turnProgress) >= std::abs(mDmBody.turnDelta))
                {
                    mDmBody.feetYaw = wrapAnglePi(mDmBody.feetYaw + mDmBody.turnDelta);
                    mDmBody.turnDelta = 0.f;
                    mDmBody.turnProgress = 0.f;
                    mDmBody.turningInPlace = false;
                    mDmBody.turnAnimCycle = 0.f;
                }
            }
        }

        const float currentLegsWorld = wrapAnglePi(mDmBody.feetYaw + mDmBody.turnProgress);
        const float legsOffset = wrapAnglePi(cameraYaw - currentLegsWorld);
        mDmBody.legsYawOffset = legsOffset;

        // Upper torso traces camera up to Dark Messiah's player_basic.mdl body_yaw range (+-47.71 deg).
        const float maxBodyYaw = osg::DegreesToRadians(47.71f);
        mDmBody.bodyYaw = std::clamp(legsOffset, -maxBodyYaw, maxBodyYaw);

        // 3. First-person arms yaw follow (Dark Messiah server.dll FUN_223dc520)
        const bool stormCover = getActiveGroup(BoneGroup_RightArm) == "idlestorm";
        const float targetArmFactor = targetFirstPersonArmYawFactor();
        float targetArmOffset = legsOffset * (1.f - targetArmFactor);
        // A planted guard leaves part of the turn in the shoulders. Ease out just
        // that offset on the first step, keeping new camera turns responsive.
        const bool guarding = mDmInput.mBlocking && !lowerOverride && !mDmInput.mActionBlocked;
        if (guarding && mDmBody.moving)
            targetArmOffset = mDmBody.plantedGuardYaw * std::exp(-12.f * dt);
        mDmBody.plantedGuardYaw = guarding ? targetArmOffset : 0.f;
        const float targetArmWorldYaw = wrapAnglePi(cameraYaw - targetArmOffset);
        const float armInterpRate = stormCover ? 8.5f : (targetArmFactor >= 0.999f ? 32.f : 20.f);
        const float armDelta = wrapAnglePi(targetArmWorldYaw - mDmBody.currentArmWorldYaw);
        const float armAlpha = dt > 0.f ? (1.f - std::exp(-armInterpRate * dt)) : 1.f;
        mDmBody.currentArmWorldYaw = wrapAnglePi(mDmBody.currentArmWorldYaw + armDelta * armAlpha);
        const float rawArmOffset = wrapAnglePi(cameraYaw - mDmBody.currentArmWorldYaw);
        const float maxArmYawOffset = osg::DegreesToRadians(stormCover ? 14.f : 45.f);
        mDmBody.armYawOffset = std::abs(rawArmOffset) > 1e-4f
            ? std::clamp(rawArmOffset, -maxArmYawOffset, maxArmYawOffset)
            : 0.f;
    }

    osg::Vec3f NpcAnimation::runAnimation(float timepassed)
    {
        restoreTransientPose();
        updateActorPose(timepassed);
        updateWeaponBlood(timepassed);
        if(mDecapitationRenderPrewarm)
        {
            mDecapitationRenderPrewarm->update();
            if(mDecapitationRenderPrewarm->drawn())
            {++mDecapitationWarmDrawn;mDecapitationRenderPrewarm.reset();}
            else if(mDecapitationRenderPrewarm->timedOut())
            {++mDecapitationWarmTimedOut;mDecapitationRenderPrewarm.reset();}
        }
        osg::Vec3f ret = Animation::runAnimation(timepassed);
        if (auto* mount = dynamic_cast<ThrownWeaponMount*>(getWeaponNode()))
            mount->update(getCurrentTime("throwweapon"));
        if (mViewMode == VM_FirstPerson && !useFullBodyFirstPerson())
        {
            const auto* state = mObjectRoot->getStateSet();
            const bool overlay = state && state->useRenderBinDetails() && state->getBinName() == "DepthClear";
            if (overlay == (isPlaying("brutal_backstab_out") || isPlaying("brutal_impale_sword")
                    || isPlayingGroundFinisher() || isPlayingSwimArms()))
                setRenderBin();
        }
        updateNpcGuardPose(timepassed);
        updateNpcTwoHandGuardPose(timepassed);

        // Script-spawned ragdolls can sleep before the death animation
        // disables blinking. Freeze the same face that the snapshot captures.
        if (!mRagdollAsleep)
            mHeadAnimationTime->update(timepassed);

        if (mFirstPersonNeckController)
        {
            if (mAccurateAiming)
                mAimingFactor = 1.f;
            else
                mAimingFactor = std::max(0.f, mAimingFactor - timepassed * 0.5f);

            const bool dmFirstPerson = mNpcType != Type_Werewolf && MWMechanics::brutalDmFirstPerson();
            float rotateFactor = useFullBodyFirstPerson() || dmFirstPerson
                ? 1.f
                : 0.75f + 0.25f * mAimingFactor;

            mFirstPersonNeckController->setRotate(
                osg::Quat(mGroundFinisherPitch.value_or(mPtr.getRefData().getPosition().rot[0] * rotateFactor),
                    osg::Vec3f(-1, 0, 0)));
            if (useFullBodyFirstPerson())
            {
                resetDmBodyState();
                mSwimCameraPivotBlend = 0.f;
                mSlideCameraPivotBlend = 0.f;
                mArmPitchFactor = 1.f;
                mArmPitchFactorInitialized = false;
                mFirstPersonNeckController->setPivotTarget(nullptr, 0.f);
                mFirstPersonNeckController->setPostPivotOffset(osg::Vec3f());
                mFirstPersonNeckController->setRotationPivot(
                    osg::Vec3f(0.f, Settings::game().mFirstPersonBodyForward.get(), 124.f + mFirstPersonOffset.z()));
                for (auto& ctrl : mFirstPersonArmPitchControllers)
                    if (ctrl)
                        ctrl->setEnabled(false);
                if (mShieldElbowController)
                    mShieldElbowController->setEnabled(false);
            }
            else if (dmFirstPerson)
            {
                // The imported rig supplies its source-derived base eye. CameraAdd
                // is an absolute offset about this pivot on land, including during pitch.
                // While swimming, pitch around the eye node itself so looking down on
                // the surface does not dip the eye below the water plane; arms rotate
                // around the same pivot and stay identically framed.
                const auto& stats = mPtr.getClass().getCreatureStats(mPtr);
                const MWBase::World* world = MWBase::Environment::get().getWorld();
                const bool swimPivot = !stats.isDead() && world->isSwimming(mPtr) && !world->isFlying(mPtr);
                constexpr float blendDuration = 0.25f;
                const float step = std::max(0.f, timepassed) / blendDuration;
                mSwimCameraPivotBlend = swimPivot ? std::min(1.f, mSwimCameraPivotBlend + step)
                                                  : std::max(0.f, mSwimCameraPivotBlend - step);
                const float w = mSwimCameraPivotBlend * mSwimCameraPivotBlend * (3.f - 2.f * mSwimCameraPivotBlend);
                const bool slidePivot = !stats.isDead() && stats.mBrutalSlideLow && stats.mBrutalSlidePhase != 0;
                if (slidePivot)
                {
                    const float u = std::clamp(stats.mBrutalSlideBlend, 0.f, 1.f);
                    mSlideCameraPivotBlend = u * u * (3.f - 2.f * u);
                }
                else
                {
                    mSlideCameraPivotBlend = std::max(0.f, mSlideCameraPivotBlend - std::max(0.f, timepassed) / 0.30f);
                }
                if (useStableCrossbowCamera())
                {
                    const osg::Vec3f pivot = mStableCrossbowEyeLocal - sCrossbowDmPivotDelta;
                    const float pitch = mGroundFinisherPitch.value_or(mPtr.getRefData().getPosition().rot[0]);
                    const osg::Quat rot(pitch, osg::Vec3f(-1, 0, 0));
                    const osg::Vec3f rotatedEye
                        = (mStableCrossbowEyeLocal - pivot) * osg::Matrixf::rotate(rot) + pivot;
                    const osg::Vec3f eyeDelta = rotatedEye - mStableCrossbowEyeLocal;
                    const float slideLock
                        = (mSlideCameraPivotBlend > 0.f && eyeDelta.y() > 0.f) ? mSlideCameraPivotBlend : 0.f;
                    const float swimLift = (w > 0.f && eyeDelta.z() < 0.f)
                        ? (-eyeDelta.z() * w * std::max(0.f, 1.f - slideLock))
                        : 0.f;
                    mFirstPersonNeckController->setRotationPivot(pivot);
                    mFirstPersonNeckController->setPostPivotOffset(osg::Vec3f(
                        sDmEyeXY.x() - mStableCrossbowEyeLocal.x() - eyeDelta.x() * slideLock,
                        sDmEyeXY.y() - mStableCrossbowEyeLocal.y() - eyeDelta.y() * slideLock,
                        swimLift - eyeDelta.z() * slideLock));
                    mFirstPersonNeckController->setPivotTarget(nullptr, 0.f);
                }
                else
                {
                    if (const auto* pivot = dynamic_cast<const osg::MatrixTransform*>(getNode("Brutal Camera Pivot")))
                        mFirstPersonNeckController->setRotationPivot(pivot->getMatrix().getTrans());
                    mFirstPersonNeckController->setPostPivotOffset(osg::Vec3f());
                    mFirstPersonNeckController->setPivotTarget(getNode("Camera"), w, mSlideCameraPivotBlend);
                }

                updateDmBodyMechanics(timepassed);

                const float pitch = mPtr.getRefData().getPosition().rot[0];
                bool restShield;
                const float target = targetFirstPersonArmPitchFactor(pitch, restShield);
                if (!mArmPitchFactorInitialized)
                {
                    mArmPitchFactor = target;
                    mArmPitchFactorInitialized = true;
                }
                else
                {
                    // Smooth exponential blend between passive/idle look-down attenuation (0.4)
                    // and active aim/attack pitch (1.0) without abrupt velocity knees.
                    const float rate = target > mArmPitchFactor ? 10.f : 5.f;
                    const float alpha = 1.f - std::exp(-rate * std::max(0.f, timepassed));
                    mArmPitchFactor += (target - mArmPitchFactor) * alpha;
                    if (std::abs(target - mArmPitchFactor) < 1e-3f)
                        mArmPitchFactor = target;
                }
                // The full-body get-up ends with the hands low. Bring both arms
                // back around the same pivot so a two-handed grip stays intact.
                mStandUpArmLowering = std::max(0.f, mStandUpArmLowering - std::max(timepassed, 0.f) / .24f);
                const float armDrop = mStandUpArmLowering * mStandUpArmLowering * (3.f - 2.f * mStandUpArmLowering);
                const float startAngle = hasPairedViewmodel() || hasPolearmViewmodel() ? 64.f : 35.f;
                const float deltaPitch = osg::DegreesToRadians(startAngle) * armDrop - (1.f - mArmPitchFactor) * pitch;
                const float armYaw = mDmBody.active ? mDmBody.armYawOffset : 0.f;
                const bool rotateArms = std::abs(deltaPitch) > 1e-4f || std::abs(armYaw) > 1e-4f;
                // First undo camera pitch in actor-local X, then lag arms around vertical Z.
                const osg::Quat armAdjust
                    = osg::Quat(deltaPitch, osg::Vec3f(-1, 0, 0)) * osg::Quat(armYaw, osg::Vec3f(0, 0, 1));
                const auto strikeView = mViewmodelSet == BrutalViewmodel_ShortBladeShield
                    ? getAttackView() : std::nullopt;
                const float shieldStep = std::max(timepassed, 0.f) / .20f;
                mShieldAttackBlend = std::clamp(mShieldAttackBlend + (strikeView ? shieldStep : -shieldStep), 0.f, 1.f);
                osg::Quat leftAdjust = armAdjust;
                if (mShieldElbowController)
                {
                    mShieldRestBlend = std::clamp(mShieldRestBlend + (restShield ? shieldStep : -shieldStep), 0.f, 1.f);
                    const float weight = mShieldRestBlend * mShieldRestBlend * (3.f - 2.f * mShieldRestBlend);
                    const float lag = std::max(-deltaPitch, 0.f) * weight;
                    mShieldElbowController->setEnabled(lag > 1e-4f);
                    if (lag > 1e-4f)
                    {
                        // Open the elbow a little as the arm swings out. A tall
                        // shield needs to follow more of the downward look.
                        const float tall = std::clamp((mShieldHeight - 40.f) / 30.f, 0.f, 1.f);
                        const osg::Quat lower(-lag * (.44f + .50f * tall), osg::X_AXIS);
                        const osg::Quat look(-pitch, osg::X_AXIS);
                        const osg::Quat outward(.36f * lag, osg::Z_AXIS);
                        leftAdjust = lower * armAdjust * look.inverse() * outward * look;
                        mShieldElbowController->setRotate(osg::Quat(.32f * lag, osg::Z_AXIS));
                    }
                }
                for (auto& ctrl : mFirstPersonArmPitchControllers)
                {
                    if (!ctrl)
                        continue;
                    const bool left = ctrl == mFirstPersonArmPitchControllers[0];
                    const bool shield = left && mShieldAttackBlend > 0.f;
                    ctrl->setEnabled(rotateArms || shield);
                    if (!shield)
                    {
                        if (left)
                            ctrl->setPostPivotOffset({});
                        if (rotateArms)
                            ctrl->setRotate(left ? leftAdjust : armAdjust);
                        continue;
                    }
                    // Turn the rim down and out to the left as one unit with
                    // the arm. Keep a little shoulder movement in the eye frame.
                    const float lowerWeight = mShieldAttackBlend * mShieldAttackBlend * (3.f - 2.f * mShieldAttackBlend);
                    const osg::Quat look(-pitch, osg::X_AXIS);
                    const osg::Vec3f turn = strikeView.value_or(osg::Vec3f()) * (-.85f * lowerWeight);
                    const osg::Quat motion(turn.z(), osg::Y_AXIS, turn.x(), osg::X_AXIS, turn.y(), osg::Z_AXIS);
                    const osg::Quat lower(osg::DegreesToRadians(-6.f * lowerWeight), osg::Y_AXIS,
                        osg::DegreesToRadians(-26.f * lowerWeight), osg::X_AXIS,
                        osg::DegreesToRadians(11.f * lowerWeight), osg::Z_AXIS);
                    ctrl->setRotate(leftAdjust * look.inverse() * lower * motion * look);
                    // Clear the near corner of a tower shield while the wrist
                    // crosses the body at the start of a high lateral windup.
                    const float drop = std::clamp(.105f * (mShieldHeight - 50.f), 0.f, 1.5f);
                    const osg::Vec3f offset(-9.5f, 8.4f, -6.f - drop);
                    ctrl->setPostPivotOffset(look * (motion * (offset * lowerWeight)));
                }
            }
            else
            {
                resetDmBodyState();
                mSwimCameraPivotBlend = 0.f;
                mSlideCameraPivotBlend = 0.f;
                mArmPitchFactor = 1.f;
                mArmPitchFactorInitialized = false;
                mFirstPersonNeckController->setPivotTarget(nullptr, 0.f);
                mFirstPersonNeckController->setPostPivotOffset(osg::Vec3f());
                for (auto& ctrl : mFirstPersonArmPitchControllers)
                    if (ctrl)
                        ctrl->setEnabled(false);
                if (mShieldElbowController)
                    mShieldElbowController->setEnabled(false);
            }
        }

        if (!mBodyAwareness || mShadowOnly)
            WeaponAnimation::configureControllers(mPtr.getRefData().getPosition().rot[0] + getBodyPitchRadians());
        syncBodyAwareness(timepassed);
        updateProceduralKickState(timepassed);
        if (mFirstPersonNeckController)
        {
            // The eye and the arms move together with the visible torso.
            // (liveBodyEyeOffset() is added by the controller itself during traversal.)
            auto offset = mFirstPersonOffset;
            const auto& neckStats = mPtr.getClass().getCreatureStats(mPtr);
            offset.z() += neckStats.mBrutalBackstabEyeLift + neckStats.mBrutalAdrenalineFinisherEyeLift;
            offset.z() -= mGroundFinisherLowering;
            mFirstPersonNeckController->setOffset(useFullBodyFirstPerson() ? osg::Vec3f() : offset);
        }
        if (mViewMode == VM_FirstPerson && !mBodyAwareness && mObjectParts[ESM::PRT_Shield] && carriesLeftWeapon())
        {
            // Hide the equipped offhand mesh while the open left hand reaches
            // for the NPC. The mount and inventory slot stay active.
            const auto past = [this](std::string_view group, std::string_view key) {
                const float marker = getTextKeyTime(key);
                return marker >= 0.f && getCurrentTime(group) >= marker;
            };
            const bool hidden = isPlaying("brutal_backstab_idle")
                || past("brutal_backstab_in", "brutal_backstab_in: hide offhand")
                || (isPlaying("brutal_backstab_out") && !past("brutal_backstab_out", "brutal_backstab_out: show offhand"))
                || (isPlaying("brutal_backstab_cancel")
                    && !past("brutal_backstab_cancel", "brutal_backstab_cancel: show offhand"));
            osg::Node* shieldNode = mObjectParts[ESM::PRT_Shield]->getNode();
            if (hidden)
                shieldNode->setNodeMask(0u);
            else if (shieldNode->getNodeMask() == 0u)
                shieldNode->setNodeMask(~0u);
        }
        if (mViewMode == VM_FirstPerson && !mBodyAwareness && mObjectParts[ESM::PRT_Weapon])
        {
            // Dark Messiah hides the right dagger off-screen during the dual-dagger
            // ground impale (events 2157/2167) and during the adrenaline dagger throw
            // between throw release and off-screen redraw ("show mainhand").
            const auto past = [this](std::string_view group, std::string_view key) {
                const float marker = getTextKeyTime(key);
                return marker >= 0.f && getCurrentTime(group) >= marker;
            };
            const bool hiddenGround = mViewmodelSet == BrutalViewmodel_Dagger
                && isPlaying("brutal_ground_finisher")
                && past("brutal_ground_finisher", "brutal_ground_finisher: hide mainhand")
                && !past("brutal_ground_finisher", "brutal_ground_finisher: show mainhand");
            const bool hiddenThrow = mViewmodelSet == BrutalViewmodel_Dagger
                && isPlaying("brutal_dagger_throw")
                && past("brutal_dagger_throw", "brutal_dagger_throw: throw")
                && !past("brutal_dagger_throw", "brutal_dagger_throw: show mainhand");
            osg::Node* weaponNode = mObjectParts[ESM::PRT_Weapon]->getNode();
            if (hiddenGround || hiddenThrow)
                weaponNode->setNodeMask(0u);
            else if (weaponNode->getNodeMask() == 0u)
                weaponNode->setNodeMask(~0u);
        }

        updateRagdollGarmentCoverage(timepassed);
        updateRagdollGarmentAudit(timepassed);
        updateCullSnapshot();

        return ret;
    }

    int NpcAnimation::getPartForNodePath(const osg::NodePath& path) const
    {
        for(int part=0;part<ESM::PRT_Count;++part)
            if(mObjectParts[part] && std::find(path.begin(),path.end(),mObjectParts[part]->getNode().get())!=path.end())
                return part;
        if(mBodyAwarenessAnimation)
            return mBodyAwarenessAnimation->getPartForNodePath(path);
        return -1;
    }

    osg::Node* NpcAnimation::getPartNode(ESM::PartReferenceType part) const
    {
        if (part < 0 || part >= ESM::PRT_Count || !mObjectParts[part])
            return nullptr;
        return mObjectParts[part]->getNode().get();
    }

    std::map<std::string, osg::Vec3f> NpcAnimation::getFootGeometryForAudit(const osg::Vec3f& normal) const
    {
        std::map<std::string, osg::Vec3f> result;
        const std::function<std::optional<osg::Matrixf>(std::string_view)> bones =
            [&](std::string_view name) { return tryGetBoneWorldMatrixReadOnly(name); };
        for (const auto& [part, prefix] : { std::pair{ ESM::PRT_LFoot, "leftFootMesh" },
                 std::pair{ ESM::PRT_RFoot, "rightFootMesh" } })
        {
            if (!mObjectParts[part])
                continue;
            // Snapshot the current pose, not a previous cull's bounding box. This
            // path is audit-only and returns extrema from actual worn/bare vertices.
            std::vector<DecapitationGeometry::Snapshot> snapshots;
            DecapitationGeometry::SnapshotVisitor visitor(snapshots, bones, osg::Matrixf(), true);
            visitor.snapshot(mObjectParts[part]->getNode());
            if (visitor.failed)
                continue;
            float low = std::numeric_limits<float>::max(), high = -low;
            osg::Vec3f lowPoint, highPoint;
            for (const auto& snapshot : snapshots)
                for (const auto& point : *static_cast<const osg::Vec3Array*>(snapshot.geometry->getVertexArray()))
                {
                    const float height = point * normal;
                    if (height < low)
                    {
                        low = height;
                        lowPoint = point;
                    }
                    if (height > high)
                    {
                        high = height;
                        highPoint = point;
                    }
                }
            if (low <= high)
            {
                result[std::string(prefix) + "Low"] = lowPoint;
                result[std::string(prefix) + "High"] = highPoint;
            }
        }
        return result;
    }

    NpcAnimation::WeaponGripGeometry NpcAnimation::getWeaponGripGeometryForAudit() const
    {
        WeaponGripGeometry result;
        const auto* leftItem = mObjectParts[ESM::PRT_Shield].get();
        result.leftItemVisible = leftItem && leftItem->getNode()->getNodeMask() != 0u;
        if (mViewmodelSet == BrutalViewmodel_Bow && mArrowMount && mAmmunition)
        {
            const auto arrow = mAmmunition->getNode();
            const auto paths = arrow->getParentalNodePaths();
            const auto nock = getBowNockWorld(true);
            const auto rest = getBowRestWorld(true);
            if (!paths.empty() && nock && rest)
            {
                const osg::Matrixf arrowWorld = osg::computeLocalToWorld(paths.front());
                result.roots["arrowNock"] = osg::Matrixf::translate(0.f, mNockedArrowBack, 0.f) * arrowWorld;
                result.roots["bowNock"] = osg::Matrixf::translate(*nock);
                result.roots["bowRest"] = osg::Matrixf::translate(*rest);
            }
        }
        if (mViewmodelSet == BrutalViewmodel_Bow && !mBowstringMorphs.empty())
        {
            const auto& bm = mBowstringMorphs.front();
            osg::ref_ptr<SceneUtil::MorphGeometry> geom;
            if (bm.mGeometry.lock(geom) && bm.mLiveOffsets && !bm.mVertices.empty()
                && geom->getMorphTargetList().size() >= 2)
            {
                const auto mpaths = geom->getParentalNodePaths();
                if (!mpaths.empty())
                {
                    const float w = geom->getMorphTarget(1).getWeight();
                    const osg::Vec3f localNock = bm.mRestNock + bm.mLastAppliedPull * w;
                    const osg::Matrixf morphWorld = osg::computeLocalToWorld(mpaths.front());
                    result.roots["bowstringNock"] = osg::Matrixf::translate(localNock * morphWorld);
                }
            }
        }
        const std::function<std::optional<osg::Matrixf>(std::string_view)> boneWorld
            = [&](std::string_view name) { return tryGetBoneWorldMatrixReadOnly(name); };
        for (const auto& [name, part] : { std::pair{ "leftHand", ESM::PRT_LHand },
                 std::pair{ "rightHand", ESM::PRT_RHand }, std::pair{ "leftItem", ESM::PRT_Shield },
                 std::pair{ "rightItem", ESM::PRT_Weapon },
                 std::pair{ "leftForearm", ESM::PRT_LForearm },
                 std::pair{ "rightForearm", ESM::PRT_RForearm },
                 std::pair{ "leftUpperArm", ESM::PRT_LUpperarm },
                 std::pair{ "rightUpperArm", ESM::PRT_RUpperarm },
                 std::pair{ "leftWrist", ESM::PRT_LWrist },
                 std::pair{ "rightWrist", ESM::PRT_RWrist },
                 std::pair{ "robe", ESM::PRT_Cuirass } })
        {
            if (!mObjectParts[part])
                continue;
            auto node = mObjectParts[part]->getNode();
            result.models[name] = mPartModels[part];
            const auto paths = node->getParentalNodePaths();
            if (!paths.empty())
                result.roots[name] = osg::computeLocalToWorld(paths.front());
            std::vector<DecapitationGeometry::Snapshot> snapshots;
            struct GripSnapshot final : DecapitationGeometry::SnapshotVisitor
            {
                using SnapshotVisitor::SnapshotVisitor;
                // Enchanted items can include emitters. They are drawables
                // but have no solid triangles to include in a grip audit.
                void apply(osg::Drawable& drawable) override
                {
                    if (!dynamic_cast<osgParticle::ParticleSystem*>(&drawable))
                        SnapshotVisitor::apply(drawable);
                }
            };
            GripSnapshot visitor(snapshots, boneWorld, osg::Matrixf(), true);
            visitor.snapshot(node);
            if (visitor.failed)
                throw std::runtime_error("Failed to snapshot actual weapon grip geometry");
            auto& output = result.triangles[name];
            for (const auto& snapshot : snapshots)
            {
                const auto* vertices = dynamic_cast<const osg::Vec3Array*>(snapshot.geometry->getVertexArray());
                if (!vertices)
                    throw std::runtime_error("Weapon grip geometry requires Vec3 vertices");
                osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> faces;
                snapshot.geometry->accept(faces);
                for (const auto& face : faces.triangles)
                    for (const auto index : face)
                        output.push_back((*vertices)[index]);
            }
        }
        return result;
    }

    namespace
    {
        // A point-to-triangle query with the eye translated to the origin.
        double eyeDistanceSquared(const osg::Vec3d& a, const osg::Vec3d& b, const osg::Vec3d& c)
        {
            const osg::Vec3d normal = (b - a) ^ (c - a);
            const double areaSquared = normal.length2();
            if (areaSquared > 1e-12 && (((b - a) ^ -a) * normal) >= 0.
                && (((c - b) ^ -b) * normal) >= 0. && (((a - c) ^ -c) * normal) >= 0.)
            {
                const double plane = a * normal;
                return plane * plane / areaSquared;
            }
            const auto edgeDistance = [](const osg::Vec3d& start, const osg::Vec3d& end) {
                const osg::Vec3d edge = end - start;
                const double along = std::clamp(-(start * edge) / std::max(edge.length2(), 1e-12), 0., 1.);
                return (start + edge * along).length2();
            };
            return std::min({ edgeDistance(a, b), edgeDistance(b, c), edgeDistance(c, a) });
        }

        double eyeSolidAngle(const osg::Vec3d& a, const osg::Vec3d& b, const osg::Vec3d& c)
        {
            const double la = a.length(), lb = b.length(), lc = c.length();
            return 2. * std::atan2(a * (b ^ c), la * lb * lc + (a * b) * lc + (b * c) * la + (c * a) * lb);
        }
    }

    std::map<std::string, double> NpcAnimation::getDeathCameraClearanceForAudit(const osg::Vec3f& eye) const
    {
        if (!mPlayerDeathView)
            return {};

        double closest = std::numeric_limits<double>::infinity();
        int nearestPart = -1;
        std::size_t triangles = 0, insideParts = 0, unsupported = 0;
        std::size_t weaponTriangles = 0, shieldTriangles = 0;
        const std::function<std::optional<osg::Matrixf>(std::string_view)> bones
            = [this](std::string_view name) { return tryGetBoneWorldMatrixReadOnly(name); };
        for (std::size_t index = 0; index < std::size(mObjectParts); ++index)
        {
            const auto& part = mObjectParts[index];
            if (!part || !part->getNode()->getNodeMask())
                continue;
            std::vector<DecapitationGeometry::Snapshot> snapshots;
            DecapitationGeometry::SnapshotVisitor visitor(snapshots, bones, osg::Matrixf(), false);
            visitor.setNodeMaskOverride(0u);
            visitor.snapshot(part->getNode());
            unsupported += visitor.failed;
            double solidAngle = 0.;
            for (const auto& snapshot : snapshots)
            {
                const auto* vertices = dynamic_cast<const osg::Vec3Array*>(snapshot.geometry->getVertexArray());
                if (!vertices)
                {
                    ++unsupported;
                    continue;
                }
                osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> faces;
                snapshot.geometry->accept(faces);
                if (index == ESM::PRT_Weapon)
                    weaponTriangles += faces.triangles.size();
                if (index == ESM::PRT_Shield)
                    shieldTriangles += faces.triangles.size();
                for (const auto& face : faces.triangles)
                {
                    const osg::Vec3d a = osg::Vec3d((*vertices)[face[0]]) - osg::Vec3d(eye);
                    const osg::Vec3d b = osg::Vec3d((*vertices)[face[1]]) - osg::Vec3d(eye);
                    const osg::Vec3d c = osg::Vec3d((*vertices)[face[2]]) - osg::Vec3d(eye);
                    const double distance = eyeDistanceSquared(a, b, c);
                    if (distance < closest)
                    {
                        closest = distance;
                        nearestPart = static_cast<int>(index);
                    }
                    solidAngle += eyeSolidAngle(a, b, c);
                    ++triangles;
                }
            }
            insideParts += std::abs(solidAngle) > 2. * osg::PI;
        }
        return { { "surfaceDistance", std::sqrt(closest) }, { "nearestPart", nearestPart },
            { "weaponTriangles", weaponTriangles }, { "shieldTriangles", shieldTriangles },
            { "triangles", triangles }, { "insideParts", insideParts }, { "unsupported", unsupported } };
    }

    std::map<std::string, osg::Vec3f> WeaponActorAnimation::getShieldGeometryForAudit() const
    {
        auto* shield = getPartNode(ESM::PRT_Shield);
        if (!getCarriedLeftShown() || !shield)
            return {};
        std::vector<DecapitationGeometry::Snapshot> snapshots;
        const std::function<std::optional<osg::Matrixf>(std::string_view)> boneWorld=
            [&](std::string_view name){return tryGetBoneWorldMatrixReadOnly(name);};
        DecapitationGeometry::SnapshotVisitor visitor(snapshots,boneWorld,osg::Matrixf(),true);
        visitor.snapshot(shield);
        if(visitor.failed || snapshots.empty())return {};
        osg::BoundingBox bounds;
        for(const auto& snapshot:snapshots)
            for(const auto& vertex:*static_cast<osg::Vec3Array*>(snapshot.geometry->getVertexArray()))bounds.expandBy(vertex);
        std::array<osg::Vec3f,3> chosen;float best=std::numeric_limits<float>::max();bool found=false;
        for(const auto& snapshot:snapshots)
        {
            osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> tris;snapshot.geometry->accept(tris);
            const auto* vertices=static_cast<osg::Vec3Array*>(snapshot.geometry->getVertexArray());
            for(const auto& tri:tris.triangles)
            {
                auto a=(*vertices)[tri[0]],b=(*vertices)[tri[1]],c=(*vertices)[tri[2]];
                if(((b-a)^(c-a)).length2()<.01f)continue;
                auto center=(a+b+c)/3.f;float score=(center-bounds.center()).length2();
                if(score<best){chosen={a,b,c};best=score;found=true;}
            }
        }
        if(!found)return {};
        auto normal=(chosen[1]-chosen[0])^(chosen[2]-chosen[0]);normal.normalize();
        return {{"center",(chosen[0]+chosen[1]+chosen[2])/3.f},{"normal",normal},
            {"minimum",bounds._min},{"maximum",bounds._max},
            {"triangleA",chosen[0]},{"triangleB",chosen[1]},{"triangleC",chosen[2]}};
    }

    std::shared_ptr<const ESM::ReleasedEquipmentState> NpcAnimation::captureReleasedEquipment(int slot,
        const osg::Matrixf& itemRoot, float mass, float& maxWorldVertexError) const
    {
        const bool ammunition = slot == MWWorld::InventoryStore::Slot_Ammunition;
        const bool left = slot == MWWorld::InventoryStore::Slot_CarriedLeft;
        if ((!left && !ammunition && slot != MWWorld::InventoryStore::Slot_CarriedRight)
            || !(left ? mShowCarriedLeft : mShowWeapons))
            return {};
        const auto part = left ? ESM::PRT_Shield : ESM::PRT_Weapon;
        const auto* root = ammunition ? mAmmunition.get() : mObjectParts[part].get();
        if (!root || (!ammunition && mPartModels[part].empty()))
            return {};
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto item = inventory.getSlot(slot);
        if (item == inventory.end())
            return {};
        auto saved = std::make_shared<ESM::ReleasedEquipmentState>();
        if (ammunition)
            saved->mModel = item->getClass().getCorrectedModel(*item).value();
        else
            saved->mModel = mPartModels[part];
        saved->mMass = mass;
        const std::function<std::optional<osg::Matrixd>(std::string_view)> bones =
            [&](std::string_view name) -> std::optional<osg::Matrixd>
            {
                const auto found = getNodeMap().find(std::string(name));
                if (found == getNodeMap().end()) return {};
                // Rebase before float conversion in the capture visitor. The
                // ordinary float world getter has already rounded exterior
                // coordinates and cannot recover the actual attachment pose.
                return SceneUtil::computeLocalToWorldUnmasked(releasedEquipmentPath(
                    found->second, mPtr.getRefData().getBaseNode()));
            };
        ReleasedEquipmentCapture capture(*saved, root->getNode(),
            !ammunition && mAmmunition ? mAmmunition->getNode().get() : nullptr, itemRoot, bones,
            mPtr.getRefData().getBaseNode(),
            item->getType() == ESM::Light::sRecordId || item->getType() == ESM::Weapon::sRecordId);
        // The dropped shield is restored from its own model. Projectiles stuck
        // to the actor's shield are separate visual attachments.
        if (left)
            for (const auto& stuck : mStuckProjectiles)
                capture.excludeAttachment(stuck.mNode.get());
        capture.snapshot();
        maxWorldVertexError = capture.maxWorldVertexError;
        if (!saved->valid())
            throw std::runtime_error("Equipped item capture descriptor is invalid");
        if (!std::isfinite(maxWorldVertexError) || maxWorldVertexError > .001f)
            throw std::runtime_error("Equipped item continuity error " + std::to_string(maxWorldVertexError)
                + " exceeds 0.001 world units");
        return saved;
    }

    osg::Matrixf NpcAnimation::getShieldReleaseTransform(const osg::Matrixf& releasedRoot) const
    {
        const auto* shield = mObjectParts[ESM::PRT_Shield].get();
        if (!shield)
            return {};
        return SceneUtil::computeLocalToWorldUnmasked(releasedEquipmentPath(shield->getNode(), mPtr.getRefData().getBaseNode()))
            * osg::Matrixd::inverse(osg::Matrixd(releasedRoot));
    }

    bool NpcAnimation::getReleasedEquipmentOwnerIsLeft(int slot) const
    {
        const PartHolder* part = slot == MWWorld::InventoryStore::Slot_Ammunition ? mAmmunition.get()
            : mObjectParts[slot == MWWorld::InventoryStore::Slot_CarriedLeft ? ESM::PRT_Shield : ESM::PRT_Weapon].get();
        if (part)
        {
            const auto path = releasedEquipmentPath(part->getNode(), mPtr.getRefData().getBaseNode());
            for (auto node = path.rbegin(); node != path.rend(); ++node)
            {
                if (Misc::StringUtils::ciEqual((*node)->getName(), "Bip01 L Forearm")
                    || Misc::StringUtils::ciEqual((*node)->getName(), "Bip01 L Hand"))
                    return true;
                if (Misc::StringUtils::ciEqual((*node)->getName(), "Bip01 R Forearm")
                    || Misc::StringUtils::ciEqual((*node)->getName(), "Bip01 R Hand"))
                    return false;
            }
        }
        if (slot == MWWorld::InventoryStore::Slot_CarriedLeft)
            return true;
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        const auto weapon = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        return weapon != inventory.end() && weapon->getType() == ESM::Weapon::sRecordId
            && MWMechanics::getWeaponType(weapon->get<ESM::Weapon>()->mBase->mData.mType)->mAttachBone.find("Left")
                != std::string::npos;
    }

    osg::Vec3d NpcAnimation::clearPlayerView(const osg::Vec3d& eye, float radius,
        const MWPhysics::RayCastingInterface& world, int mask, const PlayerViewGaze& gaze)
    {
        if (!mViewCollision)
            mViewCollision = std::make_unique<PlayerViewCollision>();
        return mViewCollision->resolve(*this, eye, radius, world, mask, gaze);
    }

    Animation::RagdollExtremityVertices NpcAnimation::getRagdollExtremityVertices(
        UnsupportedRagdollExtremityBones* unsupportedBones) const
    {
        RagdollExtremityVertices result;
        if (unsupportedBones)
            unsupportedBones->clear();
        if (!isRagdollPose())
            return result;
        const std::function<std::optional<osg::Matrixf>(std::string_view)> boneWorld
            = [&](std::string_view name) { return getBoneWorldMatrix(name); };
        for (const auto& [part, bone, parent] : {
                 std::tuple{ ESM::PRT_LHand, "Bip01 L Hand", "Bip01 L Forearm" },
                 std::tuple{ ESM::PRT_RHand, "Bip01 R Hand", "Bip01 R Forearm" },
                 std::tuple{ ESM::PRT_LFoot, "Bip01 L Foot", "Bip01 L Calf" },
                 std::tuple{ ESM::PRT_RFoot, "Bip01 R Foot", "Bip01 R Calf" } })
        {
            if (!mObjectParts[part])
                continue;
            // Only weights on this physical bone or its frozen descendants can
            // remain rigidly attached to this one-body proxy throughout a fall.
            // Some files declare an UpperArm/Thigh root without weighting it.
            const auto* physicalBone = getNode(parent);
            std::set<std::string> unsupported;
            DecapitationGeometry::RetainedRigVisitor weights;
            weights.setNodeMaskOverride(~0u);
            weights.snapshot(mObjectParts[part]->getNode());
            for (const auto& [rig, path] : weights.rigs)
                for (const auto& name : rig->getInfluencingBoneNames())
                {
                    if (rig->getVerticesInfluencedBy(name).empty())
                        continue;
                    const auto* node = getNode(name);
                    bool descendant = node && node == physicalBone;
                    if (node && physicalBone && !descendant)
                        for (const auto& bonePath : node->getParentalNodePaths())
                            if (std::find(bonePath.begin(), bonePath.end(), physicalBone) != bonePath.end())
                            {
                                descendant = true;
                                break;
                            }
                    if (!descendant)
                        unsupported.insert(name);
                }
            if (!unsupported.empty())
            {
                if (unsupportedBones)
                    unsupportedBones->emplace(bone, static_cast<unsigned>(unsupported.size()));
                continue;
            }
            std::vector<DecapitationGeometry::Snapshot> snapshots;
            DecapitationGeometry::SnapshotVisitor visitor(snapshots, boneWorld, osg::Matrixf(), true);
            // Extremity colliders consume only world positions. Keep the same
            // bone, morph and attachment transforms as a visible snapshot.
            visitor.positionsOnly = true;
            visitor.snapshot(mObjectParts[part]->getNode());
            if (visitor.failed || snapshots.empty())
                continue;
            std::vector<osg::Vec3f> vertices;
            bool finite = true;
            for (const auto& snapshot : snapshots)
                for (const auto& vertex : *static_cast<osg::Vec3Array*>(snapshot.geometry->getVertexArray()))
                {
                    if (!std::isfinite(vertex.x()) || !std::isfinite(vertex.y()) || !std::isfinite(vertex.z()))
                    {
                        finite = false;
                        break;
                    }
                    vertices.push_back(vertex);
                }
            if (finite && !vertices.empty())
                result.emplace(bone, std::move(vertices));
        }
        return result;
    }

    bool NpcAnimation::canSeverLegs() const
    {
        if (!mPtr.getClass().hasInventoryStore(mPtr)) return true;
        const auto& inventory = mPtr.getClass().getInventoryStore(mPtr);
        // The transformation equips the werewolf's skin in the robe
        // slot. It has separate legs and no fabric spanning the knees.
        const auto robe = inventory.getSlot(MWWorld::InventoryStore::Slot_Robe);
        return inventory.getSlot(MWWorld::InventoryStore::Slot_Skirt) == inventory.end()
            && (robe == inventory.end()
                || (mNpcType == Type_Werewolf && robe->getCellRef().getRefId() == "werewolfrobe"));
    }

    unsigned NpcAnimation::getLimbReplacedPartMask() const
    {
        unsigned replacedPartMask = 0;
        for (unsigned part = 0; part < ESM::PRT_Count; ++part)
            if (mLimbReplacedParts[part])
                replacedPartMask |= 1u << part;
        return replacedPartMask;
    }

    bool NpcAnimation::canPrewarmDecapitationMaterial() const
    {
        return mPtr != MWMechanics::getPlayer() && !mBodyAwareness && mViewMode == VM_Normal;
    }

    bool NpcAnimation::collectCutSources(CutSources& out)
    {
        if (mPtr == MWMechanics::getPlayer() || mBodyAwareness || mViewMode != VM_Normal)
            return false;
        for (int part = 0; part < ESM::PRT_Count; ++part)
        {
            if (!mObjectParts[part] || part == ESM::PRT_Shield || part == ESM::PRT_Weapon)
                continue;
            const bool head = part == ESM::PRT_Head || part == ESM::PRT_Hair;
            if (head && !(out.mask & LimbSeveringGeometry::Head))
                continue;
            auto node = mObjectParts[part]->getNode();
            bool relevant = head || ((out.mask & LimbSeveringGeometry::Waist)
                && (part == ESM::PRT_Cuirass || part == ESM::PRT_Groin || part == ESM::PRT_Skirt));
            if (!relevant)
            {
                // Slots are not an anatomical boundary. A robe or continuous
                // skin can carry weights from several cut joints in any slot.
                DecapitationGeometry::RetainedRigVisitor retained;
                retained.setNodeMaskOverride(~0u);
                retained.snapshot(node);
                for (const auto& [rig, path] : retained.rigs)
                {
                    // A standalone modular sleeve or boot can stay on its
                    // bone after a waist cut. Rebuild a skin if it spans
                    // both halves, even in a nominally unrelated slot.
                    std::optional<unsigned> region;
                    for (const auto& name : rig->getInfluencingBoneNames())
                    {
                        if (rig->getVerticesInfluencedBy(name).empty())
                            continue;
                        const unsigned current = out.region(name);
                        if ((out.targets(name) & ~LimbSeveringGeometry::Waist) || (region && *region != current))
                        {
                            relevant = true;
                            break;
                        }
                        region = current;
                    }
                }
                const auto paths = node->getParentalNodePaths();
                if (!paths.empty())
                    for (const auto* ancestor : paths.front())
                        if (out.targets(ancestor->getName()) & ~LimbSeveringGeometry::Waist)
                            relevant = true;
            }
            if (!relevant)
                continue;
            const auto first = out.snapshots.size();
            const bool helmet = mPartslots[part] == MWWorld::InventoryStore::Slot_Helmet;
            DecapitationGeometry::SnapshotVisitor visitor(out.snapshots, out.posed, osg::Matrixf::identity(),
                part == ESM::PRT_Hair || helmet, helmet);
            visitor.referenceOrigin = out.origin;
            visitor.snapshot(node);
            if (visitor.failed)
                return false;
            for (std::size_t i = first; i < out.snapshots.size(); ++i)
                out.snapshots[i].part = part;
            if (out.snapshots.size() > first)
                out.originals.emplace_back(node);
        }
        return true;
    }

    void NpcAnimation::commitCutSources(const CutSources& sources)
    {
        clearRagdollGarmentCoverage();
        mDecapitationReplacedParts.fill(false);
        mLimbReplacedParts.fill(false);
        for (const auto& snapshot : sources.snapshots)
            if (snapshot.part >= 0 && snapshot.part < ESM::PRT_Count)
                mLimbReplacedParts[snapshot.part] = true;
    }

    void NpcAnimation::bindCutDecals(LimbSeveringGeometry& geometry)
    {
        transferBloodDecalsToLimbs(geometry, true);
    }

    bool NpcAnimation::rebuildStandaloneHead(bool prewarmOnly)
    {
        const auto preparationStart=std::chrono::steady_clock::now();
        const int previousFailure=mDecapitationFailure;
        mDecapitationFailure=1;
        if (mPtr==MWMechanics::getPlayer() || mNpcType==Type_Werewolf || mViewMode!=VM_Normal)
            return false;
        const auto neck=getBoneWorldMatrix("Bip01 Neck"), actualHead=getBoneWorldMatrix("Bip01 Head");
        const auto& nodes=getNodeMap();
        auto neckNode=nodes.find("Bip01 Neck"), headNode=nodes.find("Bip01 Head");
        if (!neck || !actualHead || neckNode==nodes.end() || headNode==nodes.end()) return false;
        bool varied = false;
        const auto attemptBuild = [&](const osg::Matrixf& head, bool logRejection, bool vary) -> bool {
        varied = false;
        const osg::Matrixf correction=osg::Matrixf::inverse(*actualHead)*head;
        const std::function<std::optional<osg::Matrixf>(std::string_view)> boneWorld=
            [&](std::string_view name)->std::optional<osg::Matrixf>
            {
                auto world=getBoneWorldMatrix(name);if(!world)return {};
                auto found=nodes.find(std::string(name));
                if(found!=nodes.end())
                {
                    auto paths=found->second->getParentalNodePaths();
                    if(!paths.empty())
                    {
                        for(auto* node:paths.front())
                            if(Misc::StringUtils::ciEqual(node->getName(),"Bip01 Head"))
                            { *world *= correction;break; }
                    }
                }
                return world;
            };
        try
        {
            mDecapitationFailure=2;
            using WeakBoneMap = std::unordered_map<std::string, osg::observer_ptr<osg::MatrixTransform>,
                Misc::StringUtils::CiHash, Misc::StringUtils::CiEqual>;
            auto liveNodes = std::make_shared<WeakBoneMap>();
            for (const auto& [name, node] : nodes) liveNodes->emplace(name, node.get());
            const DecapitationGeometry::BoneWorld liveBoneWorld = [liveNodes](std::string_view name) -> std::optional<osg::Matrixf> {
                const auto found = liveNodes->find(std::string(name));
                osg::ref_ptr<osg::MatrixTransform> node;
                if (found == liveNodes->end() || !found->second.lock(node)) return {};
                const auto paths = node->getParentalNodePaths();
                if (paths.empty()) return {};
                return SceneUtil::computeLocalToWorldUnmasked(paths.front());
            };
            const auto followsBone = [&](std::string_view name, std::string_view ancestor) {
                const auto found = nodes.find(std::string(name));
                if (found == nodes.end()) return false;
                const auto paths = found->second->getParentalNodePaths();
                return !paths.empty() && std::any_of(paths.front().begin(), paths.front().end(),
                    [&](const osg::Node* n) { return Misc::StringUtils::ciEqual(n->getName(), ancestor); });
            };
            std::array<bool, ESM::PRT_Count> replaced{};
            std::vector<DecapitationGeometry::Snapshot> snapshots;
            std::vector<ESM::PartReferenceType> snapshotParts;
            for(auto type:{ESM::PRT_Head,ESM::PRT_Hair,ESM::PRT_Neck})
                if(mObjectParts[type])
                {
                    const bool wholeHeadPart=type==ESM::PRT_Hair
                        || mPartslots[type]==MWWorld::InventoryStore::Slot_Helmet;
                    DecapitationGeometry::SnapshotVisitor visitor(snapshots,boneWorld,correction,wholeHeadPart,
                        mPartslots[type]==MWWorld::InventoryStore::Slot_Helmet);
                    const std::size_t first = snapshots.size();
                    visitor.snapshot(mObjectParts[type]->getNode());
                    if(visitor.failed)return false;
                    for (std::size_t si = first; si < snapshots.size(); ++si)
                        snapshots[si].part = type;
                    snapshotParts.resize(snapshots.size(),type);
                    replaced[type] = true;
                }
            if(snapshots.empty())return false;
            mDecapitationFailure=11;
            if(!prewarmDecapitationMaterial())return false;
            const auto state=mDecapitationCapState;
            auto prepared=std::make_unique<DecapitationGeometry>();
            osg::Vec3f cutAxis=head.getTrans()-neck->getTrans();
            const float neckLength=cutAxis.normalize();
            // HCP1 stores a posed head without the original cut plane.
            // Retain its full clearance search even if the old neck was bent.
            const float firstCut = mRestoredHeadInNeck ? std::numeric_limits<float>::lowest()
                                                       : AnatomicalCutPlane::minimumDistance(neckLength);
            if(neckLength<.1f){mDecapitationFailure=3;return false;}
            const osg::Matrixf neckInverse=osg::Matrixf::inverse(*neck);

            float neckMinimum=std::numeric_limits<float>::max();
            float neckMaximum=std::numeric_limits<float>::lowest();
            float headMinimum=std::numeric_limits<float>::max();
            std::vector<osg::Vec3f> neckPoints,headPoints;
            for(std::size_t i=0;i<snapshots.size();++i)
            {
                const auto& snapshot=snapshots[i];
                if(snapshot.hair || snapshot.helmet)continue;
                if(snapshotParts[i]!=ESM::PRT_Head && snapshotParts[i]!=ESM::PRT_Neck)continue;
                const auto* vertices=dynamic_cast<const osg::Vec3Array*>(snapshot.geometry->getVertexArray());
                if(!vertices)continue;
                for(const auto& vertex:*vertices)
                {
                    const float distance=(vertex-neck->getTrans())*cutAxis;
                    if(snapshotParts[i]==ESM::PRT_Neck)
                    {
                        neckPoints.push_back(vertex);
                        neckMinimum=std::min(neckMinimum,distance);
                        neckMaximum=std::max(neckMaximum,distance);
                    }
                    else
                    {
                        headPoints.push_back(vertex);
                        headMinimum=std::min(headMinimum,distance);
                    }
                }
            }

            struct RigCandidate
            {
                osg::ref_ptr<SceneUtil::RigGeometry> rig;
                osg::ref_ptr<osg::Geometry> snapshot;
                SceneUtil::RigGeometry::BonePoseOverrides overrides;
                std::map<std::string, osg::Matrixf, Misc::StringUtils::CiComp> neckOverrideMap;
                std::set<unsigned short> affected;
                std::set<unsigned short> neckOrHead;
                float maxHeadDist = std::numeric_limits<float>::lowest();
            };
            std::array<std::vector<RigCandidate>, ESM::PRT_Count> partCandidates;
            bool hasSeamlessNeckCandidate = false;
            for(int part=0;part<ESM::PRT_Count;++part)
            {
                if(part==ESM::PRT_Head || part==ESM::PRT_Hair || part==ESM::PRT_Neck
                    || part==ESM::PRT_Weapon || part==ESM::PRT_Shield || !mObjectParts[part])
                    continue;
                DecapitationGeometry::RetainedRigVisitor partRigs;
                partRigs.setNodeMaskOverride(~0u);
                partRigs.snapshot(mObjectParts[part]->getNode());
                for(const auto& [rig,path]:partRigs.rigs)
                {
                    RigCandidate cand;
                    cand.rig = rig;
                    for(const auto& name:rig->getInfluencingBoneNames())
                    {
                        const bool isHead = followsBone(name, "Bip01 Head");
                        const bool isNeck = isHead || followsBone(name, "Bip01 Neck");
                        if (!isNeck) continue;
                        const auto vertices = rig->getVerticesInfluencedBy(name);
                        if (vertices.empty()) continue;
                        cand.neckOrHead.insert(vertices.begin(), vertices.end());
                        if (!isHead) continue;
                        auto world = boneWorld(name);
                        if (!world)
                        {
                            mDecapitationFailure=13;
                            if(!prewarmOnly && previousFailure!=13)Log(Debug::Warning)<<"Decapitation retained bone unavailable: "<<name;
                            return false;
                        }
                        const osg::Matrixf rel = *world * neckInverse;
                        cand.overrides.emplace(name, SceneUtil::RigGeometry::BonePoseOverride{"Bip01 Neck", rel, nullptr});
                        cand.neckOverrideMap.emplace(name, rel);
                        cand.affected.insert(vertices.begin(), vertices.end());
                    }
                    if(cand.overrides.empty())continue;
                    cand.snapshot = rig->snapshotWorldGeometry(path, boneWorld, prewarmOnly || !decapitationAuditEnabled());
                    if(!cand.snapshot)
                    {
                        mDecapitationFailure=13;
                        if(!prewarmOnly && previousFailure!=13)Log(Debug::Warning)<<"Decapitation retained rig snapshot unavailable";
                        return false;
                    }
                    const auto* vertices = static_cast<const osg::Vec3Array*>(cand.snapshot->getVertexArray());
                    for(auto index : cand.affected)
                    {
                        if(index >= vertices->size())
                        {
                            mDecapitationFailure=13;
                            if(!prewarmOnly && previousFailure!=13)Log(Debug::Warning)<<"Decapitation retained vertex out of range: "<<index<<"/"<<vertices->size();
                            return false;
                        }
                        cand.maxHeadDist = std::max(cand.maxHeadDist, ((*vertices)[index] - neck->getTrans()) * cutAxis);
                    }
                    if (cand.maxHeadDist > headMinimum - .25f)
                        hasSeamlessNeckCandidate = true;
                    partCandidates[part].push_back(std::move(cand));
                }
            }

            const std::size_t baseSnapshotsCount = snapshots.size();
            const float baseNeckMinimum = neckMinimum, baseNeckMaximum = neckMaximum, baseHeadMinimum = headMinimum;
            const osg::Vec3f baseCutAxis = cutAxis;
            const auto baseNeckPoints = neckPoints;
            const bool auditRejection = !prewarmOnly && decapitationAuditEnabled();

            std::vector<osg::Vec3f> retainedPoints;
            std::vector<osg::ref_ptr<osg::Geometry>> retainedAuditSurfaces;
            std::vector<std::array<osg::Vec3f,3>> neckTriangles;
            AnatomicalCutSearchDiagnostics searchDiagnostics;
            float cutDistance = 0.f;
            bool insideNeck = false;

            const auto tryResolvePlane = [&](bool allowSplitSeamless) -> bool {
                snapshots.resize(baseSnapshotsCount);
                snapshotParts.resize(baseSnapshotsCount);
                for (int part = 0; part < ESM::PRT_Count; ++part)
                    if (part != ESM::PRT_Head && part != ESM::PRT_Hair && part != ESM::PRT_Neck)
                        replaced[part] = false;
                neckMinimum = baseNeckMinimum;
                neckMaximum = baseNeckMaximum;
                headMinimum = baseHeadMinimum;
                cutAxis = baseCutAxis;
                neckPoints = baseNeckPoints;
                retainedPoints.clear();
                retainedAuditSurfaces.clear();
                prepared->retainedRigs.clear();
                prepared->retainedVertexMaximum = -1000000.f;
                prepared->retainedVertices = 0;
                prepared->posedCutPlane = false;

                for (int part = 0; part < ESM::PRT_Count; ++part)
                {
                    const auto& candidates = partCandidates[part];
                    if (candidates.empty())
                        continue;
                    const bool splitPart = allowSplitSeamless && std::any_of(candidates.begin(), candidates.end(),
                        [&](const RigCandidate& c) { return c.maxHeadDist > baseHeadMinimum - .25f; });
                    if (!splitPart)
                    {
                        for (const auto& cand : candidates)
                        {
                            const auto* vertices = static_cast<const osg::Vec3Array*>(cand.snapshot->getVertexArray());
                            if (auditRejection)
                                retainedAuditSurfaces.push_back(cand.snapshot);
                            for (auto index : cand.affected)
                            {
                                prepared->retainedVertexMaximum = std::max(prepared->retainedVertexMaximum,
                                    ((*vertices)[index] - neck->getTrans()) * cutAxis);
                                retainedPoints.push_back((*vertices)[index]);
                            }
                            prepared->retainedVertices += cand.affected.size();
                            prepared->retainedRigs.push_back({ cand.rig, cand.overrides });
                        }
                        continue;
                    }
                    // Seamless chest-to-head skin (such as Better Bodies Tri Chest) wraps all around
                    // the neck into the head so no unclipped plane exists: slice its neck cylinder
                    // across the decapitation plane while keeping torso and arms live-articulated.
                    const std::size_t firstSnap = snapshots.size();
                    DecapitationGeometry::SnapshotVisitor partVisitor(snapshots, boneWorld, correction, false, false);
                    partVisitor.snapshot(mObjectParts[part]->getNode());
                    if (partVisitor.failed || snapshots.size() == firstSnap)
                        return false;
                    snapshotParts.resize(snapshots.size(), static_cast<ESM::PartReferenceType>(part));
                    for (std::size_t si = firstSnap; si < snapshots.size(); ++si)
                    {
                        auto& snap = snapshots[si];
                        snap.part = part;
                        auto* rig = dynamic_cast<SceneUtil::RigGeometry*>(snap.sourceDrawable.get());
                        if (!rig)
                            return false;
                        const auto* vertices = static_cast<const osg::Vec3Array*>(snap.geometry->getVertexArray());
                        snap.bodySkin = true;
                        snap.liveBones = liveBoneWorld;
                        snap.neckVertices.assign(vertices->size(), false);
                        auto match = std::find_if(candidates.begin(), candidates.end(),
                            [&](const RigCandidate& c) { return c.rig.get() == rig; });
                        if (match != candidates.end())
                        {
                            snap.neckBoneOverrides = match->neckOverrideMap;
                            for (auto idx : match->neckOrHead)
                                if (idx < snap.neckVertices.size())
                                    snap.neckVertices[idx] = true;
                            osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> tris;
                            snap.geometry->accept(tris);
                            for (const auto& tri : tris.triangles)
                                if (tri[0] < vertices->size() && tri[1] < vertices->size() && tri[2] < vertices->size()
                                    && (match->affected.count(tri[0]) || match->affected.count(tri[1]) || match->affected.count(tri[2])))
                                {
                                    snap.neckVertices[tri[0]] = true;
                                    snap.neckVertices[tri[1]] = true;
                                    snap.neckVertices[tri[2]] = true;
                                }
                            std::vector<bool> unclippedVerts(vertices->size(), false);
                            for (const auto& tri : tris.triangles)
                                if (tri[0] < vertices->size() && tri[1] < vertices->size() && tri[2] < vertices->size()
                                    && !snap.neckVertices[tri[0]] && !snap.neckVertices[tri[1]] && !snap.neckVertices[tri[2]])
                                {
                                    unclippedVerts[tri[0]] = true;
                                    unclippedVerts[tri[1]] = true;
                                    unclippedVerts[tri[2]] = true;
                                }
                            for (std::size_t vi = 0; vi < vertices->size(); ++vi)
                                if (unclippedVerts[vi] && ((*vertices)[vi] - neck->getTrans()).length2() <= 18.f * 18.f)
                                {
                                    prepared->retainedVertexMaximum = std::max(prepared->retainedVertexMaximum,
                                        ((*vertices)[vi] - neck->getTrans()) * cutAxis);
                                    retainedPoints.push_back((*vertices)[vi]);
                                    ++prepared->retainedVertices;
                                }
                            if (neckPoints.empty())
                                for (std::size_t vi = 0; vi < vertices->size(); ++vi)
                                    if (snap.neckVertices[vi])
                                    {
                                        const float d = ((*vertices)[vi] - neck->getTrans()) * cutAxis;
                                        neckPoints.push_back((*vertices)[vi]);
                                        neckMinimum = std::min(neckMinimum, d);
                                        neckMaximum = std::max(neckMaximum, d);
                                    }
                        }
                    }
                    replaced[part] = true;
                }

                const float ceiling = std::min({ neckMaximum, headMinimum, neckLength });
                cutDistance = AnatomicalCutPlane::initialDistance(
                    neckLength, neckMinimum, prepared->retainedVertexMaximum, ceiling, firstCut);
                neckTriangles.clear();
                for (std::size_t i = 0; i < snapshots.size(); ++i)
                {
                    const auto& snapshot = snapshots[i];
                    if (snapshot.hair || snapshot.helmet) continue;
                    if (snapshotParts[i] != ESM::PRT_Neck && !(neckTriangles.empty() && snapshot.bodySkin)) continue;
                    const auto* vertices = dynamic_cast<const osg::Vec3Array*>(snapshot.geometry->getVertexArray());
                    if (!vertices) continue;
                    osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> triangles;
                    snapshot.geometry->accept(triangles);
                    for (const auto& triangle : triangles.triangles)
                    {
                        if (triangle[0] >= vertices->size() || triangle[1] >= vertices->size()
                            || triangle[2] >= vertices->size()) return false;
                        if (snapshot.bodySkin && !snapshot.neckVertices[triangle[0]]
                            && !snapshot.neckVertices[triangle[1]] && !snapshot.neckVertices[triangle[2]])
                            continue;
                        neckTriangles.push_back({ (*vertices)[triangle[0]], (*vertices)[triangle[1]], (*vertices)[triangle[2]] });
                    }
                }
                insideNeck = cutDistance > neckMinimum + .05f && cutDistance < ceiling - .05f
                    && hasClosedCutContour(neckTriangles, neck->getTrans() + cutAxis * cutDistance, cutAxis);
                // Resolve the original aperture before trying a tilted plane.
                // Reproject every retained shoulder/helmet point on the new
                // normal. A clearance measured on the old axis is insufficient.
                const auto tryNeck = [&](const osg::Vec3f& normal, float distance, bool exact) {
                    const auto projection = [&](const osg::Vec3f& p) -> float { return (p - neck->getTrans()) * normal; };
                    float retained = -1.e6f;
                    float minimum = std::numeric_limits<float>::max(), maximum = -minimum, chin = minimum;
                    for (const auto& p : retainedPoints)
                        retained = std::max(retained, projection(p));
                    for (const auto& p : neckPoints)
                    {
                        minimum = std::min(minimum, projection(p));
                        maximum = std::max(maximum, projection(p));
                    }
                    for (const auto& p : headPoints)
                        chin = std::min(chin, projection(p));
                    const float low = std::max(minimum + .05f, retained + .15f);
                    const float high = std::min({ maximum, chin, projection(head.getTrans()) }) - .05f;
                    if (exact)
                    {
                        // Allow the float round trip of the joint transform.
                        if (distance < low - .025f || distance > high + .025f)
                            return false;
                    }
                    else
                    {
                        const float lower = std::max(low, firstCut);
                        if (high - lower < .1f)
                            return false;
                        distance = std::clamp(distance, lower, high);
                    }
                    if (!hasClosedCutContour(neckTriangles, neck->getTrans() + normal * distance, normal))
                        return false;
                    cutAxis = normal;
                    cutDistance = distance;
                    prepared->retainedVertexMaximum = retained;
                    return true;
                };
                if (mStandaloneCut && !prewarmOnly)
                {
                    const auto& plane = (*mStandaloneCut)[CutLayout::Head];
                    auto normal = osg::Matrixf::transform3x3(plane.normalInParent, *neck);
                    normal.normalize();
                    insideNeck = tryNeck(normal, plane.distance, true);
                    return true;
                }
                if (!insideNeck)
                {
                    searchDiagnostics = {};
                    AnatomicalCutPlane posed;
                    if (selectAnatomicalCutPlane(
                            neck->getTrans(), head.getTrans(), osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), head),
                            osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), *neck),
                            osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), head), retainedPoints, neckPoints,
                            headPoints, posed,
                            [&](const osg::Vec3f& normal, float distance) {
                                return hasClosedCutContour(neckTriangles, neck->getTrans() + normal * distance, normal);
                            },
                            &searchDiagnostics, firstCut))
                    {
                        cutAxis = posed.normal;
                        cutDistance = posed.distance;
                        prepared->retainedVertexMaximum = posed.retainedMaximum;
                        prepared->posedCutPlane = true;
                        neckMinimum = posed.neckMinimum;
                        neckMaximum = posed.neckMaximum;
                        headMinimum = posed.headMinimum;
                        insideNeck = true;
                        if (!prewarmOnly)
                            Log(Debug::Info) << "Decapitation posed plane accepted: clearance=" << posed.clearance
                                << " normal=" << cutAxis.x() << "," << cutAxis.y() << "," << cutAxis.z();
                    }
                }
                if (insideNeck && vary)
                {
                    const auto variation = CutVariation::sample(cutSeed(), CutLayout::Head);
                    const auto ref = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), *neck);
                    for (const float strength : { 1.f, .45f })
                        if (tryNeck(variation.tilt(cutAxis, ref, .13f * strength),
                                cutDistance
                                    + neckLength * AnatomicalCutPlane::HeightVariation * variation.height * strength,
                                false))
                        {
                            varied = true;
                            break;
                        }
                }
                return true;
            };

            if (!tryResolvePlane(false))
                return false;
            if (!insideNeck && hasSeamlessNeckCandidate)
            {
                if (!tryResolvePlane(true))
                    return false;
            }
            if (!insideNeck)
            {
                mDecapitationFailure = 13;
                if (logRejection && !prewarmOnly && previousFailure != 13)
                {
                    Log(Debug::Warning) << "Decapitation anatomical plane rejected: neckLength=" << neckLength
                        << " retainedMaximum=" << prepared->retainedVertexMaximum << " cutDistance=" << cutDistance
                        << " neckRange=" << neckMinimum << "," << neckMaximum << " headMinimum=" << headMinimum;
                    Log(Debug::Warning) << "Decapitation plane search rejected: candidates="
                        << searchDiagnostics.normalCandidates << " axisRejected=" << searchDiagnostics.axisRejected
                        << " intervalRejected=" << searchDiagnostics.intervalRejected
                        << " contourTests=" << searchDiagnostics.contourTests
                        << " contourRejected=" << searchDiagnostics.contourRejected
                        << " bestClearance=" << searchDiagnostics.bestClearance
                        << " fallbackNormals=" << searchDiagnostics.fallbackNormalCandidates
                        << " fallbackContourTests=" << searchDiagnostics.fallbackContourTests
                        << " fallbackSlabTests=" << searchDiagnostics.fallbackSlabTests
                        << " budgetExhausted=" << searchDiagnostics.fallbackBudgetExhausted
                        << " invalidInput=" << searchDiagnostics.invalidInput;
                }
                if (logRejection && auditRejection)
                    dumpRejectedDecapitation(*neck, head, retainedPoints, neckPoints, headPoints, neckTriangles,
                        snapshots, snapshotParts, retainedAuditSurfaces, searchDiagnostics);
                if (logRejection && !prewarmOnly && previousFailure != 13)
                    Log(Debug::Warning) << "Decapitation retained-skin plane rejected: neckLength=" << neckLength
                        << " retainedMaximum=" << prepared->retainedVertexMaximum << " cutDistance=" << cutDistance
                        << " retainedRigs=" << prepared->retainedRigs.size() << " retainedVertices=" << prepared->retainedVertices
                        << " neck=" << neck->getTrans().x() << "," << neck->getTrans().y() << "," << neck->getTrans().z()
                        << " head=" << head.getTrans().x() << "," << head.getTrans().y() << "," << head.getTrans().z();
                return false;
            }
            prepared->lower->setName("Brutal Decapitation Lower");
            prepared->upper->setName("Brutal Decapitation Upper");
            if(!prepared->build(snapshots,*neck,head,state,cutDistance,cutAxis,mDecapitationHeadCapState))
            {
                mDecapitationFailure=prepared->failure?prepared->failure:12;
                // An open collar can be handled by the shared skin partition.
                // Keep per-mesh diagnostics for explicit geometry audits.
                if (auditRejection && logRejection && previousFailure != mDecapitationFailure)
                {
                    Log(Debug::Warning) << "Decapitation contour diagnostic stage=" << mDecapitationFailure
                        << " sourceTriangles=" << prepared->sourceTriangles
                        << " plane=" << prepared->diagnosticCenter.x() << "," << prepared->diagnosticCenter.y() << ","
                        << prepared->diagnosticCenter.z() << " normal=" << prepared->diagnosticNormal.x() << ","
                        << prepared->diagnosticNormal.y() << "," << prepared->diagnosticNormal.z();
                    for (const auto& range : prepared->diagnosticRanges)
                        Log(Debug::Warning) << "Decapitation snapshot plane range=" << range.x() << "," << range.y()
                            << " triangles=" << range.z();
                }
                return false;
            }
            mResourceSystem->getSceneManager()->recreateShaders(prepared->lower);
            mResourceSystem->getSceneManager()->recreateShaders(prepared->upper);
            if (!prewarmOnly)
                transferBloodDecalsToHead(*prepared, true);
            prepared->prepareDrawBuffers();
            if(prewarmOnly)
            {
                osg::ref_ptr<osg::Group> preview=new osg::Group;
                preview->addChild(prepared->lower);preview->addChild(prepared->upper);
                // Keep at most one pending preview per NPC when equipment changes.
                // Finish all subgraph preparation and prewarm mutations before handing
                // the nodes to ICO's DrawThreadPerContext compilation queue.
                mDecapitationRenderPrewarm.reset();
                mDecapitationRenderPrewarm=ClippedRenderPrewarm::attach(preview,mObjectRoot);
                mDecapitationWarmDrawables=mDecapitationRenderPrewarm ? mDecapitationRenderPrewarm->drawableCount() : 0;
                if(auto* compile=mResourceSystem->getSceneManager()->getIncrementalCompileOperation())
                {
                    compile->add(prepared->lower);compile->add(prepared->upper);
                    mDecapitationPrewarmQueued+=2;
                }
                return true;
            }
            // All allocation, decoding and contour validation finished before any visible mutation.
            if(mDecapitation)mDecapitation->restore();
            bool replacedBodyPart = false;
            for(int part=0;part<ESM::PRT_Count;++part)
                if(replaced[part] && mObjectParts[part])
                {
                    if (part != ESM::PRT_Head && part != ESM::PRT_Hair && part != ESM::PRT_Neck)
                        replacedBodyPart = true;
                    auto node=mObjectParts[part]->getNode();
                    prepared->originals.emplace_back(node, node->getNodeMask());
                    node->setNodeMask(0);
                }
            if (replacedBodyPart)
                clearRagdollGarmentCoverage();
            neckNode->second->addChild(prepared->lower);
            headNode->second->addChild(prepared->upper);
            if (mSkeleton)
                mSkeleton->bumpStructureVersion();
            prepared->committed=true;
            for(auto& retainedRig:prepared->retainedRigs)
                retainedRig.geometry->setBonePoseOverrides(std::move(retainedRig.poses));
            prepared->preparationMilliseconds=std::chrono::duration<double,std::milli>(
                std::chrono::steady_clock::now()-preparationStart).count();
            mDecapitationReplacedParts = replaced;
            mDecapitation=std::move(prepared);
            mDecapitationFailure=0;
            refreshDetachedVisibilityNodes();
            return true;
        }
        catch(const std::exception& error)
        { if(logRejection && !prewarmOnly)Log(Debug::Warning)<<"Procedural head separation rejected: "<<error.what();return false; }
        };
        const osg::Matrixf posedHead = mDecapitation ? mDecapitation->headInNeck * *neck
            : mRestoredHeadInNeck ? *mRestoredHeadInNeck * *neck : *actualHead;
        // A replacement helmet/neck mesh can need a different anatomical snapshot.
        // Retry through the same contour/closure guards before retaining old geometry.
        const bool canNeutralFallback = !prewarmOnly && !mStandaloneCut;
        const auto buildPose = [&](const osg::Matrixf& pose, bool logRejection) {
            return attemptBuild(pose, logRejection, canNeutralFallback)
                || (varied && attemptBuild(pose, logRejection, false));
        };
        osg::Vec3f neckPos, neckScale, actualHeadPos, actualHeadScale;
        osg::Quat neckRot, neckSo, actualHeadRot, actualHeadSo;
        neck->decompose(neckPos, neckRot, neckScale, neckSo);
        actualHead->decompose(actualHeadPos, actualHeadRot, actualHeadScale, actualHeadSo);
        const float maxAnatomicalNeck = 9.0f * std::max(1.f, std::max({ neckScale.x(), neckScale.y(), neckScale.z() }));
        const float rawNeckLen = (posedHead.getTrans() - neckPos).length();
        const bool headDisplaced = canNeutralFallback && rawNeckLen > maxAnatomicalNeck;
        if (!headDisplaced && buildPose(posedHead, !canNeutralFallback && !mStandaloneCut))
            return true;
        if (canNeutralFallback)
        {
            // A lying ragdoll corpse (or stock death pose / restored ragdoll pose on reload)
            // can flex the chin into the chest or already have Bip01 Head separated from
            // Bip01 Neck. Reconstruct an un-bent anatomical head relative to neck purely
            // for snapshot clipping; upper still attaches to live Bip01 Head at its exact
            // floor pose.
            osg::Vec3f neckUp = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), *neck);
            if (neckUp.normalize() > 1e-4f)
            {
                const float scaleRef = std::max(0.85f, std::max({ neckScale.x(), neckScale.y(), neckScale.z() }));
                const float neutralLen = headDisplaced
                    ? (6.2f * scaleRef)
                    : std::clamp((actualHeadPos - neckPos).length(), 5.f * scaleRef, 7.5f * scaleRef);
                const osg::Matrixf neutralHead = osg::Matrixf::scale(actualHeadScale)
                    * osg::Matrixf::rotate(neckRot)
                    * osg::Matrixf::translate(neckPos + neckUp * neutralLen);
                if (buildPose(neutralHead, true))
                    return true;
            }
        }
        return false;
    }

    void NpcAnimation::removeIndividualPart(ESM::PartReferenceType type)
    {
        if (type == ESM::PRT_Weapon)
        {
            mBowMountAdjust.makeIdentity();
            mNpcBowEquipped = false;
            mHasLastBowArrowAim = false;
            mBowstringMorphs.clear();
            mBowstringWeaponNode = nullptr;
        }
        if (type == ESM::PRT_Skirt || type == ESM::PRT_LKnee || type == ESM::PRT_RKnee)
            clearRagdollGarmentCoverage();
        mPartPriorities[type] = 0;
        mPartslots[type] = -1;

        mObjectParts[type].reset();
        mPartModels[type].clear();
        mFirstPersonWristCoverage[type].clear();
        if (!mSoundIds[type].empty() && !mSoundsDisabled)
        {
            MWBase::Environment::get().getSoundManager()->stopSound3D(mPtr, mSoundIds[type]);
            mSoundIds[type] = ESM::RefId();
        }
    }

    void NpcAnimation::stopPartSounds()
    {
        if (mSoundsDisabled)
            return;
        const auto soundManager = MWBase::Environment::get().getSoundManager();
        for (ESM::RefId& soundId : mSoundIds)
        {
            if (!soundId.empty())
            {
                soundManager->stopSound3D(mPtr, soundId);
                soundId = ESM::RefId();
            }
        }
    }

    void NpcAnimation::reserveIndividualPart(ESM::PartReferenceType type, int group, int priority)
    {
        if (priority > mPartPriorities[type])
        {
            removeIndividualPart(type);
            mPartPriorities[type] = priority;
            mPartslots[type] = group;
        }
    }

    void NpcAnimation::removePartGroup(int group)
    {
        for (int i = 0; i < ESM::PRT_Count; i++)
        {
            if (mPartslots[i] == group)
                removeIndividualPart((ESM::PartReferenceType)i);
        }
    }

    bool NpcAnimation::isFemalePart(const ESM::BodyPart* bodypart)
    {
        return bodypart->mData.mFlags & ESM::BodyPart::BPF_Female;
    }

    namespace
    {
        class RobeRigVisitor : public osg::NodeVisitor
        {
        public:
            RobeRigVisitor() : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN) {}
            void apply(osg::Drawable& drawable) override
            {
                if (auto* rig = dynamic_cast<SceneUtil::RigGeometry*>(&drawable))
                    mRigs.push_back(rig);
                else if (auto* holder = dynamic_cast<SceneUtil::RigGeometryHolder*>(&drawable))
                    mRigHolders.push_back(holder);
            }
            std::vector<SceneUtil::RigGeometry*> mRigs;
            std::vector<SceneUtil::RigGeometryHolder*> mRigHolders;
        };
    }

    void NpcAnimation::fitFirstPersonWrists()
    {
        // The robe reserves Forearm, but a separate rigid Wrist skin still survives under its
        // fitted sleeve. Keep the exposed distal wrist and a one-unit overlap inside the cuff.
        RobeRigVisitor robe;
        mObjectParts[ESM::PRT_Cuirass]->getNode()->accept(robe);
        for (const auto& [part, forearm, bone] : {
                 std::tuple{ESM::PRT_LWrist, ESM::PRT_LForearm, "Bip01 L Forearm"},
                 std::tuple{ESM::PRT_RWrist, ESM::PRT_RForearm, "Bip01 R Forearm"} })
        {
            if (!mObjectParts[part] || mPartslots[part] != -1 || !mFirstPersonWristCoverage[part].empty()
                || mPartslots[forearm] != MWWorld::InventoryStore::Slot_Robe)
                continue;
            std::optional<float> end;
            for (const auto* rig : robe.mRigs)
                if (const auto x = rig->getBoneLocalMaxX(bone); x && (!end || *x > *end))
                    end = x;
            if (!end)
                continue; // Sleeveless or unsupported garment: preserve its ordinary skin.
            class WristVisitor : public osg::NodeVisitor
            {
            public:
                std::string_view bone;
                float end;
                std::vector<std::tuple<osg::ref_ptr<osg::Group>, osg::ref_ptr<osg::Group>, osg::ref_ptr<osg::Geometry>>> surfaces;
                WristVisitor(std::string_view b, float x) : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN), bone(b), end(x) {}
                void apply(osg::Drawable& drawable) override
                {
                    auto* geometry = drawable.asGeometry();
                    if (!geometry || dynamic_cast<SceneUtil::RigGeometry*>(&drawable))
                        return;
                    const auto& path = getNodePath();
                    const auto start = std::find_if(path.begin(), path.end(),
                        [&](const auto* node){ return Misc::StringUtils::ciEqual(node->getName(), bone); });
                    if (start == path.end() || path.size() < 2)
                        return;
                    auto* parent = path[path.size()-2]->asGroup();
                    if (!parent)
                        return;
                    const osg::Matrixd local = osg::computeLocalToWorld(osg::NodePath(start+1, path.end()));
                    osg::ref_ptr<SceneUtil::BodyPartCoverage> clip = new SceneUtil::BodyPartCoverage;
                    if (!clip->setPlane({local(0,0), local(1,0), local(2,0), local(3,0)-end}))
                        return;
                    osg::ref_ptr<osg::Group> wrapper = new osg::Group;
                    wrapper->setName("First-person wrist beneath robe cuff");
                    wrapper->addCullCallback(clip);
                    wrapper->addChild(geometry);
                    surfaces.emplace_back(parent, wrapper, geometry);
                }
            } visitor(bone, *end-1.f);
            auto node = mObjectParts[part]->getNode();
            const auto paths = node->getParentalNodePaths();
            if (paths.empty())
                continue;
            for (std::size_t i=0; i+1<paths.front().size(); ++i)
                visitor.pushOntoNodePath(paths.front()[i]);
            node->accept(visitor);
            // Modify the scene after traversal; every wrapper belongs only to this body-part instance.
            for (const auto& [parent, wrapper, geometry] : visitor.surfaces)
                parent->replaceChild(geometry, wrapper);
            if (!visitor.surfaces.empty())
                mFirstPersonWristCoverage[part] = mPartModels[ESM::PRT_Cuirass];
        }
    }

    void NpcAnimation::fitFirstPersonRobe(osg::Node& node)
    {
        RobeRigVisitor visitor;
        node.accept(visitor);
        for (auto* rig : visitor.mRigs)
        {
            if (mBodyAwareness)
            {
                // This body has no arms of its own: the viewmodel draws them, and left here the
                // sleeves would hang from unseen arm bones in front of the camera.
                rig->removeTrianglesOfBones({ "Bip01 L UpperArm", "Bip01 R UpperArm", "Bip01 L Forearm",
                    "Bip01 R Forearm", "Bip01 L Hand", "Bip01 R Hand" });
            }
            else
            {
                // Wide hanging sleeves fill the view when the arms come up near the camera, as they do with
                // daggers. Fit them to the arm, tighter toward the hand, which stays closest to the eye.
                rig->slimAroundBones({ { "Bip01 L UpperArm", .75f }, { "Bip01 R UpperArm", .75f },
                    { "Bip01 L Forearm", .5f }, { "Bip01 R Forearm", .5f },
                    { "Bip01 L Hand", .5f }, { "Bip01 R Hand", .5f } });
            }
        }
        if (!mBodyAwareness)
            // Looking along a sleeve shows its inside: cloth, not the ground through it.
            node.getOrCreateStateSet()->setMode(GL_CULL_FACE, osg::StateAttribute::OFF);
    }

    bool NpcAnimation::addOrReplaceIndividualPart(ESM::PartReferenceType type, int group, int priority,
        VFS::Path::NormalizedView mesh, bool enchantedGlow, osg::Vec4f* glowColor, bool isLight)
    {
        if (mBodyAwareness && !mShadowOnly)
        {
            // Keep the actual worn torso/leg records. Arms, head and carried equipment
            // belong exclusively to the primary viewmodel, including during a kick.
            switch (type)
            {
                case ESM::PRT_Cuirass: case ESM::PRT_Groin: case ESM::PRT_Skirt:
                case ESM::PRT_RLeg: case ESM::PRT_LLeg: case ESM::PRT_RKnee: case ESM::PRT_LKnee:
                case ESM::PRT_RAnkle: case ESM::PRT_LAnkle: case ESM::PRT_RFoot: case ESM::PRT_LFoot:
                case ESM::PRT_Tail:
                    break;
                default:
                    return false;
            }
        }
        if ((mPlayerDeathView || useFullBodyFirstPerson()) && mPtr == MWMechanics::getPlayer())
        {
            // A death pose can expose the collar. Keep its neck surface in place.
            if (type == ESM::PRT_Head || type == ESM::PRT_Hair || (type == ESM::PRT_Neck && !mPlayerDeathView))
                return false;
        }
        if (mViewMode == VM_FirstPerson && mNpcType != Type_Werewolf && !mShadowOnly && !mPlayerDeathView
            && (Settings::game().mFirstPersonFullBody || MWMechanics::brutalDmFirstPerson())
            && mPtr == MWMechanics::getPlayer() && (type == ESM::PRT_LPauldron || type == ESM::PRT_RPauldron))
            return false;
        if (priority <= mPartPriorities[type])
            return false;

        removeIndividualPart(type);
        mPartslots[type] = group;
        mPartPriorities[type] = priority;
        try
        {
            std::string_view bonename = sPartList.at(type);
            if (type == ESM::PRT_Shield && carriesLeftWeapon())
                bonename = sBrutalLeftWeaponBone;
            // The Dark Messiah bow set holds the bow in the left hand's own mount.
            const bool leftBow = type == ESM::PRT_Weapon && (mViewMode == VM_FirstPerson || mShadowOnly)
                && mViewmodelSet == BrutalViewmodel_Bow && getNode(sBrutalLeftWeaponBone);
            if (leftBow)
                bonename = sBrutalLeftWeaponBone;
            else if (type == ESM::PRT_Weapon)
            {
                const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
                MWWorld::ConstContainerStoreIterator weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (weapon != inv.end() && weapon->getType() == ESM::Weapon::sRecordId)
                {
                    const ESM::RefId weaponTypeId = weapon->get<ESM::Weapon>()->mBase->mData.mType;
                    const std::string& weaponBonename = MWMechanics::getWeaponType(weaponTypeId)->mAttachBone;

                    if (weaponTypeId == ESM::WeaponType::MarksmanBow && mArrowMount && getNode("Brutal Archer Grip"))
                    {
                        bonename = "Brutal Archer Grip";
                        mNpcBowEquipped = true;
                    }
                    else if (weaponBonename != bonename)
                    {
                        const NodeMap& nodeMap = getNodeMap();
                        NodeMap::const_iterator found = nodeMap.find(weaponBonename);
                        if (found != nodeMap.end())
                            bonename = weaponBonename;
                    }
                }
            }

            // PRT_Hair seems to be the only type that breaks consistency and uses a filter that's different from the
            // attachment bone
            const std::string_view bonefilter = (type == ESM::PRT_Hair) ? std::string_view{ "hair" } : bonename;
            mObjectParts[type] = insertBoundedPart(mesh, bonename, bonefilter, enchantedGlow && !mShadowOnly, glowColor, isLight);
            mPartModels[type] = mesh.value();
            if (mViewMode == VM_FirstPerson && mNpcType != Type_Werewolf && !useFullBodyFirstPerson() && !mBodyAwareness
                && mPtr == MWMechanics::getPlayer() && MWMechanics::brutalDmFirstPerson()
                && type != ESM::PRT_Weapon && type != ESM::PRT_Shield)
            {
                // Some ordinary .1st garments include a chest weighted to Spine2.
                // That torso lies outside the arm rig's aimed/lowered neck subtree.
                // The separate body owns it; keep only arm-owned surfaces here.
                RobeRigVisitor visitor;
                mObjectParts[type]->getNode()->accept(visitor);
                const auto retainArms = [](auto* rig) {
                    std::vector<std::string> arms{ "Bip01 L Clavicle", "Bip01 R Clavicle",
                        "Bip01 L UpperArm", "Bip01 R UpperArm", "Bip01 L Forearm", "Bip01 R Forearm",
                        "Bip01 L Hand", "Bip01 R Hand" };
                    for (const auto& bone : rig->getInfluencingBoneNames())
                        if (Misc::StringUtils::lowerCase(bone).starts_with("bip01 l finger")
                            || Misc::StringUtils::lowerCase(bone).starts_with("bip01 r finger"))
                            arms.push_back(bone);
                    rig->retainTrianglesOfBones(arms);
                };
                for (auto* rig : visitor.mRigs)
                    retainArms(rig);
                for (auto* rig : visitor.mRigHolders)
                    retainArms(rig);
            }
            if (group == MWWorld::InventoryStore::Slot_Robe && mPtr == MWMechanics::getPlayer()
                && !mShadowOnly && (mBodyAwareness || (mViewMode == VM_FirstPerson && !useFullBodyFirstPerson())))
                fitFirstPersonRobe(*mObjectParts[type]->getNode());
        }
        catch (std::exception& e)
        {
            mAttachedOutfit.reset(); // Retry missing attachments on the next equipment update.
            Log(Debug::Error) << "Error adding NPC part: " << e.what();
            return false;
        }

        if (!mSoundsDisabled && group == MWWorld::InventoryStore::Slot_CarriedLeft)
        {
            const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
            MWWorld::ConstContainerStoreIterator csi = inv.getSlot(group);
            if (csi != inv.end())
            {
                const auto soundId = csi->getClass().getSound(*csi);
                if (!soundId.empty())
                {
                    if (MWBase::Environment::get().getSoundManager()->playSound3D(
                            mPtr, soundId, 1.0f, 1.0f, MWSound::Type::Sfx, MWSound::PlayMode::Loop))
                        mSoundIds[type] = soundId;
                }
            }
        }

        osg::Node* node = mObjectParts[type]->getNode();
        if (node->getNumChildrenRequiringUpdateTraversal() > 0)
        {
            std::shared_ptr<SceneUtil::ControllerSource> src;
            if (type == ESM::PRT_Head)
            {
                src = mHeadAnimationTime;

                if (const SceneUtil::TextKeyMap* keys = SceneUtil::findUserData<SceneUtil::TextKeyMap>(*node))
                {
                    for (const auto& key : *keys)
                    {
                        if (Misc::StringUtils::ciEqual(key.second, "talk: start"))
                            mHeadAnimationTime->setTalkStart(key.first);
                        if (Misc::StringUtils::ciEqual(key.second, "talk: stop"))
                            mHeadAnimationTime->setTalkStop(key.first);
                        if (Misc::StringUtils::ciEqual(key.second, "blink: start"))
                            mHeadAnimationTime->setBlinkStart(key.first);
                        if (Misc::StringUtils::ciEqual(key.second, "blink: stop"))
                            mHeadAnimationTime->setBlinkStop(key.first);
                    }
                }
                SceneUtil::ForceControllerSourcesVisitor assignVisitor(std::move(src));
                node->accept(assignVisitor);
            }
            else
            {
                if (type == ESM::PRT_Weapon)
                    src = mWeaponAnimationTime;
                else
                    src = mAnimationTimePtr[0];
                SceneUtil::AssignControllerSourcesVisitor assignVisitor(std::move(src));
                node->accept(assignVisitor);
            }
        }

        return true;
    }

    void NpcAnimation::addPartGroup(int group, int priority, const std::vector<ESM::PartReference>& parts,
        bool enchantedGlow, osg::Vec4f* glowColor)
    {
        const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();
        const MWWorld::Store<ESM::BodyPart>& partStore = store.get<ESM::BodyPart>();

        const bool carried
            = group == MWWorld::InventoryStore::Slot_CarriedLeft || group == MWWorld::InventoryStore::Slot_CarriedRight;
        const bool firstPersonParts = mViewMode == VM_FirstPerson && !useFullBodyFirstPerson();
        const auto findPart = [&](const ESM::RefId& id) {
            if (firstPersonParts)
                return partStore.search(ESM::RefId::stringRefId(id.getRefIdString() + ".1st"));
            return partStore.search(id);
        };
        for (const ESM::PartReference& part : parts)
        {
            // Modded shields may also cover the torso, and garments can reserve
            // a carried slot. Those outfits must be resolved together every time.
            if (carried != (part.mPart == ESM::PRT_Shield || part.mPart == ESM::PRT_Weapon))
                mAttachedOutfit.reset();

            const ESM::BodyPart* bodypart = nullptr;
            if (!mNpc->isMale() && !part.mFemale.empty())
            {
                bodypart = findPart(part.mFemale);
                if (!bodypart && mViewMode == VM_FirstPerson)
                {
                    bodypart = partStore.search(part.mFemale);
                    if (bodypart
                        && !(bodypart->mData.mPart == ESM::BodyPart::MP_Hand
                            || bodypart->mData.mPart == ESM::BodyPart::MP_Wrist
                            || bodypart->mData.mPart == ESM::BodyPart::MP_Forearm
                            || bodypart->mData.mPart == ESM::BodyPart::MP_Upperarm))
                        bodypart = nullptr;
                }
                else if (!bodypart)
                    Log(Debug::Warning) << "Warning: Failed to find body part '" << part.mFemale << "'";
            }
            if (!bodypart && !part.mMale.empty())
            {
                bodypart = findPart(part.mMale);
                if (!bodypart && mViewMode == VM_FirstPerson)
                {
                    bodypart = partStore.search(part.mMale);
                    if (bodypart
                        && !(bodypart->mData.mPart == ESM::BodyPart::MP_Hand
                            || bodypart->mData.mPart == ESM::BodyPart::MP_Wrist
                            || bodypart->mData.mPart == ESM::BodyPart::MP_Forearm
                            || bodypart->mData.mPart == ESM::BodyPart::MP_Upperarm))
                        bodypart = nullptr;
                }
                else if (!bodypart)
                    Log(Debug::Warning) << "Warning: Failed to find body part '" << part.mMale << "'";
            }

            if (bodypart)
                addOrReplaceIndividualPart(static_cast<ESM::PartReferenceType>(part.mPart), group, priority,
                    Misc::ResourceHelpers::correctMeshPath(bodypart->mModel.getNormalized()), enchantedGlow, glowColor);
            else
                reserveIndividualPart((ESM::PartReferenceType)part.mPart, group, priority);
        }
    }

    void NpcAnimation::addControllers()
    {
        Animation::addControllers();

        mLevitationLegControllers = {};
        mBodyTwistControllers = {};
        if (mBodyAwareness)
        {
            mLevitationLegControllers[0] = addRotateController("bip01 l thigh");
            mLevitationLegControllers[1] = addRotateController("bip01 r thigh");
            for (auto& controller : mLevitationLegControllers)
                if (controller)
                    controller->setEnabled(false);

            static constexpr std::array<std::string_view, 3> spineBones
                = { "bip01 spine", "bip01 spine1", "bip01 spine2" };
            for (size_t i = 0; i < spineBones.size(); ++i)
            {
                mBodyTwistControllers[i] = addRotateController(spineBones[i]);
                if (mBodyTwistControllers[i])
                    mBodyTwistControllers[i]->setEnabled(false);
            }
        }

        // The visible torso and legs keep their world-space pose.
        if (mBodyAwareness && !mShadowOnly)
            return;
        mFirstPersonNeckController = nullptr;
        mFirstPersonArmPitchControllers = {};
        mShieldElbowController = nullptr;
        if (mViewMode != VM_FirstPerson)
        {
            mArmPitchFactor = 1.f;
            mArmPitchFactorInitialized = false;
        }
        WeaponAnimation::deleteControllers();

        if (mViewMode == VM_FirstPerson)
        {
            // If there is no active animation, then the bip01 neck node will not be updated each frame, and the
            // RotateController will accumulate rotations.
            if (mStates.size() > 0)
            {
                osg::ref_ptr<osg::MatrixTransform> neckNode;
                {
                    std::lock_guard<std::mutex> lock(mNodeMapMutex);
                    if (NodeMap::iterator found = mNodeMap.find("bip01 neck"); found != mNodeMap.end())
                        neckNode = found->second;
                }
                if (neckNode)
                {
                    osg::MatrixTransform* node = neckNode.get();
                    mFirstPersonNeckController = new RotateController(mObjectRoot.get());
                    osg::observer_ptr<NpcAnimation> selfObs(this);
                    mFirstPersonNeckController->setOffsetProvider([selfObs] {
                        osg::ref_ptr<NpcAnimation> anim;
                        if (!selfObs.lock(anim))
                            return osg::Vec3f();
                        osg::Vec3f offset = anim->liveBodyEyeOffset();
                        // The high kick leans over the support leg. That sideways eye
                        // travel makes a low, straight shin appear to swing inward.
                        // Read the animated ancestor here so the arms and eye stay in sync.
                        if (anim->mKickPose.active
                            && (anim->mKickPose.group == "brutal_kick1h" || anim->mKickPose.group == "brutal_kick"))
                        {
                            if (!anim->useStableCrossbowCamera())
                            {
                                const auto* carrier = dynamic_cast<const osg::MatrixTransform*>(
                                    anim->getNode("Brutal Camera Carrier"));
                                if (carrier)
                                {
                                    const osg::Vec3f travel = carrier->getMatrix().getTrans();
                                    const float low = lowKickWeight(anim->mKickPose.currentElevRad);
                                    offset.x() -= travel.x() * low;
                                    // A deep backward lean hides a low kick behind the torso.
                                    offset.y() -= travel.y() * (0.8f * low);
                                }
                            }
                            if (!anim->useFullBodyFirstPerson())
                            {
                                const auto* baseNode = anim->mPtr.getRefData().getBaseNode();
                                const float heightScale
                                    = baseNode ? std::clamp(baseNode->getScale().z(), 0.7f, 1.4f) : 1.f;
                                offset += computeKickPelvisShift(anim->mKickPose.group, anim->mKickPose.kickTime,
                                    anim->mKickPose.currentElevRad, heightScale);
                            }
                        }
                        return offset;
                    });
                    const bool dmFirstPerson = mNpcType != Type_Werewolf && MWMechanics::brutalDmFirstPerson();
                    if (dmFirstPerson)
                        mFirstPersonNeckController->setRotationCarrier(
                            dynamic_cast<const osg::MatrixTransform*>(getNode("Brutal Camera Carrier")));
                    node->addUpdateCallback(mFirstPersonNeckController);
                    mActiveControllers.emplace_back(node, mFirstPersonNeckController);
                    if (!useFullBodyFirstPerson() && !mBodyAwareness && mPtr == MWMechanics::getPlayer()
                        && dmFirstPerson)
                    {
                        int idx = 0;
                        for (const char* bone : { "bip01 l clavicle", "bip01 r clavicle" })
                        {
                            osg::ref_ptr<osg::MatrixTransform> clavicleNode;
                            {
                                std::lock_guard<std::mutex> lock(mNodeMapMutex);
                                if (auto it = mNodeMap.find(bone); it != mNodeMap.end())
                                    clavicleNode = it->second;
                            }
                            if (clavicleNode)
                            {
                                osg::MatrixTransform* clavicle = clavicleNode.get();
                                auto* ctrl = new RotateController(mObjectRoot.get());
                                ctrl->setTransientPose(true);
                                ctrl->setPivotProvider([selfObs] {
                                    osg::ref_ptr<NpcAnimation> anim;
                                    if (!selfObs.lock(anim) || !anim->mFirstPersonNeckController)
                                        return osg::Vec3f();
                                    return anim->mFirstPersonNeckController->getLastPostPivot();
                                });
                                ctrl->setEnabled(false);
                                clavicle->addUpdateCallback(ctrl);
                                mActiveControllers.emplace_back(clavicle, ctrl);
                                mFirstPersonArmPitchControllers[idx] = ctrl;
                            }
                            ++idx;
                        }
                        if (hasShieldViewmodel())
                        {
                            osg::ref_ptr<osg::MatrixTransform> forearmNode;
                            {
                                std::lock_guard<std::mutex> lock(mNodeMapMutex);
                                if (auto it = mNodeMap.find("bip01 l forearm"); it != mNodeMap.end())
                                    forearmNode = it->second;
                            }
                            if (forearmNode)
                            {
                                // Stop the transform path at the forearm itself so the
                                // rotation is in its parent's (upper arm) joint frame.
                                auto* forearm = forearmNode.get();
                                mShieldElbowController = new RotateController(forearm);
                                mShieldElbowController->setEnabled(false);
                                mShieldElbowController->setTransientPose(true);
                                forearm->addUpdateCallback(mShieldElbowController);
                                mActiveControllers.emplace_back(forearm, mShieldElbowController);
                            }
                        }
                    }
                }
            }
        }
        else if (mViewMode == VM_Normal)
        {
            mSwimCameraPivotBlend = 0.f;
            mSlideCameraPivotBlend = 0.f;
            std::lock_guard<std::mutex> lock(mNodeMapMutex);
            WeaponAnimation::addControllers(mNodeMap, mActiveControllers, mObjectRoot.get());
        }
    }

    void NpcAnimation::showWeapons(bool showWeapon)
    {
        if (mBodyAwareness && !mShadowOnly)
            return; // In particular, do not clear the real player's attacking flag.
        mShowWeapons = showWeapon;
        mAmmunition.reset();
        if (showWeapon)
        {
            const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
            MWWorld::ConstContainerStoreIterator weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
            if (weapon != inv.end())
            {
                osg::Vec4f glowColor = weapon->getClass().getEnchantmentColor(*weapon);
                const VFS::Path::Normalized mesh = weapon->getClass().getCorrectedModel(*weapon);
                addOrReplaceIndividualPart(ESM::PRT_Weapon, MWWorld::InventoryStore::Slot_CarriedRight, 1, mesh,
                    !weapon->getClass().getEnchantment(*weapon).empty(), &glowColor);

                // Crossbows start out with a bolt attached
                if (weapon->getType() == ESM::Weapon::sRecordId
                    && weapon->get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::MarksmanCrossbow)
                {
                    const ESM::RefId ammotype
                        = MWMechanics::getWeaponType(ESM::WeaponType::MarksmanCrossbow)->mAmmoType;
                    MWWorld::ConstContainerStoreIterator ammo = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
                    if (ammo != inv.end() && ammo->get<ESM::Weapon>()->mBase->mData.mType == ammotype)
                        attachArrow();
                }
            }
        }
        else
        {
            removeIndividualPart(ESM::PRT_Weapon);
            // If we remove/hide weapon from player, we should reset attack animation as well
            if (!mBodyAwareness && mPtr == MWMechanics::getPlayer())
                mPtr.getClass().getCreatureStats(mPtr).setAttackingOrSpell(false);
        }

        updateHolsteredWeapon(!mShowWeapons);
        updateQuiver();
        if (mPlayerShadowAnimation)
            mPlayerShadowAnimation->showWeapons(mShowWeapons);
        updateCullSnapshot();
    }

    bool NpcAnimation::updateCarriedLeftVisible(ESM::RefId weaptype) const
    {
        if (mPtr == MWMechanics::getPlayer()
            && mPtr.getClass().getCreatureStats(mPtr).mBrutalCarryingObject)
            return false;

        if (carriesLeftWeapon())
            return mPtr.getClass().getCreatureStats(mPtr).getDrawState() == MWMechanics::DrawState::Weapon;

        // First-person armor shields are part of the drawn combat stance. A torch
        // remains useful while unarmed, and other actors keep the normal rules.
        if (mViewMode == VM_FirstPerson && MWMechanics::brutalDmFirstPerson()
            && mPtr == MWMechanics::getPlayer() && carriesShield()
            && mPtr.getClass().getCreatureStats(mPtr).getDrawState() == MWMechanics::DrawState::Nothing)
            return false;

        if (Settings::game().mShieldSheathing)
        {
            const MWWorld::Class& cls = mPtr.getClass();
            MWMechanics::CreatureStats& stats = cls.getCreatureStats(mPtr);
            if (stats.getDrawState() == MWMechanics::DrawState::Nothing)
            {
                SceneUtil::FindByNameVisitor findVisitor("Bip01 AttachShield");
                mObjectRoot->accept(findVisitor);
                if (findVisitor.mFoundNode || mViewMode == VM_FirstPerson)
                {
                    const MWWorld::InventoryStore& inv = cls.getInventoryStore(mPtr);
                    const MWWorld::ConstContainerStoreIterator shield
                        = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                    if (shield != inv.end() && shield->getType() == ESM::Armor::sRecordId
                        && !getSheathedShieldMesh(*shield).empty())
                        return false;
                }
            }
        }

        return !(MWMechanics::getWeaponType(weaptype)->mFlags & ESM::WeaponType::TwoHanded);
    }

    void NpcAnimation::showCarriedLeft(bool show)
    {
        if (mBodyAwareness && !mShadowOnly)
            return;
        if (show && mViewMode == VM_FirstPerson && MWMechanics::brutalDmFirstPerson()
            && mPtr == MWMechanics::getPlayer() && carriesShield()
            && mPtr.getClass().getCreatureStats(mPtr).getDrawState() == MWMechanics::DrawState::Nothing)
            show = false;
        // Only the Dark Messiah arms rig has a mount for a second dagger.
        if (show && carriesLeftWeapon()
            && (getNode(sBrutalLeftWeaponBone) == nullptr
                || mPtr.getClass().getCreatureStats(mPtr).getDrawState() != MWMechanics::DrawState::Weapon))
            show = false;
        mShowCarriedLeft = show;
        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        MWWorld::ConstContainerStoreIterator iter = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
        if (show && iter != inv.end())
        {
            osg::Vec4f glowColor = iter->getClass().getEnchantmentColor(*iter);
            VFS::Path::Normalized mesh = iter->getClass().getCorrectedModel(*iter);
            // For shields we must try to use the body part model
            if (iter->getType() == ESM::Armor::sRecordId)
            {
                mesh = getShieldMesh(*iter, !mNpc->isMale());
            }
            if (mesh.empty()
                || addOrReplaceIndividualPart(ESM::PRT_Shield, MWWorld::InventoryStore::Slot_CarriedLeft, 1, mesh,
                    !iter->getClass().getEnchantment(*iter).empty(), &glowColor,
                    iter->getType() == ESM::Light::sRecordId))
            {
                if (mesh.empty())
                    reserveIndividualPart(ESM::PRT_Shield, MWWorld::InventoryStore::Slot_CarriedLeft, 1);
                if (!mShadowOnly && iter->getType() == ESM::Light::sRecordId && mObjectParts[ESM::PRT_Shield])
                    addExtraLight(mObjectParts[ESM::PRT_Shield]->getNode()->asGroup(),
                        SceneUtil::LightCommon(*iter->get<ESM::Light>()->mBase));
            }
            if (!mShadowOnly && iter->getType() == ESM::Armor::sRecordId && mObjectParts[ESM::PRT_Shield])
                restoreShieldProjectiles(*iter, mObjectParts[ESM::PRT_Shield]->getNode()->asGroup());
        }
        else
            removeIndividualPart(ESM::PRT_Shield);

        updateHolsteredShield(mShowCarriedLeft);
        if (mPlayerShadowAnimation)
            mPlayerShadowAnimation->showCarriedLeft(mShowCarriedLeft);
        updateCullSnapshot();
    }

    struct NpcAnimation::ArcherPose final : osg::NodeCallback
    {
        osg::observer_ptr<NpcAnimation> mOwner;
        explicit ArcherPose(NpcAnimation* owner) : mOwner(owner) {}
        void operator()(osg::Node* node, osg::NodeVisitor* visitor) override
        {
            traverse(node, visitor);
            osg::ref_ptr<NpcAnimation> owner;
            if (mOwner.lock(owner) && owner->mNpcBowEquipped)
                owner->fitNockedArrow();
        }
    };

    bool NpcAnimation::isDormantCorpseController(const osg::Callback& callback)
    {
        if (const auto* pose = dynamic_cast<const ArcherPose*>(&callback))
        {
            osg::ref_ptr<NpcAnimation> owner;
            return !pose->mOwner.lock(owner) || !owner->mNpcBowEquipped;
        }
        if (const auto* morph = dynamic_cast<const NifOsg::GeomMorpherController*>(&callback))
        {
            return dynamic_cast<const HeadAnimationTime*>(morph->getSource().get()) != nullptr;
        }
        return false;
    }

    void NpcAnimation::loadArrowMount(bool npc)
    {
        mArrowMount.reset();
        const VFS::Path::NormalizedView path(npc ? "animations/brutal_npc_bow/arrow-mount.txt"
                                                 : "animations/brutal_fp_bow/arrow-mount.txt");
        if (!mResourceSystem->getVFS()->exists(path))
            return;
        try
        {
            Files::IStreamPtr stream = mResourceSystem->getVFS()->get(path);
            std::string word;
            ArrowMount mount;
            int found = 0;
            osg::Matrixf grip;
            bool hasGrip = false;
            while (*stream >> word)
            {
                if (npc && word == "grip")
                {
                    for (int r = 0; r < 4; ++r)
                        for (int c = 0; c < 3; ++c)
                            if (!(*stream >> grip(r, c)) || !std::isfinite(grip(r, c)))
                                return;
                    hasGrip = true;
                    continue;
                }
                osg::Vec3f* target = word == "nock" ? &mount.mNock
                    : word == "rest"                ? &mount.mRest
                    : word == "hold"                ? &mount.mHold
                                                    : nullptr;
                if (target == nullptr)
                    continue;
                if (!(*stream >> target->x() >> target->y() >> target->z()))
                    return;
                found |= word == "nock" ? 1 : word == "rest" ? 2 : 4;
            }
            if ((found & 3) != 3)
                return;
            if (npc)
            {
                if (!hasGrip || found != 7)
                    return;
                getNodeMap();
                osg::ref_ptr<osg::MatrixTransform> hand;
                osg::ref_ptr<osg::MatrixTransform> existingGrip;
                {
                    std::lock_guard lock(mNodeMapMutex);
                    if (auto handIt = mNodeMap.find("Bip01 L Hand"); handIt != mNodeMap.end())
                        hand = handIt->second;
                    if (auto existing = mNodeMap.find("Brutal Archer Grip"); existing != mNodeMap.end())
                        existingGrip = existing->second;
                }
                if (!hand)
                    return;
                if (existingGrip)
                {
                    existingGrip->setMatrix(grip);
                }
                else
                {
                    osg::ref_ptr<osg::MatrixTransform> bone;
                    for (unsigned int i = 0; i < hand->getNumChildren(); ++i)
                    {
                        if (auto* child = dynamic_cast<osg::MatrixTransform*>(hand->getChild(i));
                            child && child->getName() == "Brutal Archer Grip")
                        {
                            bone = child;
                            bone->setMatrix(grip);
                            break;
                        }
                    }
                    if (!bone)
                    {
                        bone = new osg::MatrixTransform(grip);
                        bone->setName("Brutal Archer Grip");
                        hand->addChild(bone);
                    }
                    std::lock_guard lock(mNodeMapMutex);
                    mNodeMap.emplace(bone->getName(), bone);
                }
                // Both wrists and the weapon morph must have advanced before fitting.
                if (mObjectRoot)
                {
                    bool hasArcherPose = false;
                    osg::Callback* cb = mObjectRoot->getUpdateCallback();
                    while (cb)
                    {
                        osg::Callback* next = cb->getNestedCallback();
                        if (auto* pose = dynamic_cast<ArcherPose*>(cb))
                        {
                            osg::ref_ptr<NpcAnimation> owner;
                            if (!hasArcherPose && pose->mOwner.lock(owner) && owner.get() == this)
                                hasArcherPose = true;
                            else
                                mObjectRoot->removeUpdateCallback(cb);
                        }
                        cb = next;
                    }
                    if (!hasArcherPose)
                        mObjectRoot->addUpdateCallback(new ArcherPose(this));
                }
            }
            mArrowMount = mount;
        }
        catch (const std::exception& e)
        {
            Log(Debug::Warning) << "Bow arrow mount: " << e.what();
        }
    }

    std::optional<osg::Vec3f> NpcAnimation::getBowNockWorld(bool readOnly) const
    {
        if (!mArrowMount)
            return std::nullopt;
        const auto boneWorld = [&](std::string_view name) {
            return readOnly ? tryGetBoneWorldMatrixReadOnly(name) : getBoneWorldMatrix(name);
        };
        // Anchor the nock and bowstring in the first-joint hook crease of the curled index and
        // middle fingers (Mediterranean draw) rather than Dark Messiah's wrist-adjacent offset
        // or the curled-in fingertips (which cross too far left at full draw).
        const auto f11 = boneWorld("Bip01 R Finger11");
        const auto f21 = boneWorld("Bip01 R Finger21");
        if (f11 && f21)
            return (f11->getTrans() + f21->getTrans()) * 0.5f;
        if (const auto right = boneWorld("Bip01 R Hand"))
            return mArrowMount->mNock * *right;
        return std::nullopt;
    }

    std::optional<osg::Vec3f> NpcAnimation::getBowRestWorld(bool readOnly) const
    {
        const auto boneWorld = [&](std::string_view name) {
            return readOnly ? tryGetBoneWorldMatrixReadOnly(name) : getBoneWorldMatrix(name);
        };
        const auto left = boneWorld("Bip01 L Hand");
        if (!mArrowMount || !left)
            return std::nullopt;
        // The rest moves with the fitted bow, including its mesh-specific grip correction.
        osg::Vec3f rest = mArrowMount->mRest * *left;
        if (const auto bowMount = boneWorld(mNpcBowEquipped ? "Brutal Archer Grip" : sBrutalLeftWeaponBone))
        {
            osg::Matrixf invBowMount;
            if (invBowMount.invert(*bowMount))
            {
                const osg::Vec3f restLocal = rest * invBowMount;
                rest = (restLocal * mBowMountAdjust) * *bowMount;
            }
        }
        return rest;
    }

    std::optional<osg::Vec3f> NpcAnimation::getBowstringNockWorld() const
    {
        if (mBowstringMorphs.empty())
            return std::nullopt;
        const auto& bm = mBowstringMorphs.front();
        osg::ref_ptr<SceneUtil::MorphGeometry> geom;
        if (!bm.mGeometry.lock(geom) || !bm.mLiveOffsets || bm.mVertices.empty()
            || geom->getMorphTargetList().size() < 2)
            return std::nullopt;
        const auto mpaths = geom->getParentalNodePaths();
        if (mpaths.empty())
            return std::nullopt;
        const float w = geom->getMorphTarget(1).getWeight();
        const osg::Vec3f localNock = bm.mRestNock + bm.mLastAppliedPull * w;
        return localNock * osg::computeLocalToWorld(mpaths.front());
    }

    void NpcAnimation::collectBowstringMorphs(osg::Node& root)
    {
        struct BowstringMorphVisitor final : osg::NodeVisitor
        {
            std::vector<BowstringMorph>& mOut;
            explicit BowstringMorphVisitor(std::vector<BowstringMorph>& out)
                : osg::NodeVisitor(TRAVERSE_ALL_CHILDREN)
                , mOut(out)
            {
                setNodeMaskOverride(~0u);
            }
            void apply(osg::Drawable& drawable) override
            {
                auto* geom = dynamic_cast<SceneUtil::MorphGeometry*>(&drawable);
                if (!geom || geom->getMorphTargetList().size() < 2)
                    return;
                const osg::Vec3Array* baseVerts = geom->getMorphTarget(0).getOffsets();
                const osg::Vec3Array* origOffsets = geom->getMorphTarget(1).getOffsets();
                if (!baseVerts || !origOffsets || baseVerts->size() != origOffsets->size() || baseVerts->empty())
                    return;

                float maxDelta = 0.f;
                for (const osg::Vec3f& d : *origOffsets)
                    maxDelta = std::max(maxDelta, d.length());
                if (maxDelta < 15.f)
                    return;

                osg::Vec3f restNockSum;
                osg::Vec3f origDeltaSum;
                std::size_t peakCount = 0;
                const float peakThreshold = maxDelta * 0.90f;
                for (std::size_t i = 0; i < origOffsets->size(); ++i)
                {
                    if ((*origOffsets)[i].length() >= peakThreshold)
                    {
                        restNockSum += (*baseVerts)[i];
                        origDeltaSum += (*origOffsets)[i];
                        ++peakCount;
                    }
                }
                if (peakCount == 0)
                    return;

                const osg::Vec3f restNock = restNockSum / static_cast<float>(peakCount);
                const osg::Vec3f origNockDelta = origDeltaSum / static_cast<float>(peakCount);
                const float origDeltaLen2 = origNockDelta.length2();
                if (origDeltaLen2 < 1e-4f)
                    return;

                BowstringMorph morph;
                morph.mGeometry = geom;
                morph.mRestNock = restNock;
                morph.mOrigNockDelta = origNockDelta;
                morph.mLastDrawPull = osg::Vec3f(origNockDelta.x(), 0.f, 0.f);
                morph.mLastAppliedPull = origNockDelta;

                const float stringThreshold = maxDelta * 0.50f;
                for (std::size_t i = 0; i < origOffsets->size(); ++i)
                {
                    const osg::Vec3f& d = (*origOffsets)[i];
                    if (d.length() > stringThreshold)
                    {
                        const float alpha = std::clamp((d * origNockDelta) / origDeltaLen2, 0.f, 1.f);
                        morph.mVertices.push_back({ i, d, alpha });
                    }
                }
                if (morph.mVertices.empty())
                    return;

                // Deep-clone target [1] offsets so we never mutate the shared VFS template.
                morph.mLiveOffsets = new osg::Vec3Array(*origOffsets);
                geom->getMorphTarget(1).setOffsets(morph.mLiveOffsets.get());
                mOut.push_back(std::move(morph));
            }
        };

        BowstringMorphVisitor visitor(mBowstringMorphs);
        root.accept(visitor);
    }

    void NpcAnimation::fitBowstring()
    {
        osg::Node* weaponNode = mObjectParts[ESM::PRT_Weapon] ? mObjectParts[ESM::PRT_Weapon]->getNode() : nullptr;
        if (!mArrowMount || (!mNpcBowEquipped && (mViewMode != VM_FirstPerson || mViewmodelSet != BrutalViewmodel_Bow)) || !weaponNode)
        {
            mBowstringMorphs.clear();
            mBowstringWeaponNode = nullptr;
            return;
        }
        if (weaponNode != mBowstringWeaponNode.get())
        {
            mBowstringMorphs.clear();
            mBowstringWeaponNode = weaponNode;
            collectBowstringMorphs(*weaponNode);
        }
        if (mBowstringMorphs.empty())
            return;

        const auto nockOpt = getBowNockWorld();
        if (!nockOpt)
            return;

        const osg::Vec3f nockWorld = *nockOpt;
        const float time = getCurrentTime("bowandarrow");
        const float fastStart = getTextKeyTime("bowandarrow: shoot fast start");
        const bool fast = fastStart >= 0.f && time >= fastStart;
        const float pullStart = getTextKeyTime(fast ? "bowandarrow: shoot fast min attack" : "bowandarrow: shoot min attack");
        const float maxAttack = getTextKeyTime(fast ? "bowandarrow: shoot fast max attack" : "bowandarrow: shoot max attack");
        // The NPC clip has a hold between maximum draw and the power
        // stroke. The vanilla weight curve starts unloading much earlier.
        const float stroke = mNpcBowEquipped ? getTextKeyTime("bowandarrow: shoot min hit") : maxAttack;
        const bool drawingOrHolding
            = mAmmunition && time >= 0.f && pullStart >= 0.f && stroke >= 0.f && time <= stroke + .005f;

        float engage = 0.f;
        if (drawingOrHolding)
        {
            constexpr float halfBlend = 0.04f;
            const float u = std::clamp((time - (pullStart - halfBlend)) / (2.f * halfBlend), 0.f, 1.f);
            engage = u * u * (3.f - 2.f * u);
        }

        for (BowstringMorph& morph : mBowstringMorphs)
        {
            osg::ref_ptr<SceneUtil::MorphGeometry> geom;
            if (!morph.mGeometry.lock(geom) || !morph.mLiveOffsets || geom->getMorphTargetList().size() < 2)
                continue;

            if (mNpcBowEquipped && mAmmunition && time >= pullStart && stroke > pullStart)
            {
                const float release = getTextKeyTime("bowandarrow: shoot release");
                const float draw = maxAttack > pullStart
                    ? std::clamp((time - pullStart) / (maxAttack - pullStart), .06f, 1.f)
                    : 1.f;
                const float hold
                    = release > stroke ? std::clamp((release - time) / std::max(.01f, release - stroke), 0.f, 1.f) : 1.f;
                const float newWeight = draw * hold;
                if (std::abs(newWeight - geom->getMorphTarget(1).getWeight()) > 1e-4f)
                {
                    geom->getMorphTarget(1).setWeight(newWeight);
                    geom->dirty();
                }
            }
            const float w = geom->getMorphTarget(1).getWeight();
            osg::Vec3f desiredPull = morph.mLastDrawPull;

            if (drawingOrHolding)
            {
                const osg::NodePathList paths = geom->getParentalNodePaths();
                if (!paths.empty())
                {
                    const osg::Matrixf morphToWorld = osg::computeLocalToWorld(paths.front());
                    osg::Matrixf invMorphToWorld;
                    if (invMorphToWorld.invert(morphToWorld))
                    {
                        const osg::Vec3f nockLocal = nockWorld * invMorphToWorld;
                        osg::Vec3f rawPull = nockLocal - morph.mRestNock;
                        // The steel shortbow has a rotated geometry node. Test
                        // against this mesh's draw vector in morph-local space.
                        if (rawPull * morph.mOrigNockDelta < 0.f)
                            rawPull.set(0.f, 0.f, 0.f);
                        const osg::Vec3f actualPull = rawPull * engage;
                        morph.mLastDrawPull = actualPull;
                        // Smoothly blend in 1/w compensation as w rises from 0 to 0.25,
                        // avoiding a 20x spike or snap discontinuity at small morph weights.
                        const float denom = std::max(w, 0.25f);
                        const float blendU = std::clamp(w / 0.25f, 0.f, 1.f);
                        const float blendS = blendU * blendU * (3.f - 2.f * blendU);
                        const float factor = 1.f + (1.f / denom - 1.f) * blendS;
                        desiredPull = actualPull * factor;
                        const float maxPull = std::max(morph.mOrigNockDelta.length() * 2.5f, 32.f);
                        const float pullLen = desiredPull.length();
                        if (pullLen > maxPull)
                            desiredPull *= maxPull / pullLen;
                    }
                }
            }

            if ((desiredPull - morph.mLastAppliedPull).length2() <= 1e-6f)
                continue;

            const osg::Vec3f deltaCorrection = desiredPull - morph.mOrigNockDelta;
            for (const BowstringMorphVertex& v : morph.mVertices)
                (*morph.mLiveOffsets)[v.mIndex] = v.mOrigOffset + deltaCorrection * v.mAlpha;

            morph.mLastAppliedPull = desiredPull;
            // Offsets can rotate as well as grow. MorphGeometry::dirty() retains
            // its cached all-target bound, so explicitly invalidate changed shapes.
            geom->dirtyBound();
            geom->dirty();
        }
    }

    namespace
    {
        std::optional<osg::Vec3f> getFirstPersonBowAimPoint(float minDist = 95.f)
        {
            auto world = MWBase::Environment::get().getWorld();
            if (!world)
                return std::nullopt;
            MWRender::Camera* camera = world->getCamera();
            if (!camera || camera->getMode() != MWRender::Camera::Mode::FirstPerson)
                return std::nullopt;
            const osg::Vec3f eye(camera->getViewPosition());
            osg::Vec3f camFwd = camera->getOrient() * osg::Vec3f(0.f, 1.f, 0.f);
            if (camFwd.normalize() < 1e-4f)
                return std::nullopt;
            const float maxRange = std::max(4096.f, static_cast<float>(Settings::game().mActorsProcessingRange));
            auto* rendering = world->getRenderingManager();
            if (!rendering)
                return std::nullopt;
            const auto aim = rendering->castCameraToViewportRay(0.5f, 0.5f, maxRange, true);
            float aimDist = 4096.f;
            if (aim.mHit)
            {
                const float hitDist = (aim.mHitPointWorld - eye) * camFwd;
                if (hitDist > 1.f)
                    aimDist = std::clamp(hitDist, minDist, maxRange);
            }
            return eye + camFwd * aimDist;
        }

        osg::Vec3f rotateDirectionToward(const osg::Vec3f& fromDir, const osg::Vec3f& toDir, float weight, float maxRad)
        {
            if (weight <= 1e-4f)
                return fromDir;
            const float dot = std::clamp(fromDir * toDir, -1.f, 1.f);
            const float angle = std::acos(dot);
            if (angle < 1e-4f)
                return fromDir;
            const float applyAngle = std::min(angle, maxRad) * std::clamp(weight, 0.f, 1.f);
            osg::Vec3f axis = fromDir ^ toDir;
            if (axis.normalize() < 1e-4f)
                return fromDir;
            osg::Vec3f out = osg::Quat(applyAngle, axis) * fromDir;
            out.normalize();
            return out;
        }
    }

    void NpcAnimation::fitBowArm(std::optional<std::optional<osg::Vec3f>>* aimCache)
    {
        if (!mArrowMount || mViewMode != VM_FirstPerson || useFullBodyFirstPerson() || mBodyAwareness
            || mViewmodelSet != BrutalViewmodel_Bow)
            return;

        const float time = getCurrentTime("bowandarrow");
        if (time < 0.f)
            return;

        const float fastStart = getTextKeyTime("bowandarrow: shoot fast start");
        const bool fast = fastStart >= 0.f && time >= fastStart;
        const float pullStart = getTextKeyTime(fast ? "bowandarrow: shoot fast min attack" : "bowandarrow: shoot min attack");
        const float maxAttack = getTextKeyTime(fast ? "bowandarrow: shoot fast max attack" : "bowandarrow: shoot max attack");
        const float followStart
            = getTextKeyTime(fast ? "bowandarrow: shoot fast follow start" : "bowandarrow: shoot follow start");
        const float followStop
            = getTextKeyTime(fast ? "bowandarrow: shoot fast follow stop" : "bowandarrow: shoot follow stop");
        if (pullStart < 0.f || maxAttack <= pullStart || time < pullStart)
            return;

        float w = 0.f;
        if (time <= maxAttack)
        {
            const float u = std::clamp((time - pullStart) / (maxAttack - pullStart), 0.f, 1.f);
            w = u * u * (3.f - 2.f * u);
        }
        else if (followStart < 0.f || time <= followStart)
        {
            w = 1.f;
        }
        else if (followStop > followStart && time < followStop)
        {
            const float u = std::clamp((followStop - time) / (followStop - followStart), 0.f, 1.f);
            w = u * u * (3.f - 2.f * u);
        }
        if (w <= 1e-4f)
            return;

        const NodeMap& nodeMap = getNodeMap();
        const auto findBone = [&](std::string_view name) -> osg::MatrixTransform* {
            const auto it = nodeMap.find(name);
            return it != nodeMap.end() ? it->second.get() : nullptr;
        };

        osg::MatrixTransform* upperBone = findBone("Bip01 L UpperArm");
        osg::MatrixTransform* forearmBone = findBone("Bip01 L Forearm");
        osg::MatrixTransform* handBone = findBone("Bip01 L Hand");
        osg::MatrixTransform* bowBone = findBone(sBrutalLeftWeaponBone);
        if (!upperBone || !forearmBone || !handBone || !bowBone || upperBone->getNumParents() == 0)
            return;

        const auto upperParentPaths = upperBone->getParent(0)->getParentalNodePaths();
        const auto wUpperOpt = getBoneWorldMatrix("Bip01 L UpperArm");
        const auto wForearmOpt = getBoneWorldMatrix("Bip01 L Forearm");
        const auto wHandOpt = getBoneWorldMatrix("Bip01 L Hand");
        const auto wBowOpt = getBoneWorldMatrix(sBrutalLeftWeaponBone);
        const auto wFinger1Opt = getBoneWorldMatrix("Bip01 L Finger1");
        if (upperParentPaths.empty() || !wUpperOpt || !wForearmOpt || !wHandOpt || !wBowOpt)
            return;

        const osg::Matrixf wUpperParent = osg::computeLocalToWorld(upperParentPaths.front());
        const osg::Matrixf wUpper = *wUpperOpt;
        const osg::Matrixf wForearm = *wForearmOpt;
        const osg::Matrixf wHand = *wHandOpt;
        const osg::Matrixf wBow = *wBowOpt;

        const osg::Vec3f pShOrig = wUpper.getTrans();
        const osg::Vec3f pEl = wForearm.getTrans();
        const osg::Vec3f pHa = wHand.getTrans();

        // Steer the bow hand and bow gently onto the player's crosshair sightline as the draw
        // completes so the arrow shaft stays seated on the bow rest while pointing at the reticle.
        osg::Vec3f pHaTarget = pHa;
        osg::Quat qBowAim;
        if (const auto nockOpt = getBowNockWorld())
        {
            if (const auto restOpt = getBowRestWorld())
            {
                std::optional<osg::Vec3f> localAimPt;
                const auto resolveAimPt = [&]() -> const std::optional<osg::Vec3f>& {
                    if (aimCache)
                    {
                        if (!aimCache->has_value())
                            aimCache->emplace(getFirstPersonBowAimPoint(95.f));
                        return **aimCache;
                    }
                    localAimPt = getFirstPersonBowAimPoint(95.f);
                    return localAimPt;
                };
                if (const auto& aimPt = resolveAimPt())
                {
                    osg::Vec3f rawDir = *restOpt - *nockOpt;
                    const float restDist = rawDir.normalize();
                    osg::Vec3f aimDir = *aimPt - *nockOpt;
                    if (restDist > 4.f && aimDir.normalize() > 1e-3f)
                    {
                        const osg::Vec3f alignedDir = rotateDirectionToward(rawDir, aimDir, w, osg::DegreesToRadians(12.f));
                        osg::Vec3f restShift = (*nockOpt + alignedDir * restDist) - *restOpt;
                        const float shiftLen = restShift.length();
                        if (shiftLen > 6.5f)
                            restShift *= (6.5f / shiftLen);
                        pHaTarget = pHa + restShift;
                        qBowAim.makeRotate(rawDir, alignedDir);
                    }
                }
            }
        }

        // Shift the left shoulder slightly outward (closer to true shoulder width) at full draw
        // so the straightened left sleeve clears the arrow fletching and bowstring cleanly.
        const float actorYaw = mPtr.getRefData().getPosition().rot[2];
        const osg::Vec3f leftDir(-std::cos(actorYaw), std::sin(actorYaw), 0.f);
        const osg::Vec3f pSh = pShOrig + leftDir * (2.6f * w);

        osg::Vec3f dShEl = pEl - pShOrig;
        osg::Vec3f dStraight = pHaTarget - pSh;
        if (dShEl.normalize() < 1e-3f || dStraight.normalize() < 1e-3f)
            return;

        const auto rotateWorldInPlace = [](const osg::Matrixf& mat, const osg::Quat& q) {
            osg::Matrixf out = mat;
            out.setTrans(0.f, 0.f, 0.f);
            out = out * osg::Matrixf::rotate(q);
            out.setTrans(mat.getTrans());
            return out;
        };

        // 1. Straighten upper arm onto shoulder -> hand line at full draw and release.
        osg::Quat qUpperFull, qUpper;
        qUpperFull.makeRotate(dShEl, dStraight);
        qUpper.slerp(w, osg::Quat(), qUpperFull);
        osg::Matrixf wUpperNew = rotateWorldInPlace(wUpper, qUpper);
        wUpperNew.setTrans(pSh);
        const osg::Matrixf mUpperNew = wUpperNew * osg::Matrixf::inverse(wUpperParent);

        // 2. Extend forearm straight along the new upper-arm axis (0 deg elbow bend at w = 1).
        const osg::Matrixf mForearmOrig = forearmBone->getMatrix();
        const osg::Matrixf mHandOrig = handBone->getMatrix();
        const osg::Matrixf wForearmAfterU = mForearmOrig * wUpperNew;
        const osg::Vec3f pElNew = wForearmAfterU.getTrans();
        osg::Vec3f dElHaCurr = (mHandOrig * wForearmAfterU).getTrans() - pElNew;
        osg::Vec3f dUpperNew = pElNew - pSh;
        if (dElHaCurr.normalize() < 1e-3f || dUpperNew.normalize() < 1e-3f)
            return;

        osg::Quat qForearmFull, qForearm;
        qForearmFull.makeRotate(dElHaCurr, dUpperNew);
        qForearm.slerp(w, osg::Quat(), qForearmFull);
        const osg::Matrixf wForearmNew = rotateWorldInPlace(wForearmAfterU, qForearm);
        const osg::Matrixf mForearmNew = wForearmNew * osg::Matrixf::inverse(wUpperNew);

        const osg::Vec3f pHaNew = (mHandOrig * wForearmNew).getTrans();

        // 3. Remove the sideways wrist kink introduced by hand_map["L"] so forearm -> wrist ->
        // fist forms one strong straight line pushing into the bow grip, while counter-rotating
        // Brutal Left Weapon around the seated grip center so bow aim stays unchanged.
        osg::Quat qWrist;
        if (wFinger1Opt)
        {
            osg::Vec3f dHandOrig = wFinger1Opt->getTrans() - pHa;
            if (dHandOrig.normalize() >= 1e-3f)
            {
                osg::Quat qWristFull;
                qWristFull.makeRotate(dHandOrig, dUpperNew);
                qWrist.slerp(0.75f * w, osg::Quat(), qWristFull);
            }
        }
        osg::Matrixf wHandNew = rotateWorldInPlace(wHand, qWrist);
        wHandNew.setTrans(pHaNew);
        const osg::Matrixf mHandNew = wHandNew * osg::Matrixf::inverse(wForearmNew);

        const osg::Matrixf mBowOrig = bowBone->getMatrix();
        const osg::Vec3f gripLocal(0.5f, 3.6f, -0.10f);
        const osg::Vec3f pGripNew = (gripLocal * mBowOrig) * wHandNew;
        osg::Matrixf wBowNew = rotateWorldInPlace(wBow, qBowAim);
        wBowNew.setTrans(0.f, 0.f, 0.f);
        wBowNew.setTrans(pGripNew - osg::Matrixf::transform3x3(gripLocal, wBowNew));
        const osg::Matrixf mBowNew = wBowNew * osg::Matrixf::inverse(wHandNew);

        mBowArmSourcePose.emplace_back(upperBone, upperBone->getMatrix());
        mBowArmSourcePose.emplace_back(forearmBone, mForearmOrig);
        mBowArmSourcePose.emplace_back(handBone, mHandOrig);
        mBowArmSourcePose.emplace_back(bowBone, mBowOrig);

        upperBone->setMatrix(mUpperNew);
        forearmBone->setMatrix(mForearmNew);
        handBone->setMatrix(mHandNew);
        bowBone->setMatrix(mBowNew);

        if (mSkeleton)
            mSkeleton->bumpPoseVersion();
    }

    void NpcAnimation::fitNockedArrow()
    {
        std::optional<std::optional<osg::Vec3f>> aimCache;
        fitBowArm(&aimCache);
        fitBowstring();

        if (!mAmmunition)
            mHasLastBowArrowAim = false;

        if (mArrowMount && mNockedArrow && mAmmunition
            && (mNpcBowEquipped || (mViewMode == VM_FirstPerson && mViewmodelSet == BrutalViewmodel_Bow)) && mNockedArrow->getNumParents() > 0)
        {
            const auto right = getBoneWorldMatrix("Bip01 R Hand");
            const auto rest = getBowRestWorld();
            const auto nockOpt = getBowNockWorld();
            const osg::NodePathList paths = mNockedArrow->getParent(0)->getParentalNodePaths();
            if (right && rest && nockOpt && !paths.empty())
            {
                const float time = getCurrentTime("bowandarrow");
                const float fastStart = getTextKeyTime("bowandarrow: shoot fast start");
                const bool fast = fastStart >= 0.f && time >= fastStart;
                const float fastNock = fast ? getTextKeyTime("bowandarrow: shoot fast nock") : -1.f;
                const float maxAttack
                    = getTextKeyTime(fast ? "bowandarrow: shoot fast max attack" : "bowandarrow: shoot max attack");
                // In Dark Messiah's fast-reload clip the right hand grabs the next arrow behind/above
                // the camera before sweeping into view from the top-right; keep the long shaft hidden
                // until the hand actually enters the frame so it doesn't poke in from the top-left sky.
                const bool hideEarlyFast = fast && fastNock >= 0.f && time < fastNock - 0.04f;
                if (hideEarlyFast)
                    mNockedArrow->setNodeMask(0u);
                else if (mNockedArrow->getNodeMask() == 0u)
                    mNockedArrow->setNodeMask(~0u);

                const float stroke = mNpcBowEquipped ? getTextKeyTime("bowandarrow: shoot min hit") : maxAttack;
                const bool launching = stroke >= 0.f && time > stroke + 0.005f;
                osg::Vec3f nock = *nockOpt;
                osg::Vec3f forward = *rest - nock;
                bool validForward = false;
                if (launching && mHasLastBowArrowAim)
                {
                    // During the release power stroke (maxAttack -> shoot release), slide the arrow
                    // straight forward along its full-draw aim ray driven by the snapping bowstring
                    // so the string propels the arrow instead of overtaking it.
                    forward = mLastBowArrowForward;
                    validForward = true;
                    if (const auto strNock = getBowstringNockWorld())
                    {
                        const float advance = std::max(0.f, (*strNock - mLastBowArrowNock) * forward);
                        nock = mLastBowArrowNock + forward * advance;
                    }
                    else
                        nock = mLastBowArrowNock;
                }
                else if (forward.normalize() >= 1e-3f)
                {
                    validForward = true;
                    // Turn the arrow onto the rest as the source animation starts pulling the string.
                    osg::Vec3f held = osg::Matrixf::transform3x3(mArrowMount->mHold, *right);
                    const float pull = fast
                        ? (getTextKeyTime("bowandarrow: shoot fast min attack") >= 0.f
                                ? getTextKeyTime("bowandarrow: shoot fast min attack") + 0.06f
                                : fastNock)
                        : getTextKeyTime("bowandarrow: shoot min attack");
                    if (pull >= 0.f && time >= 0.f && time < pull && held.normalize() > 1e-3f)
                    {
                        const float nockTime = fast ? 0.14f : 0.15f;
                        const float u = std::clamp(1.f + (time - pull) / nockTime, 0.f, 1.f);
                        const float onBow = u * u * (3.f - 2.f * u);
                        forward = held * (1.f - onBow) + forward * onBow;
                        if (forward.normalize() < 1e-3f)
                            validForward = false;
                    }
                    if (validForward && !mNpcBowEquipped && mViewMode == VM_FirstPerson
                        && mViewmodelSet == BrutalViewmodel_Bow && pull >= 0.f && maxAttack > pull && time >= pull)
                    {
                        const float u = std::clamp((time - pull) / (maxAttack - pull), 0.f, 1.f);
                        const float aimW = u * u * (3.f - 2.f * u);
                        if (aimW > 1e-4f)
                        {
                            if (!aimCache.has_value())
                                aimCache.emplace(getFirstPersonBowAimPoint(95.f));
                            if (const auto& aimPt = *aimCache)
                            {
                                osg::Vec3f aimDir = *aimPt - nock;
                                if (aimDir.normalize() > 1e-3f)
                                    forward = rotateDirectionToward(forward, aimDir, aimW, osg::DegreesToRadians(6.f));
                            }
                        }
                    }
                    if (validForward)
                    {
                        mLastBowArrowNock = nock;
                        mLastBowArrowForward = forward;
                        mHasLastBowArrowAim = true;
                    }
                }
                if (validForward)
                {
                    // Same orientation as in flight: +Y forward, no roll.
                    osg::Vec3f side = forward ^ osg::Z_AXIS;
                    if (side.normalize() < 1e-4f)
                        side = osg::X_AXIS;
                    const osg::Vec3f up = side ^ forward;
                    const osg::Matrixd worldD = osg::Matrixd(side.x(), side.y(), side.z(), 0.0, forward.x(),
                                                    forward.y(), forward.z(), 0.0, up.x(), up.y(), up.z(), 0.0, 0.0,
                                                    0.0, 0.0, 1.0)
                        * osg::Matrixd::translate(
                            osg::Vec3d(nock) - osg::Vec3d(forward) * static_cast<double>(mNockedArrowBack));
                    osg::Matrixd invParentD;
                    if (invParentD.invert(osg::computeLocalToWorld(paths.front())))
                        mNockedArrow->setMatrix(osg::Matrixf(worldD * invParentD));
                }
            }
        }
    }

    void NpcAnimation::attachArrow()
    {
        WeaponAnimation::attachArrow(mPtr);

        // The Dark Messiah bow: the arrow follows the fingers that hold it, not the bow's own arrow bone.
        if (mArrowMount && mAmmunition && (mNpcBowEquipped || (mViewMode == VM_FirstPerson && mViewmodelSet == BrutalViewmodel_Bow)))
        {
            osg::ref_ptr<osg::Node> arrow = mAmmunition->getNode();
            if (arrow->getNumParents() > 0)
            {
                osg::Group* bone = arrow->getParent(0);
                if (bone == mNockedArrow.get())
                    return;
                if (!mNockedArrow)
                {
                    mNockedArrow = new osg::MatrixTransform;
                    mNockedArrow->setName("BrutalNockedArrow");
                }
                if (mNockedArrow->getNumParents() > 0 && mNockedArrow->getParent(0) != bone)
                    mNockedArrow->getParent(0)->removeChild(mNockedArrow);
                if (mNockedArrow->getNumParents() == 0)
                    bone->addChild(mNockedArrow);
                bone->removeChild(arrow);
                if (!mNockedArrow->containsNode(arrow))
                    mNockedArrow->addChild(arrow);
                mNockedArrow->setNodeMask(~0u);
                if (mSkeleton)
                    mSkeleton->bumpStructureVersion();
                osg::ComputeBoundsVisitor bounds;
                arrow->accept(bounds);
                // The nock is the back end of the shaft.
                mNockedArrowBack = bounds.getBoundingBox().valid() ? bounds.getBoundingBox().yMin() : 0.f;
                fitNockedArrow();
            }
        }

        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        MWWorld::ConstContainerStoreIterator ammo = inv.getSlot(MWWorld::InventoryStore::Slot_Ammunition);
        if (ammo != inv.end() && !ammo->getClass().getEnchantment(*ammo).empty())
        {
            if (mAmmunition)
                registerEquipmentGlow(SceneUtil::addEnchantedGlow(
                    mAmmunition->getNode(), mResourceSystem, ammo->getClass().getEnchantmentColor(*ammo)));
        }

        updateQuiver();
    }

    void NpcAnimation::detachArrow()
    {
        WeaponAnimation::detachArrow(mPtr);
        updateQuiver();
    }

    void NpcAnimation::releaseArrow(float attackStrength, float attackWindUp)
    {
        WeaponAnimation::releaseArrow(mPtr, attackStrength, attackWindUp);
        updateQuiver();
    }

    osg::Group* NpcAnimation::getArrowBone()
    {
        const PartHolder* const part = mObjectParts[ESM::PRT_Weapon].get();
        if (part == nullptr)
            return nullptr;

        const MWWorld::InventoryStore& inv = mPtr.getClass().getInventoryStore(mPtr);
        MWWorld::ConstContainerStoreIterator weapon = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
        if (weapon == inv.end() || weapon->getType() != ESM::Weapon::sRecordId)
            return nullptr;

        const ESM::RefId type = weapon->get<ESM::Weapon>()->mBase->mData.mType;
        const ESM::RefId ammoType = MWMechanics::getWeaponType(type)->mAmmoType;
        if (ammoType.empty())
            return nullptr;

        if (mNpcBowEquipped)
            if (const auto it = getNodeMap().find("Bip01 R Hand"); it != getNodeMap().end())
                return it->second.get();
        // Try to find and attachment bone in actor's skeleton, otherwise fall back to the ArrowBone in weapon's mesh
        osg::Group* bone = getBoneByName(MWMechanics::getWeaponType(ammoType)->mAttachBone);
        if (bone == nullptr)
        {
            SceneUtil::FindByNameVisitor findVisitor("ArrowBone");
            part->getNode()->accept(findVisitor);
            bone = findVisitor.mFoundNode;
        }
        return bone;
    }

    osg::Node* NpcAnimation::getWeaponNode()
    {
        const PartHolder* const part = mObjectParts[ESM::PRT_Weapon].get();
        if (part == nullptr)
            return nullptr;
        return part->getNode();
    }

    Resource::ResourceSystem* NpcAnimation::getResourceSystem()
    {
        return mResourceSystem;
    }

    void NpcAnimation::enableHeadAnimation(bool enable)
    {
        mHeadAnimationTime->setEnabled(enable);
    }

    void NpcAnimation::setWeaponGroup(const std::string& group, bool relativeDuration)
    {
        mWeaponAnimationTime->setGroup(group, relativeDuration);
    }

    void NpcAnimation::equipmentChanged()
    {
        updateNpcPairedFamily();
        clearNpcGuardPose();
        clearNpcTwoHandGuardPose();
        if (Settings::game().mShieldSheathing)
        {
            ESM::RefId weaponTypeId;
            MWMechanics::getActiveWeapon(mPtr, &weaponTypeId);
            showCarriedLeft(updateCarriedLeftVisible(weaponTypeId));
        }

        updateParts();
    }

    void NpcAnimation::setVampire(bool vampire)
    {
        if (mNpcType == Type_Werewolf) // we can't have werewolf vampires, can we
            return;
        if ((mNpcType == Type_Vampire) != vampire)
        {
            if (mPtr == MWMechanics::getPlayer())
                MWBase::Environment::get().getWorld()->reattachPlayerCamera();
            else
                rebuild();
        }
    }

    void NpcAnimation::setFirstPersonOffset(const osg::Vec3f& offset)
    {
        mFirstPersonOffset = offset;
    }

    void NpcAnimation::updatePtr(const MWWorld::Ptr& updated)
    {
        Animation::updatePtr(updated);
        mHeadAnimationTime->updatePtr(updated);
        if (mBodyAwarenessAnimation)
            mBodyAwarenessAnimation->updatePtr(updated);
        if (mPlayerShadowAnimation)
            mPlayerShadowAnimation->updatePtr(updated);
    }

    // Remember body parts so we only have to search through the store once for each race/gender/viewmode combination
    typedef std::map<std::pair<ESM::RefId, int>, std::vector<const ESM::BodyPart*>> RaceMapping;
    static RaceMapping sRaceMapping;

    const std::vector<const ESM::BodyPart*>& NpcAnimation::getBodyParts(
        const ESM::RefId& race, bool female, bool firstPerson, bool werewolf)
    {
        constexpr int flagFirstPerson = 1 << 1;
        constexpr int flagFemale = 1 << 0;

        int flags = (werewolf ? -1 : 0);
        if (female)
            flags |= flagFemale;
        if (firstPerson)
            flags |= flagFirstPerson;

        RaceMapping::iterator found = sRaceMapping.find(std::make_pair(race, flags));
        if (found != sRaceMapping.end())
            return found->second;
        else
        {
            std::vector<const ESM::BodyPart*>& parts = sRaceMapping[std::make_pair(race, flags)];

            typedef std::multimap<ESM::BodyPart::MeshPart, ESM::PartReferenceType> BodyPartMapType;
            static const BodyPartMapType sBodyPartMap = { { ESM::BodyPart::MP_Neck, ESM::PRT_Neck },
                { ESM::BodyPart::MP_Chest, ESM::PRT_Cuirass }, { ESM::BodyPart::MP_Groin, ESM::PRT_Groin },
                { ESM::BodyPart::MP_Hand, ESM::PRT_RHand }, { ESM::BodyPart::MP_Hand, ESM::PRT_LHand },
                { ESM::BodyPart::MP_Wrist, ESM::PRT_RWrist }, { ESM::BodyPart::MP_Wrist, ESM::PRT_LWrist },
                { ESM::BodyPart::MP_Forearm, ESM::PRT_RForearm }, { ESM::BodyPart::MP_Forearm, ESM::PRT_LForearm },
                { ESM::BodyPart::MP_Upperarm, ESM::PRT_RUpperarm }, { ESM::BodyPart::MP_Upperarm, ESM::PRT_LUpperarm },
                { ESM::BodyPart::MP_Foot, ESM::PRT_RFoot }, { ESM::BodyPart::MP_Foot, ESM::PRT_LFoot },
                { ESM::BodyPart::MP_Ankle, ESM::PRT_RAnkle }, { ESM::BodyPart::MP_Ankle, ESM::PRT_LAnkle },
                { ESM::BodyPart::MP_Knee, ESM::PRT_RKnee }, { ESM::BodyPart::MP_Knee, ESM::PRT_LKnee },
                { ESM::BodyPart::MP_Upperleg, ESM::PRT_RLeg }, { ESM::BodyPart::MP_Upperleg, ESM::PRT_LLeg },
                { ESM::BodyPart::MP_Tail, ESM::PRT_Tail } };

            parts.resize(ESM::PRT_Count, nullptr);

            if (werewolf)
                return parts;

            const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();

            for (const ESM::BodyPart& bodypart : store.get<ESM::BodyPart>())
            {
                if (bodypart.mData.mFlags & ESM::BodyPart::BPF_NotPlayable)
                    continue;
                if (bodypart.mData.mType != ESM::BodyPart::MT_Skin)
                    continue;

                if (!(bodypart.mRace == race))
                    continue;

                const bool partFirstPerson = ESM::isFirstPersonBodyPart(bodypart);

                bool isHand = bodypart.mData.mPart == ESM::BodyPart::MP_Hand
                    || bodypart.mData.mPart == ESM::BodyPart::MP_Wrist
                    || bodypart.mData.mPart == ESM::BodyPart::MP_Forearm
                    || bodypart.mData.mPart == ESM::BodyPart::MP_Upperarm;

                bool isSameGender = isFemalePart(&bodypart) == female;

                /* A fallback for the arms if 1st person is missing:
                 1. Try to use 3d person skin for same gender
                 2. Try to use 1st person skin for male, if female == true
                 3. Try to use 3d person skin for male, if female == true

                 A fallback in another cases: allow to use male bodyparts, if female == true
                */
                if (firstPerson && isHand && !partFirstPerson)
                {
                    // Allow 3rd person skins as a fallback for the arms if 1st person is missing
                    BodyPartMapType::const_iterator bIt
                        = sBodyPartMap.lower_bound(BodyPartMapType::key_type(bodypart.mData.mPart));
                    while (bIt != sBodyPartMap.end() && bIt->first == bodypart.mData.mPart)
                    {
                        // If we have no fallback bodypart now and bodypart is for same gender (1)
                        if (!parts[bIt->second] && isSameGender)
                            parts[bIt->second] = &bodypart;

                        // If we have fallback bodypart for other gender and found fallback for current gender (1)
                        else if (isSameGender && isFemalePart(parts[bIt->second]) != female)
                            parts[bIt->second] = &bodypart;

                        // If we have no fallback bodypart and searching for female bodyparts (3)
                        else if (!parts[bIt->second] && female)
                            parts[bIt->second] = &bodypart;

                        ++bIt;
                    }

                    continue;
                }

                // Don't allow to use podyparts for a different view
                if (partFirstPerson != firstPerson)
                    continue;

                if (female && !isFemalePart(&bodypart))
                {
                    // Allow male parts as fallback for females if female parts are missing
                    BodyPartMapType::const_iterator bIt
                        = sBodyPartMap.lower_bound(BodyPartMapType::key_type(bodypart.mData.mPart));
                    while (bIt != sBodyPartMap.end() && bIt->first == bodypart.mData.mPart)
                    {
                        // If we have no fallback bodypart now
                        if (!parts[bIt->second])
                            parts[bIt->second] = &bodypart;

                        // If we have 3d person fallback bodypart for hand and 1st person fallback found (2)
                        else if (isHand && !ESM::isFirstPersonBodyPart(*parts[bIt->second]) && partFirstPerson)
                            parts[bIt->second] = &bodypart;

                        ++bIt;
                    }

                    continue;
                }

                // Don't allow to use podyparts for another gender
                if (female != isFemalePart(&bodypart))
                    continue;

                // Use properly found bodypart, replacing fallbacks
                BodyPartMapType::const_iterator bIt
                    = sBodyPartMap.lower_bound(BodyPartMapType::key_type(bodypart.mData.mPart));
                while (bIt != sBodyPartMap.end() && bIt->first == bodypart.mData.mPart)
                {
                    parts[bIt->second] = &bodypart;
                    ++bIt;
                }
            }
            return parts;
        }
    }

    void NpcAnimation::setAccurateAiming(bool enabled)
    {
        mAccurateAiming = enabled;
    }

    bool NpcAnimation::isArrowAttached() const
    {
        return mAmmunition != nullptr;
    }

}
