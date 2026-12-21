#ifndef OPENMW_MWRENDER_LIMBSEVERING_H
#define OPENMW_MWRENDER_LIMBSEVERING_H

#include "cutlayout.hpp"
#include "decapitation.hpp"
#include <memory>
#include <osg/MatrixTransform>

namespace MWPhysics
{
    struct CreatureRig;
}

namespace MWRender
{
    // A cut is an edge of the skeleton, ordered from the leaves towards
    // the root. A shared mesh is partitioned once even when it covers every
    // edge, e.g. a robe spanning two shoulders, the neck and the waist.
    struct LimbSeveringGeometry
    {
        using BoneWorld = std::function<std::optional<osg::Matrixf>(std::string_view)>;
        using BoneRegion = std::function<unsigned(std::string_view)>;
        using BoneTargets = std::function<unsigned(std::string_view)>;
        static constexpr unsigned Limbs = CutLayout::Limbs, Head = CutLayout::Head, Waist = CutLayout::Waist;
        // A lower appendage folded above the waist must stay on the pelvis.
        static constexpr unsigned BelowWaist = 256;
        // A neck plane must leave the entire arm available for a later cut.
        static constexpr unsigned ArmSkin = 512;
        static constexpr unsigned LeftHand = 64, RightHand = 128, Hands = LeftHand | RightHand;
        std::array<osg::ref_ptr<osg::MatrixTransform>, 2> hands;

        struct Cut
        {
            unsigned bit = 0, parentBit = 0;
            std::string name, parent, child;
            // An arm still articulates at the elbow after separation.
            std::string distal;
            osg::Matrixd toDistal;
            osg::Matrixf parentWorld, childWorld;
            CutLayout::Plane frame;
            osg::Vec3f center, normal;
            float distance = 0, length = 0;
            bool narrowWaist = false;
            bool protectForelegs = false;
            std::array<osg::ref_ptr<osg::Group>, 2> caps{ new osg::Group, new osg::Group };
            std::array<osg::Vec3f, 2> surfaceCenters, surfaceU, surfaceV;
            std::array<float, 2> surfaceRadii{};

            bool applyFrame();
        };
        static bool placeCuts(std::vector<Cut>& cuts, unsigned fresh, unsigned seed, float strength,
            float offset, float scale, bool animal);
        const Cut* find(unsigned bit) const
        {
            for (const auto& cut : cuts)
                if (cut.bit == bit)
                    return &cut;
            return nullptr;
        }
        struct Source;
        class Surface;
        unsigned mask = 0;
        std::vector<Cut> cuts;
        // Region zero follows the pelvis; subsequent regions follow cut children.
        std::vector<osg::ref_ptr<osg::Group>> regions;
        std::vector<std::string> anchors;
        std::vector<osg::Matrixd> inverse;
        std::vector<std::pair<osg::ref_ptr<osg::Node>, osg::Node::NodeMask>> originals;
        std::vector<std::shared_ptr<Source>> sources;
        std::vector<osg::ref_ptr<Surface>> surfaces;
        std::size_t sourceTriangles = 0, resultTriangles = 0, capTriangles = 0, capLoops = 0;
        std::size_t articulatedSurfaces = 0, decalTriangles = 0, seamFallbacks = 0;
        std::size_t openCutEdges = 0, seamTearEdges = 0, uncappedOpaqueMeshes = 0;
        std::size_t helmetInteriorTriangles = 0;
        float helmetSurfaceError = 0;
        float reconstructionError = 0;
        double preparationMilliseconds = 0;
        int failure = 0;
        unsigned failedCutBit = 0;
        bool committed = false;

        static osg::ref_ptr<osg::Node> visibilityTarget(const osg::NodePath& path);
        LimbSeveringGeometry();
        ~LimbSeveringGeometry();
        void restore();
        bool build(const std::vector<DecapitationGeometry::Snapshot>& snapshots,
            std::vector<Cut> requestedCuts, const BoneWorld& posedBones, const BoneWorld& liveBones,
            const BoneRegion& boneRegion, const BoneTargets& boneTargets, const BoneTargets& distalTargets,
            osg::StateSet* stumpCap, osg::StateSet* fragmentCap,
            float scale, std::string pelvisBone, unsigned islandMask);
        void bindDecalSource(osg::Drawable* source, int part, unsigned ordinal,
            const std::string& model, std::uint64_t fingerprint);
        void addDecal(int part, unsigned ordinal, const std::string& model, std::uint64_t fingerprint,
            const SceneUtil::SurfaceDecals::PatchData& patch);
        void clearDecals();
        using CollisionVertices = std::map<std::string, std::vector<osg::Vec3f>, std::less<>>;
        CollisionVertices getCollisionVertices() const;
        std::vector<std::vector<osg::Vec3f>> getCreatureCollisionVertices(
            const MWPhysics::CreatureRig& rig, const std::vector<int>& roots,
            const std::map<std::string, osg::Matrixf, std::less<>>& assembly) const;
        void prepareDrawBuffers();
    };

    // Temporary, only alive during the cut transaction. A live surface retains
    // weak bone handles and its own snapshot, never the animation owner.
    struct CutSources
    {
        unsigned mask;
        LimbSeveringGeometry::BoneWorld posed;
        LimbSeveringGeometry::BoneTargets targets;
        LimbSeveringGeometry::BoneRegion region;
        osg::Vec3d origin;
        std::vector<DecapitationGeometry::Snapshot> snapshots;
        std::vector<osg::ref_ptr<osg::Node>> originals;
    };
}
#endif
