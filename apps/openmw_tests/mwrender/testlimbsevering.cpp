#include "apps/openmw/mwphysics/creaturecuts.hpp"
#include "apps/openmw/mwphysics/creaturerig.hpp"
#include "apps/openmw/mwrender/animation.hpp"
#include "apps/openmw/mwrender/cutislands.hpp"
#include "apps/openmw/mwrender/cutsurface.hpp"
#include "apps/openmw/mwrender/limbsevering.hpp"
#include "apps/openmw/mwrender/renderprewarm.hpp"
#include "apps/openmw_tests/scopedglcontext.hpp"
#include <cmath>
#include <components/esm3/loadarmo.hpp>
#include <components/sceneutil/skeleton.hpp>
#include <components/settings/values.hpp>
#include <gtest/gtest.h>
#include <limits>
#include <osg/FrameStamp>
#include <osg/State>
#include <osgUtil/CullVisitor>

namespace
{
    using MWRender::DecapitationGeometry;
    using MWRender::LimbSeveringGeometry;

    osg::ref_ptr<osg::Geometry> box(float x, float low = -4, float high = 4, bool open = false)
    {
        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
        osg::ref_ptr<osg::Vec3Array> points = new osg::Vec3Array;
        for (float z : { low, high })
            for (int y : { -1, 1 })
                for (int s : { -1, 1 })
                    points->push_back(osg::Vec3f(x + 2 * s, 2 * y, z));
        geometry->setVertexArray(points);
        osg::ref_ptr<osg::DrawElementsUInt> triangles = new osg::DrawElementsUInt(GL_TRIANGLES);
        for (const std::array<unsigned, 3> tri :
            { std::array<unsigned, 3>{ 0, 1, 3 }, { 0, 3, 2 }, { 4, 6, 7 }, { 4, 7, 5 }, { 0, 4, 5 }, { 0, 5, 1 },
                { 2, 3, 7 }, { 2, 7, 6 }, { 0, 2, 6 }, { 0, 6, 4 }, { 1, 5, 7 }, { 1, 7, 3 } })
            for (auto index : tri)
                triangles->push_back(index);
        if (open)
            triangles->erase(triangles->begin() + 12, triangles->begin() + 15);
        geometry->addPrimitiveSet(triangles);
        return geometry;
    }

    LimbSeveringGeometry::Cut descriptor(unsigned bit, std::string name, std::string parent, std::string child,
        const osg::Vec3f& center, const osg::Matrixf& world)
    {
        LimbSeveringGeometry::Cut cut;
        cut.bit = bit;
        cut.name = std::move(name);
        cut.parent = std::move(parent);
        cut.child = std::move(child);
        cut.parentWorld = world;
        cut.childWorld = world;
        cut.center = center * world;
        cut.normal = osg::Matrixf::transform3x3(osg::Vec3f(0, 0, 1), world);
        cut.normal.normalize();
        cut.length = 20;
        return cut;
    }

    TEST(CutIslands, HidingOneRigidLimbPreservesTheOtherInstancesAndTheTemplate)
    {
        auto mesh = box(0);
        osg::ref_ptr<osg::Group> model = new osg::Group, first = new osg::Group, second = new osg::Group;
        for (auto& instance : { model, first, second })
            instance->addChild(mesh);
        auto target = LimbSeveringGeometry::visibilityTarget({ first, mesh });
        ASSERT_TRUE(target);
        ASSERT_NE(target.get(), mesh.get());
        target->setNodeMask(0);
        EXPECT_EQ(first->getChild(0)->getNodeMask(), 0u);
        EXPECT_EQ(second->getChild(0), mesh.get());
        EXPECT_EQ(model->getChild(0), mesh.get());
        EXPECT_NE(mesh->getNodeMask(), 0u);
        EXPECT_EQ(LimbSeveringGeometry::visibilityTarget({ first, target, mesh }), target);
        auto other = LimbSeveringGeometry::visibilityTarget({ second, mesh });
        ASSERT_TRUE(other);
        EXPECT_NE(target, other);
        EXPECT_NE(other->getNodeMask(), 0u);
    }

    TEST(CutIslands, AConflictAcrossTheUvSeamOfAFoldedKneeKeepsOneOwner)
    {
        const std::vector<osg::Vec3f> points{
            { 0, 0, 1 }, { 1, 0, 1 }, { 0, 1, 1 }, { 0, 1, 1 }, { 1, 1, 1 }, { 1, 2, 1 }, { 0, 0, -1 }
        };
        const std::vector<std::array<unsigned, 3>> triangles{ { 0, 1, 2 }, { 3, 4, 5 }, { 0, 1, 6 } };
        MWRender::CutIslands graph(points, triangles);
        std::vector<unsigned> regions(points.size(), 8u);
        // The small plate on the far side of the UV split votes to stay
        // with the thigh. Its shared edge may never split into two owners.
        const std::vector<float> votes{ 2, 2, 1, -1, -1, -1, -1 };
        graph.classifyVotes(points, {}, { 0, 0, 1 }, votes, 1u, regions);
        EXPECT_EQ(regions, (std::vector<unsigned>{ 9, 9, 9, 9, 9, 9, 8 }));
        graph.classifyVotes(points, {}, { 0, 0, -1 }, votes, 2u, regions);
        EXPECT_EQ(regions, (std::vector<unsigned>{ 11, 11, 11, 11, 11, 11, 8 }));
    }

    void verifyCaps(const LimbSeveringGeometry& geometry)
    {
        for (const auto& cut : geometry.cuts)
            for (unsigned side = 0; side < 2; ++side)
            {
                ASSERT_TRUE(cut.caps[side]->getNumChildren() > 0);
                for (unsigned i = 0; i < cut.caps[side]->getNumChildren(); ++i)
                {
                    const auto* cap = cut.caps[side]->getChild(i)->asGeometry();
                    ASSERT_TRUE(cap && cap->getStateSet());
                    const auto* points = static_cast<const osg::Vec3Array*>(cap->getVertexArray());
                    const auto world = side ? cut.childWorld : cut.parentWorld;
                    for (std::size_t j = 0; j < points->size(); j += 3)
                    {
                        const auto a = (*points)[j] * world, b = (*points)[j + 1] * world, c = (*points)[j + 2] * world;
                        const float winding = ((b - a) ^ (c - a)) * cut.normal * (side ? -1 : 1);
                        EXPECT_GT(winding, 0) << cut.name << " side " << side << " vertex " << j;
                    }
                }
            }
        ASSERT_TRUE(geometry.reconstructionError < .02f);
    }

    struct LimbGeometry : testing::Test
    {
        osg::ref_ptr<osg::Group> root = new osg::Group, attachment = new osg::Group;
        void SetUp() override
        {
            root->setName("Bip01 L Thigh");
            root->setNodeMask(37);
        }

        const osg::Matrixf world
            = osg::Matrixf::rotate(.91, osg::Vec3f(1, 2, 3)) * osg::Matrixf::translate(1700, -900, 333);
        const LimbSeveringGeometry::BoneWorld bones
            = [this](std::string_view) { return std::optional<osg::Matrixf>(world); };
        const LimbSeveringGeometry::BoneRegion owner = [](std::string_view) { return 0u; };
        const LimbSeveringGeometry::BoneTargets targets = [](std::string_view) { return 1u; };
        const LimbSeveringGeometry::BoneTargets distal = [](std::string_view) { return 0u; };
        osg::ref_ptr<osg::StateSet> material = new osg::StateSet;
        DecapitationGeometry::Snapshot snapshot(osg::Geometry* geometry) const
        {
            root->addChild(geometry);
            osg::ref_ptr<osg::Geometry> copy = new osg::Geometry(*geometry, osg::CopyOp::DEEP_COPY_ALL);
            for (auto& p : *static_cast<osg::Vec3Array*>(copy->getVertexArray()))
                p = p * world;
            DecapitationGeometry::Snapshot result;
            result.geometry = copy;
            result.sourceDrawable = geometry;
            result.sourcePath = { root, geometry };
            return result;
        }
        const LimbSeveringGeometry::Cut left = descriptor(1, "leftLeg", "Bip01 L Thigh", "Bip01 L Calf", {}, world);
    };

    TEST_F(LimbGeometry, CutTransfersWoundsAndRestoresOriginalVisibility)
    {
        LimbSeveringGeometry cut;
        auto geometry = box(0);
        const auto mesh = snapshot(geometry);
        const bool built = cut.build(
            { mesh }, { left }, bones, bones, owner, targets, distal, material, material, 1.f, "Bip01 Pelvis", 0);
        ASSERT_TRUE(built) << cut.failure;
        ASSERT_TRUE(cut.mask == 1 && cut.capLoops == 2 && cut.seamFallbacks == 0);
        ASSERT_TRUE(cut.resultTriangles > cut.sourceTriangles);
        verifyCaps(cut);
        SceneUtil::SurfaceDecals::Anchor anchor;
        anchor.indices = { 0, 4, 5 };
        anchor.weights = osg::Vec3f(.5, .25, .25);
        auto b = anchor, c = anchor;
        b.weights = osg::Vec3f(.1, .8, .1);
        c.weights = osg::Vec3f(.2, .1, .7);
        cut.bindDecalSource(geometry, 1, 0, "skin", 5);
        cut.addDecal(1, 0, "skin", 5, { { anchor, b, c }, material, ~0u });
        ASSERT_TRUE(cut.decalTriangles > 0);
        cut.prepareDrawBuffers();
        cut.originals.emplace_back(root, root->getNodeMask());
        root->setNodeMask(0);
        for (auto& region : cut.regions)
            attachment->addChild(region);
        for (auto& face : cut.cuts[0].caps)
            attachment->addChild(face);
        cut.committed = true;
        cut.restore();
        ASSERT_TRUE(root->getNodeMask() == 37 && attachment->getNumChildren() == 0);
        cut.clearDecals();
        ASSERT_TRUE(cut.decalTriangles == 0);
        // Hidden staging is rolled back without changing the still-visible source.
        root->setNodeMask(19);
        for (auto& region : cut.regions)
        {
            region->setNodeMask(0);
            attachment->addChild(region);
        }
        cut.restore();
        ASSERT_TRUE(root->getNodeMask() == 19 && attachment->getNumChildren() == 0);
        root->setNodeMask(37);
    }

    TEST_F(LimbGeometry, ShortGapInAnOpenSleeveIsJoinedBeforeCapping)
    {
        LimbSeveringGeometry cut;
        auto geometry = box(0, -4, 4, true);
        ASSERT_TRUE(cut.build({ snapshot(geometry) }, { left }, bones, bones, owner, targets, distal, material,
            material, 1.f, "Bip01 Pelvis", 0));
        EXPECT_EQ(cut.openCutEdges, 0u);
        EXPECT_EQ(cut.uncappedOpaqueMeshes, 0u);
        EXPECT_EQ(cut.capLoops, 2u);
        EXPECT_EQ(cut.seamFallbacks, 0u);
        verifyCaps(cut);
    }

    TEST_F(LimbGeometry, ModularMeshesCanEndAtSeparateRims)
    {
        LimbSeveringGeometry cut;
        // No triangle crosses the selected plane: each modular part ends at its joint rim.
        auto proximal = box(0, -4, -.1f), distalMesh = box(0, .1f, 4);
        ASSERT_TRUE(cut.build({ snapshot(proximal), snapshot(distalMesh) }, { left }, bones, bones, owner, targets,
            distal, material, material, 1.f, "Bip01 Pelvis", 0));
        ASSERT_TRUE(cut.seamFallbacks == 2);
        verifyCaps(cut);
    }

    TEST_F(LimbGeometry, SelfCrossingRimStillProducesTwoCaps)
    {
        // A folded skin can produce a closed edge graph with a self-crossing
        // projected rim. Its signed area cancels, so ordinary cap preparation
        // produces no usable triangles even though contour validation succeeded.
        osg::ref_ptr<osg::Geometry> folded = new osg::Geometry;
        osg::ref_ptr<osg::Vec3Array> points = new osg::Vec3Array;
        for (float z : { -4.f, 4.f })
            for (const auto& xy : { osg::Vec2f(-2, -2), osg::Vec2f(2, 2), osg::Vec2f(-2, 2), osg::Vec2f(2, -2) })
                points->push_back(osg::Vec3f(xy.x(), xy.y(), z));
        folded->setVertexArray(points);
        osg::ref_ptr<osg::DrawElementsUInt> indices = new osg::DrawElementsUInt(GL_TRIANGLES);
        for (unsigned i = 0; i < 4; ++i)
            for (unsigned index : { i, (i + 1) % 4, i + 4, (i + 1) % 4, (i + 1) % 4 + 4, i + 4 })
                indices->push_back(index);
        folded->addPrimitiveSet(indices);
        const auto mesh = snapshot(folded);
        auto atFold = left;
        atFold.center = osg::Vec3f(0, 0, .7f) * world;
        std::vector<MWRender::CutSegment> segments;
        osg::TriangleIndexFunctor<DecapitationGeometry::TriangleList> triangles;
        mesh.geometry->accept(triangles);
        const auto* posed = static_cast<const osg::Vec3Array*>(mesh.geometry->getVertexArray());
        for (const auto& tri : triangles.triangles)
            MWRender::appendCutSegment(
                { (*posed)[tri[0]], (*posed)[tri[1]], (*posed)[tri[2]] }, atFold.center, atFold.normal, segments);
        std::vector<osg::Vec3f> contourPoints;
        std::vector<std::vector<int>> loops;
        ASSERT_TRUE(MWRender::buildCutContours(segments, contourPoints, loops) == 0 && loops.size() == 1);
        LimbSeveringGeometry cut;
        ASSERT_TRUE(cut.build(
            { mesh }, { atFold }, bones, bones, owner, targets, distal, material, material, 1.f, "Bip01 Pelvis", 0));
        ASSERT_TRUE(cut.seamFallbacks == 2 && cut.capTriangles > 0 && cut.capLoops == 2);
        verifyCaps(cut);
    }

    void appendBox(osg::Geometry& geometry, const osg::Geometry& extra)
    {
        auto* points = static_cast<osg::Vec3Array*>(geometry.getVertexArray());
        const auto* more = static_cast<const osg::Vec3Array*>(extra.getVertexArray());
        const unsigned offset = points->size();
        points->insert(points->end(), more->begin(), more->end());
        auto* indices = static_cast<osg::DrawElementsUInt*>(geometry.getPrimitiveSet(0));
        for (unsigned index : *static_cast<const osg::DrawElementsUInt*>(extra.getPrimitiveSet(0)))
            indices->push_back(index + offset);
    }

    TEST_F(LimbGeometry, BothLegsShareOneSkinAndKeepFoldedExtremities)
    {
        // Both legs in a single skinned source must be partitioned once, without
        // duplicated torso surfaces or a plane amputating the opposite leg.
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        osg::ref_ptr<SceneUtil::RigGeometry> rig = new SceneUtil::RigGeometry;
        auto geometry = box(-6);
        appendBox(*geometry, *box(6));
        appendBox(*geometry, *box(-6, 14, 18));
        appendBox(*geometry, *box(-6, -18, -14));
        rig->setSourceGeometry(geometry);
        rig->setTransform(osg::Matrixf::identity());
        rig->setBoneInfo({ { "Bip01 L Thigh", {}, osg::Matrixf::identity() },
            { "Bip01 R Thigh", {}, osg::Matrixf::identity() }, { "Bip01 L Foot", {}, osg::Matrixf::identity() },
            { "Bip01 L Calf", {}, osg::Matrixf::identity() }, { "Bip01 R Calf", {}, osg::Matrixf::identity() } });
        std::vector<SceneUtil::RigGeometry::BoneWeights> weights(32);
        // Each joint spans thigh and calf weights. The last two boxes
        // are the upper thigh and foot folded across the same plane.
        constexpr std::array<unsigned, 8> ownerBone{ 0, 3, 1, 4, 0, 0, 2, 2 };
        for (unsigned i = 0; i < weights.size(); ++i)
            weights[i] = { { ownerBone[i / 4], 1.f } };
        rig->setInfluences(weights);
        skeleton->addChild(rig);
        DecapitationGeometry::Snapshot mesh;
        mesh.geometry = geometry;
        mesh.sourceDrawable = rig.get();
        mesh.sourcePath = { skeleton.get(), rig.get() };
        const auto identity = osg::Matrixf::identity();
        const LimbSeveringGeometry::BoneWorld identityBones
            = [identity](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const LimbSeveringGeometry::BoneTargets legTargets
            = [](std::string_view name) { return name.starts_with("Bip01 R ") ? 2u : 1u; };
        const LimbSeveringGeometry::BoneTargets foot
            = [](std::string_view name) { return name == "Bip01 L Foot" ? 1u : 0u; };
        const LimbSeveringGeometry::BoneRegion legOwner = [](std::string_view name) {
            if (name == "Bip01 R Calf")
                return 2u;
            return name == "Bip01 L Foot" || name == "Bip01 L Calf" ? 1u : 0u;
        };
        const auto l = descriptor(1, "leftLeg", "Bip01 L Thigh", "Bip01 L Calf", { -6, 0, 0 }, identity);
        const auto r = descriptor(2, "rightLeg", "Bip01 R Thigh", "Bip01 R Calf", { 6, 0, 0 }, identity);
        // Moving the calf skin entirely onto the thighs used to leave
        // a cap floating over an empty detached limb.
        LimbSeveringGeometry missingCalves;
        EXPECT_FALSE(missingCalves.build({ mesh }, { l, r }, identityBones, identityBones, owner, legTargets, foot,
            material, material, 1.f, "Bip01 Pelvis", 0));
        EXPECT_EQ(missingCalves.failure, 10);

        LimbSeveringGeometry cut;
        ASSERT_TRUE(cut.build({ mesh }, { l, r }, identityBones, identityBones, legOwner, legTargets, foot, material,
            material, 1.f, "Bip01 Pelvis", 0))
            << cut.failure << " caps " << cut.capLoops << " articulation " << cut.articulatedSurfaces << " triangles "
            << cut.resultTriangles << " reconstruction " << cut.reconstructionError;
        ASSERT_TRUE(cut.mask == 3 && cut.sources.size() == 1 && cut.sourceTriangles == 48);
        ASSERT_TRUE(cut.articulatedSurfaces == 3 && cut.capLoops == 4 && cut.regions.size() == 3);
        verifyCaps(cut);
        const auto countZ = [&](unsigned region, bool positive) {
            const auto* partGeometry = cut.regions[region]->getChild(0)->asGeometry();
            const auto* p = static_cast<const osg::Vec3Array*>(partGeometry->getVertexArray());
            return std::count_if(
                p->begin(), p->end(), [&](const auto& v) { return positive ? v.z() > 10 : v.z() < -10; });
        };
        ASSERT_TRUE(countZ(0, true) == 36 && countZ(1, true) == 0); // Bent upper thigh remains on body.
        ASSERT_TRUE(countZ(0, false) == 0 && countZ(1, false) == 36); // Folded foot follows detached calf.
    }

    TEST_F(LimbGeometry, NestedArmorAndSkinShareOneWaistContour)
    {
        root->setName("Bip01 Pelvis");
        const auto waist = descriptor(32, "waist", "Bip01 Pelvis", "Bip01 Spine1", {}, world);
        const auto torso = [](std::string_view) { return LimbSeveringGeometry::Waist; };
        const auto outer = box(0), inner = box(0);
        for (auto& p : *static_cast<osg::Vec3Array*>(outer->getVertexArray()))
        {
            p.x() *= 5;
            p.y() *= 3;
        }
        LimbSeveringGeometry cut;
        ASSERT_TRUE(cut.build({ snapshot(outer), snapshot(inner) }, { waist }, bones, bones, owner, torso, distal,
            material, material, 1.f, "Bip01 Pelvis", 0)) << cut.failure;
        EXPECT_EQ(cut.capLoops, 2u);
        EXPECT_NEAR(cut.cuts[0].surfaceRadii[0], std::sqrt(136.f), .01f);
        EXPECT_EQ(cut.openCutEdges, 0u);
        verifyCaps(cut);
        for (const auto& caps : cut.cuts[0].caps)
        {
            const auto* cap = caps->getChild(0)->asGeometry();
            for (const auto& p : *static_cast<const osg::Vec3Array*>(cap->getVertexArray()))
                EXPECT_NEAR(p.z(), 0.f, .001f);
        }
    }

    TEST_F(LimbGeometry, AlphaTestedBodyUsesTheSkinIntersectionInsteadOfNearbyVertices)
    {
        root->setName("Bip01 Pelvis");
        const auto waist = descriptor(32, "waist", "Bip01 Pelvis", "Bip01 Spine1", {}, world);
        const auto torso = [](std::string_view) { return LimbSeveringGeometry::Waist; };
        auto skin = snapshot(box(0));
        skin.alphaDecor = skin.bodySkin = true;
        auto overlay = snapshot(box(9, -1, 1));
        overlay.alphaDecor = true;
        LimbSeveringGeometry cut;
        ASSERT_TRUE(cut.build({ skin, overlay }, { waist }, bones, bones, owner, torso, distal, material,
            material, 1.f, "Bip01 Pelvis", 0)) << cut.failure;
        EXPECT_EQ(cut.seamFallbacks, 0u);
        EXPECT_EQ(cut.capLoops, 2u);
        EXPECT_LT(cut.cuts[0].surfaceRadii[0], 3.f);
        for (const auto& caps : cut.cuts[0].caps)
        {
            const auto* cap = caps->getChild(0)->asGeometry();
            for (const auto& p : *static_cast<const osg::Vec3Array*>(cap->getVertexArray()))
                EXPECT_NEAR(p.z(), 0.f, .001f);
        }
        verifyCaps(cut);
    }

    TEST_F(LimbGeometry, WideOpenWaistCannotConcealMissingSkin)
    {
        root->setName("Bip01 Pelvis");
        const auto waist = descriptor(32, "waist", "Bip01 Pelvis", "Bip01 Spine1", {}, world);
        const auto torso = [](std::string_view) { return LimbSeveringGeometry::Waist; };
        const auto torn = box(0, -4, 4, true);
        for (auto& p : *static_cast<osg::Vec3Array*>(torn->getVertexArray()))
        {
            p.x() *= 5;
            p.y() *= 3;
        }
        LimbSeveringGeometry cut;
        EXPECT_FALSE(cut.build({ snapshot(torn) }, { waist }, bones, bones, owner, torso, distal,
            material, material, 1.f, "Bip01 Pelvis", 0));
        EXPECT_FALSE(cut.committed);
        EXPECT_EQ(root->getNodeMask(), 37u);
    }

    DecapitationGeometry::Snapshot skinPatch(SceneUtil::Skeleton& skeleton, osg::Geometry* geometry,
        const std::string& upperBone, float lowerWeight, float upperWeight)
    {
        const auto identity = osg::Matrixf::identity();
        osg::ref_ptr<SceneUtil::RigGeometry> rig = new SceneUtil::RigGeometry;
        rig->setSourceGeometry(geometry);
        rig->setTransform(osg::Matrixf::identity());
        rig->setBoneInfo({ { "Bip01 Pelvis", {}, identity }, { upperBone, {}, identity } });
        const auto& points = *static_cast<const osg::Vec3Array*>(geometry->getVertexArray());
        std::vector<SceneUtil::RigGeometry::BoneWeights> weights(points.size());
        for (std::size_t i = 0; i < points.size(); ++i)
        {
            const float weight = points[i].z() > 0.f ? upperWeight : lowerWeight;
            weights[i] = { { 0u, 1.f - weight }, { 1u, weight } };
        }
        rig->setInfluences(weights);
        skeleton.addChild(rig);
        DecapitationGeometry::Snapshot mesh;
        mesh.geometry = geometry;
        mesh.sourceDrawable = rig.get();
        mesh.sourcePath = { &skeleton, rig.get() };
        return mesh;
    }

    TEST_F(LimbGeometry, OverlappingModularRimsOnlyUseVerticesFromTheirOwnSide)
    {
        const auto identity = osg::Matrixf::identity();
        const auto pose = [&](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const auto calf = [](std::string_view name) { return name == "Calf" ? 1u : 0u; };
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        // The stump overlaps the start of the second skin. Classifying
        // candidates by distance to the plane alone bridges the two rims.
        const auto proximal = skinPatch(*skeleton, box(1, -4.f, .3f), "Calf", .01f, .01f);
        const auto distalMesh = skinPatch(*skeleton, box(0, .1f, 4.f), "Calf", 1.f, 1.f);
        const auto leg = descriptor(1, "leftLeg", "Bip01 Pelvis", "Calf", {}, identity);
        LimbSeveringGeometry cut;
        ASSERT_TRUE(cut.build({ proximal, distalMesh }, { leg }, pose, pose, calf, calf, distal,
            material, material, 1.f, "Bip01 Pelvis", 1u)) << cut.failure;
        verifyCaps(cut);
        for (unsigned side = 0; side < 2; ++side)
        {
            const auto* cap = cut.cuts[0].caps[side]->getChild(0)->asGeometry();
            for (const auto& point : *static_cast<const osg::Vec3Array*>(cap->getVertexArray()))
            {
                EXPECT_NEAR(point.z(), side ? .1f : .3f, .0001f);
                EXPECT_NEAR(std::abs(point.x() - (side ? 0.f : 1.f)), 2.f, .0001f);
            }
        }
    }

    TEST_F(LimbGeometry, ASliverThroughContinuousSkinCannotBeCappedWithAnUnrelatedRing)
    {
        const auto identity = osg::Matrixf::identity();
        const auto pose = [&](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const auto calf = [](std::string_view name) { return name == "Calf" ? 1u : 0u; };
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        // A grazing cut at a bent knee can intersect just the tip of a
        // skin fold. The next complete ring belongs to the thigh.
        auto geometry = box(0, -4.f, .002f);
        for (auto& point : *static_cast<osg::Vec3Array*>(geometry->getVertexArray()))
            if (point.z() > 0.f)
            {
                point.x() *= .005f;
                point.y() *= .005f;
            }
        const auto mesh = skinPatch(*skeleton, geometry, "Calf", .05f, 1.f);
        auto leg = descriptor(1, "leftLeg", "Bip01 Pelvis", "Calf", {}, identity);
        LimbSeveringGeometry grazing;
        EXPECT_FALSE(grazing.build({ mesh }, { leg }, pose, pose, calf, calf, distal, material, material,
            1.f, "Bip01 Pelvis", 1u));
        EXPECT_EQ(grazing.failure, 4);
        leg.center.z() = -1.f;
        LimbSeveringGeometry retry;
        ASSERT_TRUE(retry.build({ mesh }, { leg }, pose, pose, calf, calf, distal, material, material,
            1.f, "Bip01 Pelvis", 1u)) << retry.failure;
        EXPECT_EQ(retry.seamFallbacks, 0u);
        verifyCaps(retry);
    }

    TEST_F(LimbGeometry, AClosedAlphaTestedTrimCannotStandInForTheShin)
    {
        const auto identity = osg::Matrixf::identity();
        const auto pose = [&](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const auto calf = [](std::string_view name) { return name == "Calf" ? 1u : 0u; };
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        // The goblin shaman has one alpha-tested skin. A ring of trim
        // can separate cleanly even if the shin stays on the thigh.
        auto geometry = box(0);
        appendBox(*geometry, *box(7));
        auto mesh = skinPatch(*skeleton, geometry, "Calf", 0.f, 1.f);
        mesh.alphaDecor = mesh.bodySkin = true;
        auto& points = *static_cast<osg::Vec3Array*>(geometry->getVertexArray());
        points[4].z() = .25f;
        std::vector<SceneUtil::RigGeometry::BoneWeights> weights(points.size());
        for (unsigned i = 0; i < weights.size(); ++i)
        {
            const float w = points[i].z() < 1.f ? 0.f : i < 8 ? 1.f : .6f;
            weights[i] = { { 0u, 1.f - w }, { 1u, w } };
        }
        static_cast<SceneUtil::RigGeometry*>(mesh.sourceDrawable.get())->setInfluences(weights);
        auto leg = descriptor(1, "leftLeg", "Bip01 Pelvis", "Calf", {}, identity);
        LimbSeveringGeometry trim;
        EXPECT_FALSE(trim.build({ mesh }, { leg }, pose, pose, calf, calf, distal, material, material,
            1.f, "Bip01 Pelvis", 1u));
        EXPECT_EQ(trim.failure, 4);
        leg.center.z() = 1.f;
        LimbSeveringGeometry retry;
        ASSERT_TRUE(retry.build({ mesh }, { leg }, pose, pose, calf, calf, distal, material, material,
            1.f, "Bip01 Pelvis", 1u)) << retry.failure;
        verifyCaps(retry);
    }

    TEST_F(LimbGeometry, WaistCannotTakeTheHindLegBeforeItsOwnCut)
    {
        const auto identity = osg::Matrixf::identity();
        const auto pose = [&](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const auto upper = [](std::string_view name) { return name == "Spine" ? 1u : 0u; };
        const auto torso = [](std::string_view) { return LimbSeveringGeometry::Waist; };
        const auto hind = [](std::string_view name) {
            return name == "Thigh" ? LimbSeveringGeometry::BelowWaist : 0u;
        };
        // A folded thigh shares the skin with the trunk. At the first
        // angle it wins no separate island and would follow the chest.
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        auto geometry = box(0);
        auto mesh = skinPatch(*skeleton, geometry, "Spine", 0.f, 1.f);
        (*static_cast<osg::Vec3Array*>(geometry->getVertexArray()))[4].z() = .25f;
        auto* skin = static_cast<SceneUtil::RigGeometry*>(mesh.sourceDrawable.get());
        skin->setBoneInfo({ { "Bip01 Pelvis", {}, identity }, { "Spine", {}, identity }, { "Thigh", {}, identity } });
        std::vector<SceneUtil::RigGeometry::BoneWeights> weights(8);
        for (unsigned i = 0; i < weights.size(); ++i)
            weights[i] = { { i < 4 ? 0u : i == 4 ? 2u : 1u, 1.f } };
        skin->setInfluences(weights);
        auto waist = descriptor(32, "waist", "Bip01 Pelvis", "Spine", {}, identity);
        LimbSeveringGeometry folded;
        EXPECT_FALSE(folded.build({ mesh }, { waist }, pose, pose, upper, torso, hind, material, material,
            1.f, "Bip01 Pelvis", 32u));
        EXPECT_EQ(folded.failure, 4);
        waist.center.z() = 1.f;
        LimbSeveringGeometry retry;
        ASSERT_TRUE(retry.build({ mesh }, { waist }, pose, pose, upper, torso, hind, material, material,
            1.f, "Bip01 Pelvis", 32u)) << retry.failure;
        verifyCaps(retry);
    }

    TEST_F(LimbGeometry, AHeadCutCannotClaimTheShoulderBeforeAnArmCut)
    {
        const auto identity = osg::Matrixf::identity();
        const auto pose = [&](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const auto head = [](std::string_view name) { return name == "Head" ? 1u : 0u; };
        const auto neck = [](std::string_view name) {
            return name == "Head" || name == "Neck" ? LimbSeveringGeometry::Head : 0u;
        };
        const auto shoulder = [](std::string_view name) {
            return name == "UpperArm" ? LimbSeveringGeometry::ArmSkin : 0u;
        };
        // One raised shoulder vertex shares a connected patch with the
        // skull. The tilted collar closes but would block a later arm cut.
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        auto geometry = box(0);
        auto mesh = skinPatch(*skeleton, geometry, "Head", 0.f, 1.f);
        (*static_cast<osg::Vec3Array*>(geometry->getVertexArray()))[4].z() = .25f;
        auto* skin = static_cast<SceneUtil::RigGeometry*>(mesh.sourceDrawable.get());
        skin->setBoneInfo({ { "Neck", {}, identity }, { "Head", {}, identity }, { "UpperArm", {}, identity } });
        std::vector<SceneUtil::RigGeometry::BoneWeights> weights(8);
        for (unsigned i = 0; i < weights.size(); ++i)
            weights[i] = { { i < 4 ? 0u : i == 4 ? 2u : 1u, 1.f } };
        skin->setInfluences(weights);
        auto collar = descriptor(16, "head", "Neck", "Head", {}, identity);
        LimbSeveringGeometry overlap;
        EXPECT_FALSE(overlap.build({ mesh }, { collar }, pose, pose, head, neck, shoulder, material, material,
            1.f, "Bip01 Pelvis", 0));
        EXPECT_EQ(overlap.failure, 4);
        collar.center.z() = 1.f;
        LimbSeveringGeometry retry;
        ASSERT_TRUE(retry.build({ mesh }, { collar }, pose, pose, head, neck, shoulder, material, material,
            1.f, "Bip01 Pelvis", 0)) << retry.failure;
        verifyCaps(retry);
    }

    TEST_F(LimbGeometry, AModularNeckIsCutEvenIfTheChinAlsoCrossesThePlane)
    {
        const auto identity = osg::Matrixf::identity();
        const auto identityBones = [&](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const auto collar = descriptor(16, "head", "Bip01 Neck", "Bip01 Head", {}, identity);
        const auto region = [](std::string_view name) { return name == "Bip01 Head" || name == "Head" ? 1u : 0u; };
        const auto affected = [&](std::string_view name) { return region(name) ? LimbSeveringGeometry::Head : 0u; };
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        const auto rigid = [&](const char* name, int slot, osg::Geometry* geometry) {
            osg::ref_ptr<osg::Group> node = new osg::Group;
            node->setName(name);
            root->addChild(node);
            node->addChild(geometry);
            DecapitationGeometry::Snapshot mesh;
            mesh.part = slot;
            mesh.geometry = geometry;
            mesh.sourceDrawable = geometry;
            mesh.sourcePath = { node, geometry };
            return mesh;
        };
        // Better Bodies extends both the neck and chest above the
        // collar with less than 50% influence from the head. Vanilla
        // can also attach a rigid part to Neck below Bip01 Neck.
        auto blended = skinPatch(*skeleton, box(0), "Bip01 Head", .01f, .35f);
        blended.part = ESM::PRT_Cuirass;
        const auto face = rigid("Head", ESM::PRT_Head, box(8, -1, 5));
        for (const auto& neck : { blended, rigid("Neck", ESM::PRT_Neck, box(0)) })
        {
            LimbSeveringGeometry cut;
            ASSERT_TRUE(cut.build({ neck, face }, { collar }, identityBones, identityBones, region, affected, distal,
                material, material, 1.f, "Bip01 Pelvis", LimbSeveringGeometry::Head)) << cut.failure;
            ASSERT_EQ(cut.regions[0]->getNumChildren(), 1u);
            ASSERT_EQ(cut.regions[1]->getNumChildren(), 2u);
            EXPECT_EQ(cut.seamFallbacks, 0u);
            EXPECT_EQ(cut.openCutEdges, 0u);
            EXPECT_EQ(cut.capLoops, 2u);
            const auto* stump = cut.regions[0]->getChild(0)->asGeometry();
            for (const auto& point : *static_cast<const osg::Vec3Array*>(stump->getVertexArray()))
            {
                EXPECT_LE(point.z(), .001f);
                EXPECT_LE(std::abs(point.x()), 2.001f);
            }
            for (const auto& side : cut.cuts[0].caps)
            {
                ASSERT_EQ(side->getNumChildren(), 1u);
                const auto* cap = side->getChild(0)->asGeometry();
                for (const auto& point : *static_cast<const osg::Vec3Array*>(cap->getVertexArray()))
                    EXPECT_LE(std::abs(point.x()), 2.001f);
            }
        }
    }

    TEST_F(LimbGeometry, LongHairFollowsTheSkullEvenWithSeparateLocksWeightedToTheBody)
    {
        const auto identity = osg::Matrixf::identity();
        const auto pose = [&](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const auto collar = descriptor(16, "head", "Bip01 Neck", "Bip01 Head", {}, identity);
        const auto region = [](std::string_view name) { return name == "Bip01 Head" ? 1u : 0u; };
        const auto affected = [&](std::string_view name) { return region(name) ? LimbSeveringGeometry::Head : 0u; };
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        auto neck = skinPatch(*skeleton, box(0), "Bip01 Head", .01f, .35f);
        neck.part = ESM::PRT_Neck;
        auto locks = box(8, -8, 6);
        appendBox(*locks, *box(8, -14, -9));
        auto hair = skinPatch(*skeleton, locks, "Bip01 Head", 0.f, 1.f);
        hair.part = ESM::PRT_Hair;
        hair.hair = true;
        LimbSeveringGeometry cut;
        ASSERT_TRUE(cut.build({ neck, hair }, { collar }, pose, pose, region, affected, distal, material, material,
            1.f, "Bip01 Pelvis", LimbSeveringGeometry::Head)) << cut.failure;
        ASSERT_EQ(cut.regions[0]->getNumChildren(), 1u);
        ASSERT_EQ(cut.regions[1]->getNumChildren(), 2u);
        const auto* moved = cut.regions[1]->getChild(1)->asGeometry();
        ASSERT_NE(moved, nullptr);
        const auto& points = *static_cast<const osg::Vec3Array*>(moved->getVertexArray());
        const auto& original = *static_cast<const osg::Vec3Array*>(locks->getVertexArray());
        const auto& indices = *static_cast<const osg::DrawElementsUInt*>(locks->getPrimitiveSet(0));
        ASSERT_EQ(points.size(), indices.size());
        for (std::size_t i = 0; i < indices.size(); ++i)
            EXPECT_EQ(points[i], original[indices[i]]);
        EXPECT_EQ(cut.capLoops, 2u);
        EXPECT_EQ(cut.seamTearEdges, 0u);
    }

    TEST_F(LimbGeometry, ASeparateTentacleCanFoldBehindTheNeckWithoutBeingCut)
    {
        const auto identity = osg::Matrixf::identity();
        const auto identityBones = [&](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const auto collar = descriptor(16, "head", "Bip01 Neck", "Bip01 Head", {}, identity);
        const auto region = [](std::string_view name) {
            return name == "Bip01 Head" || name == "Bone03" ? 1u : 0u;
        };
        const auto affected = [&](std::string_view name) { return region(name) ? LimbSeveringGeometry::Head : 0u; };
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        const auto neck = skinPatch(*skeleton, box(0), "Bip01 Head", 0.f, 1.f);
        // The Ascended Sleeper has a separate skin fully owned by the
        // skull and its children. The tip reaches well below the collar.
        const auto tentacle = skinPatch(*skeleton, box(12, -18, 5), "Bone03", 1.f, 1.f);
        LimbSeveringGeometry cut;
        ASSERT_TRUE(cut.build({ neck, tentacle }, { collar }, identityBones, identityBones, region, affected, distal,
            material, material, 1.f, "Bip01 Pelvis", LimbSeveringGeometry::Head)) << cut.failure;
        EXPECT_EQ(cut.regions[0]->getNumChildren(), 1u);
        EXPECT_EQ(cut.regions[1]->getNumChildren(), 2u);
        EXPECT_EQ(cut.capLoops, 2u);
        EXPECT_LT(cut.cuts[0].surfaceRadii[0], 3.f);
        verifyCaps(cut);
    }

    TEST_F(LimbGeometry, ASharedNeckCanBeWeightedMostlyToTheSkullOnBothSides)
    {
        const auto identity = osg::Matrixf::identity();
        const auto identityBones = [&](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const auto collar = descriptor(16, "head", "Bip01 Neck", "Bip01 Head", {}, identity);
        const auto region = [](std::string_view name) { return name == "Bip01 Head" ? 1u : 0u; };
        const auto affected = [&](std::string_view name) { return region(name) ? LimbSeveringGeometry::Head : 0u; };
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        const auto neck = skinPatch(*skeleton, box(0), "Bip01 Head", 1.f, 1.f);
        // Scamps and pack guars have a continuous collar with only a
        // small patch of trunk influence below the separation plane.
        std::vector<SceneUtil::RigGeometry::BoneWeights> weights(8, { { 1u, 1.f } });
        weights[0] = { { 0u, 1.f } };
        static_cast<SceneUtil::RigGeometry*>(neck.sourceDrawable.get())->setInfluences(weights);
        LimbSeveringGeometry cut;
        ASSERT_TRUE(cut.build({ neck }, { collar }, identityBones, identityBones, region, affected, distal, material,
            material, 1.f, "Bip01 Pelvis", LimbSeveringGeometry::Head)) << cut.failure;
        EXPECT_EQ(cut.regions[0]->getNumChildren(), 1u);
        EXPECT_EQ(cut.regions[1]->getNumChildren(), 1u);
        EXPECT_EQ(cut.capLoops, 2u);
        verifyCaps(cut);
    }

    TEST_F(LimbGeometry, ASharedSeamCannotMoveTheWingToThePelvis)
    {
        const auto identity = osg::Matrixf::identity();
        const auto identityBones = [&](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const auto waist = descriptor(32, "waist", "Bip01 Pelvis", "Bip01 Spine1", {}, identity);
        const auto torso = [](std::string_view) { return LimbSeveringGeometry::Waist; };
        const auto upper = [](std::string_view name) { return name == "Bip01 Pelvis" ? 0u : 1u; };
        const auto wing = [](std::string_view name) {
            return name == "Bip01 L Finger" ? LimbSeveringGeometry::Waist : 0u;
        };
        // Same positions at the wing attachment, independent skin weights.
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        const auto trunk = skinPatch(*skeleton, box(0), "Bip01 Spine1", 0.f, 1.f);
        const auto membrane = skinPatch(*skeleton, box(4), "Bip01 L Finger", 1.f, 1.f);
        for (bool reverse : { false, true })
        {
            auto meshes = std::vector{ trunk, membrane };
            if (reverse)
                std::reverse(meshes.begin(), meshes.end());
            LimbSeveringGeometry cut;
            ASSERT_TRUE(cut.build(meshes, { waist }, identityBones, identityBones, upper, torso, wing, material,
                material, 1.f, "Bip01 Pelvis", LimbSeveringGeometry::Waist)) << cut.failure;
            EXPECT_EQ(cut.regions[0]->getNumChildren(), 1u);
            EXPECT_EQ(cut.regions[1]->getNumChildren(), 2u);
            EXPECT_LT(cut.cuts[0].surfaceRadii[0], 3.f);
            verifyCaps(cut);
        }
    }

    TEST_F(LimbGeometry, WaistRimWeightedToAMovingThighExtendsItsOwnCollider)
    {
        const auto identity = osg::Matrixf::identity();
        const auto identityBones = [&](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const auto waist = descriptor(32, "waist", "Pelvis", "Spine", {}, identity);
        const auto torso = [](std::string_view) { return LimbSeveringGeometry::Waist; };
        const auto upper = [](std::string_view name) { return name == "Spine" ? 1u : 0u; };
        // A short trunk can be skinned directly to the thigh on one side,
        // like the white elk. The cut is one quarter of the way up the box.
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        auto mesh = skinPatch(*skeleton, box(0, -2, 6), "Spine", 0.f, 1.f);
        auto* skin = static_cast<SceneUtil::RigGeometry*>(mesh.sourceDrawable.get());
        skin->setBoneInfo({ { "Thigh", {}, identity }, { "Spine", {}, identity } });
        LimbSeveringGeometry cut;
        ASSERT_TRUE(cut.build({ mesh }, { waist }, identityBones, identityBones, upper, torso, distal, material,
            material, 1.f, "Pelvis", LimbSeveringGeometry::Waist)) << cut.failure;
        MWPhysics::CreatureRig rig;
        for (const auto& name : { "Pelvis", "Spine", "Thigh" })
        {
            auto& part = rig.mParts.emplace_back();
            part.mBone = name;
            part.mParent = rig.mParts.size() == 1 ? -1 : 0;
        }
        rig.mBind["pelvis"].mOwner = 0;
        rig.mBind["spine"].mOwner = 1;
        rig.mBind["thigh"].mOwner = 2;
        const auto vertices = cut.getCreatureCollisionVertices(rig, { 0, 1 }, {});
        ASSERT_EQ(vertices.size(), 3u);
        const auto onPlane = [](const osg::Vec3f& point) { return std::abs(point.z()) < .001f; };
        EXPECT_TRUE(std::any_of(vertices[2].begin(), vertices[2].end(), onPlane));
        EXPECT_TRUE(std::any_of(vertices[1].begin(), vertices[1].end(), onPlane));
        EXPECT_FALSE(std::any_of(vertices[0].begin(), vertices[0].end(), onPlane));
    }

    TEST_F(LimbGeometry, WaistContourSpansMaterialBoundariesWithDifferentSkinWeights)
    {
        const auto identity = osg::Matrixf::identity();
        const auto identityBones = [&](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const auto waist = descriptor(32, "waist", "Bip01 Pelvis", "Bip01 Spine1", {}, identity);
        const auto torso = [](std::string_view) { return LimbSeveringGeometry::Waist; };
        const auto upper = [](std::string_view name) { return name == "Bip01 Spine1" ? 1u : 0u; };
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        std::vector<DecapitationGeometry::Snapshot> meshes;
        // Two materials touch along duplicated vertices. Taken separately,
        // each patch votes for a single bone on both sides of the plane.
        for (unsigned patch = 0; patch < 2; ++patch)
        {
            auto geometry = box(0);
            auto* indices = static_cast<osg::DrawElementsUInt*>(geometry->getPrimitiveSet(0));
            for (unsigned face = 6; face > 0; --face)
            {
                const auto triangle = indices->begin() + 6 * (face - 1) + 3 * patch;
                indices->erase(triangle, triangle + 3);
            }
            const float low = patch ? .6f : .1f;
            meshes.push_back(skinPatch(*skeleton, geometry, "Bip01 Spine1", low, low + .3f));
        }
        LimbSeveringGeometry cut;
        ASSERT_TRUE(cut.build(meshes, { waist }, identityBones, identityBones, upper, torso, distal, material,
            material, 1.f, "Bip01 Pelvis", LimbSeveringGeometry::Waist)) << cut.failure;
        EXPECT_EQ(cut.articulatedSurfaces, 4u);
        EXPECT_EQ(cut.openCutEdges, 0u);
        EXPECT_EQ(cut.seamFallbacks, 0u);
        EXPECT_EQ(cut.capLoops, 2u);
        verifyCaps(cut);
    }

    TEST_F(LimbGeometry, WaistCutLeavesFoldedSleeveOnTheUpperHalf)
    {
        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        osg::ref_ptr<SceneUtil::RigGeometry> rig = new SceneUtil::RigGeometry;
        auto geometry = box(0);
        auto sleeve = box(24);
        auto* points = static_cast<osg::Vec3Array*>(geometry->getVertexArray());
        const auto* extra = static_cast<const osg::Vec3Array*>(sleeve->getVertexArray());
        points->insert(points->end(), extra->begin(), extra->end());
        auto* indices = static_cast<osg::DrawElementsUInt*>(geometry->getPrimitiveSet(0));
        for (unsigned index : *static_cast<const osg::DrawElementsUInt*>(sleeve->getPrimitiveSet(0)))
            indices->push_back(index + 8);
        const auto identity = osg::Matrixf::identity();
        rig->setSourceGeometry(geometry);
        rig->setTransform(osg::Matrixf::identity());
        rig->setBoneInfo({ { "Bip01 Pelvis", {}, identity }, { "Bip01 L Forearm", {}, identity } });
        std::vector<SceneUtil::RigGeometry::BoneWeights> weights(16);
        for (unsigned i = 0; i < weights.size(); ++i)
            weights[i] = { { i < 8 ? 0u : 1u, 1.f } };
        rig->setInfluences(weights);
        skeleton->addChild(rig);
        DecapitationGeometry::Snapshot mesh;
        mesh.geometry = geometry;
        mesh.sourceDrawable = rig.get();
        mesh.sourcePath = { skeleton.get(), rig.get() };
        const auto identityBones = [&](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const auto waist = descriptor(32, "waist", "Bip01 Pelvis", "Bip01 Spine1", {}, identity);
        const auto torso = [](std::string_view) { return LimbSeveringGeometry::Waist; };
        const auto upper = [](std::string_view name) { return name == "Bip01 L Forearm" ? 1u : 0u; };
        const auto arm = [&](std::string_view name) { return upper(name) ? LimbSeveringGeometry::Waist : 0u; };
        LimbSeveringGeometry cut;
        ASSERT_TRUE(cut.build({ mesh }, { waist }, identityBones, identityBones, upper, torso, arm, material, material,
            1.f, "Bip01 Pelvis", 0)) << cut.failure;
        EXPECT_EQ(cut.articulatedSurfaces, 2u);
        EXPECT_EQ(cut.capLoops, 2u);
        EXPECT_LT(cut.cuts[0].surfaceRadii[0], 3.f);
        verifyCaps(cut);
        for (unsigned side = 0; side < 2; ++side)
        {
            const auto* region = cut.regions[side]->getChild(0)->asGeometry();
            const auto* vertices = static_cast<const osg::Vec3Array*>(region->getVertexArray());
            const auto count = std::count_if(vertices->begin(), vertices->end(), [](const auto& p) { return p.x() > 20; });
            EXPECT_EQ(count, side ? 36 : 0);
        }
    }

    TEST_F(LimbGeometry, AClosedContourCannotLeaveItsStumpOnAThirdFragment)
    {
        // The narrow sleeve crosses the first plane entirely behind the
        // second. Both rings close, but the first stump would follow the
        // pelvis while its cap follows the independently moving spine.
        root->setName("Bip01 Spine1");
        const auto sleeve = box(-5, -1, 6);
        const auto torso = box(0, -8, -2);
        auto collar = descriptor(16, "head", "Bip01 Neck", "Bip01 Head", { 0, 0, 3 }, world);
        auto waist = descriptor(32, "waist", "Bip01 Pelvis", "Bip01 Spine1", {}, world);
        waist.normal = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), world);
        const auto region = [](std::string_view name) {
            if (name == "Bip01 Head")
                return 1u;
            return name == "Bip01 Neck" || name == "Bip01 Spine1" ? 2u : 0u;
        };
        const auto affected = [](std::string_view) { return 16u | 32u; };
        LimbSeveringGeometry cut;
        ASSERT_TRUE(cut.build({ snapshot(sleeve), snapshot(torso) }, { collar, waist }, bones, bones, region, affected,
            distal, material, material, 1.f, "Bip01 Pelvis", 0))
            << cut.failure;
        EXPECT_EQ(cut.openCutEdges, 0u);
        EXPECT_EQ(cut.capLoops, 4u);
        EXPECT_GT(cut.seamTearEdges, 0u);
    }

    TEST_F(LimbGeometry, AShirtAcrossTwoJointsIsPartitionedOnce)
    {
        root->setName("Bip01 Spine1");
        const auto shirt = box(0, -6, 6);
        auto collar = descriptor(16, "head", "Bip01 Neck", "Bip01 Head", { 0, 0, 3 }, world);
        auto waist = descriptor(32, "waist", "Bip01 Pelvis", "Bip01 Spine1", { 0, 0, -2 }, world);
        const auto region = [](std::string_view name) {
            if (name == "Bip01 Head")
                return 1u;
            if (name == "Bip01 Neck" || name == "Bip01 Spine1")
                return 2u;
            return 0u;
        };
        const auto affected = [](std::string_view) { return 16u | 32u; };
        LimbSeveringGeometry cut;
        ASSERT_TRUE(cut.build({ snapshot(shirt) }, { collar, waist }, bones, bones, region, affected, distal, material,
            material, 1.f, "Bip01 Pelvis", 0))
            << cut.failure;
        ASSERT_EQ(cut.regions.size(), 3u);
        EXPECT_EQ(cut.sources.size(), 1u);
        EXPECT_EQ(cut.sourceTriangles, 12u);
        EXPECT_EQ(cut.capLoops, 4u);
        EXPECT_EQ(cut.seamTearEdges, 0u);
        EXPECT_EQ(cut.openCutEdges, 0u);
        verifyCaps(cut);
        double area = 0;
        for (unsigned i = 0; i < cut.regions.size(); ++i)
        {
            ASSERT_EQ(cut.regions[i]->getNumChildren(), 1u);
            const auto* mesh = cut.regions[i]->getChild(0)->asGeometry();
            ASSERT_NE(mesh, nullptr);
            const auto* vertices = dynamic_cast<const osg::Vec3Array*>(mesh->getVertexArray());
            ASSERT_NE(vertices, nullptr);
            ASSERT_EQ(vertices->size() % 3, 0u);
            for (const auto& v : *vertices)
            {
                if (i == 0)
                {
                    EXPECT_LE(v.z(), -1.999f);
                }
                if (i == 1)
                {
                    EXPECT_GE(v.z(), 2.999f);
                }
                if (i == 2)
                {
                    EXPECT_GE(v.z(), -2.001f);
                    EXPECT_LE(v.z(), 3.001f);
                }
            }
            for (std::size_t j = 0; j < vertices->size(); j += 3)
            {
                const auto& a = (*vertices)[j];
                area += .5 * (((*vertices)[j + 1] - a) ^ ((*vertices)[j + 2] - a)).length();
            }
        }
        // No duplicated or missing triangle patches between the three pieces.
        EXPECT_NEAR(area, 2 * 4 * 4 + 4 * 4 * 12, .08);
    }

    TEST(CutSectionValidation, RejectsFloatingIslandsOpenAirBridgesAndThinSheets)
    {
        const osg::Vec3f center(0, 0, 0), u(1, 0, 0), v(0, 1, 0);
        const auto makeSquare = [&](float cx, float cy, float rx, float ry) {
            return std::vector<osg::Vec3f>{
                { cx - rx, cy - ry, 0 }, { cx + rx, cy - ry, 0 },
                { cx + rx, cy + ry, 0 }, { cx - rx, cy + ry, 0 }
            };
        };

        // Single solid ring centered on the joint passes.
        const auto neck = makeSquare(0, 0, 6, 6);
        EXPECT_TRUE(MWRender::validateCutRings({ neck }, center, u, v, 1.f, 1.f, 40.f, 14.f));

        // Concentric / overlapping armor layer passes.
        const auto cuirass = makeSquare(0, 0, 9, 9);
        EXPECT_TRUE(MWRender::validateCutRings({ neck, cuirass }, center, u, v, 1.f, 1.f, 40.f, 14.f));

        // Disjoint floating secondary loop (e.g. sliced frill or cape tip) is rejected.
        const auto floatingFrill = makeSquare(24, 0, 5, 5);
        EXPECT_FALSE(MWRender::validateCutRings({ neck, floatingFrill }, center, u, v, 1.f, 1.f, 40.f, 14.f));

        // Paper-thin standalone ring is rejected.
        const auto thinRibbon = makeSquare(0, 0, 15, 0.15f);
        EXPECT_FALSE(MWRender::validateCutRings({ thinRibbon }, center, u, v, 1.f, 1.f, 40.f, 14.f));

        // Detached floating thin sliver near a valid ring is rejected.
        const auto detachedSliver = makeSquare(10, 0, 0.15f, 4.f);
        EXPECT_FALSE(MWRender::validateCutRings({ neck, detachedSliver }, center, u, v, 1.f, 1.f, 40.f, 14.f));

        // Off-joint cap floating far from cut.center is rejected.
        const auto offJoint = makeSquare(28, 0, 5, 5);
        EXPECT_FALSE(MWRender::validateCutRings({ offJoint }, center, u, v, 1.f, 1.f, 40.f, 14.f));

        // Fallback hull: C-shaped open mouth (single connected curve, one open chord) passes.
        const std::vector<MWRender::CutSegment> cShape{
            { { 8, -8, 0 }, { -8, -8, 0 } },
            { { -8, -8, 0 }, { -8, 8, 0 } },
            { { -8, 8, 0 }, { 8, 8, 0 } },
        };
        const std::vector<osg::Vec3f> cHull{ { -8, -8, 0 }, { 8, -8, 0 }, { 8, 8, 0 }, { -8, 8, 0 } };
        EXPECT_TRUE(MWRender::validateFallbackHull(cHull, cShape, center, u, v, 1.f, 18.f, 0.45f));

        // Fallback hull bridging two disconnected clusters across empty air (neck + frill) is rejected.
        const std::vector<MWRender::CutSegment> disconnected{
            { { -4, -4, 0 }, { 4, -4, 0 } },
            { { 4, -4, 0 }, { 4, 4, 0 } },
            { { -4, 4, 0 }, { -4, -4, 0 } },
            { { 20, -2, 0 }, { 28, -2, 0 } },
            { { 28, -2, 0 }, { 28, 2, 0 } },
        };
        const std::vector<osg::Vec3f> bridgedHull{
            { -4, -4, 0 }, { 28, -2, 0 }, { 28, 2, 0 }, { 4, 4, 0 }, { -4, 4, 0 }
        };
        EXPECT_FALSE(MWRender::validateFallbackHull(bridgedHull, disconnected, center, u, v, 1.f, 35.f, 0.45f));

        // Fallback hull with two wide empty-air chords (protruding open fin/frill) is rejected.
        const std::vector<MWRender::CutSegment> protrudingFin{
            { { -4, -4, 0 }, { 4, -4, 0 } },
            { { 4, -4, 0 }, { 4, 4, 0 } },
            { { 4, 4, 0 }, { 0, 4, 0 } },
            { { 0, 4, 0 }, { -4, 4, 0 } },
            { { -4, 4, 0 }, { -4, -4, 0 } },
            { { 0, 4, 0 }, { 0, 28, 0 } },
        };
        const std::vector<osg::Vec3f> finHull{
            { -4, -4, 0 }, { 4, -4, 0 }, { 4, 4, 0 }, { 0, 28, 0 }, { -4, 4, 0 }
        };
        EXPECT_FALSE(MWRender::validateFallbackHull(finHull, protrudingFin, center, u, v, 1.f, 35.f, 0.45f));
    }

    TEST(CutSectionValidation, DistantPureChildAppendageBehindPlaneStaysOnHead)
    {
        // Component 0 (neck) spans z in [-4, 4] around x=0 with body weight on the negative side.
        // Component 1 (frill) is weighted 100% to Head (cut.child) and flares behind z=0 at x=25.
        const std::vector<osg::Vec3f> vertices{
            // Neck tube (indices 0..5)
            { -2, -2, -4 }, { 2, -2, -4 }, { 0, 2, -4 },
            { -2, -2, 4 }, { 2, -2, 4 }, { 0, 2, 4 },
            // Distant head frill flaring behind plane z=0 (indices 6..11)
            { 22, -2, -6 }, { 28, -2, -6 }, { 25, 2, -6 },
            { 22, -2, 6 }, { 28, -2, 6 }, { 25, 2, 6 },
        };
        const std::vector<std::array<unsigned, 3>> triangles{
            { 0, 1, 3 }, { 1, 4, 3 }, { 1, 2, 4 }, { 2, 5, 4 }, { 2, 0, 5 }, { 0, 3, 5 },
            { 6, 7, 9 }, { 7, 10, 9 }, { 7, 8, 10 }, { 8, 11, 10 }, { 8, 6, 11 }, { 6, 9, 11 },
        };
        const std::vector<float> detachedWeights{ 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1 };
        const std::vector<float> jointWeights{ 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1 };
        std::vector<unsigned> regions(vertices.size(), 0);
        MWRender::CutIslands islands(vertices, triangles);
        islands.classify(vertices, { 0, 0, 0 }, { 0, 0, 1 }, detachedWeights, 16u, regions, jointWeights, {}, 10.f);
        // Neck splits cleanly across z=0.
        EXPECT_EQ(regions[0], 0u);
        EXPECT_EQ(regions[1], 0u);
        EXPECT_EQ(regions[2], 0u);
        EXPECT_EQ(regions[3], 16u);
        EXPECT_EQ(regions[4], 16u);
        EXPECT_EQ(regions[5], 16u);
        // Entire frill stays on Head (region 16), never chopped onto the stump!
        for (std::size_t i = 6; i < 12; ++i)
            EXPECT_EQ(regions[i], 16u) << "frill vertex " << i;
    }

    TEST(LimbSeveringPlacement, PlaceCutsGuardsShortVectorMissingLegsAndZeroLength)
    {
        auto makeLegCut = [](unsigned bit, float x, float length) {
            MWRender::LimbSeveringGeometry::Cut cut;
            cut.bit = bit;
            cut.parentWorld = osg::Matrixf::translate(x, 0.f, 40.f);
            cut.childWorld = osg::Matrixf::translate(x, 0.f, 20.f);
            cut.normal = osg::Vec3f(0.f, 0.f, -1.f);
            cut.distance = 4.f;
            cut.length = length;
            return cut;
        };

        // Fewer than 2 cuts with both leg bits fresh must fail cleanly instead of indexing OOB.
        std::vector<MWRender::LimbSeveringGeometry::Cut> shortCuts{ makeLegCut(1u, -6.f, 20.f) };
        EXPECT_FALSE(MWRender::LimbSeveringGeometry::placeCuts(shortCuts, 3u, 1u, 1.f, 0.f, 1.f, false));

        // Missing right-leg bit must fail cleanly.
        std::vector<MWRender::LimbSeveringGeometry::Cut> nonLegCuts{
            makeLegCut(4u, -10.f, 20.f),
            makeLegCut(8u, 10.f, 20.f),
        };
        EXPECT_FALSE(MWRender::LimbSeveringGeometry::placeCuts(nonLegCuts, 3u, 1u, 1.f, 0.f, 1.f, false));

        // Zero length must be rejected before dividing distance / length.
        std::vector<MWRender::LimbSeveringGeometry::Cut> zeroLength{
            makeLegCut(2u, 6.f, 20.f),
            makeLegCut(1u, -6.f, 0.f),
        };
        EXPECT_FALSE(MWRender::LimbSeveringGeometry::placeCuts(zeroLength, 3u, 1u, 1.f, 0.f, 1.f, false));

        // Out-of-order legs with valid lengths must succeed and produce finite unit normals.
        std::vector<MWRender::LimbSeveringGeometry::Cut> reversed{
            makeLegCut(2u, 6.f, 20.f),
            makeLegCut(1u, -6.f, 20.f),
        };
        EXPECT_TRUE(MWRender::LimbSeveringGeometry::placeCuts(reversed, 3u, 7u, 1.f, 0.f, 1.f, false));
        for (const auto& cut : reversed)
        {
            EXPECT_TRUE(std::isfinite(cut.distance));
            EXPECT_NEAR(cut.normal.length(), 1.f, 1e-3f);
        }
    }

    TEST(CutContourLimits, CloseOpenCutChainsCapsOpenEndsAndCountSeamTearEdgesIgnoresNonFinite)
    {
        // More than maxOpenEnds (128) disconnected open segments must be rejected cleanly.
        std::vector<MWRender::CutSegment> manyChains;
        manyChains.reserve(100);
        for (int i = 0; i < 100; ++i)
        {
            const float x = float(i) * 2.f;
            manyChains.emplace_back(osg::Vec3f(x, 0.f, 0.f), osg::Vec3f(x, 1.f, 0.f));
        }
        EXPECT_FALSE(MWRender::closeOpenCutChains(manyChains, 10.f));

        // Non-finite vertices in countSeamTearEdges must be skipped safely without UB.
        osg::ref_ptr<osg::Vec3Array> positions = new osg::Vec3Array;
        positions->push_back(osg::Vec3f(std::numeric_limits<float>::quiet_NaN(), 0.f, 0.f));
        positions->push_back(osg::Vec3f(1.f, 0.f, 0.f));
        positions->push_back(osg::Vec3f(0.f, 1.f, 0.f));
        const std::vector<std::array<unsigned, 3>> triangles{ { 0, 1, 2 } };
        const std::vector<int> actions{ -1 };
        EXPECT_EQ(MWRender::countSeamTearEdges(*positions, triangles, actions, osg::Vec3f(), osg::Vec3f(0, 0, 1)), 0u);
    }

    TEST(CreatureCutsBounds, HitPartGuardsEmptyZonesAndOutOfBoundsWeldedParent)
    {
        MWPhysics::CreatureRig rig;
        MWPhysics::CreatureRigPart pelvis;
        pelvis.mBone = "Bip01 Pelvis";
        MWPhysics::CreatureRigPart head;
        head.mBone = "Bip01 Head";
        MWPhysics::CreatureRigPart tail;
        tail.mBone = "Bip01 Tail";
        tail.mIsTail = true;
        rig.mParts = { pelvis, head, tail };
        rig.mWeldedBones = {
            { "Jaw", 1, {} },
            { "BadNegative", -1, {} },
            { "BadOob", 99, {} },
            { "WeldedTail", 2, {} },
        };

        // Empty mZones (e.g. mMask == 0): must never read out of bounds.
        MWPhysics::CreatureCuts emptyCuts;
        EXPECT_EQ(emptyCuts.hitPart(rig, "Bip01 Pelvis"), -1);
        EXPECT_EQ(emptyCuts.hitPart(rig, "Bip01 Tail"), -1);
        EXPECT_EQ(emptyCuts.hitPart(rig, "Jaw"), -1);
        EXPECT_EQ(emptyCuts.hitPart(rig, "BadNegative"), -1);
        EXPECT_EQ(emptyCuts.hitPart(rig, "BadOob"), -1);

        // Short mZones (smaller than rig.mParts) + valid and out-of-range zone bits.
        MWPhysics::CreatureCuts partialCuts;
        partialCuts.mMask = 16u;
        partialCuts.mZones = { 1u << 10, 16u }; // index 0 has invalid bit >= 6, index 1 is Head, index 2 OOB
        EXPECT_EQ(partialCuts.hitPart(rig, "Bip01 Pelvis"), -1);
        EXPECT_EQ(partialCuts.hitPart(rig, "Bip01 Head"), ESM::PRT_Head);
        EXPECT_EQ(partialCuts.hitPart(rig, "Jaw"), ESM::PRT_Head);
        EXPECT_EQ(partialCuts.hitPart(rig, "Bip01 Tail"), -1);
        EXPECT_EQ(partialCuts.hitPart(rig, "WeldedTail"), -1);
        EXPECT_EQ(partialCuts.hitPart(rig, "BadNegative"), -1);
        EXPECT_EQ(partialCuts.hitPart(rig, "BadOob"), -1);

        // Full mZones with tail (zone == 0, mIsTail == true).
        MWPhysics::CreatureCuts fullCuts;
        fullCuts.mMask = 16u;
        fullCuts.mZones = { 32u, 16u, 0u };
        EXPECT_EQ(fullCuts.hitPart(rig, "Bip01 Pelvis"), ESM::PRT_Cuirass);
        EXPECT_EQ(fullCuts.hitPart(rig, "Bip01 Head"), ESM::PRT_Head);
        EXPECT_EQ(fullCuts.hitPart(rig, "Jaw"), ESM::PRT_Head);
        EXPECT_EQ(fullCuts.hitPart(rig, "Bip01 Tail"), ESM::PRT_Tail);
        EXPECT_EQ(fullCuts.hitPart(rig, "WeldedTail"), ESM::PRT_Tail);
        EXPECT_EQ(fullCuts.hitPart(rig, "BadOob"), -1);

        // CreatureCuts::contact must safely guard empty/short mZones without OOB reads.
        osg::ref_ptr<osg::Group> parentNode = new osg::Group;
        MWRender::Animation anim(MWWorld::Ptr(), parentNode, nullptr);
        EXPECT_EQ(emptyCuts.contact(rig, anim, osg::Vec3f(), ESM::PRT_Tail), 0u);
        EXPECT_EQ(emptyCuts.contact(rig, anim, osg::Vec3f(), -1), 0u);
        EXPECT_EQ(partialCuts.contact(rig, anim, osg::Vec3f(), ESM::PRT_Head), 16u);
        EXPECT_EQ(partialCuts.contact(rig, anim, osg::Vec3f(), -1), 0u);
    }

    TEST_F(LimbGeometry, QuerySampleDoesNotPoisonSleepingRagdollPoseCache)
    {
        struct CaptureDraw final : osgUtil::CullVisitor
        {
            osg::ref_ptr<osg::Geometry> mDraw;
            using osgUtil::CullVisitor::apply;
            void apply(osg::Geometry& geometry) override { mDraw = &geometry; }
        };

        const auto identity = osg::Matrixf::identity();
        const auto liveBones = [&](std::string_view) { return std::optional<osg::Matrixf>(identity); };
        const auto waist = descriptor(32, "waist", "Pelvis", "Spine", {}, identity);
        const auto torso = [](std::string_view) { return LimbSeveringGeometry::Waist; };
        const auto upper = [](std::string_view name) { return name == "Spine" ? 1u : 0u; };

        osg::ref_ptr<SceneUtil::Skeleton> skeleton = new SceneUtil::Skeleton;
        auto mesh = skinPatch(*skeleton, box(0, -2, 6), "Spine", 0.f, 1.f);
        auto* skin = static_cast<SceneUtil::RigGeometry*>(mesh.sourceDrawable.get());
        skin->setBoneInfo({ { "Pelvis", {}, identity }, { "Spine", {}, identity } });

        LimbSeveringGeometry cut;
        ASSERT_TRUE(cut.build({ mesh }, { waist }, liveBones, liveBones, upper, torso, distal, material, material, 1.f,
            "Pelvis", LimbSeveringGeometry::Waist))
            << cut.failure;
        cut.prepareDrawBuffers();

        ASSERT_EQ(cut.regions.size(), 2u);
        ASSERT_GT(cut.regions[1]->getNumChildren(), 0u);
        auto* surface = dynamic_cast<MWRender::CutSurface*>(cut.regions[1]->getChild(0));
        ASSERT_NE(surface, nullptr);

        // Frame 10: initial live cull populates cachedMatrices and sampled[1] with live pose.
        osg::ref_ptr<CaptureDraw> cull10 = new CaptureDraw;
        cull10->setTraversalNumber(10);
        surface->accept(*cull10);
        ASSERT_TRUE(cull10->mDraw.valid());

        // Interleave sQuery via getCreatureCollisionVertices with a far-shifted assembly pose.
        MWPhysics::CreatureRig rig;
        for (const auto& name : { "Pelvis", "Spine" })
        {
            auto& part = rig.mParts.emplace_back();
            part.mBone = name;
            part.mParent = rig.mParts.size() == 1 ? -1 : 0;
        }
        rig.mBind["pelvis"].mOwner = 0;
        rig.mBind["spine"].mOwner = 1;

        // Invalid roots must fail safely without out-of-bounds access.
        EXPECT_TRUE(cut.getCreatureCollisionVertices(rig, { 0, 99 }, {}).empty());
        EXPECT_TRUE(cut.getCreatureCollisionVertices(rig, { -1, 1 }, {}).empty());

        std::map<std::string, osg::Matrixf, std::less<>> shiftedAssembly;
        shiftedAssembly["Pelvis"] = identity;
        shiftedAssembly["Spine"] = osg::Matrixf::translate(100.f, 200.f, 300.f);
        const auto queryVerts = cut.getCreatureCollisionVertices(rig, { 0, 1 }, shiftedAssembly);
        ASSERT_EQ(queryVerts.size(), 2u);

        // Frame 11 (sleeping ragdoll: live bones unchanged):
        // First cull hits isPoseUnchanged(1, 11) -> updates traversal[1] = 11.
        osg::ref_ptr<CaptureDraw> cull11 = new CaptureDraw;
        cull11->setTraversalNumber(11);
        surface->accept(*cull11);
        ASSERT_TRUE(cull11->mDraw.valid());

        // Force a fresh pose evaluation on frame 11 (e.g. cap or newly attached decal sharing Source).
        ASSERT_GT(cut.cuts[0].caps[1]->getNumChildren(), 0u);
        auto* capSurface = dynamic_cast<MWRender::CutSurface*>(cut.cuts[0].caps[1]->getChild(0));
        ASSERT_NE(capSurface, nullptr);
        capSurface->prepare();
        capSurface->invalidatePose();
        osg::ref_ptr<CaptureDraw> cullCap11 = new CaptureDraw;
        cullCap11->setTraversalNumber(11);
        capSurface->accept(*cullCap11);
        ASSERT_TRUE(cullCap11->mDraw.valid());
        const auto* capPts = dynamic_cast<const osg::Vec3Array*>(cullCap11->mDraw->getVertexArray());
        ASSERT_NE(capPts, nullptr);
        ASSERT_FALSE(capPts->empty());
        for (const auto& p : *capPts)
        {
            EXPECT_LT(std::abs(p.x()), 5.f);
            EXPECT_LT(std::abs(p.y()), 5.f);
            EXPECT_LT(std::abs(p.z()), 10.f);
        }
    }

    TEST(ClippedRenderPrewarmTest, CutSurfaceAndCutRimAttachClippedDrawCallbacksAndComplete)
    {
        [[maybe_unused]] TestingOpenMW::ScopedGLContext glContext;

        struct RestoreDecalsSetting
        {
            bool prev;
            explicit RestoreDecalsSetting(bool value)
                : prev(Settings::game().mNpcBloodDecals.get())
            {
                Settings::game().mNpcBloodDecals.set(value);
            }
            ~RestoreDecalsSetting() { Settings::game().mNpcBloodDecals.set(prev); }
        };

        class TestCutSurface final : public MWRender::CutSurface
        {
        public:
            TestCutSurface()
            {
                osg::ref_ptr<osg::Vec3Array> points = new osg::Vec3Array;
                points->push_back(osg::Vec3f(-1.f, -.02f, 0.f));
                points->push_back(osg::Vec3f(-1.f, .02f, 0.f));
                points->push_back(osg::Vec3f(-1.f, 0.f, -2.f));
                setVertexArray(points);
                addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
                setCullingActive(false);
            }

        protected:
            bool pose(osg::Geometry*, unsigned) const override { return true; }
        };

        struct CaptureDraws final : osgUtil::CullVisitor
        {
            std::vector<osg::ref_ptr<osg::Geometry>> mDraws;
            using osgUtil::CullVisitor::apply;
            void apply(osg::Node& node) override { traverse(node); }
            void apply(osg::Group& group) override { traverse(group); }
            void apply(osg::Geometry& geometry) override { mDraws.emplace_back(&geometry); }
        };

        struct NoOpDrawable final : osg::Drawable
        {
            osg::BoundingBox mBox;
            mutable unsigned mDraws = 0;
            mutable double mMinDrawnEyeZ = std::numeric_limits<double>::infinity();

            explicit NoOpDrawable(const osg::BoundingBox& box)
                : mBox(box)
            {
                setInitialBound(box);
            }
            NoOpDrawable(const NoOpDrawable& other, const osg::CopyOp& op = osg::CopyOp::SHALLOW_COPY)
                : osg::Drawable(other, op)
                , mBox(other.mBox)
            {
            }
            osg::Object* cloneType() const override { return new NoOpDrawable(osg::BoundingBox()); }
            osg::Object* clone(const osg::CopyOp& op) const override { return new NoOpDrawable(*this, op); }
            osg::BoundingBox computeBoundingBox() const override { return mBox; }
            void drawImplementation(osg::RenderInfo& info) const override
            {
                ++mDraws;
                const osg::Matrix mv = info.getState()->getModelViewMatrix();
                for (unsigned i = 0; i < 8; ++i)
                    mMinDrawnEyeZ = std::min(mMinDrawnEyeZ, double((mBox.corner(i) * mv).z()));
            }
        };

        const auto runClippedDraw = [](const osg::Geometry& geom, osg::RenderInfo& renderInfo) {
            const auto* cb = geom.getDrawCallback();
            ASSERT_NE(cb, nullptr);
            NoOpDrawable proxy(geom.getBoundingBox());
            cb->drawImplementation(renderInfo, &proxy);
            EXPECT_EQ(proxy.mDraws, 1u);
            EXPECT_GE(proxy.mMinDrawnEyeZ, 0.99);
            // Once drawn, subsequent calls must be no-ops.
            cb->drawImplementation(renderInfo, &proxy);
            EXPECT_EQ(proxy.mDraws, 1u);
        };

        // Case 1: mNpcBloodDecals enabled — plain geometry, CutSurface, and CutRim all attach
        // clipping callbacks to their actual culled drawables and complete in 1 frame.
        {
            RestoreDecalsSetting enableDecals(true);

            osg::ref_ptr<osg::Group> parent = new osg::Group;
            osg::ref_ptr<osg::Group> preview = new osg::Group;
            osg::ref_ptr<osg::Geometry> plain = box(0.f);
            osg::ref_ptr<TestCutSurface> surface = new TestCutSurface;

            const std::array<osg::Vec3f, 3> contour{ { { -1.f, -.02f, 0.f }, { -1.f, .02f, 0.f }, { 1.f, 0.f, 0.f } } };
            osg::ref_ptr<MWRender::CutRim> rim = new MWRender::CutRim;
            rim->add(*surface, {}, contour, {}, osg::Vec3f(1.f, 0.f, 0.f), osg::Vec3f(0.f, 1.f, 0.f), 1.f, 0.f);
            ASSERT_GT(rim->getVertexArray()->getNumElements(), 0u);
            rim->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, rim->getVertexArray()->getNumElements()));
            rim->prepare();

            preview->addChild(plain);
            preview->addChild(surface);
            preview->addChild(rim);

            auto prewarm = MWRender::ClippedRenderPrewarm::attach(preview, parent.get());
            ASSERT_NE(prewarm, nullptr);
            EXPECT_EQ(parent->getNumChildren(), 1u);
            EXPECT_EQ(prewarm->drawableCount(), 3u);
            EXPECT_FALSE(prewarm->drawn());

            // Every triple-buffered draw slot on both CutSurface and CutRim must carry the clipping callback.
            unsigned surfaceSlots = 0;
            EXPECT_TRUE(surface->applyToDrawBuffers([&](osg::Geometry& buf) {
                ++surfaceSlots;
                EXPECT_NE(buf.getDrawCallback(), nullptr);
                EXPECT_FALSE(buf.getUseDisplayList());
                EXPECT_FALSE(buf.isCullingActive());
            }));
            EXPECT_EQ(surfaceSlots, 3u);

            unsigned rimSlots = 0;
            EXPECT_TRUE(rim->applyToDrawBuffers([&](osg::Geometry& buf) {
                ++rimSlots;
                EXPECT_NE(buf.getDrawCallback(), nullptr);
                EXPECT_FALSE(buf.getUseDisplayList());
                EXPECT_FALSE(buf.isCullingActive());
            }));
            EXPECT_EQ(rimSlots, 3u);

            // Cull the attached prewarm root and verify no unclipped drawables are emitted.
            osg::ref_ptr<CaptureDraws> cull = new CaptureDraws;
            cull->setTraversalMask(~0u);
            cull->setTraversalNumber(1);
            parent->accept(*cull);
            ASSERT_EQ(cull->mDraws.size(), 3u);

            osg::ref_ptr<osg::State> state = new osg::State;
            state->setUseModelViewAndProjectionUniforms(true);
            state->applyProjectionMatrix(new osg::RefMatrix(osg::Matrix::perspective(60.0, 1.0, 1.0, 1000.0)));
            const osg::Matrix initialMv = osg::Matrix::translate(0.0, 0.0, -50.0);
            state->applyModelViewMatrix(initialMv);
            osg::RenderInfo renderInfo(state.get(), nullptr);

            for (const auto& geom : cull->mDraws)
            {
                EXPECT_NE(geom.get(), surface.get());
                EXPECT_NE(geom.get(), rim.get());
                runClippedDraw(*geom, renderInfo);
                EXPECT_EQ(state->getModelViewMatrix(), initialMv);
            }

            EXPECT_TRUE(prewarm->drawn());

            // detach() cleanly removes the prewarm group from parent and is idempotent.
            prewarm->detach();
            EXPECT_EQ(parent->getNumChildren(), 0u);
            prewarm->detach();
            EXPECT_EQ(parent->getNumChildren(), 0u);
        }

        // Case 2: mNpcBloodDecals disabled — CutRim buffers still receive clipping callbacks
        // (never unclipped if toggled on), and CutRim does not block completion.
        {
            RestoreDecalsSetting disableDecals(false);

            osg::ref_ptr<osg::Group> parent = new osg::Group;
            osg::ref_ptr<osg::Group> preview = new osg::Group;
            osg::ref_ptr<TestCutSurface> surface = new TestCutSurface;
            const std::array<osg::Vec3f, 3> contour{ { { -1.f, -.02f, 0.f }, { -1.f, .02f, 0.f }, { 1.f, 0.f, 0.f } } };
            osg::ref_ptr<MWRender::CutRim> rim = new MWRender::CutRim;
            rim->add(*surface, {}, contour, {}, osg::Vec3f(1.f, 0.f, 0.f), osg::Vec3f(0.f, 1.f, 0.f), 1.f, 0.f);
            rim->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, rim->getVertexArray()->getNumElements()));
            rim->prepare();

            preview->addChild(surface);
            preview->addChild(rim);

            auto prewarm = MWRender::ClippedRenderPrewarm::attach(preview, parent.get());
            ASSERT_NE(prewarm, nullptr);
            EXPECT_EQ(prewarm->drawableCount(), 1u);

            EXPECT_TRUE(rim->applyToDrawBuffers([&](osg::Geometry& buf) {
                EXPECT_NE(buf.getDrawCallback(), nullptr);
            }));

            osg::ref_ptr<CaptureDraws> cull = new CaptureDraws;
            cull->setTraversalMask(~0u);
            cull->setTraversalNumber(1);
            parent->accept(*cull);
            ASSERT_EQ(cull->mDraws.size(), 1u);

            osg::ref_ptr<osg::State> state = new osg::State;
            state->setUseModelViewAndProjectionUniforms(true);
            state->applyProjectionMatrix(new osg::RefMatrix(osg::Matrix::perspective(60.0, 1.0, 1.0, 1000.0)));
            state->applyModelViewMatrix(osg::Matrix::translate(0.0, 0.0, -50.0));
            osg::RenderInfo renderInfo(state.get(), nullptr);

            runClippedDraw(*cull->mDraws[0], renderInfo);
            EXPECT_TRUE(prewarm->drawn());
            EXPECT_TRUE(prewarm->update());
            EXPECT_FALSE(prewarm->timedOut());
            EXPECT_EQ(parent->getNumChildren(), 0u);
        }
    }

    TEST(CutRimStateAndFrameReuseTest, PrepareDrawBuffersRefreshesCutRimStateSets)
    {
        osg::ref_ptr<osg::Geometry> skin = box(0.f, -0.2f, 0.2f);
        const std::array<osg::Vec3f, 3> contour{ { { -2.f, -2.f, 0.f }, { 2.f, -2.f, 0.f }, { 2.f, 2.f, 0.f } } };

        const auto makeRim = [&](osg::StateSet* initialState) {
            osg::ref_ptr<MWRender::CutRim> rim = new MWRender::CutRim;
            rim->add(*skin, {}, contour, {}, osg::Vec3f(1.f, 0.f, 0.f), osg::Vec3f(0.f, 1.f, 0.f), 3.f, 0.f);
            rim->setStateSet(initialState);
            rim->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, rim->getVertexArray()->getNumElements()));
            rim->prepare();
            return rim;
        };

        osg::ref_ptr<osg::StateSet> initialState = new osg::StateSet;
        osg::ref_ptr<osg::StateSet> recreatedState = new osg::StateSet;

        // DecapitationGeometry: CutRim children attached to lower and upper must update all 3 draw buffers.
        {
            DecapitationGeometry decap;
            auto lowerRim = makeRim(initialState);
            auto upperRim = makeRim(initialState);
            ASSERT_GT(lowerRim->getVertexArray()->getNumElements(), 0u);
            decap.lower->addChild(lowerRim);
            decap.upper->addChild(upperRim);

            lowerRim->setStateSet(recreatedState);
            upperRim->setStateSet(recreatedState);
            decap.prepareDrawBuffers();

            for (const auto& rim : { lowerRim, upperRim })
            {
                unsigned slots = 0;
                EXPECT_TRUE(rim->applyToDrawBuffers([&](osg::Geometry& buf) {
                    ++slots;
                    EXPECT_EQ(buf.getStateSet(), recreatedState.get());
                }));
                EXPECT_EQ(slots, 3u);
            }
        }

        // LimbSeveringGeometry: CutRim children attached to regions[i] must update all 3 draw buffers.
        {
            LimbSeveringGeometry limb;
            osg::ref_ptr<osg::Group> region = new osg::Group;
            auto regionRim = makeRim(initialState);
            ASSERT_GT(regionRim->getVertexArray()->getNumElements(), 0u);
            region->addChild(regionRim);
            limb.regions.push_back(region);

            regionRim->setStateSet(recreatedState);
            limb.prepareDrawBuffers();

            unsigned slots = 0;
            EXPECT_TRUE(regionRim->applyToDrawBuffers([&](osg::Geometry& buf) {
                ++slots;
                EXPECT_EQ(buf.getStateSet(), recreatedState.get());
            }));
            EXPECT_EQ(slots, 3u);
        }
    }

    TEST(CutRimStateAndFrameReuseTest, SameFrameStampReusesSlotAndUnchangedPeekDoesNotMutateSkin)
    {
        struct RestoreDecalsSetting
        {
            bool prev;
            explicit RestoreDecalsSetting(bool value)
                : prev(Settings::game().mNpcBloodDecals.get())
            {
                Settings::game().mNpcBloodDecals.set(value);
            }
            ~RestoreDecalsSetting() { Settings::game().mNpcBloodDecals.set(prev); }
        };

        class CountingCutSurface final : public MWRender::CutSurface
        {
        public:
            mutable unsigned mPoseCalls = 0;
            bool mPoseUnchanged = false;

            CountingCutSurface()
            {
                osg::ref_ptr<osg::Vec3Array> points = new osg::Vec3Array;
                points->push_back(osg::Vec3f(-1.f, -.02f, 0.f));
                points->push_back(osg::Vec3f(-1.f, .02f, 0.f));
                points->push_back(osg::Vec3f(-1.f, 0.f, -2.f));
                setVertexArray(points);
                addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
                setCullingActive(false);
                prepare();
            }

        protected:
            bool pose(osg::Geometry*, unsigned) const override
            {
                ++mPoseCalls;
                return true;
            }
            bool isPoseUnchanged(unsigned) const override { return mPoseUnchanged; }
        };

        struct CaptureDraws final : osgUtil::CullVisitor
        {
            std::vector<osg::ref_ptr<osg::Geometry>> mDraws;
            using osgUtil::CullVisitor::apply;
            void apply(osg::Node& node) override { traverse(node); }
            void apply(osg::Group& group) override { traverse(group); }
            void apply(osg::Geometry& geometry) override { mDraws.emplace_back(&geometry); }
        };

        RestoreDecalsSetting enableDecals(true);

        osg::ref_ptr<CountingCutSurface> surface = new CountingCutSurface;
        const std::array<osg::Vec3f, 3> contour{ { { -1.f, -.02f, 0.f }, { -1.f, .02f, 0.f }, { 1.f, 0.f, 0.f } } };
        osg::ref_ptr<MWRender::CutRim> rim = new MWRender::CutRim;
        rim->add(*surface, {}, contour, {}, osg::Vec3f(1.f, 0.f, 0.f), osg::Vec3f(0.f, 1.f, 0.f), 1.f, 0.f);
        ASSERT_GT(rim->getVertexArray()->getNumElements(), 0u);
        rim->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, rim->getVertexArray()->getNumElements()));
        rim->prepare();

        osg::ref_ptr<osg::Group> root = new osg::Group;
        root->addChild(surface);
        root->addChild(rim);

        const auto runCull = [&](unsigned frameNumber, unsigned traversalNumber) {
            osg::ref_ptr<CaptureDraws> cull = new CaptureDraws;
            osg::ref_ptr<osg::FrameStamp> stamp = new osg::FrameStamp;
            stamp->setFrameNumber(frameNumber);
            cull->setFrameStamp(stamp.get());
            cull->setTraversalMask(~0u);
            cull->setTraversalNumber(traversalNumber);
            root->accept(*cull);
            return cull->mDraws;
        };

        // Frame 1, pass 1: both surface and rim pose once.
        const auto draws1a = runCull(1, 100);
        ASSERT_EQ(draws1a.size(), 2u);
        EXPECT_EQ(surface->mPoseCalls, 1u);

        // Frame 1, pass 2 (different traversal number, same FrameStamp frame): both reuse the same slot.
        const auto draws1b = runCull(1, 101);
        ASSERT_EQ(draws1b.size(), 2u);
        EXPECT_EQ(surface->mPoseCalls, 1u);
        EXPECT_EQ(draws1b[0].get(), draws1a[0].get());
        EXPECT_EQ(draws1b[1].get(), draws1a[1].get());

        // Frame 2 with unchanged surface pose: rim peeks surface without rotating either draw buffer.
        surface->mPoseUnchanged = true;
        const auto draws2 = runCull(2, 102);
        ASSERT_EQ(draws2.size(), 2u);
        EXPECT_EQ(surface->mPoseCalls, 1u);
        EXPECT_EQ(draws2[0].get(), draws1a[0].get());
        EXPECT_EQ(draws2[1].get(), draws1a[1].get());
    }
}
