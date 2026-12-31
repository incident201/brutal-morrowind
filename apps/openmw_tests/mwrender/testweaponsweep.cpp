#include "apps/openmw/mwbase/environment.hpp"
#include "apps/openmw/mwclass/container.hpp"
#include "apps/openmw/mwmechanics/wristcontact.hpp"
#include "apps/openmw/mwrender/camera.hpp"
#include "apps/openmw/mwrender/swordsegmentintersector.hpp"
#include "apps/openmw/mwrender/weaponactoranimation.hpp"
#include "apps/openmw/mwrender/weaponsweep.hpp"
#include "apps/openmw/mwworld/esmstore.hpp"
#include "apps/openmw/mwworld/livecellref.hpp"
#include "apps/openmw/mwworld/worldimp.hpp"
#include "apps/openmw/mwworld/worldmodel.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <memory>
#include <thread>

#include <gtest/gtest.h>

#include <osg/Camera>
#include <osg/Geometry>
#include <osg/MatrixTransform>

#include <components/esm3/loadcont.hpp>
#include <components/esm3/loadweap.hpp>

namespace
{
    osg::ref_ptr<osg::MatrixTransform> makeSyntheticBladeNode(float baseY, float tipY, float halfWidth, int segments)
    {
        osg::ref_ptr<osg::MatrixTransform> root = new osg::MatrixTransform;
        osg::ref_ptr<osg::Geometry> geom = new osg::Geometry;
        osg::ref_ptr<osg::Vec3Array> verts = new osg::Vec3Array;
        osg::ref_ptr<osg::DrawElementsUInt> indices = new osg::DrawElementsUInt(GL_TRIANGLES);

        for (int i = 0; i <= segments; ++i)
        {
            const float t = static_cast<float>(i) / static_cast<float>(segments);
            const float y = baseY + (tipY - baseY) * t;
            verts->push_back(osg::Vec3f(-halfWidth, y, 0.f));
            verts->push_back(osg::Vec3f(halfWidth, y, 0.f));
            verts->push_back(osg::Vec3f(0.f, y, halfWidth * 0.5f));
        }
        for (int i = 0; i < segments; ++i)
        {
            const unsigned a = static_cast<unsigned>(i * 3);
            const unsigned b = static_cast<unsigned>((i + 1) * 3);
            indices->push_back(a + 0);
            indices->push_back(a + 1);
            indices->push_back(b + 0);

            indices->push_back(a + 1);
            indices->push_back(b + 1);
            indices->push_back(b + 0);

            indices->push_back(a + 0);
            indices->push_back(a + 2);
            indices->push_back(b + 2);
        }
        geom->setVertexArray(verts);
        geom->addPrimitiveSet(indices);
        root->addChild(geom);
        return root;
    }

    TEST(WeaponSweepTest, ClassifiesBladeShaftAndGripZones)
    {
        // Sword: grip at hilt, blade along most of the length.
        EXPECT_EQ(MWRender::classifyWeaponZone(osg::Vec3f(0, -10, 0), ESM::WeaponType::LongBladeOneHand, -12.f, 68.f),
            MWRender::WeaponZone::Grip);
        EXPECT_EQ(MWRender::classifyWeaponZone(osg::Vec3f(0, 40, 0), ESM::WeaponType::LongBladeOneHand, -12.f, 68.f),
            MWRender::WeaponZone::Blade);

        // Two-handed axe / warhammer: striking head near top, shaft in middle, grip at bottom.
        EXPECT_EQ(MWRender::classifyWeaponZone(osg::Vec3f(0, 5, 0), ESM::WeaponType::AxeTwoHand, 0.f, 100.f),
            MWRender::WeaponZone::Grip);
        EXPECT_EQ(MWRender::classifyWeaponZone(osg::Vec3f(0, 40, 0), ESM::WeaponType::AxeTwoHand, 0.f, 100.f),
            MWRender::WeaponZone::Shaft);
        EXPECT_EQ(MWRender::classifyWeaponZone(osg::Vec3f(0, 85, 0), ESM::WeaponType::AxeTwoHand, 0.f, 100.f),
            MWRender::WeaponZone::Blade);

        // Spear / halberd: point/head near tip.
        EXPECT_EQ(MWRender::classifyWeaponZone(osg::Vec3f(0, 50, 0), ESM::WeaponType::SpearTwoWide, 0.f, 120.f),
            MWRender::WeaponZone::Shaft);
        EXPECT_EQ(MWRender::classifyWeaponZone(osg::Vec3f(0, 105, 0), ESM::WeaponType::SpearTwoWide, 0.f, 120.f),
            MWRender::WeaponZone::Blade);

        // Staff: both ends strike, middle is shaft.
        EXPECT_EQ(MWRender::classifyWeaponZone(osg::Vec3f(0, 15, 0), ESM::WeaponType::BluntTwoWide, 0.f, 100.f),
            MWRender::WeaponZone::Blade);
        EXPECT_EQ(MWRender::classifyWeaponZone(osg::Vec3f(0, 48, 0), ESM::WeaponType::BluntTwoWide, 0.f, 100.f),
            MWRender::WeaponZone::Shaft);
        EXPECT_EQ(MWRender::classifyWeaponZone(osg::Vec3f(0, 85, 0), ESM::WeaponType::BluntTwoWide, 0.f, 100.f),
            MWRender::WeaponZone::Blade);
    }

    TEST(WeaponSweepTest, ExtractsAndDownsamplesMeshPreservingExtrema)
    {
        auto node = makeSyntheticBladeNode(-8.f, 72.f, 4.f, 40);
        const auto mesh = MWRender::extractWeaponMesh(node.get(), true);
        EXPECT_FALSE(mesh.empty());
        EXPECT_LE(mesh.edges.size(), 64u);
        EXPECT_NEAR(mesh.base, -8.f, 1e-3f);
        EXPECT_NEAR(mesh.tip, 72.f, 1e-3f);
        EXPECT_FALSE(mesh.recoilHull.empty());

        float minY = 1e9f, maxY = -1e9f, minX = 1e9f, maxX = -1e9f;
        for (const auto& v : mesh.vertices)
        {
            minY = std::min(minY, v.y());
            maxY = std::max(maxY, v.y());
            minX = std::min(minX, v.x());
            maxX = std::max(maxX, v.x());
        }
        EXPECT_NEAR(minY, -8.f, 1e-3f);
        EXPECT_NEAR(maxY, 72.f, 1e-3f);
        EXPECT_NEAR(minX, -4.f, 1e-3f);
        EXPECT_NEAR(maxX, 4.f, 1e-3f);
    }

    TEST(WeaponSweepTest, BuildsUnarmedHandGeometry)
    {
        const auto hand = MWRender::buildUnarmedHandGeometry(6.f);
        EXPECT_FALSE(hand.empty());
        EXPECT_EQ(hand.vertices.size(), 6u);
        EXPECT_EQ(hand.edges.size(), 12u);
        EXPECT_GT(hand.tip, hand.base);
    }

    TEST(WeaponSweepTest, ProjectsFirstPersonXYAndPreservesDepth)
    {
        const osg::Matrixf camWorld = osg::Matrixf::translate(10.f, 20.f, 100.f);
        const osg::Matrixf pose = osg::Matrixf::translate(14.f, 22.f, 50.f);
        const osg::Matrixf same = MWRender::projectFirstPersonMatrix(pose, camWorld, 1.f);
        EXPECT_NEAR((same.getTrans() - pose.getTrans()).length(), 0.f, 1e-4f);

        const osg::Matrixf scaled = MWRender::projectFirstPersonMatrix(pose, camWorld, 1.5f);
        const osg::Vec3f local = scaled.getTrans() - camWorld.getTrans();
        EXPECT_NEAR(local.x(), 6.f, 1e-3f);
        EXPECT_NEAR(local.y(), 3.f, 1e-3f);
        EXPECT_NEAR(local.z(), -50.f, 1e-3f);
    }

    TEST(WeaponSweepTest, BuildsSubSteppedSegmentsAndRejectsTeleport)
    {
        osg::ref_ptr<osg::MatrixTransform> actorRoot = new osg::MatrixTransform;
        auto weapon = makeSyntheticBladeNode(0.f, 50.f, 2.f, 2);
        actorRoot->addChild(weapon);

        MWRender::WeaponPoseHistory history;
        std::vector<MWRender::WeaponSweepSegment> segs;
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> rays;
        std::vector<unsigned> buckets;
        std::vector<osg::Matrixf> stepMatrices;
        osg::Matrixf raw, curr, prev, cam;
        float fov = 1.f, nearClip = 1.f;
        unsigned subSteps = 0;

        // Frame 1: no prior history -> emits static edges in bucket 0.
        weapon->setMatrix(osg::Matrixf::rotate(0.f, osg::Z_AXIS));
        const bool had1 = MWRender::sampleAndBuildWeaponSegments(history, weapon.get(), actorRoot.get(),
            osg::Vec3f(0, 0, 0), osg::Vec3f(1, 1, 1), osg::Vec3f(0, 0, 0), osg::Quat(), nullptr, false, 60.f, false,
            ESM::WeaponType::LongBladeOneHand, 0.016f, 0.10f, segs, rays, buckets, &stepMatrices, raw, curr, prev, cam,
            fov, nearClip, subSteps);
        EXPECT_FALSE(had1);
        EXPECT_EQ(subSteps, 1u);
        EXPECT_FALSE(segs.empty());

        // Frame 2: 30-degree swing -> 6 substeps (>= 6 buckets) with motion segments.
        weapon->setMatrix(osg::Matrixf::rotate(osg::DegreesToRadians(30.f), osg::Z_AXIS));
        const bool had2 = MWRender::sampleAndBuildWeaponSegments(history, weapon.get(), actorRoot.get(),
            osg::Vec3f(0, 0, 0), osg::Vec3f(1, 1, 1), osg::Vec3f(0, 0, 0), osg::Quat(), nullptr, false, 60.f, false,
            ESM::WeaponType::LongBladeOneHand, 0.016f, 0.116f, segs, rays, buckets, &stepMatrices, raw, curr, prev, cam,
            fov, nearClip, subSteps);
        EXPECT_TRUE(had2);
        EXPECT_GE(subSteps, 6u);
        const bool anyMotion = std::any_of(segs.begin(), segs.end(), [](const auto& s) { return s.motion; });
        EXPECT_TRUE(anyMotion);

        // Frame 3: teleport (> 128 units) -> rejects continuous sweep across the gap.
        const bool had3 = MWRender::sampleAndBuildWeaponSegments(history, weapon.get(), actorRoot.get(),
            osg::Vec3f(500, 0, 0), osg::Vec3f(1, 1, 1), osg::Vec3f(500, 0, 0), osg::Quat(), nullptr, false, 60.f,
            false, ESM::WeaponType::LongBladeOneHand, 0.016f, 0.132f, segs, rays, buckets, &stepMatrices, raw, curr,
            prev, cam, fov, nearClip, subSteps);
        EXPECT_FALSE(had3);
        EXPECT_EQ(subSteps, 1u);
    }

    TEST(WeaponSweepTest, CombatOnlyExtensionPreservesExactWallMeshSegments)
    {
        osg::ref_ptr<osg::MatrixTransform> actorRoot = new osg::MatrixTransform;
        auto weapon = makeSyntheticBladeNode(0.f, 40.f, 2.f, 2);
        actorRoot->addChild(weapon);

        MWRender::WeaponPoseHistory history;
        std::vector<MWRender::WeaponSweepSegment> segs;
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> rays;
        std::vector<unsigned> buckets;
        osg::Matrixf raw, curr, prev, cam;
        float fov = 1.f, nearClip = 1.f;
        unsigned subSteps = 0;

        MWRender::WeaponColliderAdjust adj;
        adj.tipExtension = 12.f;
        adj.halfWidth = 4.f;

        MWRender::sampleAndBuildWeaponSegments(history, weapon.get(), actorRoot.get(), osg::Vec3f(0, 0, 0),
            osg::Vec3f(1, 1, 1), osg::Vec3f(0, 0, 0), osg::Quat(), nullptr, false, 60.f, false,
            ESM::WeaponType::ShortBladeOneHand, 0.016f, 0.10f, segs, rays, buckets, nullptr, raw, curr, prev, cam,
            fov, nearClip, subSteps, adj);

        float maxWallY = -1e9f, maxCombatY = -1e9f;
        for (const auto& s : segs)
        {
            const float y = std::max(s.from.y(), s.to.y());
            if (s.combatOnly)
                maxCombatY = std::max(maxCombatY, y);
            else
                maxWallY = std::max(maxWallY, y);
        }
        EXPECT_NEAR(maxWallY, 40.f, 1e-3f);
        EXPECT_NEAR(maxCombatY, 52.f, 1e-3f);
    }

    TEST(WeaponSweepTest, StaffDoubleEndedCombatExtensionPreservesWallMesh)
    {
        osg::ref_ptr<osg::MatrixTransform> actorRoot = new osg::MatrixTransform;
        auto staff = makeSyntheticBladeNode(-53.f, 53.f, 1.5f, 4);
        actorRoot->addChild(staff);

        MWRender::WeaponPoseHistory history;
        std::vector<MWRender::WeaponSweepSegment> segs;
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> rays;
        std::vector<unsigned> buckets;
        osg::Matrixf raw, curr, prev, cam;
        float fov = 1.f, nearClip = 1.f;
        unsigned subSteps = 0;

        MWRender::WeaponMeshGeometry staffMesh;
        staffMesh.base = -53.f;
        staffMesh.tip = 53.f;
        const auto adj = MWRender::computeWeaponColliderAdjust(
            true, false, ESM::WeaponType::BluntTwoWide, staffMesh, osg::Vec3f(0, 1, 0));
        EXPECT_GT(adj.tipExtension, 12.f);
        EXPECT_GT(adj.baseExtension, 20.f);

        MWRender::sampleAndBuildWeaponSegments(history, staff.get(), actorRoot.get(), osg::Vec3f(0, 0, 0),
            osg::Vec3f(1, 1, 1), osg::Vec3f(0, 0, 0), osg::Quat(), nullptr, false, 60.f, false,
            ESM::WeaponType::BluntTwoWide, 0.016f, 0.10f, segs, rays, buckets, nullptr, raw, curr, prev, cam,
            fov, nearClip, subSteps, adj);

        float minWallY = 1e9f, maxWallY = -1e9f;
        float minCombatY = 1e9f, maxCombatY = -1e9f;
        for (const auto& s : segs)
        {
            const float lo = std::min(s.from.y(), s.to.y());
            const float hi = std::max(s.from.y(), s.to.y());
            if (s.combatOnly)
            {
                minCombatY = std::min(minCombatY, lo);
                maxCombatY = std::max(maxCombatY, hi);
            }
            else
            {
                minWallY = std::min(minWallY, lo);
                maxWallY = std::max(maxWallY, hi);
            }
        }
        EXPECT_NEAR(minWallY, -53.f, 1e-3f);
        EXPECT_NEAR(maxWallY, 53.f, 1e-3f);
        EXPECT_NEAR(minCombatY, -53.f - adj.baseExtension, 1e-3f);
        EXPECT_NEAR(maxCombatY, 53.f + adj.tipExtension + adj.forwardBias, 1e-3f);
    }

    TEST(WeaponSweepTest, FirstPersonReachKeepsExactShaftThroughoutThrust)
    {
        osg::ref_ptr<osg::Camera> view = new osg::Camera;
        MWRender::Camera camera(view.get());
        osg::ref_ptr<osg::MatrixTransform> root = new osg::MatrixTransform;
        auto spear = makeSyntheticBladeNode(0.f, 100.f, 1.f, 10);
        root->addChild(spear);

        MWRender::WeaponPoseHistory history;
        MWRender::WeaponColliderAdjust adj;
        adj.combatDepthScale = 1.34f;
        std::vector<MWRender::WeaponSweepSegment> segments;
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> rays;
        std::vector<unsigned> buckets;
        osg::Matrixf raw, curr, prev, cam;
        float fov = 1.f, nearClip = 1.f;
        unsigned steps = 0;
        const auto sample = [&](float time) {
            return MWRender::sampleAndBuildWeaponSegments(history, spear.get(), root.get(), {}, { 1.f, 1.f, 1.f },
                {}, {}, &camera, true, 60.f, false, ESM::WeaponType::SpearTwoWide, .016f, time, segments, rays,
                buckets, nullptr, raw, curr, prev, cam, fov, nearClip, steps, adj);
        };
        EXPECT_FALSE(sample(.1f));
        EXPECT_TRUE(std::any_of(segments.begin(), segments.end(), [](const auto& s) {
            return !s.combatOnly && s.zone == MWRender::WeaponZone::Shaft;
        }));
        spear->setMatrix(osg::Matrix::translate(0.f, 5.f, 0.f));
        ASSERT_TRUE(sample(.116f));
        bool shaftMoved = false;
        bool reachShaftMoved = false;
        float extendedTip = 0.f;
        for (const auto& s : segments)
        {
            if (s.combatOnly)
            {
                EXPECT_NE(s.zone, MWRender::WeaponZone::Grip);
                if (s.motion && s.zone == MWRender::WeaponZone::Shaft)
                {
                    reachShaftMoved = true;
                    EXPECT_NEAR(s.to.y() - s.from.y(), 5.f * adj.combatDepthScale, 1e-3f);
                }
                extendedTip = std::max(extendedTip, std::max(s.from.y(), s.to.y()));
            }
            else if (s.motion && s.zone == MWRender::WeaponZone::Shaft)
            {
                shaftMoved = true;
                EXPECT_NEAR(s.to.y() - s.from.y(), 5.f, 1e-3f);
            }
        }
        EXPECT_TRUE(shaftMoved);
        EXPECT_TRUE(reachShaftMoved);
        EXPECT_NEAR(extendedTip, 105.f * adj.combatDepthScale, 1e-3f);
    }

    TEST(WeaponSweepTest, NpcColliderAdjustStaysProportionalWithoutHugeInvisibleStick)
    {
        MWRender::WeaponMeshGeometry dagger;
        dagger.base = -4.f;
        dagger.tip = 20.f; // 24u dagger
        const auto npcDagger = MWRender::computeWeaponColliderAdjust(
            false, false, ESM::WeaponType::ShortBladeOneHand, dagger, osg::Vec3f(0, 1, 0));
        EXPECT_LE(npcDagger.tipExtension, 10.f);
        EXPECT_EQ(npcDagger.forwardBias, 0.f);

        MWRender::WeaponMeshGeometry claymore;
        claymore.base = -12.f;
        claymore.tip = 68.f; // 80u claymore
        const auto npcClaymore = MWRender::computeWeaponColliderAdjust(
            false, false, ESM::WeaponType::LongBladeTwoHand, claymore, osg::Vec3f(0, 1, 0));
        EXPECT_LE(npcClaymore.tipExtension, 24.f);
        EXPECT_GE(npcClaymore.tipExtension, 12.f);

        const auto npcUnarmed
            = MWRender::computeWeaponColliderAdjust(false, false, ESM::RefId(), dagger, osg::Vec3f(0, 1, 0));
        EXPECT_LE(npcUnarmed.forwardBias, 24.f);
    }

    TEST(WeaponSweepTest, MergeActorContactPrefersGuardAndBladeAndEarlierMotion)
    {
        std::vector<MWRender::SweepContact> contacts;
        float earliestStop = std::numeric_limits<float>::infinity();

        MWRender::SweepContact shaft;
        shaft.kind = MWRender::SweepContactKind::Actor;
        shaft.zone = MWRender::WeaponZone::Shaft;
        shaft.when = 0.50f;
        MWRender::mergeActorContact(contacts, shaft, false, earliestStop);
        ASSERT_EQ(contacts.size(), 1u);
        EXPECT_EQ(contacts[0].zone, MWRender::WeaponZone::Shaft);

        // Simultaneous Blade contact beats Shaft for the same target.
        MWRender::SweepContact blade = shaft;
        blade.zone = MWRender::WeaponZone::Blade;
        blade.when = 0.51f;
        MWRender::mergeActorContact(contacts, blade, false, earliestStop);
        ASSERT_EQ(contacts.size(), 1u);
        EXPECT_EQ(contacts[0].zone, MWRender::WeaponZone::Blade);

        // Simultaneous Guard contact beats Body contact.
        MWRender::SweepContact guard = blade;
        guard.kind = MWRender::SweepContactKind::Guard;
        guard.when = 0.52f;
        MWRender::mergeActorContact(contacts, guard, false, earliestStop);
        ASSERT_EQ(contacts.size(), 1u);
        EXPECT_EQ(contacts[0].kind, MWRender::SweepContactKind::Guard);

        // Strictly earlier motion contact wins and tightens earliestStop.
        MWRender::SweepContact early = blade;
        early.when = 0.20f;
        early.motion = true;
        MWRender::mergeActorContact(contacts, early, false, earliestStop);
        ASSERT_EQ(contacts.size(), 1u);
        EXPECT_NEAR(contacts[0].when, 0.20f, 1e-4f);
        EXPECT_NEAR(earliestStop, 0.20f, 1e-4f);
    }

    TEST(WeaponSweepTest, ArmedSweepContinuesAcrossBodiesUntilGuard)
    {
        MWRender::WeaponSweepResult result;
        auto& contacts = result.actorContacts;
        float stop = std::numeric_limits<float>::infinity();
        MWRender::SweepContact body;
        body.kind = MWRender::SweepContactKind::Actor;
        body.when = 0.1f;
        MWRender::mergeActorContact(contacts, body, true, stop);
        MWRender::mergeActorContact(contacts, body, true, stop);
        ASSERT_EQ(contacts.size(), 1u);
        EXPECT_TRUE(std::isinf(stop));

        MWRender::SweepContact guard;
        guard.kind = MWRender::SweepContactKind::Guard;
        guard.when = 0.3f;
        // Merge samples of the guard independently, then combine the two targets.
        std::vector<MWRender::SweepContact> defender;
        MWRender::mergeActorContact(defender, guard, true, stop);
        EXPECT_FLOAT_EQ(stop, guard.when);
        body.when = 0.5f;
        contacts.push_back(body);
        body.when = guard.when;
        contacts.push_back(body);
        contacts.push_back(defender.front());
        MWRender::pruneAndSortSweepContacts(result);
        ASSERT_EQ(contacts.size(), 2u);
        EXPECT_FLOAT_EQ(contacts.front().when, 0.1f);
        EXPECT_EQ(contacts.back().kind, MWRender::SweepContactKind::Guard);
    }

    TEST(WeaponSweepTest, SimultaneousBodyContactsResolveFromBaseRatherThanMeshOrder)
    {
        MWRender::WeaponSweepResult result;
        result.previousBase.set(0, 200, 0);
        result.currentBase.set(0, 180, 0);
        MWRender::SweepContact body;
        body.kind = MWRender::SweepContactKind::Actor;
        body.when = 0.f;
        body.position.set(0, 50, 0);
        result.actorContacts.push_back(body);
        body.position.set(0, 110, 0);
        result.actorContacts.push_back(body);
        MWRender::pruneAndSortSweepContacts(result);
        ASSERT_EQ(result.actorContacts.size(), 2u);
        EXPECT_FLOAT_EQ(result.actorContacts.front().position.y(), 110.f);
    }

    TEST(WeaponSweepTest, PruneAndSortSweepContactsEnforcesWallPriorityAndOrder)
    {
        // Wall at 0.30 prunes later actor at 0.50 and preserves wall bounce.
        {
            MWRender::WeaponSweepResult res;
            MWRender::SweepContact wall;
            wall.kind = MWRender::SweepContactKind::Wall;
            wall.when = 0.30f;
            res.wallContact = wall;

            MWRender::SweepContact lateActor;
            lateActor.kind = MWRender::SweepContactKind::Actor;
            lateActor.when = 0.50f;
            res.actorContacts.push_back(lateActor);

            MWRender::pruneAndSortSweepContacts(res);
            EXPECT_TRUE(res.wallContact.has_value());
            EXPECT_TRUE(res.actorContacts.empty());
        }

        // Pre-wall actors survive sorted in order while post-wall actors are pruned;
        // wallContact is preserved here so caller reach-validation decides whether an actor suppresses wall bounce.
        {
            MWRender::WeaponSweepResult res;
            MWRender::SweepContact wall;
            wall.kind = MWRender::SweepContactKind::Wall;
            wall.when = 0.40f;
            res.wallContact = wall;

            MWRender::SweepContact a1, a2;
            a1.kind = MWRender::SweepContactKind::Actor;
            a1.when = 0.35f;
            a2.kind = MWRender::SweepContactKind::Actor;
            a2.when = 0.25f;
            res.actorContacts.push_back(a1);
            res.actorContacts.push_back(a2);
            a1.when = 0.5f;
            res.actorContacts.push_back(a1);

            MWRender::pruneAndSortSweepContacts(res);
            EXPECT_TRUE(res.wallContact.has_value());
            ASSERT_EQ(res.actorContacts.size(), 2u);
            EXPECT_NEAR(res.actorContacts[0].when, 0.25f, 1e-4f);
            EXPECT_NEAR(res.actorContacts[1].when, 0.35f, 1e-4f);
        }
    }

    TEST(WeaponSweepTest, DynamicPropOverrideRequiresPropAtOrBeforeWallAndPrunesPostWallProps)
    {
        // A prop strictly behind/after the wall must NOT override wallContact and must be pruned.
        {
            MWRender::WeaponSweepResult res;
            MWRender::SweepContact wall;
            wall.kind = MWRender::SweepContactKind::Wall;
            wall.when = 0.30f;
            res.wallContact = wall;

            MWRender::SweepContact lateProp;
            lateProp.kind = MWRender::SweepContactKind::Prop;
            lateProp.when = 0.65f;
            res.propContacts.push_back(lateProp);

            EXPECT_FALSE(MWRender::hasPropBeforeOrAtWall(res));
            MWRender::pruneAndSortSweepContacts(res);
            EXPECT_TRUE(res.wallContact.has_value());
            EXPECT_TRUE(res.propContacts.empty());
        }

        // A prop hit before or at the wall overrides wallContact.
        {
            MWRender::WeaponSweepResult res;
            MWRender::SweepContact wall;
            wall.kind = MWRender::SweepContactKind::Wall;
            wall.when = 0.40f;
            res.wallContact = wall;

            MWRender::SweepContact earlyProp;
            earlyProp.kind = MWRender::SweepContactKind::Prop;
            earlyProp.when = 0.25f;
            res.propContacts.push_back(earlyProp);

            EXPECT_TRUE(MWRender::hasPropBeforeOrAtWall(res));
            res.wallContact.reset();
            MWRender::pruneAndSortSweepContacts(res);
            EXPECT_FALSE(res.wallContact.has_value());
            ASSERT_EQ(res.propContacts.size(), 1u);
            EXPECT_NEAR(res.propContacts[0].when, 0.25f, 1e-4f);
        }
    }

    TEST(WeaponSweepTest, FloorWallDoesNotPruneLyingRagdollContacts)
    {
        // A vertical wall strictly before a ragdoll still prunes the ragdoll behind it.
        {
            MWRender::WeaponSweepResult res;
            MWRender::SweepContact wall;
            wall.kind = MWRender::SweepContactKind::Wall;
            wall.normal = osg::Vec3f(0.f, -1.f, 0.f);
            wall.when = 0.25f;
            res.wallContact = wall;

            MWRender::SweepContact rag;
            rag.kind = MWRender::SweepContactKind::Ragdoll;
            rag.when = 0.55f;
            res.ragdollContacts.push_back(rag);

            EXPECT_FALSE(MWRender::hasRagdollBeforeOrAtWall(res));
            MWRender::pruneAndSortSweepContacts(res);
            EXPECT_TRUE(res.ragdollContacts.empty());
        }

        // A horizontal floor beneath a lying ragdoll must NOT prune the ragdoll contact.
        {
            MWRender::WeaponSweepResult res;
            MWRender::SweepContact floorWall;
            floorWall.kind = MWRender::SweepContactKind::Wall;
            floorWall.normal = osg::Vec3f(0.f, 0.f, 1.f);
            floorWall.when = 0.25f;
            res.wallContact = floorWall;

            MWRender::SweepContact rag;
            rag.kind = MWRender::SweepContactKind::Ragdoll;
            rag.when = 0.45f;
            res.ragdollContacts.push_back(rag);

            MWRender::pruneAndSortSweepContacts(res);
            ASSERT_EQ(res.ragdollContacts.size(), 1u);
            EXPECT_NEAR(res.ragdollContacts[0].when, 0.45f, 1e-4f);
        }
    }

    TEST(WeaponSweepTest, ParallelSegmentPairHandlesInteriorOverlapAndScaleInvariance)
    {
        using MWMechanics::WristContact::closestSegmentPair;
        using MWMechanics::WristContact::Sweep;

        // Parallel interior overlap: segment B [30..60] strictly inside segment A [0..100] at offset 5.
        const auto forward = closestSegmentPair(
            osg::Vec3f(0.f, 0.f, 0.f), osg::Vec3f(100.f, 0.f, 0.f),
            osg::Vec3f(30.f, 5.f, 0.f), osg::Vec3f(60.f, 5.f, 0.f));
        EXPECT_NEAR(forward.distance2, 25.f, 1e-3f);
        EXPECT_NEAR(forward.s, 0.3f, 1e-3f);

        // Reversed segment B [60..30] still picks the earliest overlap parameter s along segment A.
        const auto reversed = closestSegmentPair(
            osg::Vec3f(0.f, 0.f, 0.f), osg::Vec3f(100.f, 0.f, 0.f),
            osg::Vec3f(60.f, 5.f, 0.f), osg::Vec3f(30.f, 5.f, 0.f));
        EXPECT_NEAR(reversed.distance2, 25.f, 1e-3f);
        EXPECT_NEAR(reversed.s, 0.3f, 1e-3f);

        // Partial parallel overlap where seg.to reaches B.
        const auto partial = closestSegmentPair(
            osg::Vec3f(0.f, 0.f, 0.f), osg::Vec3f(40.f, 0.f, 0.f),
            osg::Vec3f(30.f, 4.f, 0.f), osg::Vec3f(80.f, 4.f, 0.f));
        EXPECT_NEAR(partial.distance2, 16.f, 1e-3f);
        EXPECT_NEAR(partial.s, 0.75f, 1e-3f);

        // Scale-invariant relative parallelism threshold on very long nearly-parallel segments.
        const auto longNearlyParallel = closestSegmentPair(
            osg::Vec3f(0.f, 0.f, 0.f), osg::Vec3f(10000.f, 0.f, 0.f),
            osg::Vec3f(2000.f, 3.f, 0.f), osg::Vec3f(6000.f, 3.5f, 0.f));
        EXPECT_TRUE(std::isfinite(longNearlyParallel.distance2));
        EXPECT_LE(longNearlyParallel.distance2, 9.1f);
        EXPECT_GE(longNearlyParallel.s, 0.19f);
        EXPECT_LE(longNearlyParallel.s, 0.61f);

        // WristContact::Sweep::traceSegment must detect a long parallel blade segment spanning across a grip zone.
        Sweep grip({ -10.f, 80.f, 0.f }, { 10.f, 80.f, 0.f }, 3u, true, 1.f);
        grip.traceSegment({ -80.f, 85.f, 0.f }, { 80.f, 85.f, 0.f });
        EXPECT_EQ(grip.hit, 3u);
    }

    TEST(WeaponSweepTest, FailedRecoilHullDoesNotWipeHistoryEveryFrame)
    {
        // Flat coplanar quad in Z=0 plane: ConvexHullBuilder cannot form a 3D hull, so recoilHull stays empty.
        osg::ref_ptr<osg::MatrixTransform> actorRoot = new osg::MatrixTransform;
        osg::ref_ptr<osg::MatrixTransform> flatWeapon = new osg::MatrixTransform;
        {
            // Collinear degenerate blade: has valid tip/edges, but Jolt ConvexHullBuilder fails (empty recoilHull).
            osg::ref_ptr<osg::Geometry> g = new osg::Geometry;
            osg::ref_ptr<osg::Vec3Array> v = new osg::Vec3Array;
            v->push_back(osg::Vec3f(0.f, 0.f, 0.f));
            v->push_back(osg::Vec3f(0.f, 20.f, 0.f));
            v->push_back(osg::Vec3f(0.f, 40.f, 0.f));
            g->setVertexArray(v);
            osg::ref_ptr<osg::DrawElementsUInt> idx = new osg::DrawElementsUInt(GL_TRIANGLES);
            idx->push_back(0);
            idx->push_back(1);
            idx->push_back(2);
            g->addPrimitiveSet(idx);
            flatWeapon->addChild(g);
        }
        actorRoot->addChild(flatWeapon);

        MWRender::WeaponPoseHistory history;
        std::vector<MWRender::WeaponSweepSegment> segs;
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> rays;
        std::vector<unsigned> buckets;
        osg::Matrixf raw, curr, prev, cam;
        float fov = 1.f, nearClip = 1.f;
        unsigned subSteps = 0;

        // Frame 1: attempts recoil hull (empty), records history.
        const bool had1 = MWRender::sampleAndBuildWeaponSegments(history, flatWeapon.get(), actorRoot.get(),
            osg::Vec3f(), osg::Vec3f(1, 1, 1), osg::Vec3f(), osg::Quat(), nullptr, false, 60.f,
            /*buildRecoilHull=*/true, ESM::WeaponType::AxeTwoHand, 0.016f, 0.10f, segs, rays, buckets, nullptr, raw,
            curr, prev, cam, fov, nearClip, subSteps);
        EXPECT_FALSE(had1);
        EXPECT_TRUE(history.recoilHullAttempted);
        EXPECT_TRUE(history.mesh.recoilHull.empty());
        EXPECT_TRUE(history.history);

        // Frame 2: rotating the same flat mesh must preserve continuous history rather than re-extracting and wiping it.
        flatWeapon->setMatrix(osg::Matrixf::rotate(osg::DegreesToRadians(25.f), osg::Z_AXIS));
        const bool had2 = MWRender::sampleAndBuildWeaponSegments(history, flatWeapon.get(), actorRoot.get(),
            osg::Vec3f(), osg::Vec3f(1, 1, 1), osg::Vec3f(), osg::Quat(), nullptr, false, 60.f,
            /*buildRecoilHull=*/true, ESM::WeaponType::AxeTwoHand, 0.016f, 0.116f, segs, rays, buckets, nullptr, raw,
            curr, prev, cam, fov, nearClip, subSteps);
        EXPECT_TRUE(had2);
        EXPECT_GE(subSteps, 5u);

        // Switching to a 3D blade resets recoilHullAttempted and builds a valid recoil hull.
        auto solidBlade = makeSyntheticBladeNode(0.f, 50.f, 3.f, 4);
        actorRoot->addChild(solidBlade);
        const bool had3 = MWRender::sampleAndBuildWeaponSegments(history, solidBlade.get(), actorRoot.get(),
            osg::Vec3f(), osg::Vec3f(1, 1, 1), osg::Vec3f(), osg::Quat(), nullptr, false, 60.f,
            /*buildRecoilHull=*/true, ESM::WeaponType::AxeTwoHand, 0.016f, 0.132f, segs, rays, buckets, nullptr, raw,
            curr, prev, cam, fov, nearClip, subSteps);
        EXPECT_FALSE(had3);
        EXPECT_TRUE(history.recoilHullAttempted);
        EXPECT_FALSE(history.mesh.recoilHull.empty());
    }

    TEST(WeaponSweepTest, LargeWorldCoordinatesPreservePrecisionAtNarsisScale)
    {
        // Simulate Narsis / Tamriel Rebuilt scale coordinates (±350,000 units from origin) where
        // float-only matrix inverse + rescale loses precision and drifts/jitters weapon tips.
        const osg::Vec3f bigOrigin(350000.f, -350000.f, 12000.f);
        const osg::Quat camRot(osg::DegreesToRadians(37.f), osg::Z_AXIS);
        const osg::Matrixf camAtOrigin = osg::Matrixf::rotate(camRot);
        const osg::Matrixf camAtBig = osg::Matrixf::rotate(camRot) * osg::Matrixf::translate(bigOrigin);

        const osg::Vec3f localOffset(12.f, 45.f, -6.f);
        const osg::Matrixf poseAtOrigin = osg::Matrixf::translate(localOffset) * camAtOrigin;
        const osg::Matrixf poseAtBig = osg::Matrixf::translate(localOffset) * camAtBig;

        const osg::Matrixf projOrigin = MWRender::projectFirstPersonMatrix(poseAtOrigin, camAtOrigin, 1.35f);
        const osg::Matrixf projBig = MWRender::projectFirstPersonMatrix(poseAtBig, camAtBig, 1.35f);

        const osg::Vec3f tipOrigin = osg::Vec3f(0.f, 50.f, 0.f) * projOrigin;
        const osg::Vec3f tipBigRelative = (osg::Vec3f(0.f, 50.f, 0.f) * projBig) - bigOrigin;
        EXPECT_NEAR((tipBigRelative - tipOrigin).length(), 0.f, 0.05f);

        // Verify double-precision camera matrices with precomputed inverse and depth scaling at ±350,000+ coordinates.
        const osg::Vec3d bigOriginD(350000.125, -350000.375, 12000.25);
        const osg::Matrixd camOriginD = osg::Matrixd::rotate(camRot);
        const osg::Matrixd camBigD = osg::Matrixd::rotate(camRot) * osg::Matrixd::translate(bigOriginD);
        const osg::Matrixd invCamOriginD = osg::Matrixd::inverse(camOriginD);
        const osg::Matrixd invCamBigD = osg::Matrixd::inverse(camBigD);
        const osg::Matrixd poseOriginD = osg::Matrixd::translate(osg::Vec3d(localOffset)) * camOriginD;
        const osg::Matrixd poseBigD = osg::Matrixd::translate(osg::Vec3d(localOffset)) * camBigD;

        const osg::Matrixf projPreOrigin = MWRender::projectFirstPersonMatrix(poseOriginD, camOriginD, invCamOriginD, 1.35f);
        const osg::Matrixf projPreBig = MWRender::projectFirstPersonMatrix(poseBigD, camBigD, invCamBigD, 1.35f);
        const osg::Vec3f tipPreOrigin = osg::Vec3f(0.f, 50.f, 0.f) * projPreOrigin;
        const osg::Vec3f tipPreBigRel = osg::Vec3f(osg::Vec3d(0.0, 50.0, 0.0) * osg::Matrixd(projPreBig) - bigOriginD);
        EXPECT_NEAR((tipPreBigRel - tipPreOrigin).length(), 0.f, 0.05f);

        const osg::Matrixf depthOrigin = MWRender::depthScaleFirstPersonMatrix(projPreOrigin, camOriginD, invCamOriginD, 1.34f);
        const osg::Matrixf depthBig = MWRender::depthScaleFirstPersonMatrix(projPreBig, camBigD, invCamBigD, 1.34f);
        const osg::Vec3f depthTipOrigin = osg::Vec3f(0.f, 50.f, 0.f) * depthOrigin;
        const osg::Vec3f depthTipBigRel = osg::Vec3f(osg::Vec3d(0.0, 50.0, 0.0) * osg::Matrixd(depthBig) - bigOriginD);
        EXPECT_NEAR((depthTipBigRel - depthTipOrigin).length(), 0.f, 0.05f);

        // Also verify full sub-stepped segment generation at Narsis coordinates matches origin ground truth!
        osg::ref_ptr<osg::MatrixTransform> rootOrigin = new osg::MatrixTransform;
        auto weapOrigin = makeSyntheticBladeNode(0.f, 50.f, 2.f, 2);
        rootOrigin->addChild(weapOrigin);

        osg::ref_ptr<osg::MatrixTransform> rootBig = new osg::MatrixTransform;
        rootBig->setMatrix(osg::Matrixf::translate(bigOrigin));
        auto weapBig = makeSyntheticBladeNode(0.f, 50.f, 2.f, 2);
        rootBig->addChild(weapBig);

        MWRender::WeaponPoseHistory hO, hB;
        std::vector<MWRender::WeaponSweepSegment> sO, sB;
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> rO, rB;
        std::vector<unsigned> bO, bB;
        osg::Matrixf rawO, currO, prevO, cO, rawB, currB, prevB, cB;
        float fO, nO, fB, nB;
        unsigned subO = 0, subB = 0;

        weapOrigin->setMatrix(osg::Matrixf::rotate(0.f, osg::Z_AXIS));
        weapBig->setMatrix(osg::Matrixf::rotate(0.f, osg::Z_AXIS));
        MWRender::sampleAndBuildWeaponSegments(hO, weapOrigin.get(), rootOrigin.get(), osg::Vec3f(),
            osg::Vec3f(1, 1, 1), osg::Vec3f(), osg::Quat(), nullptr, false, 60.f, false,
            ESM::WeaponType::LongBladeOneHand, 0.016f, 0.10f, sO, rO, bO, nullptr, rawO, currO, prevO, cO, fO, nO,
            subO);
        MWRender::sampleAndBuildWeaponSegments(hB, weapBig.get(), rootBig.get(), bigOrigin, osg::Vec3f(1, 1, 1),
            bigOrigin, osg::Quat(), nullptr, false, 60.f, false, ESM::WeaponType::LongBladeOneHand, 0.016f, 0.10f,
            sB, rB, bB, nullptr, rawB, currB, prevB, cB, fB, nB, subB);

        weapOrigin->setMatrix(osg::Matrixf::rotate(osg::DegreesToRadians(35.f), osg::Z_AXIS));
        weapBig->setMatrix(osg::Matrixf::rotate(osg::DegreesToRadians(35.f), osg::Z_AXIS));
        const bool okO = MWRender::sampleAndBuildWeaponSegments(hO, weapOrigin.get(), rootOrigin.get(), osg::Vec3f(),
            osg::Vec3f(1, 1, 1), osg::Vec3f(), osg::Quat(), nullptr, false, 60.f, false,
            ESM::WeaponType::LongBladeOneHand, 0.016f, 0.116f, sO, rO, bO, nullptr, rawO, currO, prevO, cO, fO, nO,
            subO);
        const bool okB = MWRender::sampleAndBuildWeaponSegments(hB, weapBig.get(), rootBig.get(), bigOrigin,
            osg::Vec3f(1, 1, 1), bigOrigin, osg::Quat(), nullptr, false, 60.f, false,
            ESM::WeaponType::LongBladeOneHand, 0.016f, 0.116f, sB, rB, bB, nullptr, rawB, currB, prevB, cB, fB, nB,
            subB);

        EXPECT_TRUE(okO);
        EXPECT_TRUE(okB);
        EXPECT_EQ(subO, subB);
        ASSERT_EQ(sO.size(), sB.size());
        float maxErr = 0.f;
        for (std::size_t i = 0; i < sO.size(); ++i)
        {
            maxErr = std::max(maxErr, ((sB[i].from - bigOrigin) - sO[i].from).length());
            maxErr = std::max(maxErr, ((sB[i].to - bigOrigin) - sO[i].to).length());
        }
        EXPECT_LT(maxErr, 0.05f);
    }

    TEST(WeaponSweepTest, SwordSegmentIntersectorResolvesMultiLayerAndRefnumSpans)
    {
        auto makeQuadAtY = [](float y) {
            osg::ref_ptr<osg::Geometry> g = new osg::Geometry;
            osg::ref_ptr<osg::Vec3Array> v = new osg::Vec3Array;
            v->push_back(osg::Vec3f(-10.f, y, -10.f));
            v->push_back(osg::Vec3f(10.f, y, -10.f));
            v->push_back(osg::Vec3f(10.f, y, 10.f));
            v->push_back(osg::Vec3f(-10.f, y, 10.f));
            g->setVertexArray(v);
            osg::ref_ptr<osg::DrawElementsUInt> idx = new osg::DrawElementsUInt(GL_TRIANGLES);
            idx->push_back(0);
            idx->push_back(1);
            idx->push_back(2);
            idx->push_back(0);
            idx->push_back(2);
            idx->push_back(3);
            g->addPrimitiveSet(idx);
            return g;
        };

        osg::ref_ptr<osg::Group> root = new osg::Group;
        auto nearQuad = makeQuadAtY(20.f);
        auto skippedQuad = makeQuadAtY(30.f);
        // Combined paged-like quad with two vertex spans: vertices [0..3] at y=40 (ignored) and [4..7] at y=60.
        osg::ref_ptr<osg::Geometry> pagedQuad = new osg::Geometry;
        {
            osg::ref_ptr<osg::Vec3Array> v = new osg::Vec3Array;
            for (float y : { 40.f, 60.f })
            {
                v->push_back(osg::Vec3f(-10.f, y, -10.f));
                v->push_back(osg::Vec3f(10.f, y, -10.f));
                v->push_back(osg::Vec3f(10.f, y, 10.f));
                v->push_back(osg::Vec3f(-10.f, y, 10.f));
            }
            pagedQuad->setVertexArray(v);
            osg::ref_ptr<osg::DrawElementsUInt> idx = new osg::DrawElementsUInt(GL_TRIANGLES);
            for (unsigned base : { 0u, 4u })
            {
                idx->push_back(base + 0);
                idx->push_back(base + 1);
                idx->push_back(base + 2);
                idx->push_back(base + 0);
                idx->push_back(base + 2);
                idx->push_back(base + 3);
            }
            pagedQuad->addPrimitiveSet(idx);
        }

        root->addChild(pagedQuad);
        root->addChild(skippedQuad);
        root->addChild(nearQuad);

        const ESM::RefNum ignoredRef{ .mIndex = 10, .mContentFile = 0 };
        const ESM::RefNum activeRef{ .mIndex = 20, .mContentFile = 0 };

        auto classifier = [&](osgUtil::IntersectionVisitor&,
                              osg::Drawable* drawable) -> MWRender::SwordSegmentIntersector::DrawableClassification {
            MWRender::SwordSegmentIntersector::DrawableClassification info;
            if (drawable == skippedQuad.get())
            {
                info.skip = true;
                return info;
            }
            if (drawable == pagedQuad.get())
            {
                info.refnumSpans = {
                    { 4u, ignoredRef, /*ignored=*/true },
                    { 8u, activeRef, /*ignored=*/false },
                };
                return info;
            }
            info.ownerKey = 100u;
            info.hitPart = 7;
            return info;
        };

        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> segs = { { osg::Vec3f(0, 0, 0), osg::Vec3f(0, 100, 0) } };
        std::vector<unsigned> buckets = { 0u };
        osg::ref_ptr<MWRender::SwordSegmentIntersector> inter
            = new MWRender::SwordSegmentIntersector(segs, buckets, classifier);
        osgUtil::IntersectionVisitor iv(inter);
        root->accept(iv);

        const auto& hits = inter->hits();
        ASSERT_EQ(hits.size(), 1u);
        EXPECT_FALSE(hits[0].needsConfirm);
        ASSERT_EQ(hits[0].layerCount, 2u);
        // Layer 0 must be nearQuad at y=20 (ratio 0.2), layer 1 must be activeRef at y=60 (ratio 0.6).
        EXPECT_EQ(hits[0].layers[0].ownerKey, 100u);
        EXPECT_EQ(hits[0].layers[0].hitPart, 7);
        EXPECT_NEAR(hits[0].layers[0].ratio, 0.2f, 1e-3f);
        EXPECT_EQ(hits[0].layers[1].refnum, activeRef);
        EXPECT_NEAR(hits[0].layers[1].ratio, 0.6f, 1e-3f);
        EXPECT_EQ(inter->stats().skippedDrawables, 1u);

        // Adding 3 more distinct owners (> kMaxLayers = 4 total) must flag needsConfirm.
        auto extra1 = makeQuadAtY(70.f);
        auto extra2 = makeQuadAtY(80.f);
        auto extra3 = makeQuadAtY(90.f);
        root->addChild(extra1);
        root->addChild(extra2);
        root->addChild(extra3);
        auto classifier5 = [&](osgUtil::IntersectionVisitor& iv2,
                               osg::Drawable* drawable) -> MWRender::SwordSegmentIntersector::DrawableClassification {
            if (drawable == extra1.get() || drawable == extra2.get() || drawable == extra3.get())
            {
                MWRender::SwordSegmentIntersector::DrawableClassification info;
                info.ownerKey = reinterpret_cast<std::uintptr_t>(drawable);
                return info;
            }
            return classifier(iv2, drawable);
        };
        osg::ref_ptr<MWRender::SwordSegmentIntersector> inter5
            = new MWRender::SwordSegmentIntersector(segs, buckets, classifier5);
        osgUtil::IntersectionVisitor iv5(inter5);
        root->accept(iv5);
        EXPECT_TRUE(inter5->hits()[0].needsConfirm);

        // wallOnly drawables must skip combatOnly segments while still hitting non-combatOnly segments.
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> twoSegs = {
            { osg::Vec3f(0, 0, 0), osg::Vec3f(0, 100, 0) },
            { osg::Vec3f(0, 0, 0), osg::Vec3f(0, 100, 0) },
        };
        std::vector<unsigned> twoBuckets = { 0u, 0u };
        std::vector<std::uint8_t> combatFlags = { 0u, 1u };
        auto wallClassifier = [&](osgUtil::IntersectionVisitor&,
                                  osg::Drawable* drawable) -> MWRender::SwordSegmentIntersector::DrawableClassification {
            MWRender::SwordSegmentIntersector::DrawableClassification info;
            if (drawable == nearQuad.get())
            {
                info.ownerKey = 200u;
                info.wallOnly = true;
                return info;
            }
            info.skip = true;
            return info;
        };
        osg::ref_ptr<MWRender::SwordSegmentIntersector> interWall
            = new MWRender::SwordSegmentIntersector(twoSegs, twoBuckets, wallClassifier, combatFlags);
        osgUtil::IntersectionVisitor ivWall(interWall);
        root->accept(ivWall);
        ASSERT_EQ(interWall->hits().size(), 2u);
        EXPECT_EQ(interWall->hits()[0].layerCount, 1u);
        EXPECT_EQ(interWall->hits()[1].layerCount, 0u);
        EXPECT_TRUE(std::isinf(interWall->hits()[1].lowerRatio));
    }

    TEST(WeaponSweepTest, SwordSegmentIntersectorRequiresConfirmForConservativeEpsilonHits)
    {
        // Large 2000u x 2000u triangle at y = 50: barycentricEps = 1e-4 extends ~0.2u past the edge.
        osg::ref_ptr<osg::Group> root = new osg::Group;
        osg::ref_ptr<osg::Geometry> bigTri = new osg::Geometry;
        {
            osg::ref_ptr<osg::Vec3Array> v = new osg::Vec3Array;
            v->push_back(osg::Vec3f(0.f, 50.f, 0.f));
            v->push_back(osg::Vec3f(2000.f, 50.f, 0.f));
            v->push_back(osg::Vec3f(0.f, 50.f, 2000.f));
            bigTri->setVertexArray(v);
            osg::ref_ptr<osg::DrawElementsUInt> idx = new osg::DrawElementsUInt(GL_TRIANGLES);
            idx->push_back(0);
            idx->push_back(1);
            idx->push_back(2);
            bigTri->addPrimitiveSet(idx);
        }
        root->addChild(bigTri);

        auto classifier = [](osgUtil::IntersectionVisitor&,
                              osg::Drawable*) -> MWRender::SwordSegmentIntersector::DrawableClassification {
            MWRender::SwordSegmentIntersector::DrawableClassification info;
            info.ownerKey = 777u;
            return info;
        };

        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> segs = {
            // 0: Clean interior hit -> confirmed directly without needsConfirm.
            { osg::Vec3f(100.f, 0.f, 100.f), osg::Vec3f(100.f, 100.f, 100.f) },
            // 1: 0.1u outside x=0 edge (u = -5e-5, within barycentricEps) -> must NOT be admitted silently; needsConfirm!
            { osg::Vec3f(-0.1f, 0.f, 100.f), osg::Vec3f(-0.1f, 100.f, 100.f) },
            // 2: Stops 0.005u short of plane (within distanceEps) -> must flag needsConfirm, not direct hit!
            { osg::Vec3f(100.f, 0.f, 100.f), osg::Vec3f(100.f, 49.995f, 100.f) },
            // 3: 1.0u outside edge (well outside barycentricEps) -> rejected completely.
            { osg::Vec3f(-1.0f, 0.f, 100.f), osg::Vec3f(-1.0f, 100.f, 100.f) },
        };
        std::vector<unsigned> buckets = { 0u, 0u, 0u, 0u };
        osg::ref_ptr<MWRender::SwordSegmentIntersector> inter
            = new MWRender::SwordSegmentIntersector(segs, buckets, classifier);
        osgUtil::IntersectionVisitor iv(inter);
        root->accept(iv);

        const auto& hits = inter->hits();
        ASSERT_EQ(hits.size(), 4u);

        EXPECT_FALSE(hits[0].needsConfirm);
        ASSERT_EQ(hits[0].layerCount, 1u);
        EXPECT_NEAR(hits[0].layers[0].ratio, 0.5f, 1e-3f);

        EXPECT_TRUE(hits[1].needsConfirm);
        EXPECT_EQ(hits[1].layerCount, 0u);
        EXPECT_TRUE(std::isfinite(hits[1].lowerRatio));

        EXPECT_TRUE(hits[2].needsConfirm);
        EXPECT_EQ(hits[2].layerCount, 0u);
        EXPECT_TRUE(std::isfinite(hits[2].lowerRatio));

        EXPECT_FALSE(hits[3].needsConfirm);
        EXPECT_EQ(hits[3].layerCount, 0u);
        EXPECT_TRUE(std::isinf(hits[3].lowerRatio));
    }

    TEST(WeaponSweepTest, SwordSegmentIntersectorResolvesPrimitiveFunctorRefnumSpansWithoutConfirm)
    {
        struct BatchLikeDrawable final : osg::Drawable
        {
            std::vector<osg::Vec3f> verts;
            std::vector<GLuint> indices;

            BatchLikeDrawable() = default;
            BatchLikeDrawable(const BatchLikeDrawable& other, const osg::CopyOp& copyop = osg::CopyOp::SHALLOW_COPY)
                : osg::Drawable(other, copyop)
                , verts(other.verts)
                , indices(other.indices)
            {
            }

            osg::Object* cloneType() const override { return new BatchLikeDrawable; }
            osg::Object* clone(const osg::CopyOp& copyop) const override { return new BatchLikeDrawable(*this, copyop); }
            void drawImplementation(osg::RenderInfo&) const override {}
            osg::BoundingBox computeBoundingBox() const override
            {
                osg::BoundingBox box;
                for (const auto& v : verts)
                    box.expandBy(v);
                return box;
            }
            bool supports(const osg::PrimitiveFunctor&) const override { return true; }
            void accept(osg::PrimitiveFunctor& pf) const override
            {
                pf.setVertexArray(static_cast<unsigned int>(verts.size()), verts.data());
                pf.drawElements(GL_TRIANGLES, static_cast<GLsizei>(indices.size()), indices.data());
            }
        };

        osg::ref_ptr<BatchLikeDrawable> batch = new BatchLikeDrawable;
        // Span 0 (vertices 0..2): triangle at y = 30
        batch->verts.push_back(osg::Vec3f(-10.f, 30.f, -10.f));
        batch->verts.push_back(osg::Vec3f(10.f, 30.f, -10.f));
        batch->verts.push_back(osg::Vec3f(0.f, 30.f, 10.f));
        // Span 1 (vertices 3..5): triangle at y = 70
        batch->verts.push_back(osg::Vec3f(-10.f, 70.f, -10.f));
        batch->verts.push_back(osg::Vec3f(10.f, 70.f, -10.f));
        batch->verts.push_back(osg::Vec3f(0.f, 70.f, 10.f));
        batch->indices = { 0, 1, 2, 3, 4, 5 };

        osg::ref_ptr<osg::Group> root = new osg::Group;
        root->addChild(batch);

        const ESM::RefNum refA{ 101u, 0 };
        const ESM::RefNum refB{ 202u, 0 };
        auto classifier = [&](osgUtil::IntersectionVisitor&,
                              osg::Drawable*) -> MWRender::SwordSegmentIntersector::DrawableClassification {
            MWRender::SwordSegmentIntersector::DrawableClassification info;
            info.refnumSpans.push_back({ 3u, refA, false });
            info.refnumSpans.push_back({ 6u, refB, false });
            return info;
        };

        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> segs = {
            { osg::Vec3f(0.f, 0.f, 0.f), osg::Vec3f(0.f, 100.f, 0.f) },
        };
        std::vector<unsigned> buckets = { 0u };
        osg::ref_ptr<MWRender::SwordSegmentIntersector> inter
            = new MWRender::SwordSegmentIntersector(segs, buckets, classifier);
        osgUtil::IntersectionVisitor iv(inter);
        root->accept(iv);

        ASSERT_EQ(inter->hits().size(), 1u);
        const auto& hit = inter->hits()[0];
        EXPECT_FALSE(hit.needsConfirm);
        ASSERT_EQ(hit.layerCount, 2u);
        EXPECT_EQ(hit.layers[0].refnum, refA);
        EXPECT_NEAR(hit.layers[0].ratio, 0.3f, 1e-3f);
        EXPECT_EQ(hit.layers[1].refnum, refB);
        EXPECT_NEAR(hit.layers[1].ratio, 0.7f, 1e-3f);
    }

    TEST(WeaponSweepTest, ActiveSweepRegistryIsThreadSafeAndUnregistersOnRemoveFromScene)
    {
        class TestWeaponActorAnimation final : public MWRender::WeaponActorAnimation
        {
        public:
            using MWRender::WeaponActorAnimation::WeaponActorAnimation;
            void reloadBrutalAnimations() override {}
            osg::Node* getPartNode(ESM::PartReferenceType) const override { return nullptr; }

        protected:
            osg::Group* getArrowBone() override { return nullptr; }
            osg::Node* getWeaponNode() override { return nullptr; }
            Resource::ResourceSystem* getResourceSystem() override { return nullptr; }
            void showWeapon(bool) override {}
        };

        MWBase::Environment env;
        MWWorld::World world{ nullptr, -1, {}, {} };
        env.setWorld(world);
        env.setWorldModel(world.getWorldModel());
        env.setESMStore(world.getStore());
        MWClass::Container::registerSelf();

        ESM::Container cont;
        cont.blank();
        cont.mId = ESM::RefId::stringRefId("sweep_registry_test");
        world.getStore().insertStatic(cont);

        auto makeLiveRef = [&](unsigned index) {
            ESM::CellRef ref;
            ref.blank();
            ref.mRefID = cont.mId;
            ref.mRefNum = ESM::RefNum{ .mIndex = index, .mContentFile = 0 };
            return std::make_unique<MWWorld::LiveCellRef<ESM::Container>>(ref, &cont);
        };

        constexpr std::size_t kActorCount = 8;
        std::vector<std::unique_ptr<MWWorld::LiveCellRef<ESM::Container>>> liveRefs;
        std::vector<osg::ref_ptr<osg::Group>> roots;
        std::vector<osg::ref_ptr<TestWeaponActorAnimation>> anims;
        liveRefs.reserve(kActorCount);
        roots.reserve(kActorCount);
        anims.reserve(kActorCount);

        for (std::size_t i = 0; i < kActorCount; ++i)
        {
            liveRefs.push_back(makeLiveRef(static_cast<unsigned>(i + 1)));
            roots.emplace_back(new osg::Group);
            anims.emplace_back(new TestWeaponActorAnimation(MWWorld::Ptr(liveRefs.back().get()), roots.back(), nullptr));
        }

        // Verify removeFromScene() unregisters an active sweep while the animation is still alive
        // (before deferred destruction in UnrefQueue).
        {
            auto& anim = anims[0];
            MWRender::WeaponSweepRequest req;
            req.swingId = 42u;
            req.meleeActive = true;
            anim->configureWeaponSweep(req);
            EXPECT_TRUE(anim->hasActiveWeaponSweep());
            EXPECT_TRUE(MWRender::WeaponActorAnimation::isActiveSweepAnimation(anim.get()));
            const auto before = MWRender::WeaponActorAnimation::snapshotActiveSweepAnimations();
            EXPECT_NE(std::find(before.begin(), before.end(), anim.get()), before.end());

            anim->removeFromScene();
            EXPECT_FALSE(anim->hasActiveWeaponSweep());
            EXPECT_FALSE(MWRender::WeaponActorAnimation::isActiveSweepAnimation(anim.get()));
            const auto after = MWRender::WeaponActorAnimation::snapshotActiveSweepAnimations();
            EXPECT_EQ(std::find(after.begin(), after.end(), anim.get()), after.end());

            // Calling removeFromScene() again must remain idempotent.
            anim->removeFromScene();
            EXPECT_FALSE(MWRender::WeaponActorAnimation::isActiveSweepAnimation(anim.get()));
        }

        // Verify concurrent registration, erasure, snapshot, and lookup across threads.
        std::atomic<bool> done{ false };
        std::vector<std::thread> writers;
        constexpr std::size_t kWriters = 4;
        writers.reserve(kWriters);
        for (std::size_t t = 0; t < kWriters; ++t)
        {
            writers.emplace_back([&, t]() {
                auto* a = anims[t * 2].get();
                auto* b = anims[t * 2 + 1].get();
                MWRender::WeaponSweepRequest activeReq;
                activeReq.meleeActive = true;
                for (int iter = 0; iter < 400; ++iter)
                {
                    activeReq.swingId = static_cast<std::uint64_t>(iter + 1);
                    a->configureWeaponSweep(activeReq);
                    b->configureWeaponSweep(activeReq);
                    a->disarmWeaponSweep();
                    b->removeFromScene();
                }
                a->removeFromScene();
                b->removeFromScene();
            });
        }

        std::vector<std::thread> readers;
        readers.reserve(2);
        for (int r = 0; r < 2; ++r)
        {
            readers.emplace_back([&]() {
                while (!done.load(std::memory_order_acquire))
                {
                    const auto snap = MWRender::WeaponActorAnimation::snapshotActiveSweepAnimations();
                    for (auto* ptr : snap)
                        (void)MWRender::WeaponActorAnimation::isActiveSweepAnimation(ptr);
                    for (const auto& anim : anims)
                        (void)MWRender::WeaponActorAnimation::isActiveSweepAnimation(anim.get());
                }
            });
        }

        for (auto& w : writers)
            w.join();
        done.store(true, std::memory_order_release);
        for (auto& r : readers)
            r.join();

        for (const auto& anim : anims)
            EXPECT_FALSE(MWRender::WeaponActorAnimation::isActiveSweepAnimation(anim.get()));
        const auto finalSnap = MWRender::WeaponActorAnimation::snapshotActiveSweepAnimations();
        for (const auto& anim : anims)
            EXPECT_EQ(std::find(finalSnap.begin(), finalSnap.end(), anim.get()), finalSnap.end());
    }

    TEST(WeaponSweepTest, SegmentIntersectsSolidCylinderHandlesPointBlankInsideAndSlideHeight)
    {
        const osg::Vec3f basePos(100.f, 200.f, 0.f);
        const float radius = 22.f;
        const float standingHeight = 128.f;
        const float slideHeight = standingHeight * 0.42f;
        float ratio = -1.f;
        osg::Vec3f hitPos;
        osg::Vec3f hitNormal;

        // 1. Segment starting strictly inside the cylinder (point-blank 1st-person body hit)
        // must register at ratio = 0 with outward normal opposing sweepDir.
        {
            const osg::Vec3f a(100.f, 205.f, 80.f);
            const osg::Vec3f b(100.f, 240.f, 80.f);
            const osg::Vec3f dir(0.f, 1.f, 0.f);
            ASSERT_TRUE(MWRender::segmentIntersectsSolidCylinder(
                a, b, basePos, radius, standingHeight, dir, ratio, hitPos, hitNormal));
            EXPECT_NEAR(ratio, 0.f, 1e-5f);
            EXPECT_NEAR((hitPos - a).length(), 0.f, 1e-4f);
            EXPECT_NEAR(hitNormal.y(), -1.f, 1e-4f);
        }

        // 2. Segment entering from outside hits the front cylinder surface cleanly.
        {
            const osg::Vec3f a(100.f, 150.f, 70.f);
            const osg::Vec3f b(100.f, 210.f, 70.f);
            const osg::Vec3f dir(0.f, 1.f, 0.f);
            ASSERT_TRUE(MWRender::segmentIntersectsSolidCylinder(
                a, b, basePos, radius, standingHeight, dir, ratio, hitPos, hitNormal));
            EXPECT_NEAR(hitPos.y(), 200.f - radius, 1e-3f);
            EXPECT_NEAR(ratio, (178.f - 150.f) / 60.f, 1e-4f);
            EXPECT_NEAR(hitNormal.y(), -1.f, 1e-4f);
        }

        // 3. Same chest-height swing (z = 70) must MISS a lowered sliding player (height ~53.76).
        {
            const osg::Vec3f a(100.f, 150.f, 70.f);
            const osg::Vec3f b(100.f, 210.f, 70.f);
            const osg::Vec3f dir(0.f, 1.f, 0.f);
            EXPECT_FALSE(MWRender::segmentIntersectsSolidCylinder(
                a, b, basePos, radius, slideHeight, dir, ratio, hitPos, hitNormal));
        }

        // 4. Segment passing strictly outside radius misses.
        {
            const osg::Vec3f a(130.f, 150.f, 70.f);
            const osg::Vec3f b(130.f, 250.f, 70.f);
            const osg::Vec3f dir(0.f, 1.f, 0.f);
            EXPECT_FALSE(MWRender::segmentIntersectsSolidCylinder(
                a, b, basePos, radius, standingHeight, dir, ratio, hitPos, hitNormal));
        }

        // 5. Downward chop entering through the top cap hits at z = height with +Z normal.
        {
            const osg::Vec3f a(100.f, 200.f, 150.f);
            const osg::Vec3f b(100.f, 200.f, 90.f);
            const osg::Vec3f dir(0.f, 0.f, -1.f);
            ASSERT_TRUE(MWRender::segmentIntersectsSolidCylinder(
                a, b, basePos, radius, standingHeight, dir, ratio, hitPos, hitNormal));
            EXPECT_NEAR(hitPos.z(), standingHeight, 1e-3f);
            EXPECT_NEAR(hitNormal.z(), 1.f, 1e-4f);
        }

        // 6. Non-finite inputs (NaN and Inf) must be rejected cleanly without producing NaN contacts.
        {
            const float qnan = std::numeric_limits<float>::quiet_NaN();
            const float inf = std::numeric_limits<float>::infinity();
            const osg::Vec3f dir(0.f, 1.f, 0.f);
            EXPECT_FALSE(MWRender::segmentIntersectsSolidCylinder(
                osg::Vec3f(qnan, 200.f, 70.f), osg::Vec3f(100.f, 210.f, 70.f), basePos, radius, standingHeight, dir,
                ratio, hitPos, hitNormal));
            EXPECT_FALSE(MWRender::segmentIntersectsSolidCylinder(
                osg::Vec3f(100.f, 200.f, 70.f), osg::Vec3f(100.f, 210.f, 70.f), basePos, qnan, standingHeight, dir,
                ratio, hitPos, hitNormal));
            EXPECT_FALSE(MWRender::segmentIntersectsSolidCylinder(
                osg::Vec3f(inf, 200.f, 70.f), osg::Vec3f(100.f, 210.f, 70.f), basePos, radius, standingHeight, dir,
                ratio, hitPos, hitNormal));
            EXPECT_FALSE(MWRender::segmentIntersectsSolidCylinder(
                osg::Vec3f(100.f, 200.f, 70.f), osg::Vec3f(100.f, -inf, 70.f), basePos, radius, standingHeight, dir,
                ratio, hitPos, hitNormal));
            EXPECT_FALSE(MWRender::segmentIntersectsSolidCylinder(
                osg::Vec3f(100.f, 200.f, 70.f), osg::Vec3f(100.f, 210.f, 70.f), osg::Vec3f(0.f, inf, 0.f), radius,
                standingHeight, dir, ratio, hitPos, hitNormal));
        }
    }

    TEST(WeaponSweepTest, SingleEndedBladeCombatBandCoversLowerBlade)
    {
        auto root = osg::ref_ptr<osg::MatrixTransform>(new osg::MatrixTransform);
        auto sword = makeSyntheticBladeNode(0.f, 50.f, 1.f, 4);
        root->addChild(sword);

        MWRender::WeaponPoseHistory state;
        ASSERT_TRUE(MWRender::ensureWeaponSweepMesh(state, sword, ESM::WeaponType::LongBladeOneHand, false));

        MWRender::WeaponColliderAdjust adj;
        adj.tipExtension = 10.f;
        adj.halfWidth = 5.f;

        std::vector<MWRender::WeaponSweepSegment> segments;
        std::vector<std::pair<osg::Vec3f, osg::Vec3f>> rays;
        std::vector<unsigned> buckets;
        osg::Matrixf curRaw, curProj, prevProj, camWorld;
        float fovRatio = 1.f, nearClip = 1.f;
        unsigned subSteps = 0;

        MWRender::sampleAndBuildWeaponSegments(state, sword, root, osg::Vec3f(), osg::Vec3f(1, 1, 1), osg::Vec3f(),
            osg::Quat(), nullptr, false, 0.f, false, ESM::WeaponType::LongBladeOneHand, 0.016f, 0.1f, segments, rays,
            buckets, nullptr, curRaw, curProj, prevProj, camWorld, fovRatio, nearClip, subSteps, adj, true);

        float minCombatBandY = 1e9f;
        for (const auto& seg : segments)
        {
            if (seg.combatOnly && std::abs(seg.localFrom.x()) > 4.f)
                minCombatBandY = std::min({ minCombatBandY, seg.localFrom.y(), seg.localTo.y() });
        }
        // Lower blade band must start near 20% of blade length (~10u), not 55% (~27.5u).
        EXPECT_LE(minCombatBandY, 12.f);
    }
}
