#include <gtest/gtest.h>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>

#include <algorithm>
#include <components/misc/mathutil.hpp>

#include <apps/openmw/mwphysics/ragdoll.hpp>
#include <apps/openmw/mwphysics/ragdollcontrol.hpp>
#include <apps/openmw/mwphysics/ragdollneutral.hpp>
#include <apps/openmw/mwrender/cutislands.hpp>
#include <apps/openmw/mwrender/cutlayout.hpp>
#include <apps/openmw/mwrender/cutplane.hpp>
#include <apps/openmw/mwrender/decapitationplane.hpp>
#include <apps/openmw/mwrender/limbsevering.hpp>
#include <apps/openmw/mwworld/surfacematerial.hpp>

#include <apps/openmw/mwclass/misc.hpp>
#include <apps/openmw/mwclass/npc.hpp>
#include <apps/openmw/mwphysics/actor.hpp>
#include <apps/openmw/mwphysics/actorconvexcallback.hpp>
#include <apps/openmw/mwphysics/bodypush.hpp>
#include <apps/openmw/mwphysics/creaturerig.hpp>
#include <apps/openmw/mwphysics/heightfield.hpp>
#include <apps/openmw/mwphysics/joltfilters.hpp>
#include <apps/openmw/mwphysics/joltlisteners.hpp>
#include <apps/openmw/mwphysics/mtphysics.hpp>
#include <apps/openmw/mwphysics/object.hpp>
#include <apps/openmw/mwphysics/physicssystem.hpp>
#include <apps/openmw/mwphysics/ragdollenhancement.hpp>
#include <apps/openmw/mwphysics/stepper.hpp>
#include <apps/openmw/mwphysics/superkick.hpp>
#include <apps/openmw/mwphysics/trace.h>
#include <apps/openmw/mwphysics/walkingfeet.hpp>
#include <apps/openmw/mwphysics/water.hpp>
#include <apps/openmw/mwworld/cellstore.hpp>
#include <apps/openmw/mwworld/esmstore.hpp>
#include <apps/openmw/mwworld/livecellref.hpp>
#include <apps/openmw/mwworld/scene.hpp>
#include <components/detournavigator/agentbounds.hpp>
#include <components/detournavigator/navigatorstub.hpp>
#include <components/detournavigator/navmeshcacheitem.hpp>
#include <components/esm3/loadcell.hpp>
#include <components/esm3/loadmisc.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/esm3/readerscache.hpp>
#include <components/esm3/releasedequipmentstate.hpp>
#include <components/physicshelpers/aabb.hpp>
#include <components/physicshelpers/rigidsurface.hpp>
#include <components/resource/physicsshape.hpp>
#include <components/terrain/landgrid.hpp>

#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/PhysicsSettings.h>

namespace MWPhysics
{
    JPH::ShapeRefC testSceneryBoxPart(const osg::Vec3f& center, const osg::Vec3f& half, float angle = 0.f);
}

namespace
{
    TEST(SurfaceMaterial, OnlyRecognizableWoodenPropsFloat)
    {
        using MWWorld::propWaterDensity;
        EXPECT_LT(propWaterDensity("m\\Misc_Com_Wood_Cup_01.nif", ""), 1.f);
        EXPECT_LT(propWaterDensity("misc.nif", "misc_com_wood_bowl_01"), 1.f);
        EXPECT_LT(propWaterDensity("contain_crate_01.nif", ""), 1.f);
        EXPECT_GT(propWaterDensity("wood/unknown.nif", ""), 1.f);
        EXPECT_GT(propWaterDensity("mushroom.nif", ""), 1.f);
        EXPECT_GT(propWaterDensity("wood_hilt.nif", "steel longsword"), 1.f);
        EXPECT_GT(propWaterDensity("iron_shield.nif", "wooden shield"), 1.f);
        EXPECT_GT(propWaterDensity("glass_bottle.nif", "wood"), 1.f);
        EXPECT_GT(propWaterDensity("iron_arrow.nif", ""), propWaterDensity("", ""));
    }

    TEST(SurfaceMaterial, WoodenArchitectureUsesTheContactTextureBeforeTheModel)
    {
        using MWWorld::SurfaceMaterial;
        using MWWorld::classifySurface;
        for (const auto* model : { "ex_imp_dock_01.nif", "ex_de_docks_128.nif", "in_prison_ship.nif",
                 "in_de_shack_01.nif", "ex_pier_01.nif", "ex_gg_fence_01.nif", "in_cavern_beam10.nif",
                 "in_t_council_beams.nif", "in_nord_rafter_01.nif", "in_nord_rafterboards_01.nif" })
            EXPECT_EQ(classifySurface({}, model, SurfaceMaterial::Stone), SurfaceMaterial::Wood) << model;
        EXPECT_EQ(classifySurface("tx_wood_wornfloor_01.dds", "in_stone.nif", SurfaceMaterial::Stone),
            SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("tx_Natural_Cave_Beam01.dds", {}, SurfaceMaterial::Stone), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("tx_iron.dds", "ex_de_shack_door.nif", SurfaceMaterial::Wood), SurfaceMaterial::Metal);
        EXPECT_EQ(classifySurface("tx_stone.dds", "ex_imp_dock_01.nif", SurfaceMaterial::Wood), SurfaceMaterial::Stone);
        EXPECT_EQ(classifySurface({}, "misc_shackles00.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Unknown);
    }

    TEST(SurfaceMaterial, TokenBoundaryClassificationAvoidsFalseSubstrings)
    {
        using MWWorld::SurfaceMaterial;
        using MWWorld::classifySurface;
        using MWWorld::propWaterDensity;

        // Furniture words classify as wood (never cloth via "fur" in "furn").
        EXPECT_EQ(classifySurface("", "furn_com_table_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "furn_com_chair_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "furn_de_bench_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "furn_com_bookshelf_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "furn_de_p_stool_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "furn_de_p_desk_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "furn_de_cabinet_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "furn_de_r_chest_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "furn_com_rm_bed_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "in_com_door_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_LT(propWaterDensity("furn_com_table_01.nif", ""), 1.f);

        // Soft furniture still classifies as cloth rather than wood.
        EXPECT_EQ(classifySurface("", "furn_de_rug_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Cloth);
        EXPECT_EQ(classifySurface("", "furn_de_pillow_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Cloth);
        EXPECT_EQ(classifySurface("", "furn_de_bedroll_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Cloth);

        // False substring traps must never misclassify.
        EXPECT_EQ(classifySurface("", "ingred_saltrice_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Earth);
        EXPECT_EQ(classifySurface("", "misc_com_chalice_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Unknown);
        EXPECT_EQ(classifySurface("", "apprentice_mortar.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Unknown);
        EXPECT_EQ(classifySurface("tx_textile_01.dds", "", SurfaceMaterial::Unknown), SurfaceMaterial::Cloth);
        EXPECT_EQ(classifySurface("", "potion_drug_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Unknown);
        EXPECT_EQ(classifySurface("", "clothing_sandal_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Unknown);
        EXPECT_EQ(classifySurface("", "dialog_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Unknown);
        EXPECT_EQ(classifySurface("", "ironwood_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);

        // Flora/organic and paper take precedence over metal tokens.
        EXPECT_EQ(classifySurface("", "flora_gold_kanet_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Earth);
        EXPECT_LT(propWaterDensity("flora_gold_kanet_01.nif", "ingred_gold_kanet_01"), 2.f);
        EXPECT_LT(propWaterDensity("flora_marigold_01.nif", "ingred_marigold_01"), 2.f);
        EXPECT_LT(propWaterDensity("text_scroll_gold_01.nif", "sc_gold_01"), 1.f);
        EXPECT_LT(propWaterDensity("book_gold_01.nif", "bk_gold_ribbon_01"), 1.f);

        // Genuine metal, ice, rug, sand, and log tokens still classify accurately.
        EXPECT_EQ(classifySurface("", "a_iron_cuirass.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Metal);
        EXPECT_GT(propWaterDensity("a_iron_cuirass.nif", ""), 5.f);
        EXPECT_EQ(classifySurface("tx_ice_01.dds", "", SurfaceMaterial::Unknown), SurfaceMaterial::Stone);
        EXPECT_EQ(classifySurface("tx_rug_01.dds", "", SurfaceMaterial::Unknown), SurfaceMaterial::Cloth);
        EXPECT_EQ(classifySurface("tx_sand_01.dds", "", SurfaceMaterial::Unknown), SurfaceMaterial::Earth);
        EXPECT_EQ(classifySurface("tx_wood_log_01.dds", "", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
    }

    TEST(SurfaceMaterial, MossyHardSurfacesAndFurnitureContainersPreserveMaterialAndDensity)
    {
        using MWWorld::SurfaceMaterial;
        using MWWorld::classifySurface;
        using MWWorld::hasMetalSurfaceToken;
        using MWWorld::propWaterDensity;

        // Hard materials beat surface overlays (moss/ivy/vine).
        EXPECT_EQ(classifySurface("tx_stone_moss_01.dds", "", SurfaceMaterial::Unknown), SurfaceMaterial::Stone);
        EXPECT_EQ(classifySurface("tx_dwrv_moss.dds", "", SurfaceMaterial::Unknown), SurfaceMaterial::Metal);
        EXPECT_EQ(classifySurface("", "in_velothi_ivy_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Stone);
        EXPECT_EQ(classifySurface("tx_wood_moss_01.dds", "", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("tx_moss_01.dds", "", SurfaceMaterial::Unknown), SurfaceMaterial::Earth);

        // Metal/furniture containers are not downgraded to paper or flora density.
        EXPECT_GT(propWaterDensity("dwrv_scroll_case_01.nif", ""), 5.f);
        EXPECT_GT(propWaterDensity("furn_book_case_01.nif", ""), 1.f);
        EXPECT_GT(propWaterDensity("a_bk_iron_cuirass.nif", "bk_iron_01"), 5.f);
        EXPECT_LT(propWaterDensity("contain_barrel_herb_01.nif", "barrel_01_herbs"), 1.f);
        EXPECT_LT(propWaterDensity("contain_crate_saltrice_01.nif", ""), 1.f);
        EXPECT_LT(propWaterDensity("com_sack_01_saltrice.nif", ""), 1.f);

        // Plant species still beat metal color words.
        EXPECT_EQ(classifySurface("", "flora_gold_kanet_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Earth);
        EXPECT_GT(propWaterDensity("flora_gold_kanet_01.nif", "ingred_gold_kanet_01"), 1.f);
        EXPECT_LT(propWaterDensity("flora_gold_kanet_01.nif", "ingred_gold_kanet_01"), 2.f);

        // Generic furn_* tokens without wood furniture words no longer default to Wood.
        EXPECT_EQ(classifySurface("", "furn_brazier_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Unknown);
        EXPECT_EQ(classifySurface("", "furn_lantern_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Unknown);
        EXPECT_EQ(classifySurface("", "furn_stone_hearth_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Stone);
        EXPECT_GT(propWaterDensity("furn_brazier_01.nif", ""), 1.f);

        // Shared metal token helper recognizes dwemer/silver/iron without matching ironwood.
        EXPECT_TRUE(hasMetalSurfaceToken("tr/m/tr_dwemer_chest_01.nif"));
        EXPECT_TRUE(hasMetalSurfaceToken("m/misc_silver_urn.nif"));
        EXPECT_FALSE(hasMetalSurfaceToken("m/ironwood_01.nif"));

        // Wooden furniture, doors with regional/gilded tokens, compound wood* names, and soft furnishings.
        EXPECT_EQ(classifySurface("", "furn_de_shelf_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "furn_com_counter_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "furn_com_drawer_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("tx_woodpanel_01.dds", "", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "in_velothi_door_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("tx_wood_gold_trim.dds", "", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "furn_com_curtain_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Cloth);
        EXPECT_EQ(classifySurface("", "furn_de_mattress_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Cloth);
        EXPECT_EQ(classifySurface("", "in_dwrv_door_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Metal);
        EXPECT_EQ(classifySurface("", "in_dae_door_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Stone);
        // Wooden furniture/doors with compound names or regional ruin tokens.
        EXPECT_EQ(classifySurface("", "contain_com_closet_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "furn_com_barstool.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "furn_com_winerack.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
        EXPECT_EQ(classifySurface("", "in_ruin_wood_door_01.nif", SurfaceMaterial::Unknown), SurfaceMaterial::Wood);
    }

    TEST(ItemHull, RecessedPlatterKeepsInteriorBasinOpen)
    {
        // Construct a platter geometry modeled after misc_redware_platter.nif:
        // flat floor z in [-4.0, -2.8], raised rim/handles up to z=+3.7.
        std::vector<osg::Vec3f> verts;
        for (int i = 0; i < 24; ++i)
        {
            const float a = float(i) * (2.f * 3.14159265f / 24.f);
            const float ca = std::cos(a), sa = std::sin(a);
            // Inner floor ring
            verts.emplace_back(ca * 10.f, sa * 6.f, -4.0f);
            verts.emplace_back(ca * 10.f, sa * 6.f, -2.8f);
            // Mid floor ring
            verts.emplace_back(ca * 22.f, sa * 12.f, -4.0f);
            verts.emplace_back(ca * 22.f, sa * 12.f, -2.8f);
            // Outer rim (elevated)
            verts.emplace_back(ca * 31.f, sa * 17.5f, -2.2f);
            verts.emplace_back(ca * 31.f, sa * 17.5f, 3.7f);
            verts.emplace_back(ca * 27.f, sa * 15.f, 3.4f);
        }
        verts.emplace_back(0.f, 0.f, -4.0f);
        verts.emplace_back(0.f, 0.f, -2.8f);

        JPH::AABox bounds;
        const JPH::ShapeRefC shape = MWPhysics::Object::itemHull(verts, 1.f, false, bounds);
        ASSERT_NE(shape.GetPtr(), nullptr);
        EXPECT_EQ(shape->GetSubType(), JPH::EShapeSubType::StaticCompound);

        auto pointInside = [&](const JPH::Vec3& p) {
            JPH::AllHitCollisionCollector<JPH::CollidePointCollector> collector;
            shape->CollidePoint(p - shape->GetCenterOfMass(), JPH::SubShapeIDCreator(), collector);
            return !collector.mHits.empty();
        };
        // Seated small item inside the basin (z = -1.0) must NOT penetrate the platter.
        EXPECT_FALSE(pointInside(JPH::Vec3(0.f, 0.f, -1.0f)));
        EXPECT_FALSE(pointInside(JPH::Vec3(12.f, 4.f, -0.5f)));
        // Solid platter floor (z = -3.4) and raised rim must still collide.
        EXPECT_TRUE(pointInside(JPH::Vec3(0.f, 0.f, -3.4f)));
        EXPECT_TRUE(pointInside(JPH::Vec3(29.f, 0.f, 1.5f)));
    }

    TEST(ItemHull, LowPolyRedwarePlatterHasOpenBasinAndCarriesRingsOnKick)
    {
        // Match the actual Morrowind Misc_Redware_Platter.nif radial distribution:
        // only 1 center bottom vertex (r=0, z=-4.01), flat inner bottom ring at r~0.75 (z=-2.85..-2.79),
        // low side rims along +-Y (z=+1.48) and taller handles at +-X (z=+3.71).
        std::vector<osg::Vec3f> verts;
        verts.emplace_back(0.f, 0.f, -4.01f);
        for (int i = 0; i < 10; ++i)
        {
            const float a = float(i) * (2.f * 3.14159265f / 10.f);
            const float ca = std::cos(a), sa = std::sin(a);
            // Inner basin floor ring (r ~ 0.75, zero vertices in 0 < r < 0.70!)
            verts.emplace_back(ca * 23.8f, sa * 12.8f, -4.01f);
            verts.emplace_back(ca * 23.8f, sa * 12.8f, -2.82f);
            // Outer rim wall
            const float rimZ = std::abs(ca) > 0.85f ? 3.71f : 1.48f;
            verts.emplace_back(ca * 28.8f, sa * 16.3f, -2.85f);
            verts.emplace_back(ca * 28.8f, sa * 16.3f, rimZ);
            verts.emplace_back(ca * 31.65f, sa * 17.79f, -3.10f);
            verts.emplace_back(ca * 31.65f, sa * 17.79f, rimZ);
        }

        JPH::AABox bounds;
        const JPH::ShapeRefC platterShape = MWPhysics::Object::itemHull(verts, 1.f, false, bounds);
        ASSERT_NE(platterShape.GetPtr(), nullptr);
        EXPECT_EQ(platterShape->GetSubType(), JPH::EShapeSubType::StaticCompound);

        auto pointInside = [&](const JPH::Vec3& p) {
            JPH::AllHitCollisionCollector<JPH::CollidePointCollector> collector;
            platterShape->CollidePoint(p - platterShape->GetCenterOfMass(), JPH::SubShapeIDCreator(), collector);
            return !collector.mHits.empty();
        };
        // Entire inner basin floor up to r ~ 0.65 must remain open (no sloping rim wedges, no raised base!).
        EXPECT_FALSE(pointInside(JPH::Vec3(0.f, 0.f, -2.2f)));
        EXPECT_FALSE(pointInside(JPH::Vec3(14.f, 6.f, -2.0f)));
        EXPECT_FALSE(pointInside(JPH::Vec3(-12.f, -6.f, -2.0f)));
        // Solid floor and continuous side rim along +-Y must collide!
        EXPECT_TRUE(pointInside(JPH::Vec3(0.f, 0.f, -3.4f)));
        EXPECT_TRUE(pointInside(JPH::Vec3(0.f, 16.8f, 0.2f)));
        EXPECT_TRUE(pointInside(JPH::Vec3(0.f, -16.8f, 0.2f)));

        // Real Jolt simulation: kick the platter along +Y (short axis, matching Falanaamo's Platter 2)
        // with 2 small rings seated inside the basin and verify the platter transfers momentum to them!
        MWPhysics::JoltBPLayerInterface bpInterface;
        MWPhysics::JoltObjectLayerPairFilter pairFilter;
        MWPhysics::JoltObjectVsBroadPhaseLayerFilter vsBpFilter(bpInterface, pairFilter);
        JPH::PhysicsSystem world;
        world.Init(256, 0, 256, 256, bpInterface, vsBpFilter, pairFilter);
        world.SetGravity(JPH::Vec3(0.f, 0.f, -981.f));
        JPH::TempAllocatorImpl tempAlloc(2 * 1024 * 1024);
        JPH::JobSystemSingleThreaded jobs(64);
        auto& bi = world.GetBodyInterface();

        // Static counter top at Z = 192.89
        JPH::BodyCreationSettings counterSet(new JPH::BoxShape(JPH::Vec3(100.f, 100.f, 5.f)),
            JPH::RVec3(0.0, 0.0, 187.89), JPH::Quat::sIdentity(), JPH::EMotionType::Static, MWPhysics::ObjectLayers::WORLD);
        bi.CreateAndAddBody(counterSet, JPH::EActivation::DontActivate);

        // Platter sitting on counter (origin Z = 196.90 -> bottom = 192.89, inner floor = 194.08)
        JPH::BodyCreationSettings platterSet(platterShape, JPH::RVec3(0.0, 0.0, 196.90), JPH::Quat::sIdentity(),
            JPH::EMotionType::Dynamic, MWPhysics::ObjectLayers::PROP);
        platterSet.mMotionQuality = JPH::EMotionQuality::LinearCast;
        platterSet.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        platterSet.mMassPropertiesOverride.mMass = 2.0f;
        const JPH::BodyID platterId = bi.CreateAndAddBody(platterSet, JPH::EActivation::Activate);

        // Two small rings seated inside the platter basin (matching C_Ring_common04 height ~1.06u)
        JPH::ShapeRefC ringShape = new JPH::BoxShape(JPH::Vec3(1.88f, 1.88f, 0.53f), 0.05f);
        JPH::BodyCreationSettings r1Set(ringShape, JPH::RVec3(-11.0, 0.5, 194.65), JPH::Quat::sIdentity(),
            JPH::EMotionType::Dynamic, MWPhysics::ObjectLayers::PROP);
        r1Set.mMotionQuality = JPH::EMotionQuality::LinearCast;
        r1Set.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        r1Set.mMassPropertiesOverride.mMass = 0.25f;
        const JPH::BodyID r1 = bi.CreateAndAddBody(r1Set, JPH::EActivation::Activate);

        JPH::BodyCreationSettings r2Set(ringShape, JPH::RVec3(14.0, -4.0, 194.65), JPH::Quat::sIdentity(),
            JPH::EMotionType::Dynamic, MWPhysics::ObjectLayers::PROP);
        r2Set.mMotionQuality = JPH::EMotionQuality::LinearCast;
        r2Set.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        r2Set.mMassPropertiesOverride.mMass = 0.25f;
        const JPH::BodyID r2 = bi.CreateAndAddBody(r2Set, JPH::EActivation::Activate);

        // Kick platter across its short axis (+Y) with minKickZ=0.14 at 400 u/s
        bi.SetLinearVelocity(platterId, JPH::Vec3(0.f, 396.f, 56.f));
        for (int i = 0; i < 60; ++i)
            world.Update(1.f / 120.f, 2, &tempAlloc, &jobs);

        const JPH::RVec3 r1End = bi.GetPosition(r1);
        const JPH::RVec3 r2End = bi.GetPosition(r2);
        const float r1Horiz = std::hypot(float(r1End.GetX()) - (-11.f), float(r1End.GetY()) - 0.5f);
        const float r2Horiz = std::hypot(float(r2End.GetX()) - 14.f, float(r2End.GetY()) - (-4.f));
        EXPECT_GT(r1Horiz, 5.f);
        EXPECT_GT(r2Horiz, 5.f);
        // Rings must actually be carried forward along +Y with the kicked platter, not merely nudged.
        EXPECT_GT(float(r1End.GetY()), 20.f);
        EXPECT_GT(float(r2End.GetY()), 20.f);
    }

    TEST(ItemHull, ElongatedOctagonalPlatterHasWatertightSideWallsWithNoMidEdgeGaps)
    {
        // Exact elongated octagon topology of vanilla Morrowind Misc_Redware_Platter.nif:
        // vertices only at the 8 corners (no vertices at the midpoint of the long straight sides!).
        const std::array<std::pair<float, float>, 8> corners{ {
            { 16.f, 22.f }, { 32.f, 10.f }, { 32.f, -10.f }, { 16.f, -22.f },
            { -16.f, -22.f }, { -32.f, -10.f }, { -32.f, 10.f }, { -16.f, 22.f },
        } };
        std::vector<osg::Vec3f> verts;
        verts.emplace_back(0.f, 0.f, -4.0f);
        for (const auto& [cx, cy] : corners)
        {
            const float rimZ = std::abs(cx) > 25.f ? 3.7f : 1.5f;
            verts.emplace_back(cx * 0.72f, cy * 0.72f, -4.0f);
            verts.emplace_back(cx * 0.72f, cy * 0.72f, -2.8f);
            verts.emplace_back(cx * 0.92f, cy * 0.92f, -2.8f);
            verts.emplace_back(cx * 0.92f, cy * 0.92f, rimZ);
            verts.emplace_back(cx, cy, -3.1f);
            verts.emplace_back(cx, cy, rimZ);
        }

        JPH::AABox bounds;
        const JPH::ShapeRefC shape = MWPhysics::Object::itemHull(verts, 1.f, false, bounds);
        ASSERT_NE(shape.GetPtr(), nullptr);
        EXPECT_EQ(shape->GetSubType(), JPH::EShapeSubType::StaticCompound);

        const JPH::Vec3 com = shape->GetCenterOfMass();
        // Verify interior basin center is completely open.
        {
            JPH::AllHitCollisionCollector<JPH::CollidePointCollector> collector;
            shape->CollidePoint(JPH::Vec3(0.f, 0.f, -2.0f) - com, JPH::SubShapeIDCreator(), collector);
            EXPECT_TRUE(collector.mHits.empty());
        }
        // Cast horizontal rays every 5 degrees from the center at rim height (z = 0.0)
        // and verify EVERY direction hits a solid perimeter rim wall (zero side-wall gaps!).
        for (int deg = 0; deg < 360; deg += 5)
        {
            const float rad = float(deg) * (3.14159265f / 180.f);
            const JPH::Vec3 dir(std::cos(rad) * 45.f, std::sin(rad) * 45.f, 0.f);
            JPH::RayCast ray(JPH::Vec3(0.f, 0.f, 0.f) - com, dir);
            JPH::RayCastResult hit;
            const bool struck = shape->CastRay(ray, JPH::SubShapeIDCreator(), hit);
            EXPECT_TRUE(struck) << "Rim wall gap detected at angle " << deg << " deg";
        }
    }

    TEST(ProjectileShield, EmbeddedMissileEsmRotationMatchesFlightAcrossAllHeadingsAndPitches)
    {
        for (int yawDeg = -180; yawDeg < 180; yawDeg += 30)
        {
            for (int pitchDeg : { -90, -89, -75, -40, -15, 0, 15, 40, 75, 89, 90 })
            {
                const float yaw = float(yawDeg) * (3.14159265f / 180.f);
                const float pitch = float(pitchDeg) * (3.14159265f / 180.f);
                const float cp = std::cos(pitch);
                const osg::Vec3f dir(std::sin(yaw) * cp, std::cos(yaw) * cp, std::sin(pitch));
                osg::Vec3f right = dir ^ osg::Z_AXIS;
                if (right.normalize() < 1e-4f)
                    right = osg::X_AXIS;
                const osg::Vec3f up = right ^ dir;
                const osg::Matrixf mat(right.x(), right.y(), right.z(), 0.f, dir.x(), dir.y(), dir.z(), 0.f,
                    up.x(), up.y(), up.z(), 0.f, 0.f, 0.f, 0.f, 1.f);
                const osg::Vec3f angles = Misc::toEulerAnglesZYX(mat.getRotate());
                ASSERT_TRUE(std::isfinite(angles.x()) && std::isfinite(angles.y()) && std::isfinite(angles.z()))
                    << "Non-finite Euler angle at yaw=" << yawDeg << " pitch=" << pitchDeg;
                const float rot[3] = { angles.x(), angles.y(), angles.z() };
                const osg::Vec3f reconstructed = Misc::Convert::makeOsgQuat(rot) * osg::Vec3f(0.f, 1.f, 0.f);
                EXPECT_GT(reconstructed * dir, 0.9999f)
                    << "Mismatch at yaw=" << yawDeg << " pitch=" << pitchDeg;
            }
        }
    }

    TEST(SuperKick, TransferGuardsNonFiniteVelocitiesAndClamps)
    {
        const float nan = std::numeric_limits<float>::quiet_NaN();
        const float inf = std::numeric_limits<float>::infinity();
        const float huge = std::numeric_limits<float>::max();

        EXPECT_EQ(MWPhysics::SuperKick::transfer(JPH::Vec3(nan, 100.f, 0.f)), JPH::Vec3::sZero());
        EXPECT_EQ(MWPhysics::SuperKick::transfer(JPH::Vec3(inf, 0.f, 0.f)), JPH::Vec3::sZero());
        EXPECT_EQ(MWPhysics::SuperKick::transfer(JPH::Vec3(-inf, 50.f, 0.f)), JPH::Vec3::sZero());
        EXPECT_EQ(MWPhysics::SuperKick::transfer(JPH::Vec3(huge, huge, huge)), JPH::Vec3::sZero());

        const JPH::Vec3 moderate = MWPhysics::SuperKick::transfer(JPH::Vec3(100.f, 0.f, 0.f));
        EXPECT_NEAR(moderate.GetX(), 100.f * MWPhysics::SuperKick::MomentumShare, 1e-3f);
        const JPH::Vec3 clamped = MWPhysics::SuperKick::transfer(JPH::Vec3(10000.f, 0.f, 0.f));
        EXPECT_NEAR(clamped.Length(), MWPhysics::SuperKick::MaximumTransferSpeed, 1e-3f);
    }

    TEST(NavigatorStub, AddDoorObjectIsANoOp)
    {
        DetourNavigator::NavigatorStub stub;
        auto shape = Resource::makeInstance(std::make_shared<Resource::PhysicsShape>());
        DetourNavigator::DoorShapes door(shape, DetourNavigator::ObjectTransform{}, osg::Vec3f(), osg::Vec3f(0, 10, 0));
        stub.addObject(DetourNavigator::ObjectId(std::size_t{ 1 }), door, osg::Matrixd::identity(), nullptr);
        SUCCEED();
    }

    using namespace MWPhysics;

    TEST(Dismemberment, APlaneThroughAFoldedLegDoesNotSliceAnUnrelatedPatch)
    {
        // The leg crosses the plane at x=0. Its distal half has a split
        // UV seam. The belly and the other leg also cross the same plane.
        const std::vector<osg::Vec3f> vertices{ { -1, 0, 0 }, { -1, 1, 0 }, { 1, 0, 0 },
            { 1, 0, 0 }, { 2, 0, 0 }, { 2, 1, 0 }, { -1, 2, 0 }, { 1, 2, 0 }, { 1, 3, 0 },
            { -1, 4, 0 }, { 1, 4, 0 }, { -1, 5, 0 } };
        const std::vector<std::array<unsigned, 3>> triangles{ { 0, 1, 2 }, { 3, 4, 5 }, { 6, 7, 8 }, { 9, 10, 11 } };
        MWRender::CutIslands islands(vertices, triangles);
        std::vector<unsigned> regions(vertices.size());
        std::vector<float> weights(vertices.size());
        weights[2] = .35f;
        weights[3] = .35f;
        weights[4] = weights[5] = 1.f;
        weights[7] = .6f;
        islands.classify(vertices, {}, { 1, 0, 0 }, weights, 1, regions);
        std::fill(weights.begin(), weights.end(), 0.f);
        weights[10] = 1.f;
        islands.classify(vertices, {}, { -1, 0, 0 }, weights, 2, regions);
        EXPECT_EQ(regions, (std::vector<unsigned>{ 0, 0, 1, 1, 1, 1, 0, 0, 0, 0, 2, 0 }));
    }

    TEST(Dismemberment, MissingPawRimCannotDetachAProtectedTail)
    {
        const std::vector<osg::Vec3f> points{ { -1, 0, 0 }, { -1, 1, 0 }, { 1, 0, 0 },
            { 2, 0, 0 }, { 1, 1, 0 } };
        const std::vector<std::array<unsigned, 3>> faces{ { 0, 1, 2 }, { 2, 3, 4 } };
        const std::vector<float> weights{ 0, 0, 0, 1, 1 };
        const std::vector<unsigned> protectedRegions{ 1, 1, 1, 0, 0 };
        std::vector<unsigned> regions{ 0, 4, 0, 0, 0 };
        MWRender::CutIslands islands(points, faces);
        islands.classify(points, {}, { 1, 0, 0 }, weights, 1, regions, weights, protectedRegions);
        // The only path to the paw cuts a protected edge. Keep
        // existing assignments intact and let the caller retry a
        // neighbouring plane rather than detaching part of the tail.
        EXPECT_EQ(regions, (std::vector<unsigned>{ 0, 4, 0, 0, 0 }));
    }

    TEST(Dismemberment, ASharedEdgeWithinTheKneeCannotBecomeAWaistSeam)
    {
        // The tip of a folded leg lies across the cut, with a pair of
        // blended vertices also belonging to the adjacent thigh.
        const std::vector<osg::Vec3f> vertices{ { -2, 0, 0 }, { -2, 1, 0 }, { 1, 0, 0 },
            { 1, 1, 0 }, { -1, 2, 0 }, { 1, 2, 0 }, { 1, 3, 0 } };
        const std::vector<std::array<unsigned, 3>> faces{ { 0, 1, 2 }, { 1, 2, 3 }, { 4, 5, 6 } };
        MWRender::CutIslands islands(vertices, faces);
        const std::vector<float> weights{ 0, 0, .6f, .6f, 0, 1, 1 };
        const std::vector<unsigned> protectedRegions{ 64, 64, 64, 64, 0, 0, 0 };
        std::vector<unsigned> regions(vertices.size());
        islands.classify(vertices, {}, { 1, 0, 0 }, weights, 32, regions, {}, protectedRegions);
        EXPECT_EQ(regions, (std::vector<unsigned>{ 0, 0, 0, 0, 0, 32, 32 }));
    }

    TEST(Dismemberment, SharedHemIncludesPelvisWeightsButNotTwoBoots)
    {
        const std::vector<osg::Vec3f> points{ { -1, 0, -1 }, { -2, 0, -1 }, { -1, 0, 3 },
            { 1, 0, -1 }, { 2, 0, -1 }, { 1, 0, 3 }, { 0, 0, -1 }, { 0, 0, -1 } };
        const std::array<unsigned char, 8> sides{ 1, 1, 0, 2, 2, 0, 0, 0 };
        std::vector<std::array<unsigned, 3>> triangles{ { 0, 1, 2 }, { 3, 4, 5 }, { 2, 5, 6 } };
        const auto covered = [&] {
            MWRender::CutIslands islands(points, triangles);
            return islands.joinsShins(points, {}, { 0, 0, -1 }, sides);
        };
        EXPECT_FALSE(covered());
        triangles.push_back({ 0, 2, 6 });
        EXPECT_FALSE(covered());
        triangles.push_back({ 3, 5, 7 }); // UV duplicate of vertex 6
        EXPECT_TRUE(covered());
    }

    TEST(Dismemberment, AShoulderCanOwnVerticesOnBothSidesOfItsCut)
    {
        const std::array<osg::Vec3f, 4> points{ { { -1, 0, 0 }, { -1, 1, 0 }, { 1, 0, 0 }, { 1, 1, 0 } } };
        const std::array<std::array<unsigned, 3>, 2> faces{ { { 0, 1, 2 }, { 2, 1, 3 } } };
        const std::array<float, 4> arm{ .9f, .9f, 1.f, 1.f }, shoulder{ .9f, .9f, .8f, .8f };
        std::array<unsigned, 4> regions{};
        MWRender::CutIslands islands(points, faces);
        islands.classify(points, {}, { 1, 0, 0 }, arm, 4u, regions, shoulder);
        EXPECT_EQ(regions, (std::array<unsigned, 4>{ 0, 0, 4, 4 }));
    }

    TEST(Dismemberment, TheSectionLimitIsLocalAndScaledPerActor)
    {
        CreatureRig rig;
        rig.mParts.resize(4);
        const auto box = [&](int part, int parent, osg::Vec3f pos, osg::Vec3f half) {
            auto& p = rig.mParts[part];
            p.mParent = parent;
            p.mBindWorld.makeTranslate(pos);
            auto& hull = p.mHulls.emplace_back();
            for (float x : { -half.x(), half.x() })
                for (float y : { -half.y(), half.y() })
                    for (float z : { -half.z(), half.z() })
                        hull.mVertices.emplace_back(x, y, z);
        };
        box(0, -1, {}, { 50, 50, 50 });
        box(1, 0, { 0, 0, 15 }, { 48, 48, 40 });
        box(2, 1, { 0, 0, 90 }, { 150, 15, 20 });
        box(3, 1, { 0, 0, 42 }, { 5, 6, 12 });
        rig.mParts[3].mCenter = { 0, 0, -6 };
        rig.mAnimalCuts.mMask = 60;
        rig.mAnimalCuts.mJoints[5].mPart = 1;
        rig.mAnimalCuts.mJoints[4].mPart = 2;
        rig.mAnimalCuts.mJoints[3].mPart = rig.mAnimalCuts.mJoints[2].mPart = 3;
        const auto sections = CreatureSections::measure(rig);
        EXPECT_FLOAT_EQ(sections.mWidths[5], 100.f);
        EXPECT_NEAR(sections.mWidths[4], 30.f, .001f);
        EXPECT_NEAR(sections.mWidths[2], 10.f, .001f);
        EXPECT_EQ(sections.available(.5f) & 60u, 60u);
        EXPECT_EQ(sections.available(1.f) & 60u, 28u);
        EXPECT_EQ(sections.available(3.f) & 60u, 12u);
        EXPECT_EQ(sections.available(8.f) & 60u, 0u);
        // The elbow pivot and the centre of mass both fall in a gap.
        // A missing plane must not turn a scaled-up limb into a free cut.
        rig.mParts[3].mHulls.clear();
        rig.mParts[3].mCenter = {};
        for (float z : { -24.f, 24.f })
        {
            box(3, 1, { 0, 0, 42 }, { 5, 6, 8 });
            for (auto& vertex : rig.mParts[3].mHulls.back().mVertices)
                vertex.z() += z;
        }
        const auto compound = CreatureSections::measure(rig);
        EXPECT_NEAR(compound.mWidths[2], 10.f, .001f);
        EXPECT_EQ(compound.available(8.f) & 12u, 0u);
        CreatureSections asymmetric;
        asymmetric.mWidths = { 20, 80, 72, 72, 50, 50 };
        EXPECT_EQ(asymmetric.available(1.f), 60u);
        asymmetric.mSharedHem = true;
        EXPECT_EQ(asymmetric.available(.1f), 60u);
    }

    TEST(Dismemberment, ShortTrunkFitsTheWaistBetweenTheTwoPairsOfLegs)
    {
        CreatureRig rig;
        rig.mParts.resize(6);
        rig.mAnimalCuts.mMask = 47;
        rig.mAnimalCuts.mJoints[5] = { 1, "Hips", "Chest" };
        rig.mParts[1].mParent = 0;
        const auto fit = [&](float back, float front, float scale) {
            rig.mBind["hips"].mWorld.makeTranslate(0, -8 * scale, 0);
            rig.mBind["chest"].mWorld.makeTranslate(0, 22 * scale, 0);
            for (int i = 0; i < 4; ++i)
            {
                auto& part = rig.mParts[i + 2];
                part.mParent = i < 2 ? 0 : 1;
                part.mBindWorld.makeTranslate((i % 2 ? -5 : 5) * scale, (i < 2 ? back : front) * scale, -6 * scale);
                rig.mAnimalCuts.mJoints[i].mPart = i + 2;
            }
            return CreatureSections::measure(rig).mWaistFit;
        };
        EXPECT_FALSE(fit(-14, 14, 1));
        EXPECT_FALSE(fit(2, 1, 1));
        const auto narrow = fit(-4, 1, 1);
        ASSERT_TRUE(narrow);
        EXPECT_FLOAT_EQ(narrow->mOffset, 0);
        const auto offset = fit(-12, 1, 1);
        ASSERT_TRUE(offset);
        EXPECT_GT(offset->mOffset, -12);
        EXPECT_LT(offset->mOffset, -3);
        EXPECT_NEAR(offset->mNormal.y(), 1.f, .00001f);
        const auto scaled = fit(-12, 1, 3);
        ASSERT_TRUE(scaled);
        EXPECT_NEAR(scaled->mOffset, 3.f * offset->mOffset, .0001f);
    }

    TEST(Dismemberment, ALowChinCannotMoveTheCutBelowTheNeckPivot)
    {
        using MWRender::AnatomicalCutPlane;
        // A helmeted Imperial guard. Slicing halfway between the bottom of
        // the clothing and the chin used to include a ring of the shoulders.
        constexpr float length = 5.00606f;
        constexpr float first = AnatomicalCutPlane::minimumDistance(length);
        constexpr float chin = 2.43497f;
        const float distance = AnatomicalCutPlane::initialDistance(length, -3.2f, -10.f, chin, first);
        EXPECT_GE(distance, first);
        EXPECT_LT(distance, chin - .05f);
        EXPECT_FLOAT_EQ(AnatomicalCutPlane::initialDistance(length, -3.2f, -10.f, length, first), length * .5f);

        const osg::Vec3f axis(0, 0, 1);
        AnatomicalCutPlane plane;
        const auto fit = [&](float limit) {
            return MWRender::selectAnatomicalCutPlane({}, axis * length, axis, axis, { 1, 0, 0 }, {},
                { -axis * 3.2f, axis * 9.67f }, { axis * limit }, plane, {}, nullptr, first);
        };
        ASSERT_TRUE(fit(chin));
        EXPECT_GE(plane.distance, first);
        EXPECT_LT(plane.distance, chin - .05f);
        EXPECT_FALSE(fit(first));
    }

    TEST(Dismemberment, HunchedSpineLeavesTheKneesAndShouldersClear)
    {
        CreatureRig rig;
        const auto pivot = [&](const char* name, osg::Vec3f position) {
            rig.mBind[name].mWorld.makeTranslate(position);
        };
        pivot("bip01 pelvis", {});
        pivot("bip01 spine1", { 0, 0, 15 });
        pivot("bip01 neck1", { 0, 30, 30 });
        pivot("bip01 head", { 0, 40, 30 });
        pivot("bip01 l calf", { -8, 28, -10 });
        const auto sections = CreatureSections::measure(rig);
        ASSERT_TRUE(sections.mNeckFit);
        ASSERT_TRUE(sections.mWaistFit);
        const auto& neck = *sections.mNeckFit;
        EXPECT_GT(neck.mNormal * osg::Vec3f(0, 10, 0), neck.mOffset);
        EXPECT_LT(neck.mNormal * osg::Vec3f(15, 8, -8), neck.mOffset);
        EXPECT_LT(sections.mWaistFit->mNormal * osg::Vec3f(-8, 28, -25), -5.f);
        // A quadruped can have the same Bip01 aliases as this biped.
        // Its own joint map must take precedence, even with no neck cut.
        rig.mAnimalCuts.mMask = 3;
        const auto animal = CreatureSections::measure(rig);
        EXPECT_FALSE(animal.mNeckFit);
        EXPECT_FALSE(animal.mWaistFit);
        rig.mAnimalCuts.mMask = 0;
        rig.mBind.erase("bip01 neck1");
        const auto missing = CreatureSections::measure(rig);
        EXPECT_FALSE(missing.mNeckFit);
        EXPECT_FALSE(missing.mWaistFit);
        pivot("bip01 neck1", { 0, 0, 40 });
        pivot("bip01 head", { 0, 0, 50 });
        const auto upright = CreatureSections::measure(rig);
        EXPECT_FALSE(upright.mNeckFit);
        EXPECT_FALSE(upright.mWaistFit);
    }

    TEST(Dismemberment, AHighShoulderReservesTheLowerNeckForTheTorso)
    {
        CreatureRig rig;
        rig.mBind["bip01 pelvis"].mWorld.makeTranslate(0, 0, 64);
        rig.mBind["bip01 neck"].mWorld.makeTranslate(0, 11, 102);
        rig.mBind["bip01 head"].mWorld.makeTranslate(0, 15, 119);
        rig.mBind["bip01 l upperarm"].mWorld.makeTranslate(-8, 12, 114);
        rig.mBind["bip01 r upperarm"].mWorld.makeTranslate(9, 14, 116);
        const auto fit = CreatureSections::measure(rig).mNeckFit;
        ASSERT_TRUE(fit);
        EXPECT_LT(fit->mNormal * osg::Vec3f(9, 3, 14), fit->mOffset);
        EXPECT_GT(fit->mNormal * osg::Vec3f(0, 4, 17), fit->mOffset);
        for (auto name : { "bip01 l upperarm", "bip01 r upperarm" })
            rig.mBind[name].mWorld.makeTranslate(0, 11, 99);
        EXPECT_FALSE(CreatureSections::measure(rig).mNeckFit);
    }

    TEST(Dismemberment, AShortFemurLimitsWaistVariationBeforeASeparateKneeCut)
    {
        CreatureRig rig;
        // The Vermai uses Spjne1 for the belt, with the knees very
        // close to it even though the lower legs point straight down.
        rig.mBind["bip01 pelvis"].mWorld.makeTranslate(0, -4, 65);
        rig.mBind["bip01 spjne1"].mWorld.makeTranslate(0, 0, 71);
        rig.mBind["bip01 neck"].mWorld.makeTranslate(0, 11, 102);
        auto& knee = rig.mBind["bip01 r calf"].mWorld;
        knee.makeTranslate(8, 3, 62);
        const auto fit = CreatureSections::measure(rig).mWaistFit;
        ASSERT_TRUE(fit);
        EXPECT_FLOAT_EQ(fit->mOffset, 0.f);
        EXPECT_LT(fit->mNormal * osg::Vec3f(8, 3, -9), -6.f);
        knee.makeTranslate(8, 3, 42);
        EXPECT_FALSE(CreatureSections::measure(rig).mWaistFit);
    }

    TEST(Dismemberment, OneSwingUsesOneWorldPlaneEvenOnFoldedLegs)
    {
        using MWRender::CutVariation;
        for (const float facing : { -1.f, 1.f })
        {
            const CutVariation::Shaft left{ { 7312, -435, 37 }, { 0, 0, -1 }, 26 };
            const CutVariation::Shaft right{ { 7328, -430, 37 }, { 0, .6f, -.8f * facing }, 21 };
            for (unsigned seed = 0; seed < 100; ++seed)
            {
                const auto sample = CutVariation::sample(seed, 3);
                const float f = .15f + sample.height * .08f;
                std::array<osg::Vec3f, 2> normals;
                std::array<float, 2> distances;
                ASSERT_TRUE(sample.paired(left, right, f, .23f, normals, distances));
                EXPECT_NEAR(std::abs(normals[0] * normals[1]), 1.f, 1e-5f);
                const auto center = left.pivot + normals[0] * distances[0];
                unsigned i = 0;
                for (const auto& shaft : { left, right })
                {
                    const auto intersection = shaft.pivot + shaft.axis * (shaft.length * f);
                    EXPECT_GT(normals[i] * shaft.axis, 0.f);
                    EXPECT_NEAR((intersection - center) * normals[0], 0.f, .001f);
                    EXPECT_NEAR((intersection - shaft.pivot) * normals[i], distances[i], .001f);
                    ++i;
                }
            }
        }
    }

    TEST(Dismemberment, BoundedVariationIsStableUntilANewJointIsCut)
    {
        using Geometry = MWRender::LimbSeveringGeometry;
        for (const unsigned bit : { 1u, 2u, 4u, 8u, 16u, 32u })
        {
            float least = 100.f, greatest = -100.f, tilt = 0.f;
            for (unsigned seed = 1; seed <= 64; ++seed)
            {
                std::vector<Geometry::Cut> cuts(1);
                auto& cut = cuts.front();
                cut.bit = bit;
                cut.normal.set(0, 0, 1);
                cut.distance = bit == 32 ? 0.f : bit < 4 ? 2.f : 10.f;
                cut.length = 20;
                auto repeated = cuts;
                ASSERT_TRUE(Geometry::placeCuts(cuts, bit, seed, 1, 0, 1, false));
                ASSERT_TRUE(Geometry::placeCuts(repeated, bit, seed, 1, 0, 1, false));
                EXPECT_EQ(cut.normal, repeated.front().normal);
                EXPECT_EQ(cut.distance, repeated.front().distance);
                EXPECT_GE(cut.normal.z(), .97f);
                EXPECT_TRUE(cut.frame.valid());
                least = std::min(least, cut.distance);
                greatest = std::max(greatest, cut.distance);
                tilt = std::max(tilt, std::abs(cut.normal.x()));
                ASSERT_TRUE(Geometry::placeCuts(cuts, bit == 4 ? 8 : 4, seed + 1, 1, 0, 1, false));
                EXPECT_EQ(cut.normal, repeated.front().normal);
                EXPECT_EQ(cut.distance, repeated.front().distance);
            }
            EXPECT_GT(tilt, .08f);
            EXPECT_GT(greatest - least, 1.f);
        }
    }

    TEST(Dismemberment, FreshAndRestoredCutsUseExactlyTheSamePlaneOnABentJoint)
    {
        using Geometry = MWRender::LimbSeveringGeometry;
        std::vector<Geometry::Cut> cuts(1);
        auto& cut = cuts.front();
        cut.bit = 8;
        cut.parentWorld.makeRotate(.73f, osg::Vec3f(.1f, 1.f, -.6f));
        cut.childWorld.makeTranslate(12.f, -5.f, 31.f);
        cut.normal.set(0, 0, 1);
        cut.distance = 9.f;
        cut.length = 20.f;
        ASSERT_TRUE(Geometry::placeCuts(cuts, cut.bit, 53, 1, 0, 1, false));
        auto normal = osg::Matrixf::transform3x3(cut.frame.normalInParent, cut.parentWorld);
        normal.normalize();
        EXPECT_EQ(cut.normal, normal);
        EXPECT_EQ(cut.center, osg::Vec3f(cut.childWorld.getTrans() + normal * cut.frame.distance));
    }

    TEST(Dismemberment, JointPlanesRoundTripWithTheirOwnReferenceFrames)
    {
        using MWRender::CutLayout;
        for (unsigned mask = 1; mask <= CutLayout::All; ++mask)
        {
            CutLayout layout;
            layout.mask = mask;
            for (unsigned bit = 1; bit <= CutLayout::Waist; bit <<= 1)
            {
                layout[bit].normalInParent = osg::Vec3f(0, .6f, .8f);
                layout[bit].distance = (bit - 3.5f) * .125f;
                layout[bit].childInParent.makeTranslate(2.f, -3.f, float(bit));
            }
            const auto data = layout.encode();
            ASSERT_FALSE(data.empty());
            const auto loaded = CutLayout::decode(data, mask);
            ASSERT_TRUE(loaded);
            EXPECT_EQ(data, loaded->encode());
            EXPECT_FALSE(CutLayout::decode(data, mask ^ 1));
            EXPECT_FALSE(CutLayout::decode(data.substr(0, data.size() - 1), mask));
            EXPECT_FALSE(CutLayout::decode(data + "?", mask));
            auto bad = data;
            bad.replace(5, 4, 4, char(255));
            EXPECT_FALSE(CutLayout::decode(bad, mask));
        }
    }

    TEST(Dismemberment, FragmentPoseIncludesSpineAndHeadEvenWithoutLimbs)
    {
        using namespace LimbSevering;
        const auto frame = JPH::RMat44::sTranslation(JPH::RVec3(3746, -672, 8));
        const std::vector<JPH::RMat44> parts{ frame, frame, frame };
        for (unsigned mask = 1; mask <= 63; ++mask)
        {
            const auto pose = encodePose(mask, parts, frame, Orientation::FragmentBone);
            ASSERT_TRUE(decodePose(pose, mask, parts.size(), frame, Orientation::FragmentBone));
            EXPECT_FALSE(decodePose(pose, mask ^ 1, parts.size(), frame, Orientation::FragmentBone));
            EXPECT_FALSE(decodePose(pose, mask, parts.size() + 1, frame, Orientation::FragmentBone));
            EXPECT_FALSE(decodePose(pose, mask, parts.size(), frame, Orientation::Bone));
            EXPECT_FALSE(decodePose(pose, mask, parts.size(), frame));
        }
        EXPECT_TRUE(encodePose(64, parts, frame, Orientation::FragmentBone).empty());
    }

    TEST(Dismemberment, EveryCutOrderPreservesPreviousIslands)
    {
        // Pelvis, chest, head, upper arms, forearms, thighs, calves.
        constexpr std::array<int, 11> parent{ -1, 0, 1, 1, 3, 1, 5, 0, 7, 0, 9 };
        constexpr std::array<unsigned, 6> roots{ 8, 10, 3, 5, 1, 2 };
        std::array<unsigned, 6> order{ 1, 2, 3, 4, 5, 6 };
        do
        {
            std::vector<unsigned> live(parent.size(), 0);
            for (const unsigned piece : order)
            {
                const auto root = roots[piece - 1];
                LimbSevering::Split split(live);
                split.separate(root, piece, [&](int part, int ancestor) {
                    while (part >= 0 && part != ancestor)
                        part = parent[part];
                    return part == ancestor;
                });
                ASSERT_TRUE(split.detached(root));
                for (std::size_t i = 0; i < parent.size(); ++i)
                {
                    ASSERT_EQ(split.affected(i), live[i] == live[root]);
                    if (!split.affected(i))
                    {
                        ASSERT_EQ(split.after[i], live[i]);
                    }
                }
                live = std::move(split.after);
            }
            ASSERT_EQ(live, (std::vector<unsigned>{ 0, 5, 6, 3, 3, 4, 4, 0, 1, 0, 2 }));
        } while (std::next_permutation(order.begin(), order.end()));
    }

    using JPH::Vec3;
    using JPH::RVec3;
    using JPH::Quat;

    TEST(PhysicsWorkers, AutomaticSelectionIncludesTheCallingThread)
    {
        EXPECT_EQ(physicsWorkerCount(-1, 0), 1);
        EXPECT_EQ(physicsWorkerCount(-1, 1), 0);
        EXPECT_EQ(physicsWorkerCount(-1, 2), 1);
        EXPECT_EQ(physicsWorkerCount(-1, 4), 1);
        EXPECT_EQ(physicsWorkerCount(-1, 8), 3);
        EXPECT_EQ(physicsWorkerCount(-1, 16), 7);
        EXPECT_EQ(physicsWorkerCount(-1, 64), 7);
    }

    TEST(PhysicsWorkers, ExplicitSingleThreadedAndCustomSettingsArePreserved)
    {
        EXPECT_EQ(physicsWorkerCount(0, 0), 0);
        EXPECT_EQ(physicsWorkerCount(0, 32), 0);
        EXPECT_EQ(physicsWorkerCount(1, 32), 1);
        EXPECT_EQ(physicsWorkerCount(10, 16), 10);
        EXPECT_EQ(physicsWorkerCount(24, 4), 3);
    }

    class JoltWorld : public testing::Test
    {
    protected:
        PhysicsTaskScheduler mScheduler{ 1.f / 60 };
        JPH::PhysicsSystem& mWorld = mScheduler.world();
        JPH::JobSystemSingleThreaded mJobs{ JPH::cMaxPhysicsJobs };
        JPH::TempAllocatorMalloc mTemp;
        std::vector<JPH::Body*> mBodies;

        JPH::Body* add(const JPH::Shape* shape, RVec3 position, JPH::ObjectLayer layer)
        {
            const bool dynamic = ObjectLayers::isDynamicWorld(layer);
            const auto motion = dynamic ? JPH::EMotionType::Dynamic
                : layer == ObjectLayers::ACTOR ? JPH::EMotionType::Kinematic : JPH::EMotionType::Static;
            JPH::BodyCreationSettings settings(shape, position, Quat::sIdentity(), motion, layer);
            if (layer == ObjectLayers::PROP)
                configureProp(settings, 2.f, false);
            else if (dynamic)
                configureDynamicBody(settings, 1.f);
            auto* body = mScheduler.createPhysicsBody(settings);
            mScheduler.addCollisionObject(body, dynamic);
            mBodies.push_back(body);
            return body;
        }

        void expectLegacyHalfLift(float chest, float hand, float lift)
        {
            std::vector<JPH::Body*> parts;
            for (float z : { chest, hand })
            {
                JPH::BodyCreationSettings settings(new JPH::SphereShape(4), RVec3(0, 0, z), Quat::sIdentity(),
                    JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
                configureDynamicBody(settings, 1.f);
                auto* body = mScheduler.createPhysicsBody(settings);
                mBodies.push_back(body);
                parts.push_back(body);
            }
            mScheduler.addRagdollBodies(parts, {}, nullptr, Vec3::sZero(), RagdollStart::Saved);
            mScheduler.sleepRagdollBodies(parts);
            mScheduler.fitFragment(parts, PhysicsTaskScheduler::FragmentFit::LegacyAnchor);
            for (const auto* body : parts)
                EXPECT_EQ(body->IsActive(), lift > 0.f);
            EXPECT_NEAR(parts.front()->GetPosition().GetZ(), chest + lift, .01);
            EXPECT_NEAR(parts.back()->GetPosition().GetZ(), hand + lift, .01);
            EXPECT_TRUE(parts.front()->GetLinearVelocity().IsNearZero());
            EXPECT_TRUE(parts.back()->GetLinearVelocity().IsNearZero());
            mScheduler.removeRagdollBodies(parts, {}, nullptr);
        }

        void step(int count = 1, float dt = 1.f / 120)
        {
            for (int i = 0; i < count; ++i)
                ASSERT_EQ(mWorld.Update(dt, 1, &mTemp, &mJobs), JPH::EPhysicsUpdateError::None);
        }

        void TearDown() override
        {
            for (auto* body : mBodies)
                mScheduler.destroyCollisionObject(body);
        }
    };

    TEST_F(JoltWorld, LooseAnimatedMeshSettlesOnSceneryWithoutSupportingTheCorpse)
    {
        const JoltObjectLayerPairFilter pairs;
        EXPECT_EQ(Layers::group(ObjectLayers::LOOSE_MESH), 0);
        for (const auto other : { ObjectLayers::WORLD, ObjectLayers::RIGID_SURFACE, ObjectLayers::HEIGHTMAP, ObjectLayers::DOOR })
        {
            EXPECT_TRUE(pairs.ShouldCollide(ObjectLayers::LOOSE_MESH, other));
            EXPECT_TRUE(pairs.ShouldCollide(other, ObjectLayers::LOOSE_MESH));
        }
        for (const auto other : { ObjectLayers::ACTOR, ObjectLayers::FOOT, ObjectLayers::SLIDING_FOOT, ObjectLayers::PROP, ObjectLayers::RAGDOLL,
                 ObjectLayers::LOOSE_MESH, ObjectLayers::PROJECTILE, ObjectLayers::MOVEMENT_HULL, ObjectLayers::WATER })
        {
            EXPECT_FALSE(pairs.ShouldCollide(ObjectLayers::LOOSE_MESH, other));
            EXPECT_FALSE(pairs.ShouldCollide(other, ObjectLayers::LOOSE_MESH));
        }
        add(new JPH::BoxShape(Vec3(128, 128, 5)), RVec3(0, 0, -5), ObjectLayers::WORLD);
        auto* prop = add(new JPH::BoxShape(Vec3(32, 1, 1)), RVec3(0, 0, 12), ObjectLayers::LOOSE_MESH);
        auto* torso = add(new JPH::BoxShape(Vec3(6, 6, 4)), RVec3(0, 0, 30), ObjectLayers::RAGDOLL);
        step(240);
        EXPECT_NEAR(prop->GetPosition().GetZ(), 1.f, .3f);
        EXPECT_NEAR(torso->GetPosition().GetZ(), 4.f, .3f);
        EXPECT_FALSE(prop->IsActive());
        EXPECT_FALSE(torso->IsActive());
    }

    TEST(DynamicTransform, ContinuousWhenSlowMotionSwitchesToHalfSteps)
    {
        constexpr float tick = 1.f / 120.f;
        // Full tick pair [0, 2], then half tick pair [2, 3]. Five frames
        // per half tick should move the rendered point from 1 to 3 uniformly.
        for (int i = 0; i <= 5; ++i)
        {
            const float t = i / 5.f;
            EXPECT_NEAR(2 * dynamicsInterpolation(t * tick, 2 * tick, tick), 1.f + t, 1e-6f);
            EXPECT_NEAR(2 + dynamicsInterpolation(t * tick, tick, tick), 2.f + t, 1e-6f);
            EXPECT_NEAR(dynamicsInterpolation(t * tick, tick, tick * 2), t, 1e-6f);
        }
    }

    TEST_F(JoltWorld, LooseMeshInterpolatesAroundItsCenterBetweenDynamicsSteps)
    {
        struct NoStats : Misc::FrameStats
        {
            bool collectStats(const std::string&) const override { return false; }
            void setAttribute(unsigned int, const std::string&, double) override {}
        } stats;
        std::vector<Simulation> simulations;
        float accumulated = 0.f;
        const auto frame = [&](float dt) {
            accumulated += dt;
            mScheduler.applyQueuedMovements(dt, accumulated, simulations, Misc::FrameClock::now(), 1, stats);
        };
        const Vec3 offset(3, -2, 1);
        auto* hand = add(new JPH::RotatedTranslatedShape(offset, Quat::sIdentity(), new JPH::BoxShape(Vec3(3, 2, 1))),
            RVec3(10, 20, 50), ObjectLayers::LOOSE_MESH);
        const auto start = hand->GetCenterOfMassTransform();
        mScheduler.bodies().SetLinearAndAngularVelocity(hand->GetID(), Vec3(56, 44, 52), Vec3(5, 8, 2));
        constexpr float stepDt = 1.f / 120.f;
        frame(stepDt);
        const auto end = hand->GetCenterOfMassTransform();
        ASSERT_GT((end.GetTranslation() - start.GetTranslation()).Length(), .5f);
        for (int i = 0; i < 5; ++i)
        {
            if (i > 0)
                frame(stepDt / 5);
            const float alpha = i / 5.f;
            const auto pose = mScheduler.renderedLooseMeshTransform(*hand);
            const auto center = start.GetTranslation() + (end.GetTranslation() - start.GetTranslation()) * alpha;
            const auto rotation = start.GetQuaternion().SLERP(end.GetQuaternion(), alpha);
            EXPECT_LT((pose * offset - center).Length(), .0001f);
            EXPECT_LT((pose.GetAxisX() - rotation * Vec3::sAxisX()).Length(), .0001f);
            EXPECT_EQ(hand->GetCenterOfMassTransform(), end);
        }
        mScheduler.bodies().DeactivateBody(hand->GetID());
        EXPECT_EQ(mScheduler.renderedLooseMeshTransform(*hand), hand->GetWorldTransform());
        mScheduler.destroyCollisionObject(hand);
        mBodies.pop_back();
        EXPECT_FALSE(mScheduler.hasTrackedDynamics());
    }

    TEST_F(JoltWorld, PublishSleepingPropOnceAndRefreshItOnWakeOrExternalMove)
    {
        MWClass::Miscellaneous::registerSelf();
        ESM::Miscellaneous item;
        item.blank();
        item.mId = ESM::RefId::stringRefId("test_item");
        ESM::CellRef ref;
        ref.blank();
        ref.mRefID = item.mId;
        MWWorld::LiveCellRef<ESM::Miscellaneous> live(ref, &item);
        auto source = std::make_shared<Resource::PhysicsShape>();
        source->mCollisionShape = new JPH::BoxShape(Vec3(1, 2, 3));
        auto object = std::make_shared<Object>(
            MWWorld::Ptr(&live), Resource::makeInstance(source), osg::Quat(), Layers::WORLD, &mScheduler);
        mScheduler.addSleepingProp(object, {}, 2.f);
        EXPECT_EQ(mScheduler.readDynamicObjectTransforms().size(), 1u);
        EXPECT_TRUE(mScheduler.readDynamicObjectTransforms().empty());

        const auto id = object->getPhysicsBody();
        auto& bodies = mWorld.GetBodyInterface();
        const RVec3 destination(512, -331, 42);
        bodies.SetPosition(id, destination, JPH::EActivation::DontActivate);
        const auto moved = mScheduler.readDynamicObjectTransforms();
        ASSERT_EQ(moved.size(), 1u);
        EXPECT_TRUE(moved.front().authoritativeChanged);
        EXPECT_EQ(moved.front().rendered.GetTranslation(), destination);
        EXPECT_TRUE(mScheduler.readDynamicObjectTransforms().empty());

        mScheduler.wakeDynamicProp(object);
        EXPECT_EQ(mScheduler.readDynamicObjectTransforms().size(), 1u);
        bodies.SetPosition(id, RVec3(50, 20, 10), JPH::EActivation::Activate);
        bodies.DeactivateBody(id);
        const auto last = mScheduler.readDynamicObjectTransforms();
        ASSERT_EQ(last.size(), 1u);
        EXPECT_EQ(last.front().authoritative, last.front().rendered);
        EXPECT_EQ(last.front().rendered.GetTranslation(), RVec3(50, 20, 10));
        EXPECT_TRUE(mScheduler.readDynamicObjectTransforms().empty());
    }

    TEST(DynamicItemRender, OffsetRootFollowsTheRotatingCenterOfMass)
    {
        const RVec3 center(12, -30, 5);
        const Vec3 offset(11, -9, 6);
        DynamicTransformHistory history(JPH::RMat44::sTranslation(center));
        const auto end = JPH::RMat44::sRotationTranslation(Quat::sRotation(Vec3::sAxisZ(), JPH::JPH_PI / 2), center);
        history.advance(end);
        for (int i = 0; i <= 10; ++i)
        {
            const float alpha = i / 10.f;
            const auto pose = dynamicItemRoot(history.rendered(alpha), offset, 1.7f);
            EXPECT_LT((pose * (offset * 1.7f) - center).Length(), .001);
            EXPECT_LT((pose.Multiply3x3(Vec3::sAxisX())
                - Quat::sRotation(Vec3::sAxisZ(), alpha * JPH::JPH_PI / 2) * Vec3::sAxisX()).Length(), .001);
            EXPECT_EQ(history.current(), end);
        }
        history.reset(end);
        EXPECT_EQ(history.rendered(0.f), end);
    }

    TEST_F(JoltWorld, ReleasedItemExcludesAllGripContactsUntilTheShapesSeparate)
    {
        JPH::StaticCompoundShapeSettings parts;
        for (const float x : { -3.f, 3.f })
            parts.AddShape(Vec3(x, 0, 0), Quat::sIdentity(), new JPH::SphereShape(2));
        const auto shape = parts.Create();
        ASSERT_FALSE(shape.HasError());
        auto* grip = add(shape.Get(), RVec3(0, 0, 0), ObjectLayers::RAGDOLL);
        auto* item = add(new JPH::BoxShape(Vec3(6, 2, 1)), RVec3(0, 3, 2.65), ObjectLayers::PROP);
        mWorld.SetGravity(Vec3::sZero());
        auto& events = static_cast<ContactEvents&>(*mWorld.GetContactListener());
        // Each lobe touches the edge of the box. Both hits are delayed
        // until the internal edge collector flushes this compound pair.
        events.exclude(mWorld, *item, *grip, .05f);
        ASSERT_NE(mWorld.GetSimShapeFilter(), nullptr);
        EXPECT_TRUE(events.excluded(*grip, *item));
        step();
        EXPECT_FALSE(mWorld.WereBodiesInContact(item->GetID(), grip->GetID()));
        EXPECT_NEAR(item->GetPosition().GetZ(), 2.65, .001);
        events.expireExclusions(mWorld, .1f);
        EXPECT_TRUE(events.excluded(*item, *grip));

        auto& bodies = mWorld.GetBodyInterface();
        bodies.SetPosition(item->GetID(), RVec3(0, 0, 3.25), JPH::EActivation::Activate);
        step();
        events.expireExclusions(mWorld, .01f);
        EXPECT_FALSE(events.excluded(*grip, *item));
        EXPECT_EQ(mWorld.GetSimShapeFilter(), nullptr);
        EXPECT_TRUE(item->IsCollisionCacheInvalid());
        bodies.SetLinearVelocity(item->GetID(), Vec3(0, 0, -120));
        step();
        EXPECT_TRUE(mWorld.WereBodiesInContact(item->GetID(), grip->GetID()));
    }

    std::shared_ptr<ESM::ReleasedEquipmentState> releasedWeapon()
    {
        auto release = std::make_shared<ESM::ReleasedEquipmentState>();
        release->mMass = 3.f;
        auto& drawable = release->mDrawables.emplace_back();
        for (float x : { -1.f, 1.f })
            for (float y : { -1.f, 1.f })
                for (float z : { -12.f, 12.f })
                    drawable.mVertices.push_back({ x, y, z });
        return release;
    }

    TEST_F(JoltWorld, ThinItemPaddingRebuildsTheHullWithoutLoweringTheRestingFace)
    {
        std::vector<osg::Vec3f> vertices;
        for (float x : { -20.f, 20.f })
            for (float y : { -3.f, 3.f })
                for (float z : { 0.f, 0.1f })
                    vertices.emplace_back(x, y, z);

        for (bool released : { false, true })
        {
            JPH::AABox bounds;
            const auto shape = mScheduler.getItemHull(vertices, 1.f, released, bounds);
            ASSERT_NE(shape.GetPtr(), nullptr);
            // Jolt reports local bounds relative to the center of mass.
            auto box = shape->GetLocalBounds();
            box.Translate(shape->GetCenterOfMass());
            EXPECT_NEAR(box.mMin.GetZ(), 0.f, 0.001f);
            EXPECT_NEAR(box.mMax.GetZ(), 2.f, 0.001f);
        }
    }

    TEST_F(JoltWorld, ItemHullReuseRequiresMatchingVerticesScaleAndReleaseMode)
    {
        std::vector<osg::Vec3f> vertices{ { 0, 0, 0 }, { 10, 0, 0 }, { 0, 10, 0 }, { 0, 0, 10 } };
        JPH::AABox bounds;
        const auto first = mScheduler.getItemHull(vertices, 1.f, false, bounds);
        ASSERT_NE(first.GetPtr(), nullptr);
        const auto copy = vertices;
        JPH::AABox restored;
        EXPECT_EQ(mScheduler.getItemHull(copy, 1.f, false, restored).GetPtr(), first.GetPtr());
        EXPECT_EQ(restored.mMin, bounds.mMin);
        EXPECT_EQ(restored.mMax, bounds.mMax);
        JPH::AABox scaled;
        EXPECT_NE(mScheduler.getItemHull(vertices, 2.f, false, scaled).GetPtr(), first.GetPtr());
        EXPECT_FLOAT_EQ(scaled.mMax.GetX(), 20.f);
        JPH::AABox released;
        EXPECT_NE(mScheduler.getItemHull(vertices, 1.f, true, released).GetPtr(), first.GetPtr());
        vertices[1].x() = 12.f;
        JPH::AABox changed;
        EXPECT_NE(mScheduler.getItemHull(vertices, 1.f, false, changed).GetPtr(), first.GetPtr());
        EXPECT_FLOAT_EQ(changed.mMax.GetX(), 12.f);
    }

    TEST_F(JoltWorld, ReleasedHullMatchesOnlyTheCapturedPoseAndScale)
    {
        MWClass::Miscellaneous::registerSelf();
        ESM::Miscellaneous item;
        item.blank();
        item.mId = ESM::RefId::stringRefId("dropped_weapon");
        ESM::CellRef ref;
        ref.blank();
        ref.mRefID = item.mId;
        MWWorld::LiveCellRef<ESM::Miscellaneous> live(ref, &item);
        auto source = std::make_shared<Resource::PhysicsShape>();
        source->mCollisionShape = new JPH::BoxShape(Vec3(1, 1, 12));
        auto object = std::make_shared<Object>(
            MWWorld::Ptr(&live), Resource::makeInstance(source), osg::Quat(), Layers::WORLD, &mScheduler);

        auto invalid = releasedWeapon();
        invalid->mDrawables.front().mVertices.clear();
        const auto failed = mScheduler.prepareReleasedEquipment(invalid, 1.f);
        auto release = releasedWeapon();
        release->mDrawables.front().mTransform[12] = 5.f;
        const auto differentScale = mScheduler.prepareReleasedEquipment(release, 2.f);
        EXPECT_THROW(mScheduler.addReleasedObject(object, *invalid), std::runtime_error);
        ASSERT_FALSE(object->isDynamic());
        mScheduler.addReleasedObject(object, *release);
        const auto* shape = object->getCollisionObject()->GetShape();
        EXPECT_NEAR(shape->GetCenterOfMass().GetX(), 5.f, .01f);
        EXPECT_NEAR(shape->GetLocalBounds().GetExtent().GetZ(), 12.f, .01f);
    }

    TEST_F(JoltWorld, ReleasedWeaponHitsStandingActorWithoutStoppingMovement)
    {
        MWClass::Miscellaneous::registerSelf();
        ESM::Miscellaneous item;
        item.blank();
        item.mId = ESM::RefId::stringRefId("dropped_weapon");
        ESM::CellRef ref;
        ref.blank();
        ref.mRefID = item.mId;
        MWWorld::LiveCellRef<ESM::Miscellaneous> live(ref, &item);
        auto source = std::make_shared<Resource::PhysicsShape>();
        source->mCollisionShape = new JPH::BoxShape(Vec3(1, 1, 12));
        auto object = std::make_shared<Object>(
            MWWorld::Ptr(&live), Resource::makeInstance(source), osg::Quat(), Layers::WORLD, &mScheduler);
        const auto release = releasedWeapon();
        const auto pending = mScheduler.prepareReleasedEquipment(release, 1.f);
        mScheduler.addReleasedObject(object, *release);
        mWorld.SetGravity(Vec3::sZero());
        auto* actor = add(new JPH::BoxShape(Vec3(6, 6, 30)), RVec3(14, 0, 0), ObjectLayers::ACTOR);

        // A slide can continue across a loose weapon, while the reverse
        // motion must stop the weapon at the actor's near side.
        ActorTracer tracer;
        tracer.doTrace(actor->GetID(), { 14, 0, 0 }, { -14, 0, 0 }, &mWorld, CollisionMask_Default);
        EXPECT_EQ(tracer.mHitObject, nullptr);
        mScheduler.setReleasedObjectMotion(object, { 200, 0, 0 }, {}, {});
        step(16);
        const auto* weapon = object->getCollisionObject();
        EXPECT_NEAR(weapon->GetCenterOfMassPosition().GetX(), 7.f, .3f);
        EXPECT_LT(weapon->GetLinearVelocity().GetX(), 1.f);
    }

    TEST_F(JoltWorld, ReleasedItemCcdSkipsOnlyItsOwnerAndStopsAtTheNextActor)
    {
        auto* owner = add(new JPH::BoxShape(Vec3(.5f, 4, 4)), RVec3::sZero(), ObjectLayers::ACTOR);
        auto* next = add(new JPH::BoxShape(Vec3(.5f, 4, 4)), RVec3(6, 0, 0), ObjectLayers::ACTOR);
        const RVec3 start(-8, 0, 0);
        auto* item = add(new JPH::SphereShape(1), start, ObjectLayers::PROP);
        mWorld.SetGravity(Vec3::sZero());
        auto& events = static_cast<ContactEvents&>(*mWorld.GetContactListener());
        events.exclude(mWorld, *item, *owner, .1f);
        events.expireExclusions(mWorld, .05f);
        EXPECT_TRUE(events.excluded(*item, *owner));
        EXPECT_FALSE(events.excluded(*item, *next));
        item->SetLinearVelocity(Vec3(2160, 0, 0));
        step();
        EXPECT_NEAR(item->GetPosition().GetX(), 4.5, .2);
        events.expireExclusions(mWorld, .06f);
        EXPECT_FALSE(events.excluded(*item, *owner));
        mWorld.GetBodyInterface().SetPosition(item->GetID(), start, JPH::EActivation::Activate);
        item->SetLinearVelocity(Vec3(2160, 0, 0));
        step();
        EXPECT_NEAR(item->GetPosition().GetX(), -1.5, .2);
    }

    TEST_F(JoltWorld, InitialTangentialContactDoesNotBlockWalkingOrRecoil)
    {
        const auto* surface = add(new JPH::BoxShape(Vec3(128, 128, 5)), RVec3(0, 0, -5), ObjectLayers::WORLD);
        const auto blocks = [&](Vec3 normal, Vec3 motion, float fraction = 0.f) {
            ActorConvexCallback callback(JPH::BodyID(), &mWorld, RVec3::sZero(), RVec3::sZero(), 0.f, motion);
            callback.AddHit(JPH::ShapeCastResult(fraction, Vec3::sZero(), Vec3::sZero(), -normal, false,
                JPH::SubShapeID(), JPH::SubShapeID(), surface->GetID()));
            return callback.hasHit();
        };

        // Observed at the floor of Vivec, Arena Pit during player knockback.
        const Vec3 floor(2.3391e-8f, 2.32773e-7f, 1.f);
        const Vec3 wall(2.32773e-7f, 1.f, 0.f);
        for (const float distance : { .1f, 9.f, 200.f })
        {
            EXPECT_FALSE(blocks(floor, Vec3(-distance, 0, 0)));
            EXPECT_FALSE(blocks(wall, Vec3(-distance, 0, 0)));
            EXPECT_TRUE(blocks(floor, Vec3(0, 0, -distance)));
            EXPECT_TRUE(blocks(wall, Vec3(-distance, -.001f * distance, 0)));
        }
        EXPECT_TRUE(blocks(floor, Vec3(-1, 0, 0), .5f));
    }

    TEST_F(JoltWorld, DynamicPropsDoNotBlockActorJumpOrMovementSweep)
    {
        const auto* ceiling = add(new JPH::BoxShape(Vec3(128, 128, 5)), RVec3(0, 0, 140), ObjectLayers::WORLD);
        const auto* goblet = add(new JPH::BoxShape(Vec3(4, 4, 6)), RVec3(0, 0, 138), ObjectLayers::PROP);

        // Upward jump sweep into a dynamic prop overhead must not block.
        ActorConvexCallback propCallback(JPH::BodyID(), &mWorld, RVec3(0, 0, 66.5f), RVec3(0, 0, 66.5f), 0.f,
            Vec3(0, 0, 80));
        propCallback.AddHit(JPH::ShapeCastResult(0.1f, Vec3::sZero(), Vec3::sZero(), Vec3(0, 0, 1), false,
            JPH::SubShapeID(), JPH::SubShapeID(), goblet->GetID()));
        EXPECT_FALSE(propCallback.hasHit());

        // Real static world ceiling still blocks jumping as expected.
        ActorConvexCallback ceilCallback(JPH::BodyID(), &mWorld, RVec3(0, 0, 66.5f), RVec3(0, 0, 66.5f), 0.f,
            Vec3(0, 0, 80));
        ceilCallback.AddHit(JPH::ShapeCastResult(0.1f, Vec3::sZero(), Vec3::sZero(), Vec3(0, 0, 1), false,
            JPH::SubShapeID(), JPH::SubShapeID(), ceiling->GetID()));
        EXPECT_TRUE(ceilCallback.hasHit());
    }

    TEST_F(JoltWorld, APhysicalBodyRestsOnOnlyTheDetailedSurface)
    {
        add(new JPH::BoxShape(Vec3(50, 50, 5)), RVec3(0, 0, 0), ObjectLayers::RIGID_SURFACE);
        add(new JPH::BoxShape(Vec3(50, 50, 5)), RVec3(0, 0, 25), ObjectLayers::MOVEMENT_HULL);
        const auto surface = [&](int group) {
            JPH::RRayCast ray(RVec3(0, 0, 110), Vec3(0, 0, -150));
            JPH::RayCastResult result;
            if (!mWorld.GetNarrowPhaseQuery().CastRay(ray, result, {}, MaskedObjectLayerFilter(Layers::WORLD, group)))
                return -100.f;
            return static_cast<float>(ray.GetPointOnRay(result.mFraction).GetZ());
        };
        EXPECT_NEAR(surface(Layers::ACTOR), 30.f, .01f);
        EXPECT_NEAR(surface(Layers::PROJECTILE), 5.f, .01f);
        EXPECT_NEAR(surface(Layers::RAGDOLL), 5.f, .01f);
        EXPECT_NEAR(surface(Layers::PROP), 5.f, .01f);
        auto* limb = add(new JPH::SphereShape(8.f), RVec3(0, 0, 75), ObjectLayers::RAGDOLL);
        auto* item = add(new JPH::SphereShape(5.f), RVec3(25, 0, 66), ObjectLayers::PROP);
        step(240);
        EXPECT_NEAR(limb->GetPosition().GetZ(), 13.f, .2f);
        EXPECT_NEAR(item->GetPosition().GetZ(), 10.f, .2f);
    }

    TEST_F(JoltWorld, HeldPropsAndFragmentsDoNotOccludeTheGripObstacle)
    {
        const auto* obstacle = add(new JPH::BoxShape(Vec3(50, 2, 50)), RVec3(0, 76, 0), ObjectLayers::WORLD);
        const auto* item = add(new JPH::BoxShape(Vec3(6, 3, 10)), RVec3(0, 40, 0), ObjectLayers::PROP);
        const auto* limb = add(new JPH::SphereShape(8.f), RVec3(0, 20, 0), ObjectLayers::RAGDOLL);
        const auto hit = [&](int mask) {
            JPH::RRayCast ray(RVec3::sZero(), Vec3(0, 100, 0));
            JPH::RayCastResult result;
            mWorld.GetNarrowPhaseQuery().CastRay(ray, result, {}, MaskedObjectLayerFilter(mask));
            return result.mBodyID;
        };
        mScheduler.bodies().SetObjectLayer(item->GetID(), ObjectLayers::HELD_PROP);
        mScheduler.bodies().SetObjectLayer(limb->GetID(), ObjectLayers::HELD_RAGDOLL);
        EXPECT_EQ(hit(Layers::WORLD), obstacle->GetID());
        EXPECT_EQ(hit(Layers::WORLD | Layers::DYNAMIC_WORLD), obstacle->GetID());
        mScheduler.bodies().SetObjectLayer(item->GetID(), ObjectLayers::PROP);
        mScheduler.bodies().SetObjectLayer(limb->GetID(), ObjectLayers::RAGDOLL);
        EXPECT_EQ(hit(Layers::WORLD), item->GetID());
        EXPECT_EQ(hit(Layers::WORLD | Layers::DYNAMIC_WORLD), limb->GetID());
    }

    TEST_F(JoltWorld, LoosePropsSupportInPlaceReleaseWithoutBlockingTheGrip)
    {
        MWClass::Miscellaneous::registerSelf();
        ESM::Miscellaneous item;
        item.blank();
        item.mId = ESM::RefId::stringRefId("test_note");
        ESM::CellRef ref;
        ref.blank();
        ref.mRefID = item.mId;
        MWWorld::LiveCellRef<ESM::Miscellaneous> live(ref, &item);
        auto source = std::make_shared<Resource::PhysicsShape>();
        source->mCollisionShape = new JPH::BoxShape(Vec3(6, 4, .5f));
        auto note = std::make_shared<Object>(
            MWWorld::Ptr(&live), Resource::makeInstance(source), osg::Quat(), Layers::WORLD, &mScheduler);
        mScheduler.holdObject(note, {}, .1f, nullptr);
        const auto center = mScheduler.getHeldCenter();
        const auto below = center - osg::Vec3f(0, 0, 2);
        add(new JPH::BoxShape(Vec3(12, 12, 2)), RVec3(0, 0, -3.5f), ObjectLayers::PROP);
        osg::Vec3f normal;
        EXPECT_EQ(mScheduler.sweepHeldPose(center, below, osg::Quat()), 1.f);
        const float supportedFraction = mScheduler.sweepHeldPose(center, below, osg::Quat(), &normal, true);
        EXPECT_LT(supportedFraction, 1.f);
        EXPECT_GT(normal.z(), .5f);
        const bool keepActiveWhenSupported = !(supportedFraction < 1.f && normal.z() > .5f);
        EXPECT_FALSE(keepActiveWhenSupported);
        EXPECT_TRUE(mScheduler.releaseHeldObject(
            nullptr, {}, {}, false, false, .1f, true, keepActiveWhenSupported));
        EXPECT_FALSE(note->getCollisionObject()->IsActive());

        // Re-hold away from support: the derived keepActive flag keeps the body awake on release.
        mScheduler.holdObject(note, {}, .1f, nullptr);
        const osg::Vec3f airyCenter = center + osg::Vec3f(40, 0, 20);
        mScheduler.setHeldPose(airyCenter, osg::Quat(), note.get());
        osg::Vec3f airNormal;
        const float airFraction = mScheduler.sweepHeldPose(
            airyCenter, airyCenter - osg::Vec3f(0, 0, 2), osg::Quat(), &airNormal, true);
        EXPECT_EQ(airFraction, 1.f);
        const bool keepActiveInAir = !(airFraction < 1.f && airNormal.z() > .5f);
        EXPECT_TRUE(keepActiveInAir);
        EXPECT_TRUE(mScheduler.releaseHeldObject(
            nullptr, {}, {}, false, false, .1f, true, keepActiveInAir));
        EXPECT_TRUE(note->getCollisionObject()->IsActive());
    }

    TEST_F(JoltWorld, AReleasedItemAboveTheEyeDoesNotRaiseTheCameraFloor)
    {
        const auto* floor = add(new JPH::BoxShape(Vec3(50, 50, 2)), RVec3(0, 0, -2), ObjectLayers::RIGID_SURFACE);
        const auto* item = add(new JPH::SphereShape(2.f), RVec3(0, 0, 7), ObjectLayers::PROP);
        const JPH::RRayCast ray(RVec3(0, 0, 16), Vec3(0, 0, -25));
        JPH::RayCastResult result;
        ASSERT_TRUE(mWorld.GetNarrowPhaseQuery().CastRay(ray, result, {},
            MaskedObjectLayerFilter(Layers::SCENERY, Layers::CAMERA_ONLY)));
        EXPECT_EQ(result.mBodyID, floor->GetID());
        result.Reset();
        ASSERT_TRUE(mWorld.GetNarrowPhaseQuery().CastRay(ray, result, {}, MaskedObjectLayerFilter(Layers::SCENERY)));
        EXPECT_EQ(result.mBodyID, item->GetID());
    }

    TEST_F(JoltWorld, WalkingOverAPinnedBodyCannotPressItThroughTheFloor)
    {
        add(new JPH::BoxShape(Vec3(100, 100, 5)), RVec3(0, 0, -5), ObjectLayers::WORLD);
        add(new JPH::BoxShape(Vec3(5, 100, 50)), RVec3(20, 0, 50), ObjectLayers::WORLD);
        auto* limb = add(new JPH::SphereShape(8.f), RVec3(7, 0, 8), ObjectLayers::RAGDOLL);
        auto* actor = add(new JPH::BoxShape(Vec3(20, 20, 68)), RVec3(-60, 0, 68), ObjectLayers::ACTOR);
        step(120);
        WalkingFeet feet;
        for (int i = 0; i < 50; ++i)
        {
            const float x = -60.f + i * 2.f;
            mScheduler.bodies().SetPosition(actor->GetID(), RVec3(x, 0, 68), JPH::EActivation::DontActivate);
            feet.track(mScheduler, 0, RVec3(x, 0, 9), Vec3(240, 0, 0), 8.f, false);
            step();
            EXPECT_GT(limb->GetPosition().GetZ(), 7.f);
            EXPECT_LT(limb->GetPosition().GetX(), 8.f);
            EXPECT_LT(limb->GetLinearVelocity().Length(), 240.f);
        }
        EXPECT_TRUE(feet.boots[0]);
    }

    TEST_F(JoltWorld, ARisingRagdollLinkMeetsTheUndersideOfTheStandingHull)
    {
        add(new JPH::BoxShape(Vec3(20, 20, 68)), RVec3(0, 0, 84), ObjectLayers::ACTOR);
        auto* limb = add(new JPH::SphereShape(8.f), RVec3(0, 0, 7.8f), ObjectLayers::RAGDOLL);
        mWorld.GetBodyInterface().SetLinearVelocity(limb->GetID(), Vec3(0, 0, 120));
        step();
        EXPECT_LE(limb->GetPosition().GetZ(), 8.1f);
        step();
        EXPECT_LE(limb->GetPosition().GetZ(), 8.1f);
    }

    TEST_F(JoltWorld, ADescendingWalkerCannotCrushARisingPinnedLink)
    {
        add(new JPH::BoxShape(Vec3(100, 100, 5)), RVec3(0, 0, -5), ObjectLayers::WORLD);
        auto* limb = add(new JPH::SphereShape(8.f), RVec3(0, 0, 8), ObjectLayers::RAGDOLL);
        auto* actor = add(new JPH::BoxShape(Vec3(20, 20, 68)), RVec3(0, 0, 90), ObjectLayers::ACTOR);
        for (int i = 0; i < 10; ++i)
        {
            mScheduler.bodies().SetPosition(actor->GetID(), RVec3(0, 0, 90 - i * 2), JPH::EActivation::DontActivate);
            mWorld.GetBodyInterface().SetLinearVelocity(limb->GetID(), Vec3(0, 0, 15));
            step();
            EXPECT_GT(limb->GetPosition().GetZ(), 7.5f);
        }
    }

    TEST_F(JoltWorld, StandingShoulderToShoulderCannotHideTheFloor)
    {
        auto* floor = add(new JPH::BoxShape(Vec3(210, 210, 5)), RVec3(0, 0, -5), ObjectLayers::WORLD);
        const Vec3 size(29.279995f, 28.479998f, 66.5f);
        auto* actor = add(new JPH::BoxShape(size, .001f), RVec3(102, 0, 67.5), ObjectLayers::ACTOR);
        auto* neighbour = add(new JPH::BoxShape(size, .001f), RVec3(52, 0, 67.5), ObjectLayers::ACTOR);
        const Stepper stepper(&mWorld, actor->GetID());
        const osg::Vec3f start(102, 0, 67.5f);
        // Move the neighbour out of an overlap so the broad phase still
        // covers the player's path. Include both directions of sliding.
        for (const float gap : { 0.f, .001f, .005f, .01f, .25f })
        {
            for (const float offset : { -15.f, -.45f, 0.f, 4.125f, 15.f })
            {
                SCOPED_TRACE(offset);
                mScheduler.bodies().SetPosition(neighbour->GetID(), RVec3(102 - 2 * size.GetX() - gap, offset, 67.5),
                    JPH::EActivation::DontActivate);
                for (const float distance : { 2.f, 64.f })
                {
                    const auto support = stepper.findSupport(start, distance, CollisionMask_Default);
                    EXPECT_EQ(support.mHitObject, floor) << gap << " dist " << distance;
                }
                ActorTracer sweep;
                sweep.doTrace(actor->GetID(), start, start + osg::Vec3f(-5, 0, 0), &mWorld, CollisionMask_Default);
                EXPECT_EQ(sweep.mHitObject, neighbour) << gap;
                sweep.doTrace(actor->GetID(), start, start + osg::Vec3f(5, 0, 0), &mWorld, CollisionMask_Default);
                EXPECT_EQ(sweep.mHitObject, nullptr) << gap;
                sweep.doTrace(actor->GetID(), start, start + osg::Vec3f(0, 4, 0), &mWorld, CollisionMask_Default);
                EXPECT_EQ(sweep.mHitObject, nullptr) << gap;
            }
        }
        mScheduler.bodies().SetPosition(neighbour->GetID(), RVec3(102, 0, 67.5), JPH::EActivation::DontActivate);
        for (const float height : { 200.5f, 202.f })
            EXPECT_EQ(stepper.findSupport({ 102, 0, height }, 64.f, CollisionMask_Default).mHitObject, neighbour);
    }

    TEST_F(JoltWorld, FlushWorldMeshDoesNotBlockActorSweepsOrStepping)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = {
            // Flat floor (z = 0, x in [-40, 120], y in [-100, 100])
            { -40, -100, 0 }, { 120, -100, 0 }, { 120, 100, 0 }, { -40, 100, 0 },
            // Step riser (x = 120, z in [0, 16]) and upper tread (z = 16, x in [120, 240])
            { 120, -100, 16 }, { 120, 100, 16 }, { 240, -100, 16 }, { 240, 100, 16 },
            // Vertical wall facing +X (x = -40, z in [0, 200])
            { -40, -100, 200 }, { -40, 100, 200 },
        };
        mesh.mIndexedTriangles = {
            // Floor (+Z normal)
            { 0, 1, 2, 0 }, { 0, 2, 3, 0 },
            // Step riser (-X normal)
            { 1, 4, 5, 0 }, { 1, 5, 2, 0 },
            // Step tread (+Z normal)
            { 4, 6, 7, 0 }, { 4, 7, 5, 0 },
            // Vertical wall (+X normal)
            { 0, 3, 9, 0 }, { 0, 9, 8, 0 },
        };
        const auto shape = mesh.Create();
        ASSERT_FALSE(shape.HasError());
        auto* world = add(shape.Get(), RVec3::sZero(), ObjectLayers::WORLD);

        const float radius = 29.f;
        const float halfHeight = 66.5f;
        const JPH::ShapeRefC cylinder = new JPH::RotatedTranslatedShape(JPH::Vec3::sZero(),
            JPH::Quat::sRotation(JPH::Vec3::sAxisX(), JPH::JPH_PI / 2),
            new JPH::CylinderShape(halfHeight, radius, JPH::cDefaultConvexRadius));
        const JPH::ShapeRefC box = new JPH::BoxShape(Vec3(radius, radius, halfHeight), JPH::cDefaultConvexRadius);

        auto* actor = add(cylinder, RVec3(0, 0, halfHeight), ObjectLayers::ACTOR);
        for (const JPH::ShapeRefC& actorShape : { cylinder, box })
        {
            mScheduler.bodies().SetShape(actor->GetID(), actorShape, false, JPH::EActivation::DontActivate);
            for (const float gap : { -0.01f, 0.f, 1e-5f, 1e-4f })
            {
                SCOPED_TRACE(gap);
                const osg::Vec3f floorPos(0.f, 0.f, halfHeight + gap);
                mScheduler.bodies().SetPosition(
                    actor->GetID(), RVec3(floorPos.x(), floorPos.y(), floorPos.z()), JPH::EActivation::DontActivate);

                ActorTracer sweep;
                sweep.doTrace(actor->GetID(), floorPos, floorPos + osg::Vec3f(0, 0, 2), &mWorld, CollisionMask_Default);
                EXPECT_EQ(sweep.mHitObject, nullptr);
                EXPECT_FLOAT_EQ(sweep.mFraction, 1.f);

                sweep.doTrace(actor->GetID(), floorPos, floorPos + osg::Vec3f(0, 0, 34), &mWorld, CollisionMask_Default);
                EXPECT_EQ(sweep.mHitObject, nullptr);
                EXPECT_FLOAT_EQ(sweep.mFraction, 1.f);

                sweep.doTrace(actor->GetID(), floorPos, floorPos + osg::Vec3f(60, 0, 0), &mWorld, CollisionMask_Default);
                EXPECT_EQ(sweep.mHitObject, nullptr);
                EXPECT_FLOAT_EQ(sweep.mFraction, 1.f);

                sweep.doTrace(actor->GetID(), floorPos + osg::Vec3f(0, 0, 1), floorPos + osg::Vec3f(0, 0, -2),
                    &mWorld, CollisionMask_Default);
                EXPECT_EQ(sweep.mHitObject, world);
                EXPECT_GT(sweep.mPlaneNormal.z(), 0.99f);

                // Flush against both floor and vertical wall: only motion into the wall is blocked.
                const osg::Vec3f cornerPos(-40.f + radius + gap, 0.f, halfHeight + gap);
                mScheduler.bodies().SetPosition(actor->GetID(),
                    RVec3(cornerPos.x(), cornerPos.y(), cornerPos.z()), JPH::EActivation::DontActivate);

                sweep.doTrace(actor->GetID(), cornerPos, cornerPos + osg::Vec3f(10, 0, 0), &mWorld, CollisionMask_Default);
                EXPECT_EQ(sweep.mHitObject, nullptr);
                sweep.doTrace(actor->GetID(), cornerPos, cornerPos + osg::Vec3f(0, 10, 0), &mWorld, CollisionMask_Default);
                EXPECT_EQ(sweep.mHitObject, nullptr);
                sweep.doTrace(actor->GetID(), cornerPos, cornerPos + osg::Vec3f(0, 0, 34), &mWorld, CollisionMask_Default);
                EXPECT_EQ(sweep.mHitObject, nullptr);
                sweep.doTrace(actor->GetID(), cornerPos, cornerPos + osg::Vec3f(-5, 0, 0), &mWorld, CollisionMask_Default);
                EXPECT_EQ(sweep.mHitObject, world);
                EXPECT_GT(sweep.mPlaneNormal.x(), 0.99f);
            }

            // Stepping up a 16-unit stair riser from a flush resting height succeeds.
            osg::Vec3f pos(120.f - radius - 0.5f, 0.f, halfHeight);
            mScheduler.bodies().SetPosition(
                actor->GetID(), RVec3(pos.x(), pos.y(), pos.z()), JPH::EActivation::DontActivate);
            osg::Vec3f velocity(200.f, 0.f, 0.f);
            float remainingTime = 0.05f;
            Stepper stepper(&mWorld, actor->GetID());
            EXPECT_TRUE(stepper.step(pos, velocity, remainingTime, true, true, CollisionMask_Default));
            EXPECT_GT(pos.x(), 120.f - radius + 1.f);
            EXPECT_GE(pos.z(), halfHeight + 15.9f);
        }
    }

    TEST_F(JoltWorld, ACaughtFootFindsTheFloorWithoutWalkingThroughTheLimb)
    {
        auto* floor = add(new JPH::BoxShape(Vec3(100, 100, 5)), RVec3(0, 0, -5), ObjectLayers::WORLD);
        auto* actor = add(new JPH::BoxShape(Vec3(14, 14, 42), .001f), RVec3(0, 0, 43), ObjectLayers::ACTOR);
        auto* link = add(new JPH::BoxShape(Vec3(9, 5, .3f)), RVec3(16.95, 0, 8.55), ObjectLayers::RAGDOLL);
        mScheduler.bodies().SetRotation(link->GetID(), Quat::sRotation(Vec3::sAxisY(), -1.17f), JPH::EActivation::Activate);

        ActorTracer sweep;
        const osg::Vec3f start(0, 0, 43);
        sweep.doTrace(actor->GetID(), start, { 0, 0, 41 }, &mWorld, CollisionMask_Default);
        ASSERT_EQ(sweep.mHitObject, link);
        ASSERT_EQ(sweep.mFraction, 0.f);
        ASSERT_LT(sweep.mPlaneNormal.z(), .5f);

        Stepper stepper(&mWorld, actor->GetID());
        for (const float distance : { 2.f, 64.f })
        {
            const auto support = stepper.findSupport(start, distance, CollisionMask_Default);
            EXPECT_EQ(support.mHitObject, floor);
            EXPECT_NEAR(support.mEndPos.z(), 42.f, .01f);
        }
        sweep.doTrace(actor->GetID(), start, { 3, 0, 43 }, &mWorld, CollisionMask_Default);
        EXPECT_EQ(sweep.mHitObject, link);
        sweep.doTrace(actor->GetID(), start, { -3, 0, 43 }, &mWorld, CollisionMask_Default);
        EXPECT_EQ(sweep.mHitObject, nullptr);
        mScheduler.bodies().SetPosition(floor->GetID(), RVec3(0, 0, -35), JPH::EActivation::DontActivate);
        EXPECT_EQ(stepper.findSupport(start, 64.f, CollisionMask_Default).mHitObject, link);
    }

    TEST_F(JoltWorld, AForearmRollingUnderTheFootCanLiftTheWalkerWithinTheAvailableClearance)
    {
        add(new JPH::BoxShape(Vec3(100, 100, 5)), RVec3(0, 0, -5), ObjectLayers::WORLD);
        auto* actor = add(new JPH::BoxShape(Vec3(14, 14, 42)), RVec3(0, 0, 54), ObjectLayers::ACTOR);
        auto* arm = add(new JPH::BoxShape(Vec3(12, 8, 8)), RVec3(0, 0, 8), ObjectLayers::RAGDOLL);
        Stepper stepper(&mWorld, actor->GetID());
        const osg::Vec3f position(0, 0, 54);
        const auto raised = stepper.findSupport(position, 64.f, CollisionMask_Default);
        EXPECT_EQ(raised.mHitObject, arm);
        EXPECT_NEAR(raised.mEndPos.z(), 58.f, .01f);
        EXPECT_EQ(raised.mFraction, 0.f);

        // A low ceiling and a pile higher than a step both prevent the lift.
        auto* roof = add(new JPH::BoxShape(Vec3(60, 60, 5)), RVec3(0, 0, 103), ObjectLayers::WORLD);
        const auto blocked = stepper.findSupport(position, 64.f, CollisionMask_Default);
        EXPECT_LE(blocked.mEndPos.z(), 56.f);
        mScheduler.bodies().SetPosition(roof->GetID(), RVec3(0, 0, 200), JPH::EActivation::DontActivate);
        mScheduler.bodies().SetPosition(arm->GetID(), RVec3(0, 0, 32), JPH::EActivation::Activate);
        const auto tall = stepper.findSupport({ 0, 0, 78 }, 64.f, CollisionMask_Default);
        EXPECT_EQ(tall.mHitObject, arm);
        EXPECT_LE(tall.mEndPos.z(), 78.f);
    }

    TEST_F(JoltWorld, OnlyTheUnderlyingFloorCountsTowardTheStepHeight)
    {
        add(new JPH::BoxShape(Vec3(100, 100, 5)), RVec3(0, 0, -5), ObjectLayers::WORLD);
        auto* actor = add(new JPH::BoxShape(Vec3(14, 14, 42)), RVec3(0, -80, 42), ObjectLayers::ACTOR);
        add(new JPH::BoxShape(Vec3(12, 12, 10)), RVec3(0, 0, 10), ObjectLayers::RAGDOLL);
        add(new JPH::BoxShape(Vec3(12, 12, 10)), RVec3(0, 0, 30), ObjectLayers::RAGDOLL);
        Stepper stepper(&mWorld, actor->GetID());
        EXPECT_TRUE(stepper.withinStepOfGround({ 0, 0, 42 + 34 }, CollisionMask_Default));
        EXPECT_FALSE(stepper.withinStepOfGround({ 0, 0, 42 + 40 }, CollisionMask_Default));
    }

    TEST_F(JoltWorld, GlancingContactBelowSleepSpeedDoesNotWakeAStationaryBody)
    {
        auto* body = add(new JPH::SphereShape(8.f), RVec3(0, 0, 50), ObjectLayers::RAGDOLL);
        mScheduler.bodies().DeactivateBody(body->GetID());
        BodyPushes pushes(mWorld);
        pushes.add(body->GetID(), body->GetCenterOfMassPosition(), Vec3::sAxisX(),
            mWorld.GetPhysicsSettings().mPointVelocitySleepThreshold * .5f, 64.f);
        step();
        EXPECT_FALSE(body->IsActive());
        EXPECT_TRUE(pushes.motors().empty());
    }

    TEST_F(JoltWorld, WalkingPushHasFiniteTractionAndNeverPulls)
    {
        auto* body = add(new JPH::SphereShape(8.f), RVec3(0, 0, 50), ObjectLayers::RAGDOLL);
        body->GetMotionProperties()->SetGravityFactor(0.f);
        body->GetMotionProperties()->SetLinearDamping(0.f);
        mScheduler.bodies().DeactivateBody(body->GetID());
        const auto count = mWorld.GetConstraints().size();
        const auto push = [&](float speed) {
            BodyPushes pushes(mWorld);
            pushes.add(body->GetID(), body->GetCenterOfMassPosition(), Vec3::sAxisX(), speed, 64.f);
            EXPECT_TRUE(body->IsActive());
            EXPECT_EQ(mWorld.GetConstraints().size(), count + 1);
            step();
        };
        push(1000.f);
        const auto speed = body->GetLinearVelocity().GetX();
        EXPECT_GT(speed, 0.f);
        EXPECT_LE(speed, 64.f * .65f * mWorld.GetGravity().Length() / 120.f + .01f);
        EXPECT_EQ(mWorld.GetConstraints().size(), count);
        push(speed * .5f);
        EXPECT_NEAR(body->GetLinearVelocity().GetX(), speed, .01f);
    }

    TEST_F(JoltWorld, ABodyPushMovesAnObstacleUntilItReachesTheWall)
    {
        add(new JPH::BoxShape(Vec3(100, 100, 5)), RVec3(0, 0, -5), ObjectLayers::WORLD);
        add(new JPH::BoxShape(Vec3(4, 100, 50)), RVec3(60, 0, 50), ObjectLayers::WORLD);
        auto* body = add(new JPH::BoxShape(Vec3(10, 12, 12)), RVec3(0, 0, 12), ObjectLayers::RAGDOLL);
        step(120);
        for (int i = 0; i < 180; ++i)
        {
            BodyPushes pushes(mWorld);
            pushes.add(body->GetID(), body->GetCenterOfMassPosition(), Vec3::sAxisX(), 130.f, 64.f);
            step();
            EXPECT_GT(body->GetPosition().GetZ(), 11.f);
            EXPECT_LT(body->GetPosition().GetX(), 47.f);
        }
        EXPECT_NEAR(body->GetPosition().GetX(), 46.f, .5f);
    }

    TEST_F(JoltWorld, SlideRetainsMomentumOnlyAtAClearingContactAndStillStopsAtItsSurface)
    {
        auto* actor = add(new JPH::BoxShape(Vec3(14, 14, 22)), RVec3(0, -80, 22), ObjectLayers::ACTOR);
        auto* link = add(new JPH::SphereShape(15), RVec3(0, 0, 20), ObjectLayers::RAGDOLL);
        ActorTracer sweep;
        const auto clears = [&](Vec3 velocity) {
            mScheduler.bodies().SetLinearVelocity(link->GetID(), velocity);
            sweep.doTrace(actor->GetID(), { 0, -80, 22 }, { 0, 80, 22 }, &mWorld, Layers::WORLD | Layers::ACTOR);
            EXPECT_EQ(sweep.mHitObject, link);
            EXPECT_NEAR(sweep.mEndPos.y(), -29.f, .2f);
            return sweep.clearsSlidePath({ 0, -1, 0 }, 278.f);
        };
        // One frame of a charged slide through a robed NPC in Vivec.
        EXPECT_TRUE(clears({ 348, -34, 101 }));
        EXPECT_TRUE(clears({ -348, -34, 101 }));
        EXPECT_TRUE(clears({ 0, 310, 0 }));
        EXPECT_FALSE(clears({ 0, -310, 0 }));
        EXPECT_FALSE(clears({ 18, 12, 300 }));
        EXPECT_FALSE(clears(Vec3::sZero()));
        mScheduler.bodies().DeactivateBody(link->GetID());
        EXPECT_FALSE(sweep.clearsSlidePath({ 0, -1, 0 }, 278.f));
        auto* wall = add(new JPH::BoxShape(Vec3(100, 5, 50)), RVec3(0, -35, 50), ObjectLayers::WORLD);
        sweep.doTrace(actor->GetID(), { 0, -80, 22 }, { 0, 80, 22 }, &mWorld, Layers::WORLD | Layers::ACTOR);
        ASSERT_EQ(sweep.mHitObject, wall);
        EXPECT_FALSE(sweep.clearsSlidePath({ 0, -1, 0 }, 278.f));
    }

    TEST_F(JoltWorld, SlideTransfersAtMostOneStepOfClosingMomentumAndNeverPulls)
    {
        auto* body = add(new JPH::SphereShape(8.f), RVec3(0, 0, 50), ObjectLayers::RAGDOLL);
        body->GetMotionProperties()->SetGravityFactor(0.f);
        body->GetMotionProperties()->SetLinearDamping(0.f);
        const auto id = body->GetID();
        for (const float dt : { 1.f / 60.f, 1.f / 120.f })
        {
            mScheduler.bodies().SetLinearVelocity(id, Vec3(10, 300, 0));
            BodyPushes pushes(mWorld);
            // The test link has unit mass. A height scale of 1/16 limits
            // the effective mass to 1/4, so the impulse cannot exceed 25.
            pushes.add(id, body->GetCenterOfMassPosition(), Vec3::sAxisX(), 110.f, 4.f, dt);
            ASSERT_EQ(pushes.motors().size(), 1u);
            step(1, dt);
            EXPECT_NEAR(body->GetLinearVelocity().GetX(), 35.f, .01f);
            EXPECT_NEAR(body->GetLinearVelocity().GetY(), 300.f, .01f);
        }
        BodyPushes pushes(mWorld);
        pushes.add(id, body->GetCenterOfMassPosition(), Vec3::sAxisX(), 30.f, 28.f, 1.f / 60.f);
        mScheduler.bodies().DeactivateBody(id);
        pushes.add(id, body->GetCenterOfMassPosition(), Vec3::sAxisX(), 300.f, 28.f, 1.f / 60.f);
        EXPECT_TRUE(pushes.motors().empty());
        EXPECT_FALSE(body->IsActive());
    }

    TEST_F(JoltWorld, SlideFollowsOnlyTheVacatedSpaceOnSupportedGround)
    {
        const auto* actor = add(new JPH::BoxShape(Vec3(14, 14, 22)), RVec3(0, 0, 23), ObjectLayers::ACTOR);
        auto* link = add(new JPH::SphereShape(15), RVec3(0, 29, 23), ObjectLayers::RAGDOLL);
        const auto* floor = add(new JPH::BoxShape(Vec3(100, 40, 4)), RVec3(0, -20, -4), ObjectLayers::WORLD);
        const Stepper stepper(&mWorld, actor->GetID());
        ActorTracer support;
        const auto follow = [&](float distance) {
            return stepper.followSlide({ 0, 0, 23 }, { 0, 1, 0 }, distance, CollisionMask_Default, support);
        };
        EXPECT_NEAR(follow(5.f), 0.f, .05f);
        mScheduler.bodies().SetPosition(link->GetID(), RVec3(0, 32, 23), JPH::EActivation::Activate);
        EXPECT_NEAR(follow(5.f), 2.8f, .05f);
        EXPECT_EQ(support.mHitObject, floor);
        mScheduler.bodies().SetPosition(link->GetID(), RVec3(80, 32, 23), JPH::EActivation::Activate);
        EXPECT_FLOAT_EQ(follow(5.f), 5.f);
        EXPECT_FLOAT_EQ(follow(40.f), 0.f);
        add(new JPH::BoxShape(Vec3(100, 3, 60)), RVec3(0, 19, 60), ObjectLayers::WORLD);
        EXPECT_NEAR(follow(5.f), 1.8f, .05f);
    }

    TEST_F(JoltWorld, WalkingSweepsBlockMovingLinksWithoutRidingRisingOrCarriedOnes)
    {
        auto* actor = add(new JPH::BoxShape(Vec3(14, 14, 42)), RVec3(0, -80, 42), ObjectLayers::ACTOR);
        auto* link = add(new JPH::SphereShape(40), RVec3(0, 0, 40), ObjectLayers::RAGDOLL);
        ActorTracer sweep;
        const auto move = [&] {
            sweep.doTrace(actor->GetID(), { 0, -80, 42 }, { 0, 80, 42 }, &mWorld, Layers::WORLD | Layers::ACTOR);
            return sweep.mHitObject;
        };
        mScheduler.bodies().DeactivateBody(link->GetID());
        EXPECT_EQ(move(), link);
        EXPECT_NEAR(sweep.mEndPos.y(), -54.f, .2f);
        sweep.doTrace(actor->GetID(), { 0, 0, 160 }, { 0, 0, 42 }, &mWorld, Layers::WORLD | Layers::ACTOR);
        EXPECT_EQ(sweep.mHitObject, link);
        EXPECT_NEAR(sweep.mEndPos.z(), 122.f, .2f);
        EXPECT_FALSE(MaskedObjectLayerFilter(Layers::WORLD, Layers::ACTOR).ShouldCollide(ObjectLayers::RAGDOLL));
        mScheduler.bodies().SetLinearVelocity(link->GetID(), Vec3(0, -600, 0));
        EXPECT_EQ(move(), link);
        mScheduler.bodies().SetLinearVelocity(link->GetID(), Vec3(0, 105, 0));
        EXPECT_EQ(move(), link);
        mScheduler.bodies().SetLinearVelocity(link->GetID(), Vec3(0, 0, 250));
        sweep.doTrace(actor->GetID(), { 0, 0, 160 }, { 0, 0, 42 }, &mWorld, Layers::WORLD | Layers::ACTOR);
        EXPECT_EQ(sweep.mHitObject, nullptr);
        mScheduler.bodies().SetLinearVelocity(link->GetID(), Vec3::sZero());
        mScheduler.bodies().SetObjectLayer(link->GetID(), ObjectLayers::HELD_RAGDOLL);
        EXPECT_EQ(move(), nullptr);
    }

    TEST_F(JoltWorld, ANewFootCanOnlyPlantOutsideARagdoll)
    {
        auto* limb = add(new JPH::SphereShape(10.f), RVec3(0, 0, 10), ObjectLayers::RAGDOLL);
        WalkingFeet feet;
        feet.track(mScheduler, 0, limb->GetPosition(), Vec3(200, 0, 0), 8.f, false);
        EXPECT_FALSE(feet.boots[0]);
        feet.track(mScheduler, 0, RVec3(20, 0, 10), Vec3(200, 0, 0), 8.f, false);
        ASSERT_TRUE(feet.boots[0]);
        EXPECT_TRUE(feet.boots[0]->body->IsDynamic());
        EXPECT_EQ(feet.boots[0]->body->GetObjectLayer(), ObjectLayers::FOOT);
    }

    TEST_F(JoltWorld, CreatureImpactReachesTheLastPhysicalLinkOnlyOnce)
    {
        RagdollController rig;
        rig.mWorld = &mWorld;
        rig.mCreature = true;
        rig.mConfig.enabled = true;
        rig.mConfig.limbResponse = false;
        for (int i = 0; i < 19; ++i)
            rig.mBodies.push_back(add(new JPH::SphereShape(2), RVec3(10 * i, 0, 20), ObjectLayers::RAGDOLL));

        auto* tip = rig.mBodies.back();
        const auto initial = Vec3(tip->GetCenterOfMassPosition());
        const RagdollImpact hit{ 101, rig.mBodies.size() - 1, initial + Vec3::sAxisY(), Vec3(4, 0, 0) };
        EXPECT_TRUE(rig.impact(hit));
        EXPECT_FALSE(rig.impact(hit));
        EXPECT_FALSE(rig.impact({ 102, rig.mBodies.size(), initial, Vec3(4, 0, 0) }));
        EXPECT_EQ(rig.mImpactCount, 1u);
        EXPECT_EQ(rig.mDuplicateCount, 1u);
        EXPECT_EQ(rig.mInvalidCount, 1u);
        EXPECT_NEAR(tip->GetLinearVelocity().GetX(), 4.f, 1e-5f);
        EXPECT_LT(tip->GetAngularVelocity().GetZ(), 0.f);
        for (std::size_t i = 0; i < rig.mBodies.size() - 1; ++i)
        {
            EXPECT_TRUE(rig.mBodies[i]->GetLinearVelocity().IsNearZero());
            EXPECT_TRUE(rig.mBodies[i]->GetAngularVelocity().IsNearZero());
        }
    }

    TEST_F(JoltWorld, AnimatedCreatureResolvesFoldedLimbsButRespectsBindAndRestoredOverlaps)
    {
        auto* chest = add(new JPH::SphereShape(10), RVec3(0, 0, 20), ObjectLayers::RAGDOLL);
        auto* hand = add(new JPH::SphereShape(10), RVec3(14, 0, 20), ObjectLayers::RAGDOLL);
        auto* shoulder = add(new JPH::SphereShape(10), RVec3(-14, 0, 20), ObjectLayers::RAGDOLL);
        JPH::Ref<JPH::GroupFilterTable> anatomy = new JPH::GroupFilterTable(3);
        anatomy->DisableCollision(0, 2);
        RagdollController rig;
        rig.mCreature = true;
        rig.mStartFromAnimation = true;
        rig.mBodies = { chest, hand, shoulder };
        rig.mAnatomy = anatomy;
        RagdollControlConfig config;
        config.enabled = true;
        rig.configure(config, &mWorld);
        EXPECT_TRUE(rig.mFilter->IsCollisionEnabled(0, 1));
        EXPECT_FALSE(rig.mFilter->IsCollisionEnabled(0, 2));
        EXPECT_TRUE(rig.mPendingCollisionPairs.empty());

        config.selfCollision = false;
        rig.configure(config, &mWorld);
        EXPECT_FALSE(rig.mFilter->IsCollisionEnabled(0, 1));
        config.selfCollision = true;
        rig.configure(config, &mWorld);
        EXPECT_FALSE(rig.mFilter->IsCollisionEnabled(0, 1));
        EXPECT_FALSE(rig.mFilter->IsCollisionEnabled(0, 2));
        ASSERT_EQ(rig.mPendingCollisionPairs.size(), 1u);
        mWorld.GetBodyInterface().SetPosition(hand->GetID(), RVec3(22, 0, 20), JPH::EActivation::Activate);
        rig.afterStep(&mWorld, .05f);
        EXPECT_TRUE(rig.mFilter->IsCollisionEnabled(0, 1));
        EXPECT_FALSE(rig.mFilter->IsCollisionEnabled(0, 2));
    }

    TEST_F(JoltWorld, IndependentLegsCollideAfterLeavingOverlappingBindPose)
    {
        auto* hip = add(new JPH::SphereShape(3), RVec3(0, 0, 50), ObjectLayers::RAGDOLL);
        auto* left = add(new JPH::SphereShape(5), RVec3(-7, 0, 20), ObjectLayers::RAGDOLL);
        auto* right = add(new JPH::SphereShape(5), RVec3(7, 0, 20), ObjectLayers::RAGDOLL);
        JPH::Ref<JPH::GroupFilterTable> bind = new JPH::GroupFilterTable(3);
        bind->DisableCollision(0, 1);
        bind->DisableCollision(0, 2);
        bind->DisableCollision(1, 2);

        RagdollController rig;
        rig.mCreature = true;
        rig.mBodies = { hip, left, right };
        rig.mAnatomy = bind;
        rig.enableIndependentPair(1, 2);
        EXPECT_FALSE(bind->IsCollisionEnabled(1, 2));
        EXPECT_FALSE(rig.mAnatomy->IsCollisionEnabled(0, 2));
        RagdollControlConfig config;
        config.enabled = true;
        rig.configure(config, &mWorld);
        EXPECT_FALSE(rig.mFilter->IsCollisionEnabled(0, 1));
        EXPECT_TRUE(rig.mFilter->IsCollisionEnabled(1, 2));
        left->SetLinearVelocity(Vec3(60, 0, 0));
        right->SetLinearVelocity(Vec3(-60, 0, 0));
        step(24);
        EXPECT_GT(right->GetPosition().GetX() - left->GetPosition().GetX(), 9.8);
        config.selfCollision = false;
        rig.configure(config, &mWorld);
        EXPECT_FALSE(rig.mFilter->IsCollisionEnabled(1, 2));
    }

    TEST_F(JoltWorld, RestoredCreatureArmsShallowContactsOnlyOnItsFirstActiveStep)
    {
        auto* anchor = add(new JPH::SphereShape(10), RVec3(0, 0, 20), ObjectLayers::RAGDOLL);
        auto* near = add(new JPH::SphereShape(10), RVec3(19, 0, 20), ObjectLayers::RAGDOLL);
        auto* deep = add(new JPH::SphereShape(10), RVec3(-10, 0, 20), ObjectLayers::RAGDOLL);
        auto* adjacent = add(new JPH::SphereShape(10), RVec3(0, 40, 20), ObjectLayers::RAGDOLL);
        JPH::Ref<JPH::GroupFilterTable> anatomy = new JPH::GroupFilterTable(4);
        anatomy->DisableCollision(0, 3);
        RagdollController rig;
        rig.mCreature = true;
        rig.mBodies = { anchor, near, deep, adjacent };
        rig.mAnatomy = anatomy;
        RagdollControlConfig config;
        config.enabled = true;
        rig.configure(config, &mWorld);
        auto& bodies = mWorld.GetBodyInterface();
        for (auto* body : rig.mBodies)
            bodies.DeactivateBody(body->GetID());
        constexpr float dt = 1.f / 120;
        rig.beforeStep(dt);
        rig.afterStep(&mWorld, dt);
        ASSERT_EQ(rig.mPendingCollisionPairs.size(), 2u);
        EXPECT_FALSE(rig.mFilter->IsCollisionEnabled(0, 1));
        EXPECT_FALSE(anchor->IsActive());
        bodies.ActivateBody(anchor->GetID());
        rig.beforeStep(dt);
        EXPECT_TRUE(rig.mFilter->IsCollisionEnabled(0, 1));
        EXPECT_FALSE(rig.mFilter->IsCollisionEnabled(0, 2));
        EXPECT_FALSE(rig.mFilter->IsCollisionEnabled(0, 3));
        bodies.SetPosition(deep->GetID(), RVec3(-21, 0, 20), JPH::EActivation::Activate);
        rig.afterStep(&mWorld, .05f);
        EXPECT_TRUE(rig.mFilter->IsCollisionEnabled(0, 2));
        EXPECT_TRUE(rig.mPendingCollisionPairs.empty());
        EXPECT_FALSE(rig.mFilter->IsCollisionEnabled(0, 3));
    }

    TEST_F(JoltWorld, AnInterlockedThinLimbWaitsForClearanceEvenBelowTheWorldLimit)
    {
        auto* chest = add(new JPH::SphereShape(10), RVec3(0, 0, 20), ObjectLayers::RAGDOLL);
        auto* arm = add(new JPH::SphereShape(2), RVec3(9, 0, 20), ObjectLayers::RAGDOLL);
        RagdollController rig;
        rig.mCreature = true;
        rig.mBodies = { chest, arm };
        rig.mAnatomy = new JPH::GroupFilterTable(2);
        RagdollControlConfig config;
        config.enabled = true;
        rig.configure(config, &mWorld);
        rig.beforeStep(1.f / 120);
        EXPECT_FALSE(rig.mFilter->IsCollisionEnabled(0, 1));
        ASSERT_EQ(rig.mPendingCollisionPairs.size(), 1u);
        mWorld.GetBodyInterface().SetPosition(arm->GetID(), RVec3(13, 0, 20), JPH::EActivation::Activate);
        rig.afterStep(&mWorld, .05f);
        EXPECT_TRUE(rig.mFilter->IsCollisionEnabled(0, 1));
        EXPECT_TRUE(rig.mPendingCollisionPairs.empty());
    }

    TEST_F(JoltWorld, SeveringACreatureKeepsAnatomicalExclusionsOnTheSurvivingLinks)
    {
        auto* root = add(new JPH::SphereShape(5), RVec3(0, 0, 20), ObjectLayers::RAGDOLL);
        auto* tip = add(new JPH::SphereShape(5), RVec3(9, 0, 20), ObjectLayers::RAGDOLL);
        auto* sibling = add(new JPH::SphereShape(5), RVec3(-9, 0, 20), ObjectLayers::RAGDOLL);
        JPH::Ref<JPH::GroupFilterTable> anatomy = new JPH::GroupFilterTable(3);
        anatomy->DisableCollision(0, 2);
        RagdollController original;
        original.mCreature = true;
        original.mBodies = { root, tip, sibling };
        original.mAnatomy = anatomy;
        RagdollControlConfig config;
        config.enabled = true;
        original.configure(config, &mWorld);
        RagdollController cut;
        cut.mSeveredLimbsMask = 1;
        cut.mPartFragment = { 0, 1, 0 };
        cut.inherit(original, nullptr, &mWorld);
        cut.beforeStep(1.f / 120);
        ASSERT_TRUE(cut.mFilter->IsCollisionEnabled(0, 1));
        EXPECT_TRUE(cut.mFilter->IsCollisionEnabled(1, 2));
        EXPECT_FALSE(cut.mFilter->IsCollisionEnabled(0, 2));
        EXPECT_NEAR(cut.snapshot().at("fragmentPenetration"), 1.f, .01f);
        EXPECT_EQ(cut.overlappingIslands(), 3u);
        step(12);
        EXPECT_GT((tip->GetPosition() - root->GetPosition()).Length(), 9.9f);
        EXPECT_LT(cut.snapshot().at("fragmentPenetration"), .1f);
        EXPECT_EQ(cut.overlappingIslands(), 0u);
        EXPECT_NEAR((tip->GetLinearVelocity() - root->GetLinearVelocity()).Length(), 0.f, .1f);
        config.selfCollision = false;
        cut.configure(config, &mWorld);
        config.selfCollision = true;
        cut.configure(config, &mWorld);
        EXPECT_TRUE(cut.mFilter->IsCollisionEnabled(0, 1));
        EXPECT_FALSE(cut.mFilter->IsCollisionEnabled(0, 2));
        EXPECT_TRUE(cut.mAnatomy->IsCollisionEnabled(0, 1));
    }

    TEST_F(JoltWorld, ChangingTheJointProfilePreservesSolverOrderAndDisabledState)
    {
        auto* anchor = add(new JPH::SphereShape(1), RVec3(0, 0, 10), ObjectLayers::WORLD);
        auto* child = add(new JPH::SphereShape(1), RVec3::sZero(), ObjectLayers::RAGDOLL);
        const auto a = JPH::Mat44::sIdentity();
        const auto b = JPH::Mat44::sTranslation(Vec3(0, 0, 10));
        RagdollEnhancement::ConeTwist joint(*anchor, *child, a, b);
        JPH::SwingTwistConstraintSettings settings;
        settings.mConstraintPriority = 7;
        joint.configure(settings, a, b, Vec3(.8f, .4f, .5f));
        const auto steps = joint.constraint()->GetNumVelocityStepsOverride();
        joint.constraint()->SetEnabled(false);
        joint.configure(a, b, Vec3(.7f, .5f, .3f));
        EXPECT_EQ(joint.constraint()->GetConstraintPriority(), 7u);
        EXPECT_EQ(joint.constraint()->GetNumVelocityStepsOverride(), steps);
        EXPECT_FALSE(joint.constraint()->GetEnabled());
    }

    TEST_F(JoltWorld, SwingTwistUsesJoltLimitsAndOnlyDrivesTheAxisInTheCushion)
    {
        auto* anchor = add(new JPH::SphereShape(1), RVec3(0, 0, 10), ObjectLayers::WORLD);
        auto* child = add(new JPH::SphereShape(1), RVec3::sZero(), ObjectLayers::RAGDOLL);
        const auto parentFrame = JPH::Mat44::sIdentity();
        const auto childFrame = JPH::Mat44::sTranslation(Vec3(0, 0, 10));
        RagdollEnhancement::ConeTwist joint(*anchor, *child, parentFrame, childFrame);
        joint.configure(parentFrame, childFrame, Vec3(.8f, .4f, .5f));
        RagdollJointControl link;
        link.joint = &joint;
        link.configureDrive(true, mWorld.GetGravity().Length());
        const auto test = [&](Vec3 axis, float angle) {
            mWorld.GetBodyInterface().SetRotation(child->GetID(), Quat::sRotation(axis, angle),
                JPH::EActivation::Activate);
            link.drive(true, false, 1.f, 0.f);
            return joint.limitViolation(joint.relativeRotation());
        };
        EXPECT_NEAR(test(Vec3::sAxisZ(), .5f), 0.f, 1.e-4f);
        EXPECT_EQ(joint.constraint()->GetSwingMotorState(), JPH::EMotorState::Off);
        EXPECT_EQ(joint.constraint()->GetTwistMotorState(), JPH::EMotorState::Off);
        EXPECT_NEAR(test(Vec3::sAxisY(), .5f), .1f, 1.e-4f);
        EXPECT_EQ(joint.constraint()->GetSwingMotorState(), JPH::EMotorState::PositionAndVelocity);
        EXPECT_EQ(joint.constraint()->GetTwistMotorState(), JPH::EMotorState::Off);
        EXPECT_NEAR(test(Vec3::sAxisX(), .48f), 0.f, 1.e-4f);
        EXPECT_EQ(joint.constraint()->GetSwingMotorState(), JPH::EMotorState::Off);
        EXPECT_EQ(joint.constraint()->GetTwistMotorState(), JPH::EMotorState::PositionAndVelocity);
        EXPECT_NEAR(joint.constraint()->GetTargetOrientationCS().GetRotationAngle(Vec3::sAxisX()),
            .5f - link.softWidth, 1.e-4f);
        link.drive(true, false, 0.f, 0.f);
        EXPECT_EQ(joint.constraint()->GetTwistMotorState(), JPH::EMotorState::Off);
    }

    TEST_F(JoltWorld, SaturatedLimbKickOnlyRaisesPositionIterationsForOneUpdate)
    {
        auto* upper = add(new JPH::SphereShape(2), RVec3(0, 0, 20), ObjectLayers::RAGDOLL);
        auto* lower = add(new JPH::SphereShape(2), RVec3::sZero(), ObjectLayers::RAGDOLL);
        auto* head = add(new JPH::SphereShape(2), RVec3(0, 0, 40), ObjectLayers::RAGDOLL);
        const auto a = JPH::Mat44::sTranslation(Vec3(0, 0, -10));
        const auto b = JPH::Mat44::sTranslation(Vec3(0, 0, 10));
        RagdollEnhancement::ConeTwist joint(*upper, *lower, a, b);
        joint.configure(a, b, Vec3(.8f, .4f, .5f));
        RagdollController rig;
        rig.mWorld = &mWorld;
        rig.mBodies = { upper, lower, head };
        auto* motion = lower->GetMotionProperties();
        motion->SetNumPositionStepsOverride(6);
        const auto point = Vec3::sZero();
        ASSERT_TRUE(rig.kick(1, point, Vec3(0, 0, -100), 1));
        EXPECT_EQ(motion->GetNumPositionStepsOverride(), 6u);
        ASSERT_TRUE(rig.kick(1, point, Vec3(0, 0, -1500), 2));
        EXPECT_FLOAT_EQ(lower->GetLinearVelocity().GetZ(), -motion->GetMaxLinearVelocity());
        EXPECT_TRUE(upper->GetLinearVelocity().IsNearZero());
        EXPECT_GT(motion->GetNumPositionStepsOverride(), 6u);
        EXPECT_EQ(upper->GetMotionProperties()->GetNumPositionStepsOverride(), 0u);
        ASSERT_TRUE(rig.kick(1, point, Vec3(0, 0, -1500), 3));

        // A cut can replace the controller between the kick and the next update.
        RagdollController cut;
        cut.mDetachedHead = head;
        cut.inherit(rig, nullptr, &mWorld);
        mWorld.AddConstraint(joint.constraint());
        constexpr float dt = 1.f / 60;
        step(1, dt);
        cut.afterStep(&mWorld, dt);
        mWorld.RemoveConstraint(joint.constraint());
        EXPECT_EQ(motion->GetNumPositionStepsOverride(), 6u);
        EXPECT_LT(((upper->GetCenterOfMassTransform() * a.GetTranslation())
            - (lower->GetCenterOfMassTransform() * b.GetTranslation())).Length(), 1.f);
    }

    TEST_F(JoltWorld, ResizingALimbPreservesTheElbowAcrossProfileChanges)
    {
        auto* upper = add(new JPH::SphereShape(1), RVec3(0, 0, 10), ObjectLayers::RAGDOLL);
        auto* lower = add(new JPH::SphereShape(1), RVec3::sZero(), ObjectLayers::RAGDOLL);
        const auto a = JPH::Mat44::sIdentity();
        const auto b = JPH::Mat44::sTranslation(Vec3(0, 0, 10));
        const Vec3 limits(.8f, .4f, .5f);
        RagdollEnhancement::ConeTwist joint(*upper, *lower, a, b);
        joint.configure(a, b, limits);
        mWorld.AddConstraint(joint.constraint());
        RagdollController rig;
        rig.mCreature = true;
        rig.mBodies = { upper, lower };
        rig.mPartFragment = { 3, 3 };
        auto& link = rig.mLinks.emplace_back();
        link.joint = &joint;
        link.parent = 0;
        link.child = 1;
        link.baselineA = link.enhancedA = a;
        link.baselineB = link.enhancedB = b;
        link.baselineSpans = link.enhancedSpans = limits;
        RagdollControlConfig config;
        config.enabled = true;
        rig.configure(config, &mWorld);
        const auto move = [&](unsigned index, Vec3 delta) {
            auto* body = rig.mBodies[index];
            JPH::Ref<JPH::Shape> shape = new JPH::OffsetCenterOfMassShape(body->GetShape(), delta);
            mWorld.GetBodyInterface().SetShape(body->GetID(), shape, true, JPH::EActivation::Activate);
            rig.notifyShapeChanged(index, delta);
        };
        move(0, Vec3(2, 0, 0));
        move(1, Vec3(0, -3, 0));
        const RVec3 elbow(0, 0, 10);
        for (bool enabled : { true, false, true })
        {
            config.enabled = enabled;
            rig.configure(config, &mWorld);
            EXPECT_TRUE((upper->GetCenterOfMassTransform() * joint.parentFrame().GetTranslation()).IsClose(elbow));
            EXPECT_TRUE((lower->GetCenterOfMassTransform() * joint.childFrame().GetTranslation()).IsClose(elbow));
            EXPECT_TRUE((upper->GetCenterOfMassTransform() * joint.constraint()->GetLocalSpacePosition1()).IsClose(elbow));
            EXPECT_TRUE((lower->GetCenterOfMassTransform() * joint.constraint()->GetLocalSpacePosition2()).IsClose(elbow));
        }
        mWorld.RemoveConstraint(joint.constraint());
    }

    TEST_F(JoltWorld, DetachedPawKeepsElbowStopsWithoutDrivingBackToTheStandingPose)
    {
        auto* upper = add(new JPH::SphereShape(1), RVec3(0, 0, 10), ObjectLayers::RAGDOLL);
        auto* lower = add(new JPH::SphereShape(1), RVec3::sZero(), ObjectLayers::RAGDOLL);
        const auto a = JPH::Mat44::sIdentity();
        const auto b = JPH::Mat44::sTranslation(Vec3(0, 0, 10));
        RagdollEnhancement::ConeTwist joint(*upper, *lower, a, b);
        joint.configure(a, b, Vec3(.8f, .4f, .5f));
        RagdollController rig;
        rig.mCreature = true;
        rig.mBodies = { upper, lower };
        auto& link = rig.mLinks.emplace_back();
        link.joint = &joint;
        link.parent = 0;
        link.child = 1;
        link.elbow = true;
        RagdollControlConfig config;
        config.enabled = config.neutralPose = config.softStops = true;
        config.toneStrength = config.softStrength = 1.f;
        rig.configure(config, &mWorld);
        rig.beforeStep(1.f / 120);
        EXPECT_EQ(joint.constraint()->GetSwingMotorState(), JPH::EMotorState::PositionAndVelocity);
        rig.mPartFragment = { 3, 3 };
        rig.beforeStep(1.f / 120);
        EXPECT_EQ(joint.constraint()->GetSwingMotorState(), JPH::EMotorState::Off);
        EXPECT_EQ(joint.constraint()->GetTwistMotorState(), JPH::EMotorState::Off);
        mWorld.GetBodyInterface().SetRotation(lower->GetID(), Quat::sRotation(Vec3::sAxisY(), .5f),
            JPH::EActivation::Activate);
        rig.beforeStep(1.f / 120);
        EXPECT_EQ(joint.constraint()->GetSwingMotorState(), JPH::EMotorState::PositionAndVelocity);
        EXPECT_EQ(joint.constraint()->GetTwistMotorState(), JPH::EMotorState::Off);
    }

    TEST_F(JoltWorld, ExtraCollisionStepTracksTheMovingChildOfAnOffsetCompound)
    {
        JPH::StaticCompoundShapeSettings parts;
        parts.AddShape(Vec3(-15, 0, 0), Quat::sIdentity(), new JPH::SphereShape(1));
        parts.AddShape(Vec3(15, 0, 0), Quat::sIdentity(), new JPH::SphereShape(1));
        const auto shape = parts.Create();
        ASSERT_FALSE(shape.HasError());
        auto* body = add(new JPH::OffsetCenterOfMassShape(shape.Get(), Vec3(-14, 0, 0)), RVec3(0, 0, 40),
            ObjectLayers::RAGDOLL);
        constexpr float dt = 1.f / 120;
        body->SetLinearVelocity(Vec3(0, 0, -600));
        EXPECT_FALSE(needsRotationSubstep(*body, dt)); // covered by LinearCast
        body->SetAngularVelocity(Vec3(0, 1, 0));
        EXPECT_FALSE(needsRotationSubstep(*body, dt));
        body->SetAngularVelocity(Vec3(0, 5, 0));
        EXPECT_TRUE(needsRotationSubstep(*body, dt));
        EXPECT_FALSE(needsRotationSubstep(*body, dt * .5f));
        mScheduler.bodies().SetShape(body->GetID(), new JPH::SphereShape(1), false, JPH::EActivation::Activate);
        EXPECT_FALSE(needsRotationSubstep(*body, dt));
    }

    TEST_F(JoltWorld, ShaftContactResolvesIncomingMotionBeforeTheFirstAngularImpulse)
    {
        constexpr float dt = 1.f / 60;
        add(new JPH::BoxShape(Vec3(100, 100, 1)), RVec3(0, 0, -1), ObjectLayers::WORLD);
        auto* shaft = add(new JPH::BoxShape(Vec3(1, 30, 1)), RVec3(0, 0, 30), ObjectLayers::PROP);
        shaft->SetLinearVelocity(Vec3(0, 0, -780));
        EXPECT_EQ(propCollisionSteps(mWorld, *shaft, dt, 1), 1); // Free flight.
        mScheduler.bodies().SetPosition(shaft->GetID(), RVec3(0, 0, 1.4), JPH::EActivation::Activate);
        EXPECT_TRUE(shaft->GetAngularVelocity().IsNearZero());
        EXPECT_EQ(propCollisionSteps(mWorld, *shaft, dt, 1), 7);
        EXPECT_EQ(propCollisionSteps(mWorld, *shaft, dt, 8), 8);
        shaft->SetLinearVelocity(Vec3(0, 0, -1800));
        EXPECT_EQ(propCollisionSteps(mWorld, *shaft, dt, 1), maxCollisionSteps);
        mScheduler.bodies().DeactivateBody(shaft->GetID());
        EXPECT_EQ(propCollisionSteps(mWorld, *shaft, dt, 1), 1);
    }

    TEST_F(JoltWorld, ThinPropRollsBackOnlyAnActualFloorCrossing)
    {
        add(new JPH::BoxShape(Vec3(100, 100, .25f)), RVec3(0, 0, -.25f), ObjectLayers::WORLD);
        auto* blade = add(new JPH::BoxShape(Vec3(.6f, 16, 1)), RVec3(0, 0, 4), ObjectLayers::PROP);
        ASSERT_TRUE(ThinPropSweep::applies(*blade));
        auto& bodies = mScheduler.bodies();
        const ThinPropSweep sweep{ blade, blade->GetCenterOfMassPosition(), blade->GetRotation() };
        const auto spin = Vec3(4, 0, 0);
        const auto velocity = Vec3(2, 3, -1200);
        bodies.SetPositionRotationAndVelocity(blade->GetID(), RVec3(0, 0, 1), Quat::sIdentity(), velocity, spin);
        EXPECT_FALSE(sweep.recoverFloorCrossing(mWorld));
        // Reproduce the pose after a missed CCD contact, including rotation.
        bodies.SetPositionRotationAndVelocity(
            blade->GetID(), RVec3(1, 0, -8), Quat::sRotation(Vec3::sAxisX(), .12f), velocity, spin);
        ASSERT_TRUE(sweep.recoverFloorCrossing(mWorld));
        EXPECT_TRUE(blade->GetCenterOfMassPosition().IsClose(sweep.center));
        EXPECT_TRUE(blade->GetRotation().IsClose(sweep.rotation));
        EXPECT_TRUE(blade->GetLinearVelocity().IsClose(Vec3(2, 3, 0)));
        EXPECT_TRUE(blade->GetAngularVelocity().IsClose(spin));
        EXPECT_FALSE(sweep.recoverFloorCrossing(mWorld));
    }

    TEST_F(JoltWorld, ThinPropFindsTheSupportingFaceOfADoubleSidedFloor)
    {
        // The two coincident triangles can be visited in either order. A lone
        // downward-facing triangle, however, must never act as a floor.
        for (const int winding : { -1, 1, 0 })
        {
            const bool doubleSided = winding != 0;
            const float x = 100.f * winding;
            JPH::MeshShapeSettings mesh;
            mesh.mTriangleVertices = { { -40, -40, 0 }, { 40, -40, 0 }, { 0, 40, 0 } };
            if (winding > 0)
                mesh.mIndexedTriangles.emplace_back(0, 1, 2, 0);
            else
                mesh.mIndexedTriangles.emplace_back(0, 2, 1, 0);
            if (doubleSided)
                PhysicsSystemHelpers::addBackFacesToOpenComponents(mesh);
            const auto shape = mesh.Create();
            ASSERT_FALSE(shape.HasError());
            add(shape.Get(), RVec3(x, 0, 0), ObjectLayers::RIGID_SURFACE);
            auto* blade = add(new JPH::BoxShape(Vec3(1, 15, 1)), RVec3(x, 0, 4), ObjectLayers::PROP);
            const ThinPropSweep sweep{ blade, blade->GetCenterOfMassPosition(), blade->GetRotation() };
            blade->SetLinearVelocity(Vec3(0, 0, -720));
            EXPECT_EQ(propCollisionSteps(mWorld, *blade, 1.f / 60.f, 1) > 1, doubleSided);
            mScheduler.bodies().SetPosition(blade->GetID(), RVec3(x, 0, -8), JPH::EActivation::Activate);
            EXPECT_EQ(sweep.recoverFloorCrossing(mWorld), doubleSided);
        }
    }

    TEST_F(JoltWorld, ThinPropCanClearAnEdgeAndTravelUpThroughAnOpening)
    {
        add(new JPH::BoxShape(Vec3(100, 100, 1)), RVec3(0, 0, -1), ObjectLayers::WORLD);
        auto* blade = add(new JPH::BoxShape(Vec3(1, 30, 1)), RVec3(110, 0, 3), ObjectLayers::PROP);
        auto& bodies = mScheduler.bodies();
        const ThinPropSweep sweep{ blade, blade->GetCenterOfMassPosition(), blade->GetRotation() };
        blade->SetLinearVelocity(Vec3(0, 0, -1200));
        EXPECT_EQ(propCollisionSteps(mWorld, *blade, 1.f / 60.f, 1), 1);
        bodies.SetPosition(blade->GetID(), RVec3(110, 0, -10), JPH::EActivation::Activate);
        EXPECT_FALSE(sweep.recoverFloorCrossing(mWorld));
        const ThinPropSweep below{ blade, blade->GetCenterOfMassPosition(), blade->GetRotation() };
        bodies.SetPosition(blade->GetID(), RVec3(110, 0, 4), JPH::EActivation::Activate);
        EXPECT_FALSE(below.recoverFloorCrossing(mWorld));
        auto* box = add(new JPH::BoxShape(Vec3::sReplicate(4)), RVec3(0, 0, 20), ObjectLayers::PROP);
        EXPECT_FALSE(ThinPropSweep::applies(*box));
        bodies.DeactivateBody(blade->GetID());
        EXPECT_FALSE(ThinPropSweep::applies(*blade));
    }

    TEST_F(JoltWorld, ThinPropIgnoresDoorsAndSensors)
    {
        add(new JPH::BoxShape(Vec3(20, 20, 1)), RVec3(0, 0, 0), ObjectLayers::DOOR);
        auto* sensor = add(new JPH::BoxShape(Vec3(20, 20, 1)), RVec3(50, 0, 0), ObjectLayers::WORLD);
        sensor->SetIsSensor(true);
        for (const float x : { 0.f, 50.f })
        {
            auto* blade = add(new JPH::BoxShape(Vec3(1, 15, 1)), RVec3(x, 0, 5), ObjectLayers::PROP);
            const ThinPropSweep sweep{ blade, blade->GetCenterOfMassPosition(), blade->GetRotation() };
            blade->SetLinearVelocity(Vec3(0, 0, -900));
            EXPECT_EQ(propCollisionSteps(mWorld, *blade, 1.f / 60.f, 1), 1);
            mScheduler.bodies().SetPosition(blade->GetID(), RVec3(x, 0, -5), JPH::EActivation::Activate);
            EXPECT_FALSE(sweep.recoverFloorCrossing(mWorld));
        }
    }

    TEST_F(JoltWorld, ThinPropRestoresTheOriginOfAnOffCentreShape)
    {
        add(new JPH::BoxShape(Vec3(100, 100, 1)), RVec3::sZero(), ObjectLayers::WORLD);
        auto* shape = new JPH::BoxShape(Vec3(1, 25, 1));
        const RVec3 origin(4, 3, 5);
        auto* blade = add(new JPH::OffsetCenterOfMassShape(shape, Vec3(0, 7, 0)), origin, ObjectLayers::PROP);
        auto& bodies = mScheduler.bodies();
        bodies.SetRotation(blade->GetID(), Quat::sRotation(Vec3::sAxisZ(), .8f), JPH::EActivation::Activate);
        const ThinPropSweep sweep{ blade, blade->GetCenterOfMassPosition(), blade->GetRotation() };
        ASSERT_FALSE(sweep.center.IsClose(origin));
        bodies.SetPositionAndRotation(blade->GetID(), RVec3(3, 0, -5), Quat::sIdentity(), JPH::EActivation::Activate);
        ASSERT_TRUE(sweep.recoverFloorCrossing(mWorld));
        EXPECT_TRUE(blade->GetPosition().IsClose(origin));
        EXPECT_TRUE(blade->GetCenterOfMassPosition().IsClose(sweep.center));
    }

    TEST_F(JoltWorld, ThinPropKeepsItsDownhillSpeedOnASlope)
    {
        auto* ramp = add(new JPH::BoxShape(Vec3(100, 100, 1)), RVec3::sZero(), ObjectLayers::WORLD);
        const auto tilt = Quat::sRotation(Vec3::sAxisY(), .35f);
        auto& bodies = mScheduler.bodies();
        bodies.SetRotation(ramp->GetID(), tilt, JPH::EActivation::DontActivate);
        auto* blade = add(new JPH::BoxShape(Vec3(1, 30, 1)), RVec3(0, 0, 4), ObjectLayers::PROP);
        const ThinPropSweep sweep{ blade, blade->GetCenterOfMassPosition(), blade->GetRotation() };
        blade->SetLinearVelocity(Vec3(0, 0, -1200));
        EXPECT_EQ(propCollisionSteps(mWorld, *blade, 1.f / 60.f, 1, 4), 4);
        bodies.SetPosition(blade->GetID(), RVec3(0, 0, -3), JPH::EActivation::Activate);
        ASSERT_TRUE(sweep.recoverFloorCrossing(mWorld));
        EXPECT_NEAR(blade->GetLinearVelocity().Dot(tilt * Vec3::sAxisZ()), 0.f, .001f);
        EXPECT_GT(blade->GetLinearVelocity().GetX(), 0.f);
    }

    TEST_F(JoltWorld, RotationAboutAShaftOnlyAddsStepsWhenTheTipsCanReachSomething)
    {
        constexpr float dt = 1.f / 60;
        auto* shaft = add(new JPH::BoxShape(Vec3(1, 30, 1)), RVec3(0, 0, 7), ObjectLayers::PROP);
        auto rotation = Quat::sRotation(Vec3::sAxisZ(), .8f);
        mScheduler.bodies().SetRotation(shaft->GetID(), rotation, JPH::EActivation::Activate);
        shaft->SetAngularVelocity(rotation * Vec3(35, 0, 0));
        EXPECT_EQ(propCollisionSteps(mWorld, *shaft, dt, 1), 1);
        add(new JPH::BoxShape(Vec3(100, 100, 1)), RVec3(0, 0, -1), ObjectLayers::WORLD);
        EXPECT_EQ(propCollisionSteps(mWorld, *shaft, dt, 1), maxCollisionSteps);
        shaft->SetAngularVelocity(rotation * Vec3(0, 35, 0));
        EXPECT_EQ(propCollisionSteps(mWorld, *shaft, dt, 1), 1);
    }

    TEST_F(JoltWorld, RotationalSpeedAndEnergyUsePhysicalLinkSizeAndPrincipalAxes)
    {
        auto* body = add(new JPH::BoxShape(Vec3(1, 2, 8)), RVec3(0, 0, 10), ObjectLayers::RAGDOLL);
        RagdollController rig;
        rig.mBodies = { body };
        auto props = body->GetShape()->GetMassProperties();
        props.ScaleToMass(12.f);
        props.Rotate(JPH::Mat44::sRotationX(JPH::JPH_PI / 2));
        body->GetMotionProperties()->SetMassProperties(JPH::EAllowedDOFs::All, props);
        for (const auto& axis : { Vec3::sAxisY(), Vec3::sAxisZ() })
        {
            body->SetAngularVelocity(axis * 3);
            const auto stats = mScheduler.readRagdollControl(&rig, rig.mBodies);
            // Long axis is now Y. I / mass = (a^2 + b^2) / 3 for
            // half extents a and b perpendicular to the rotation axis.
            const double speedSquared = (axis.GetY() ? 5. : 65.) * 3.;
            EXPECT_NEAR(stats.at("maxSpinRmsSpeed"), std::sqrt(speedSquared), 1e-4);
            EXPECT_NEAR(2. * stats.at("gravity") * stats.at("kineticHeight"), speedSquared, 1e-3);
        }
    }

    TEST_F(JoltWorld, LinkStabilizationPreservesOrdinaryInertiaAndLimitsThinAxialResponse)
    {
        for (float halfLength : { 3.f, 120.f })
        {
            auto* body = add(new JPH::BoxShape(Vec3(1, 2, halfLength)), RVec3(0, 0, halfLength), ObjectLayers::RAGDOLL);
            auto& motion = *body->GetMotionProperties();
            auto props = body->GetShape()->GetMassProperties();
            props.ScaleToMass(12.f);
            props.Rotate(JPH::Mat44::sRotationX(0.61f));
            motion.SetMassProperties(JPH::EAllowedDOFs::All, props);
            const auto before = motion.GetInverseInertiaDiagonal();
            const auto axes = motion.GetInertiaRotation();
            const auto volume = body->GetShape()->GetVolume();
            RagdollEnhancement::setLinkMass(motion, props, volume, volume / props.mMass);
            const auto after = motion.GetInverseInertiaDiagonal();
            EXPECT_FLOAT_EQ(motion.GetInverseMass(), 1.f / props.mMass);
            EXPECT_FLOAT_EQ(std::abs(axes.Dot(motion.GetInertiaRotation())), 1.f);
            EXPECT_FLOAT_EQ(before.GetX(), after.GetX());
            EXPECT_FLOAT_EQ(before.GetY(), after.GetY());
            if (halfLength == 3.f)
                EXPECT_FLOAT_EQ(before.GetZ(), after.GetZ());
            else
            {
                EXPECT_GT(before.GetZ(), after.GetZ());
                EXPECT_FLOAT_EQ(after.GetZ(), 64.f * after.GetX());
            }
        }
    }

    TEST_F(JoltWorld, LinkStabilizationGivesRedistributedMassATransverseSection)
    {
        auto* body = add(new JPH::BoxShape(Vec3(1, 1, 5)), RVec3::sZero(), ObjectLayers::RAGDOLL);
        auto& motion = *body->GetMotionProperties();
        auto props = body->GetShape()->GetMassProperties();
        props.ScaleToMass(6.f);
        const float volume = body->GetShape()->GetVolume();
        RagdollEnhancement::setLinkMass(motion, props, volume, 4.f * volume / props.mMass);
        // At the mean density this link occupies a 4 x 4 x 10 box.
        EXPECT_FLOAT_EQ(motion.GetInverseInertiaDiagonal().GetZ(), 1.f / 16.f);
    }

    TEST_F(JoltWorld, FallingLimbsStayAboveTheMeshOnLongFrames)
    {
        constexpr float maxStep = 1.f / 120.f;
        constexpr float dt = .2f / 8;
        EXPECT_EQ(dynamicsCollisionSteps(maxStep, maxStep, false), 1);
        EXPECT_EQ(dynamicsCollisionSteps(maxStep, maxStep, true), 2);
        EXPECT_EQ(dynamicsCollisionSteps(dt, maxStep, false), 3);
        EXPECT_EQ(dynamicsCollisionSteps(dt, maxStep, true), 6);
        EXPECT_EQ(dynamicsCollisionSteps(1.f, maxStep, true), 8);

        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = { { -100, -100, 0 }, { 100, -100, 0 }, { 0, 100, 0 } };
        mesh.mIndexedTriangles.emplace_back(0, 1, 2);
        const auto floor = mesh.Create();
        ASSERT_FALSE(floor.HasError());
        add(floor.Get(), RVec3::sZero(), ObjectLayers::WORLD);
        JPH::StaticCompoundShapeSettings parts;
        for (const float x : { -20.f, 20.f })
            parts.AddShape(Vec3(x, 0, 0), Quat::sIdentity(), new JPH::SphereShape(1));
        const auto shape = parts.Create();
        ASSERT_FALSE(shape.HasError());
        auto* limb = add(shape.Get(), RVec3(0, 0, 2.1), ObjectLayers::RAGDOLL);
        // The centre hardly moves. With just two collision steps, the tip
        // is already behind the one-sided triangle at the second query.
        limb->SetAngularVelocity(Vec3(0, 12, 0));
        const int steps = dynamicsCollisionSteps(dt, maxStep, needsRotationSubstep(*limb, dt));
        ASSERT_EQ(mWorld.Update(dt, steps, &mTemp, &mJobs), JPH::EPhysicsUpdateError::None);
        const auto tip = limb->GetWorldTransform() * Vec3(20, 0, 0);
        EXPECT_GT(tip.GetZ(), .8);
    }

    TEST(CreatureRig, RecoverScaleOnlyWhenLegacyJointsStillSpanTheFullModel)
    {
        CreatureRig rig;
        rig.mParts.resize(3);
        Ragdoll::BoneMatrices bones;
        for (int i = 0; i < 3; ++i)
        {
            auto& part = rig.mParts[i];
            part.mParent = i - 1;
            part.mBone = std::to_string(i);
            part.mBindWorld = osg::Matrixf::translate(0.f, 10.f * i, 0.f);
            bones[part.mBone] = osg::Matrixf::scale(.025f, .025f, .025f)
                * osg::Matrixf::translate(10.f, .25f * i, 20.f);
        }
        const auto collapsed = bones;
        Ragdoll::repairLegacyCreatureScale(rig, 1.25f, bones);
        EXPECT_EQ(collapsed, bones);
        bones.at("1").setTrans(10.f, 12.5f, 20.f);
        bones.at("2").setTrans(10.f, 25.f, 20.f);
        Ragdoll::repairLegacyCreatureScale(rig, 1.25f, bones);
        for (int i = 0; i < 3; ++i)
        {
            const auto& bone = bones.at(std::to_string(i));
            EXPECT_EQ(bone.getTrans(), osg::Vec3f(10.f, 12.5f * i, 20.f));
            EXPECT_NEAR(bone.getScale().x(), 1.25f, 1e-5f);
        }
    }

    TEST(LimbPose, RotatedNonUniformNpcScaleSurvivesAssemblyRestore)
    {
        Ragdoll::BoneMatrices bones;
        for (const auto& name : Ragdoll::getRequiredBones())
            bones[name] = osg::Matrixf::rotate(.66f, osg::Vec3f(0, 1, 0))
                * osg::Matrixf::scale(1.25f, 1.25f, 1.f) * osg::Matrixf::translate(48.f, -80.f, 15.f);
        const auto frame = JPH::RMat44::sRotationTranslation(Quat::sRotation(Vec3::sAxisZ(), .75f), RVec3(50, -67, 10));
        const auto bytes = Ragdoll::encodeNpcAssembly(bones, frame);
        ASSERT_TRUE(bytes.starts_with("RGB3"));
        Ragdoll::BoneMatrices restored;
        ASSERT_TRUE(Ragdoll::decodeNpcAssembly(bytes, frame, restored));
        for (const auto& [name, pose] : bones)
            for (int i = 0; i < 16; ++i)
                EXPECT_NEAR(pose.ptr()[i], restored.at(name).ptr()[i], 1.e-5f);

        const auto saved = restored;
        auto corrupt = bytes;
        std::fill(corrupt.end() - 48, corrupt.end(), '\0');
        EXPECT_FALSE(Ragdoll::decodeNpcAssembly(corrupt, frame, restored));
        EXPECT_FALSE(Ragdoll::decodeNpcAssembly(bytes.substr(1), frame, restored));
        EXPECT_FALSE(Ragdoll::decodeNpcAssembly(bytes + "x", frame, restored));
        EXPECT_EQ(saved, restored);
        bones.begin()->second = osg::Matrixf::scale(0.f, 1.f, 1.f);
        EXPECT_TRUE(Ragdoll::encodeNpcAssembly(bones, frame).empty());
    }

    TEST(LimbPose, RagdollInheritsTheLastCompletePoseInterval)
    {
        RagdollAnimationSample sample;
        Ragdoll::BoneMatrices rest;
        for (const auto& name : Ragdoll::getRequiredBones())
            rest.try_emplace(name);
        sample.previousBones = rest;
        sample.commitPose({}, nullptr);
        EXPECT_TRUE(sample.motion(nullptr).empty());

        sample.previousBones = rest;
        sample.elapsed = .02f;
        sample.commitPose({ 10, 0, 0 }, nullptr);
        auto turned = rest;
        turned.at("Bip01 Head").makeRotate(.4f, osg::Vec3f(0, 0, 1));
        sample.previousBones = turned;
        sample.elapsed = .11f;
        sample.commitPose({ 13, 0, 0 }, nullptr);
        // A skipped passive update and delayed death must not stretch the interval.
        sample.elapsed = .04f;
        sample.deadAge = .15f;
        EXPECT_EQ(sample.motion(nullptr), Ragdoll::sampleAnimationMotion(rest, turned, { 3, 0, 0 }, .11f));

        sample.bones.clear(); // Resurrection
        sample.previousBones = rest;
        sample.commitPose({}, nullptr);
        EXPECT_TRUE(sample.motion(nullptr).empty());
    }

    TEST(LimbPose, RagdollDoesNotMixCreatureRigsWithMatchingBoneNames)
    {
        CreatureRig first;
        first.mParts.resize(1);
        first.mParts.front().mBone = "root";
        const CreatureRig replacement = first;
        RagdollAnimationSample sample;
        sample.previousBones["root"].makeIdentity();
        sample.commitPose({}, &first);
        sample.previousBones["root"].makeTranslate(2.f, 0.f, 0.f);
        sample.elapsed = .1f;
        sample.commitPose({}, &first);
        EXPECT_FLOAT_EQ(sample.motion(&first).at("root").first.x(), 20.f);
        EXPECT_TRUE(sample.motion(&replacement).empty());
        sample.previousBones["root"].makeIdentity();
        sample.commitPose({}, &replacement);
        EXPECT_TRUE(sample.motion(&replacement).empty());
    }

    TEST(LimbPose, SkullCentreFollowsTheHeadWhenItTurnsRelativeToTheNeck)
    {
        Ragdoll::BoneMatrices rest;
        for (const auto& name : Ragdoll::getRequiredBones())
            rest.try_emplace(name);
        rest.at("Bip01 Neck").setTrans(-5.f, 0.f, 0.f);
        auto turned = rest;
        turned.at("Bip01 Head").makeRotate(osg::PI_2, osg::Vec3f(0, 0, 1));
        const auto velocity = Ragdoll::sampleAnimationMotion(rest, turned, {}, .1f).at("Bip01 Head").first;
        EXPECT_NEAR(velocity.x(), -70.f, .001f);
        EXPECT_NEAR(velocity.y(), 70.f, .001f);
        EXPECT_NEAR(velocity.z(), 0.f, .001f);
        turned = rest;
        turned.at("Bip01 Neck").setTrans(0.f, -5.f, 0.f);
        EXPECT_EQ(Ragdoll::sampleAnimationMotion(rest, turned, {}, .1f).at("Bip01 Head").first, osg::Vec3f());
    }

    TEST(LimbPose, BeastToesTailAndFingersStayInTheirOwnLocalFrames)
    {
        const Ragdoll::BoneMatrices locals{
            { "Bip01 L Toe0", osg::Matrixf::rotate(.92f, osg::Vec3f(0, 0, 1)) * osg::Matrixf::translate(6, 20, 0) },
            { "Bip01 R Toe0", osg::Matrixf::rotate(-.47f, osg::Vec3f(0, 1, 0)) },
            { "Bip01 Tail2", osg::Matrixf::translate(8, 0, 0) },
            { "Bip01 L Finger01", osg::Matrixf::rotate(.2f, osg::Vec3f(1, 0, 0)) },
            { "Bip01 R Clavicle", osg::Matrixf::translate(1, -3, 5) },
        };
        const auto bytes = Ragdoll::encodeNpcLocalPose(locals);
        Ragdoll::BoneMatrices restored;
        ASSERT_TRUE(Ragdoll::decodeNpcLocalPose(bytes, restored));
        EXPECT_EQ(restored, locals);
        EXPECT_EQ(Ragdoll::encodeNpcLocalPose(restored), bytes);
    }

    TEST(LimbPose, InvalidFrozenJointsCannotPartiallyChangeAnNpcPose)
    {
        Ragdoll::BoneMatrices input{ { "Bip01 L Toe0", {} }, { "Bip01 Tail", {} } };
        const auto bytes = Ragdoll::encodeNpcLocalPose(input);
        ASSERT_EQ(bytes.size(), 5 + 2 * 49);
        Ragdoll::BoneMatrices bones{ { "Bip01 Spine", {} } };
        const auto before = bones;
        for (std::size_t n = 0; n < bytes.size(); ++n)
            EXPECT_FALSE(Ragdoll::decodeNpcLocalPose(bytes.substr(0, n), bones));
        auto corrupt = bytes;
        corrupt[5 + 49] = corrupt[5];
        EXPECT_FALSE(Ragdoll::decodeNpcLocalPose(corrupt, bones));
        corrupt[5 + 49] = char(125);
        EXPECT_FALSE(Ragdoll::decodeNpcLocalPose(corrupt, bones));
        corrupt = bytes;
        std::fill(corrupt.end() - 48, corrupt.end(), '\0');
        EXPECT_FALSE(Ragdoll::decodeNpcLocalPose(corrupt, bones));
        EXPECT_EQ(bones, before);
        input["Bip01 Head"] = osg::Matrixf{};
        EXPECT_TRUE(Ragdoll::encodeNpcLocalPose(input).empty());
    }

    TEST(CreatureRig, WeldedMeshesKeepTheirLocalPoseAndScaleAndRequireTheSameBones)
    {
        CreatureRig rig;
        rig.mWeldedBones = { { "sacrum", 0, {} }, { "calf", 4, {} } };
        std::vector<osg::Matrixf> local{ osg::Matrixf::translate(17.f, -2.f, -69.f),
            osg::Matrixf::scale(.7f, 1.2f, .9f) * osg::Matrixf::rotate(.91f, osg::Vec3f(0, 1, 0)) };
        const auto bytes = Ragdoll::encodeWeldedPose(rig, local);
        ASSERT_FALSE(bytes.empty());
        std::vector<osg::Matrixf> restored;
        ASSERT_TRUE(Ragdoll::decodeWeldedPose(rig, bytes, restored));
        EXPECT_EQ(restored, local);
        EXPECT_FALSE(Ragdoll::decodeWeldedPose(rig, bytes.substr(0, bytes.size() - 1), restored));
        auto corrupt = bytes;
        corrupt.replace(8, 4, 4, static_cast<char>(0xff));
        EXPECT_FALSE(Ragdoll::decodeWeldedPose(rig, corrupt, restored));
        rig.mWeldedBones[1].mParent = 3;
        EXPECT_FALSE(Ragdoll::decodeWeldedPose(rig, bytes, restored));
        EXPECT_EQ(restored, local);
        local[1] = osg::Matrixf::scale(1.f, 1.f, 0.f);
        EXPECT_TRUE(Ragdoll::encodeWeldedPose(rig, local).empty());
    }

    TEST(CreatureRig, AssembleOldCutsAtTheSavedHipWithoutUsingTheRemoteCalfAsAPivot)
    {
        CreatureRig rig;
        Ragdoll::BoneMatrices connected, saved;
        const auto add = [&](const char* name, int parent, float liveX, float savedX) {
            auto& part = rig.mParts.emplace_back();
            part.mBone = name;
            part.mParent = parent;
            connected[name] = osg::Matrixf::translate(liveX, 0, 0);
            saved[name] = osg::Matrixf::translate(savedX, 0, 0);
        };
        add("Bip01 Pelvis", -1, 0, 10);
        add("Bip01 L Thigh", 0, 1, 13);
        add("bip01 l calf", 1, 3, 500);
        add("Bip01 L Foot", 2, 4, 501);
        add("Bip01 R Calf", 0, 5, 11);
        Ragdoll::reconnectCreatureLimbs(rig, 1, connected, saved);
        EXPECT_FLOAT_EQ(saved.at("Bip01 L Thigh").getTrans().x(), 13.f);
        EXPECT_FLOAT_EQ(saved.at("bip01 l calf").getTrans().x(), 15.f);
        EXPECT_FLOAT_EQ(saved.at("Bip01 L Foot").getTrans().x(), 16.f);
        EXPECT_FLOAT_EQ(saved.at("Bip01 R Calf").getTrans().x(), 11.f);
    }

    TEST(CreatureRig, AClippedLinkWithOnlyOneTriangleStillUsesTheRemainingSkin)
    {
        CreatureRigPart part;
        part.mRadius = 3.f;
        // A foreleg can leave only three distinct vertices on the proximal link.
        // Re-evaluating the skin on load can collapse a duplicated UV seam.
        const osg::Vec3f a(9.37f, -3.25f, -1.51f), b(9.41f, -3.90f, -1.51f), c(9.44f, -1.32f, -5.87f);
        EXPECT_TRUE(part.fitCutHulls({}).empty());
        for (const auto& points : { std::vector{ a, b, c, a }, std::vector{ a, b, c, a + osg::Vec3f(1e-6f, 0, 0) },
                 std::vector{ a, c }, std::vector{ a } })
        {
            const auto hulls = part.fitCutHulls(points);
            ASSERT_EQ(hulls.size(), 1u) << points.size();
            const auto& hull = hulls.front();
            EXPECT_GT(hull.mVolume, 0.f);
            EXPECT_GE(hull.mVertices.size(), 4u);
            for (const auto& vertex : hull.mVertices)
                EXPECT_NEAR(vertex.x(), 9.4f, .5f);
            for (const auto& p : points)
                EXPECT_TRUE(std::any_of(hull.mVertices.begin(), hull.mVertices.end(),
                    [&](const osg::Vec3f& v) { return (v - p).length() < .5f; }));
        }
    }

    TEST(CreatureRig, AClippedWingCannotLeaveATinyIsolatedCollisionShape)
    {
        CreatureRigPart part;
        part.mRadius = 2.6f;
        const auto fit = [&](float halfWidth) {
            std::vector<osg::Vec3f> points;
            for (float x : { -4.f, -2.f, 0.f, 2.f, 4.f })
                for (float y : { -2.f, 2.f })
                    for (float z : { -2.f, 2.f })
                        points.emplace_back(x, y, z);
            // The wing skin spans this gap, but its triangles have no
            // intermediate vertices for the clustering pass to follow.
            for (float x : { -5.f, -1.f, 1.f, 5.f })
                for (float y : { 13.f - halfWidth, 13.f + halfWidth })
                    for (float z : { -halfWidth, halfWidth })
                        points.emplace_back(x, y, z);
            return part.fitCutHulls(std::move(points));
        };
        part.mCutMembrane = true;
        const auto thin = fit(.18f);
        ASSERT_EQ(thin.size(), 1u);
        EXPECT_TRUE(std::ranges::any_of(thin.front().mVertices, [](const auto& v) { return v.y() > 13.f; }));
        EXPECT_EQ(fit(2.f).size(), 1u);
        // Ordinary limbs can still use a separate hull for a second lobe.
        part.mCutMembrane = false;
        EXPECT_EQ(fit(2.f).size(), 2u);
    }

    TEST(CreatureRig, AThinLegNeedsSupportBetweenItsEndsOnlyWhenSkinConnectsThem)
    {
        const auto frame = osg::Matrixf::rotate(.91f, osg::Vec3f(1, 2, 3)) * osg::Matrixf::translate(12, -8, 24);
        CreatureHull upper, lower;
        std::vector<osg::Vec3f> points;
        for (auto* hull : { &upper, &lower })
        {
            const float z = hull == &upper ? 8.f : -8.f;
            hull->mCenter = osg::Vec3f(0, 0, z) * frame;
            for (float x : { -1.f, 1.f })
                for (float y : { -1.f, 1.f })
                    for (float dz : { -1.f, 1.f })
                    {
                        points.push_back(osg::Vec3f(x, y, z + dz) * frame);
                        hull->mVertices.push_back(points.back());
                    }
        }
        std::vector<std::array<unsigned, 3>> triangles{ { 0, 2, 4 }, { 9, 11, 13 } };
        EXPECT_FALSE(upper.missesConnectingTriangle(lower, points, triangles, .5f));
        triangles.push_back({ 0, 2, 9 });
        EXPECT_TRUE(upper.missesConnectingTriangle(lower, points, triangles, .5f));
        EXPECT_TRUE(lower.missesConnectingTriangle(upper, points, triangles, .5f));
        EXPECT_FALSE(upper.missesConnectingTriangle(lower, points, triangles, 15.f));
        lower.mVertices.push_back(osg::Vec3f(9, 0, -8) * frame);
        EXPECT_FALSE(upper.missesConnectingTriangle(lower, points, triangles, .5f));
    }

    TEST(CreatureRig, ThinAppendagesRetainTheirLongAxisAndSurfaceNormal)
    {
        osg::Vec3f along(3, -7, 11);
        osg::Vec3f across(7, 3, 0);
        along.normalize();
        across.normalize();
        const auto normal = along ^ across;
        for (const float scale : { .1f, 1.f, 100.f })
        {
            const osg::Vec3f center(5, 6, 8);
            for (float width : { 0.f, 1.f })
            {
                std::vector<osg::Vec3f> points;
                for (float x : { -20.f, 20.f })
                    for (float y : { -width, width })
                        points.push_back(center + (along * x + across * y) * scale);
                const auto axes = creaturePrincipalAxes(points, center);
                EXPECT_NEAR(std::abs(axes[0] * along), 1.f, 1e-5f);
                if (width > 0.f)
                {
                    EXPECT_NEAR(std::abs(axes[2] * normal), 1.f, 1e-5f);
                }
                EXPECT_NEAR(std::abs((axes[0] ^ axes[1]) * axes[2]), 1.f, 1e-5f);
            }
        }
    }

    TEST(CreatureRig, MirroredBonesUseTheVisibleSegmentAndHinge)
    {
        CreatureRigPart parent, child;
        child.mAxis.set(.6f, 0.f, .8f);
        child.mHasBendAxis = true;
        child.mBindBendAxisParent.set(0.f, 1.f, 0.f);
        for (const float side : { 1.f, -1.f })
        {
            parent.mBindWorld = osg::Matrixf::scale(2.f, side * 2.f, 2.f);
            child.mBindWorld = osg::Matrixf::scale(1.f, 1.f, side) * osg::Matrixf::translate(12.f, 5.f, 2.f);
            const auto frame = creatureJointBasis(parent, child);
            const auto a = extractMatrixQuat(parent.mBindWorld) * frame.mParent;
            const auto b = extractMatrixQuat(child.mBindWorld) * frame.mChild;
            EXPECT_TRUE(a.RotateAxisX().IsClose(Vec3(.6f, 0.f, side * .8f)));
            EXPECT_TRUE(b.RotateAxisZ().IsClose(Vec3(0.f, side, 0.f)));
            EXPECT_NEAR(std::abs(a.Dot(b)), 1.f, 1.e-5f);
        }
    }

    TEST(CreatureRig, TerminalClawTwistsAboutTheLeverWithoutMovingItsMassCenter)
    {
        CreatureRigPart parent, child;
        parent.mIsThin = true;
        child.mAxis.set(.6f, .8f, 0.f);
        child.mCenter.set(150.f, 0.f, 0.f);
        for (const float side : { 1.f, -1.f })
        {
            child.mBindWorld = osg::Matrixf::scale(side, 1.f, 1.f) * osg::Matrixf::translate(7.f, 8.f, 9.f);
            child.mHasDistalBone = false;
            const auto joint = creatureJointBasis(parent, child);
            const auto a = extractMatrixQuat(parent.mBindWorld) * joint.mParent;
            const auto b = extractMatrixQuat(child.mBindWorld) * joint.mChild;
            EXPECT_NEAR(std::abs(a.Dot(b)), 1.f, 1.e-5f);
            const Vec3 lever(side * 150.f, 0.f, 0.f);
            EXPECT_TRUE((Quat::sRotation(b.RotateAxisX(), JPH::DegreesToRadians(25.f)) * lever)
                            .IsClose(lever, 1.e-7f));

            child.mHasDistalBone = true;
            const auto authored = creatureJointBasis(parent, child);
            EXPECT_TRUE(authored.mParent.RotateAxisX().IsClose(Vec3(side * .6f, .8f, 0.f)));
        }
        child.mHasDistalBone = false;
        child.mBindWorld.makeIdentity();
        child.mCenter.set(0.f, 0.f, 0.f);
        EXPECT_TRUE(creatureJointBasis(parent, child).mParent.RotateAxisX().IsClose(Vec3(.6f, .8f, 0.f)));
    }

    TEST(CreatureRig, BipedLimitFollowsTheBoneWhenReloadingARotatedBody)
    {
        CreatureRigPart hip;
        hip.mAxis.set(-1.f, 0.f, 0.f);
        hip.mCenter.set(10.f, 0.f, 0.f);
        const auto frame = makeJointQuat(
            bipedHipLimitAxis(Vec3::sAxisX(), Vec3::sAxisY(), Vec3::sAxisZ(), 1.f), Vec3::sAxisX());
        for (const float side : { 1.f, -1.f })
        {
            hip.mBindWorld = osg::Matrixf::scale(side * 2.f, 2.f, 2.f) * osg::Matrixf::translate(5.f, -9.f, 8.f);
            EXPECT_TRUE(creatureDistalAxis(hip).IsClose(side * Vec3::sAxisX()));
            const auto fold = Quat::sRotation(Vec3::sAxisY(), JPH::DegreesToRadians(113.f));
            const auto bone = hip.mBindWorld * osg::Matrixf::rotate(Misc::Convert::toOsg(fold));
            // Body yaw is free to change when a fresh hull is fitted.
            for (float yaw : { 0.f, 1.4f, -2.7f })
            {
                const auto body = Quat::sRotation(Vec3::sAxisZ(), yaw);
                const auto local = creatureBindToBody(hip, bone, body) * frame;
                EXPECT_NEAR(std::abs((body * local).Dot(fold * frame)), 1.f, 1.e-5f);
            }
        }
    }

    TEST(CreatureRig, FitOnlyTheAxesNeededByTheAnimatedPose)
    {
        using RagdollEnhancement::fitCreatureJoint;
        EXPECT_EQ(fitCreatureJoint(Vec3::sZero(), Quat::sIdentity()), Vec3::sZero());
        const auto locked = fitCreatureJoint(Vec3::sZero(), Quat::sRotation(Vec3::sAxisZ(), .8f));
        EXPECT_GE(locked.GetX(), .8f);
        EXPECT_FLOAT_EQ(locked.GetY(), 0.f);
        const Vec3 hingeX(.85f, 0.f, 0.f);
        const Vec3 hingeY(0.f, .85f, 0.f);
        EXPECT_EQ(fitCreatureJoint(hingeX, Quat::sRotation(Vec3::sAxisZ(), .8f)), hingeX);
        EXPECT_EQ(fitCreatureJoint(hingeY, Quat::sRotation(Vec3::sAxisY(), .8f)), hingeY);
        const Vec3 limits(.85f, .4f, .25f);
        EXPECT_EQ(fitCreatureJoint(limits, Quat::sRotation(Vec3::sAxisZ(), .8f)), limits);
        const auto twist = fitCreatureJoint(limits, Quat::sRotation(Vec3::sAxisX(), -3.1f));
        EXPECT_EQ(twist.GetX(), limits.GetX());
        EXPECT_EQ(twist.GetY(), limits.GetY());
        EXPECT_GE(twist.GetZ(), 3.1f);
        const auto flex = fitCreatureJoint(limits, Quat::sRotation(Vec3::sAxisZ(), 2.6f));
        EXPECT_GE(flex.GetX(), 2.6f);
        EXPECT_EQ(flex.GetY(), limits.GetY());
        EXPECT_EQ(flex.GetZ(), limits.GetZ());
        EXPECT_EQ(fitCreatureJoint(Vec3::sReplicate(JPH::JPH_PI), Quat(0, 1, 0, 0)), Vec3::sReplicate(JPH::JPH_PI));
    }

    TEST(CreatureRig, JoltAcceptsMixedSwingAndTwistInBothDirections)
    {
        const Vec3 limits(1.f, .4f, .3f);
        for (float direction : { -1.5f, -.8f, -.1f, 0.f, .01f, .5f, 1.4f })
            for (float bend : { .1f, .75f, 1.6f, 2.9f, 3.13f })
                for (float axial : { -3.1f, -.75f, -.05f, .05f, 1.8f, 3.1f })
                {
                    const Vec3 axis(0.f, std::cos(direction), std::sin(direction));
                    const auto pose = Quat::sRotation(axis, bend) * Quat::sRotation(Vec3::sAxisX(), axial);
                    const auto spans = RagdollEnhancement::fitCreatureJoint(limits, pose);
                    EXPECT_EQ(spans, RagdollEnhancement::fitCreatureJoint(limits, -pose));
                    EXPECT_EQ(spans, JPH::Vec3::sMax(limits, spans));
                    JPH::SwingTwistConstraintPart joint;
                    RagdollEnhancement::setLimits(joint, spans, 0.f);
                    Quat swing, twist;
                    pose.GetSwingTwist(swing, twist);
                    JPH::uint clamped;
                    joint.ClampSwingTwist(swing, twist, clamped);
                    EXPECT_EQ(clamped, 0u) << direction << " " << bend << " " << axial;
                }
    }

    TEST(BipedHip, BothSidesAllowSeatedFlexionAndLimitExtension)
    {
        // A winged biped can land sitting with both feet pinned to the
        // floor. A hip stop before 90 degrees forces the knees apart.
        for (const auto& pose : { Quat::sIdentity(), Quat::sRotation(Vec3(1, 2, 3).Normalized(), 2.4f) })
        {
            const auto right = pose.RotateAxisX();
            const auto forward = pose.RotateAxisY();
            const auto up = pose.RotateAxisZ();
            for (float side : { -1.f, 1.f })
            {
                const auto axis = bipedHipLimitAxis(right, forward, up, side);
                EXPECT_TRUE(axis.IsNormalized());
                EXPECT_GT(axis.Dot(right) * side, 0.f);
                const auto y = right.Cross(axis).Normalized();
                const auto z = axis.Cross(y);
                JPH::SwingTwistConstraintPart limits;
                RagdollEnhancement::setLimits(limits, Vec3(68, 32, 25) * JPH::DegreesToRadians(1.f), 0.f);
                const auto allows = [&](float angle) {
                    const auto thigh = Quat::sRotation(right, JPH::DegreesToRadians(angle)) * -up;
                    auto swing = Quat::sFromTo(Vec3::sAxisX(), Vec3(axis.Dot(thigh), y.Dot(thigh), z.Dot(thigh)));
                    auto twist = Quat::sIdentity();
                    JPH::uint clamped;
                    limits.ClampSwingTwist(swing, twist, clamped);
                    return clamped == 0;
                };
                EXPECT_TRUE(allows(95.f));
                EXPECT_TRUE(allows(0.f));
                EXPECT_FALSE(allows(-45.f));
            }
        }
    }

    TEST_F(JoltWorld, BentKneeRetainsLateralClearanceWithoutDrivingAgainstTheHardLimit)
    {
        auto* anchor = add(new JPH::SphereShape(1), RVec3(0, 0, 10), ObjectLayers::WORLD);
        auto* child = add(new JPH::SphereShape(1), RVec3::sZero(), ObjectLayers::RAGDOLL);
        const auto a = JPH::Mat44::sIdentity();
        const auto b = JPH::Mat44::sTranslation(Vec3(0, 0, 10));
        const Vec3 spans(JPH::DegreesToRadians(70.f), JPH::DegreesToRadians(12.f), JPH::DegreesToRadians(12.f));
        RagdollEnhancement::ConeTwist joint(*anchor, *child, a, b, JPH::ESwingType::Pyramid);
        joint.configure(a, b, spans);
        RagdollJointControl link;
        link.joint = &joint;
        link.configureDrive(true, mWorld.GetGravity().Length());
        // Near full flexion with six degrees of lateral rotation, as in a
        // crouched scamp. An elliptical cone would already be at its stop.
        const auto swing = [](float lateral) {
            const auto yz = Quat::sRotation(Vec3::sAxisZ(), JPH::DegreesToRadians(64.f))
                * Quat::sRotation(Vec3::sAxisY(), JPH::DegreesToRadians(lateral));
            return Quat(0.f, yz.GetY(), yz.GetZ(), yz.GetW()).Normalized();
        };
        mScheduler.bodies().SetRotation(child->GetID(), swing(6.f), JPH::EActivation::Activate);
        link.drive(true, false, 1.f, 0.f);
        EXPECT_EQ(joint.constraint()->GetSwingMotorState(), JPH::EMotorState::Off);
        EXPECT_EQ(joint.limitViolation(joint.relativeRotation()), 0.f);
        const auto target = swing(11.f);
        joint.constraint()->SetTargetOrientationCS(target);
        EXPECT_NEAR(joint.constraint()->GetTargetOrientationCS().Dot(target), 1.f, 1.e-5f);
        EXPECT_GT(joint.limitViolation(swing(14.f)), 0.f);
        auto restored = swing(14.f);
        EXPECT_TRUE(joint.clampToLimits(restored));
        EXPECT_NEAR(joint.limitViolation(restored), 0.f, 1.e-4f);
        joint.constraint()->SetTargetOrientationCS(swing(14.f));
        EXPECT_NEAR(std::abs(joint.constraint()->GetTargetOrientationCS().Dot(restored)), 1.f, 1.e-5f);
        EXPECT_NEAR(joint.limitViolation(joint.constraint()->GetTargetOrientationCS()), 0.f, 1.e-4f);
    }

    TEST_F(JoltWorld, NativeMotorDampsAFreeNeckWithoutPullingItBackToTheBindPose)
    {
        auto* anchor = add(new JPH::SphereShape(1), RVec3(0, 0, 10), ObjectLayers::WORLD);
        auto* head = add(new JPH::SphereShape(2), RVec3::sZero(), ObjectLayers::RAGDOLL);
        const auto parentFrame = JPH::Mat44::sIdentity();
        const auto childFrame = JPH::Mat44::sTranslation(Vec3(0, 0, 10));
        RagdollEnhancement::ConeTwist joint(*anchor, *head, parentFrame, childFrame);
        joint.configure(parentFrame, childFrame, Vec3::sReplicate(1.3f));
        RagdollJointControl link;
        link.neck = true;
        link.joint = &joint;
        link.configureDrive(true, mWorld.GetGravity().Length());
        mWorld.AddConstraint(joint.constraint());
        // A velocity motor can stop rotation on its very first step. Start
        // away from the bind pose so a return to it is observable regardless.
        constexpr float initialAngle = .3f;
        mWorld.GetBodyInterface().SetRotation(head->GetID(), Quat::sRotation(Vec3::sAxisZ(), initialAngle),
            JPH::EActivation::Activate);
        head->SetAngularVelocity(Vec3(0, 0, 2));
        link.drive(true, false, 1.f, 1.f);
        step();
        EXPECT_GT(joint.constraint()->GetTotalLambdaMotor().Length(), 0.f);
        EXPECT_LT(head->GetAngularVelocity().Length(), 2.f);
        step(240);
        EXPECT_FALSE(head->IsActive());
        EXPECT_NEAR(head->GetAngularVelocity().Length(), 0.f, .01f);
        EXPECT_NEAR(joint.relativeRotation().GetRotationAngle(Vec3::sAxisZ()), initialAngle, .02f);
        EXPECT_NEAR(head->GetPosition().GetZ(), 0., .1);
        mWorld.RemoveConstraint(joint.constraint());
    }

    TEST_F(JoltWorld, DroppedEquipmentCannotBlockPlacementAboveTheFloor)
    {
        add(new JPH::PlaneShape(JPH::Plane(Vec3::sAxisZ(), 0)), RVec3::sZero(), ObjectLayers::WORLD);
        // A loose prop overhead is on the other side of the floor from
        // the submerged limb. Only fixed scenery can block its placement.
        add(new JPH::BoxShape(Vec3(10, 10, 3)), RVec3(0, 0, 6), ObjectLayers::PROP);
        JPH::BodyCreationSettings settings(new JPH::SphereShape(8), RVec3(0, 0, -30),
            Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
        configureDynamicBody(settings, 1.f);
        auto* body = mScheduler.createPhysicsBody(settings);
        mBodies.push_back(body);
        mScheduler.addRagdollBodies({ body }, {}, nullptr, Vec3(0, 0, 60), RagdollStart::Active);
        EXPECT_NEAR(body->GetPosition().GetZ(), 8.5, .01);
        mScheduler.removeRagdollBodies({ body }, {}, nullptr);
    }

    TEST(LimbPose, AllLegacyLimbMasksRestoreInAnExteriorWithoutAcceptingMalformedPoses)
    {
        using namespace MWPhysics::LimbSevering;
        const auto frame = JPH::RMat44::sRotationTranslation(
            Quat::sRotation(Vec3::sAxisZ(), .8f), RVec3(96515, 115568, 1474));
        std::array<JPH::RMat44, PartCount> parts;
        for (std::size_t i = 0; i < parts.size(); ++i)
            parts[i] = frame * JPH::RMat44::sRotationTranslation(
                Quat::sRotation(Vec3::sAxisX(), .13f * i), RVec3(i * 230, i * 70, 12));
        for (unsigned mask = 1; mask <= 15; ++mask)
        {
            const auto pose = encodePose(mask, parts, frame);
            ASSERT_EQ(pose.size(), 316u);
            const auto restored = decodePose(pose, mask, frame);
            ASSERT_TRUE(restored);
            for (std::size_t i = 0; i < parts.size(); ++i)
            {
                EXPECT_LT((parts[i].GetTranslation() - (*restored)[i].GetTranslation()).Length(), .04);
                EXPECT_NEAR(std::abs(parts[i].GetQuaternion().Dot((*restored)[i].GetQuaternion())), 1.f, .00001f);
            }
            EXPECT_FALSE(decodePose(pose, mask ^ 1, frame));
            EXPECT_FALSE(decodePose(pose + "x", mask, frame));
            EXPECT_FALSE(decodePose(pose.substr(0, pose.size() - 1), mask, frame));
            auto bad = pose;
            bad.replace(8, 4, 4, char(255));
            EXPECT_FALSE(decodePose(bad, mask, frame));
            bad = pose;
            bad.replace(8 + 3 * sizeof(float), 4 * sizeof(float), 4 * sizeof(float), char(0));
            EXPECT_FALSE(decodePose(bad, mask, frame));
        }
        EXPECT_TRUE(encodePose(16, parts, frame).empty());
        parts[0] = frame * JPH::RMat44::sTranslation(RVec3(MaximumOffset * 2, 0, 0));
        EXPECT_TRUE(encodePose(1, parts, frame).empty());
    }

    TEST(LimbPose, SeparationSpeedIsIndependentOfTheImpactAndZeroOnLoad)
    {
        using namespace MWPhysics::LimbSevering;
        const Vec3 direction(12, -6, 9);
        const auto velocity = separationVelocity(direction);
        EXPECT_NEAR(velocity.Length(), 40.f, .0001f);
        EXPECT_NEAR(velocity.Normalized().Dot(direction.Normalized()), 1.f, .00001f);
        EXPECT_EQ(separationVelocity(Vec3::sZero()).LengthSq(), 0.f);
        EXPECT_EQ(separationVelocity(Vec3(std::numeric_limits<float>::quiet_NaN(), 0, 0)).LengthSq(), 0.f);
    }

    TEST(LimbPose, BoneRotationsHaveAnExplicitFormatEvenOnAnElevenLinkCreature)
    {
        using namespace MWPhysics::LimbSevering;
        const auto frame = JPH::RMat44::sRotationTranslation(Quat::sRotation(Vec3::sAxisZ(), .8f), RVec3(14, 21, 0));
        const auto angle = Quat::sRotation(Vec3::sAxisX(), .4f);
        const auto part = JPH::RMat44::sRotationTranslation(angle, RVec3(18, 30, -7));
        const std::vector<JPH::RMat44> pose(PartCount, part);
        const auto npc = encodePose(LeftArm, pose, frame);
        EXPECT_TRUE(npc.starts_with("LSP1"));
        EXPECT_EQ(npc.size(), PoseBytes);
        EXPECT_FALSE(decodePose(npc, LeftArm, PartCount, frame, Orientation::Bone));
        const auto bytes = encodePose(LeftArm, pose, frame, Orientation::Bone);
        EXPECT_TRUE(bytes.starts_with("LSP3"));
        EXPECT_FALSE(decodePose(bytes, LeftArm, PartCount, frame));
        EXPECT_FALSE(decodePose(bytes, RightArm, PartCount, frame, Orientation::Bone));
        EXPECT_FALSE(decodePose(bytes, LeftArm, PartCount - 1, frame, Orientation::Bone));
        EXPECT_FALSE(decodePose(bytes.substr(0, bytes.size() - 1), LeftArm, PartCount, frame, Orientation::Bone));
        const auto decoded = decodePose(bytes, LeftArm, PartCount, frame, Orientation::Bone);
        ASSERT_TRUE(decoded);
        EXPECT_NEAR(std::abs(decoded->front().GetQuaternion().Dot(angle)), 1.f, .00001f);
        EXPECT_LT((decoded->front().GetTranslation() - part.GetTranslation()).Length(), .00001);
    }

    TEST_F(JoltWorld, PreplacedCorpseRestsOnItsLowestLinkWithoutFallingOrWaking)
    {
        add(new JPH::PlaneShape(JPH::Plane(Vec3::sAxisZ(), 0)), RVec3::sZero(), ObjectLayers::WORLD);
        add(new JPH::BoxShape(Vec3(6, 6, 3)), RVec3(10, 0, 3), ObjectLayers::RIGID_SURFACE);
        std::vector<JPH::Body*> links;
        for (const int x : { -10, 10 })
        {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(3), RVec3(x, 0, 27),
                Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* body = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(body);
            links.push_back(body);
        }
        mScheduler.addRagdollBodies(links, {}, nullptr, Vec3(0, 0, 27), RagdollStart::Placed);
        mScheduler.sleepRagdollBodies(links);
        step(12);
        for (const auto* body : links)
        {
            EXPECT_FALSE(body->IsActive());
            EXPECT_NEAR(body->GetPosition().GetZ(), 9., .02);
            EXPECT_NEAR(body->GetLinearVelocity().Length(), 0.f, .001f);
        }
        EXPECT_NEAR((links[0]->GetPosition() - links[1]->GetPosition()).Length(), 20., .001);
        mScheduler.removeRagdollBodies(links, {}, nullptr);
    }

    TEST_F(JoltWorld, AnImportedJointCrossingAOneSidedFloorRecoversItsBuriedLink)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = { { -100, -100, 0 }, { 100, -100, 0 }, { 0, 100, 0 } };
        mesh.mIndexedTriangles.emplace_back(0, 1, 2);
        const auto floor = mesh.Create();
        ASSERT_FALSE(floor.HasError());
        add(floor.Get(), RVec3::sZero(), ObjectLayers::WORLD);
        add(floor.Get(), RVec3(0, 0, 65), ObjectLayers::WORLD);
        const auto link = [&](float z) {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(4), RVec3(0, 0, z),
                Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* part = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(part);
            return part;
        };
        auto* upper = link(8.f);
        auto* lower = link(-36.f);
        const auto a = JPH::Mat44::sTranslation(Vec3(0, 0, -22));
        const auto b = JPH::Mat44::sTranslation(Vec3(0, 0, 22));
        RagdollEnhancement::ConeTwist joint(*upper, *lower, a, b);
        joint.configure(a, b, Vec3::sReplicate(.5f));
        mScheduler.addRagdollBodies({ upper, lower }, { &joint }, nullptr, Vec3::sZero(),
            RagdollStart::RestoredWhole, -40.f);
        EXPECT_NEAR(upper->GetPosition().GetZ(), 48., .01);
        EXPECT_NEAR(lower->GetPosition().GetZ(), 4., .01);
        mScheduler.removeRagdollBodies({ upper, lower }, { &joint }, nullptr);
    }

    TEST_F(JoltWorld, StraighteningASavedLimbPreservesItsStoreyAndItsJoint)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = { { -150, -150, 0 }, { 150, -150, 0 }, { 0, 150, 0 } };
        mesh.mIndexedTriangles.emplace_back(0, 1, 2);
        const auto floor = mesh.Create();
        ASSERT_FALSE(floor.HasError());
        add(floor.Get(), RVec3::sZero(), ObjectLayers::WORLD);
        add(floor.Get(), RVec3(0, 0, 64), ObjectLayers::WORLD);
        std::vector<JPH::Body*> parts;
        for (float x : { 0.f, 24.f })
        {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(4), RVec3(x, 0, 68),
                Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            parts.push_back(mScheduler.createPhysicsBody(settings));
            mBodies.push_back(parts.back());
        }
        mScheduler.addRagdollBodies(parts, {}, nullptr, Vec3(0, 0, 64), RagdollStart::RestoredWhole);
        std::array pose{ JPH::RMat44::sTranslation(RVec3(0, 0, 68)), JPH::RMat44::sTranslation(RVec3(0, 0, 44)) };
        const float lift = RagdollEnhancement::projectedSupportLift(parts, pose);
        EXPECT_FLOAT_EQ(lift, 24.f);
        for (std::size_t i = 0; i < parts.size(); ++i)
        {
            pose[i].SetTranslation(pose[i].GetTranslation() + RVec3(0, 0, lift));
            mScheduler.restoreRagdollPart(*parts[i], pose[i], Vec3::sZero(), Vec3::sZero());
        }
        mScheduler.fitFragment(parts);
        EXPECT_NEAR(parts.front()->GetPosition().GetZ(), 92., .01);
        EXPECT_NEAR(parts.back()->GetPosition().GetZ(), 68., .01);
        EXPECT_NEAR(RagdollEnhancement::projectedSupportLift(parts, pose), 0.f, .01);
        mScheduler.removeRagdollBodies(parts, {}, nullptr);
    }

    TEST_F(JoltWorld, ImportedCreatureUsesThePosedCompoundToClearAThinFloor)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = { { -100, -100, 0 }, { 100, -100, 0 }, { 0, 100, 0 } };
        mesh.mIndexedTriangles.emplace_back(0, 1, 2);
        const auto floor = mesh.Create();
        ASSERT_FALSE(floor.HasError());
        add(floor.Get(), RVec3::sZero(), ObjectLayers::WORLD);

        // A short lower link is entirely below the triangle. A sweep
        // down from this pose would stop on the link 40 units above it.
        JPH::StaticCompoundShapeSettings parts;
        parts.AddShape(Vec3(0, 0, -4), Quat::sIdentity(), new JPH::SphereShape(2));
        parts.AddShape(Vec3(0, 0, 46), Quat::sIdentity(), new JPH::SphereShape(6));
        const auto shape = parts.Create();
        ASSERT_FALSE(shape.HasError());
        JPH::BodyCreationSettings settings(shape.Get(), RVec3::sZero(), Quat::sIdentity(),
            JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
        configureDynamicBody(settings, 1.f);
        auto* body = mScheduler.createPhysicsBody(settings);
        mBodies.push_back(body);
        mScheduler.addRagdollBodies({ body }, {}, nullptr, Vec3::sZero(), RagdollStart::RestoredWhole, 0.f);
        EXPECT_NEAR(body->GetPosition().GetZ(), 6., .02);
        mScheduler.sleepRagdollBodies({ body });
        mScheduler.bodies().ActivateBody(body->GetID());
        step(60);
        EXPECT_NEAR(body->GetPosition().GetZ(), 6., .15);
        mScheduler.removeRagdollBodies({ body }, {}, nullptr);
    }

    TEST_F(JoltWorld, ShortenedCreatureFindsItsSavedSupportWithoutPassingAnInterveningFloor)
    {
        add(new JPH::PlaneShape(JPH::Plane(Vec3::sAxisZ(), 0)), RVec3::sZero(), ObjectLayers::WORLD);
        add(new JPH::BoxShape(Vec3(10, 10, 1)), RVec3(50, 0, 44), ObjectLayers::WORLD);
        for (const float x : { 0.f, 50.f })
        {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(3), RVec3(x, 0, 146),
                Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* body = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(body);
            mScheduler.addRagdollBodies({ body }, {}, nullptr, Vec3::sZero(), RagdollStart::RestoredWhole, 2.f);
            EXPECT_NEAR(body->GetPosition().GetZ(), x > 0 ? 48. : 3., .02);
            mScheduler.removeRagdollBodies({ body }, {}, nullptr);
        }
    }

    TEST_F(JoltWorld, RestoredSkinContactsPreserveTheAnchorButBuriedLinksAreLifted)
    {
        add(new JPH::PlaneShape(JPH::Plane(Vec3::sAxisZ(), 0)), RVec3::sZero(), ObjectLayers::WORLD);
        const float envelope = mWorld.GetPhysicsSettings().mSpeculativeContactDistance;
        for (const float overlap : { -.5f * envelope, .5f * envelope, 2.f * envelope })
        {
            const float height = 3.f - overlap;
            JPH::BodyCreationSettings settings(new JPH::SphereShape(3), RVec3(0, 0, height),
                Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* body = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(body);
            mScheduler.addRagdollBodies({ body }, {}, nullptr, Vec3(0, 0, height), RagdollStart::RestoredWhole);
            mScheduler.sleepRagdollBodies({ body });
            step(12);
            EXPECT_FALSE(body->IsActive());
            EXPECT_NEAR(body->GetPosition().GetZ(), overlap > envelope ? 3.f : height, .001);
            mScheduler.removeRagdollBodies({ body }, {}, nullptr);
        }
    }

    TEST_F(JoltWorld, ANewCutClearsFloorPenetrationButKeepsAirborneMotion)
    {
        add(new JPH::PlaneShape(JPH::Plane(Vec3::sAxisZ(), 0)), RVec3::sZero(), ObjectLayers::WORLD);
        for (float height : { 1.5f, 18.f })
        {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(3), RVec3(0, 0, height),
                Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* body = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(body);
            mScheduler.addRagdollBodies({ body }, {}, nullptr, Vec3(0, 0, height), RagdollStart::Saved);
            const Vec3 velocity(4, 5, 11);
            const Vec3 spin(0, 1, 2);
            mScheduler.bodies().SetLinearAndAngularVelocity(body->GetID(), velocity, spin);
            mScheduler.fitFragment({ body }, PhysicsTaskScheduler::FragmentFit::Resized);
            EXPECT_NEAR(body->GetPosition().GetZ(), std::max(height, 3.f), .01);
            EXPECT_TRUE(body->GetLinearVelocity().IsClose(velocity));
            EXPECT_TRUE(body->GetAngularVelocity().IsClose(spin));
            EXPECT_TRUE(body->IsActive());
            mScheduler.removeRagdollBodies({ body }, {}, nullptr);
        }
    }

    TEST_F(JoltWorld, GrowingACutHullAcrossASingleSidedTriangleUsesTheOriginalSupportSide)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = { { -100, -100, 0 }, { 100, -100, 0 }, { 0, 100, 0 } };
        mesh.mIndexedTriangles.emplace_back(0, 1, 2);
        const auto floor = mesh.Create();
        ASSERT_FALSE(floor.HasError());
        add(floor.Get(), RVec3::sZero(), ObjectLayers::WORLD);
        // After fitting the skin the shape is centred below the floor.
        // Its old bottom was at zero. Keep the two links together.
        std::vector<JPH::Body*> parts;
        for (float height : { -2.f, 8.f })
        {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(3), RVec3(0, 0, height),
                Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* body = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(body);
            parts.push_back(body);
        }
        mScheduler.addRagdollBodies(parts, {}, nullptr, Vec3::sZero(), RagdollStart::Saved);
        mScheduler.fitFragment(parts, PhysicsTaskScheduler::FragmentFit::Resized, 5.f);
        EXPECT_NEAR(parts.front()->GetPosition().GetZ(), 3.f, .01);
        EXPECT_NEAR(parts.back()->GetPosition().GetZ(), 13.f, .01);
        mScheduler.removeRagdollBodies(parts, {}, nullptr);
    }

    TEST_F(JoltWorld, NewFootHullCanReturnThroughTheBackFaceOfItsSupport)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = { { -100, -100, 0 }, { 100, -100, 0 }, { 0, 100, 0 } };
        mesh.mIndexedTriangles.emplace_back(0, 1, 2);
        PhysicsSystemHelpers::addBackFacesToOpenComponents(mesh);
        const auto floor = mesh.Create();
        ASSERT_FALSE(floor.HasError());
        add(floor.Get(), RVec3::sZero(), ObjectLayers::RIGID_SURFACE);

        // A paw can start wholly below a thin floor after a shape change.
        // The upward correction encounters the added back face at a
        // positive fraction, even though the old shape rested above it.
        JPH::BodyCreationSettings settings(new JPH::SphereShape(3), RVec3(0, 0, -6), Quat::sIdentity(),
            JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
        configureDynamicBody(settings, 1.f);
        auto* body = mScheduler.createPhysicsBody(settings);
        mBodies.push_back(body);
        mScheduler.addRagdollBodies({ body }, {}, nullptr, Vec3::sZero(), RagdollStart::Saved);
        mScheduler.fitFragment({ body }, PhysicsTaskScheduler::FragmentFit::Resized, 9.f);
        EXPECT_NEAR(body->GetPosition().GetZ(), 3.f, .01);
        step(60);
        EXPECT_NEAR(body->GetPosition().GetZ(), 3.f, .1);
        mScheduler.removeRagdollBodies({ body }, {}, nullptr);
    }

    TEST_F(JoltWorld, OldTorsoAnchorRecoversABuriedArmBelowAnotherStorey)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = { { -100, -100, 0 }, { 100, -100, 0 }, { 0, 100, 0 } };
        mesh.mIndexedTriangles.emplace_back(0, 1, 2);
        PhysicsSystemHelpers::addBackFacesToOpenComponents(mesh);
        const auto floor = mesh.Create();
        ASSERT_FALSE(floor.HasError());
        for (float height : { -60.f, 0.f, 49.f })
            add(floor.Get(), RVec3(0, 0, height), ObjectLayers::RIGID_SURFACE);

        // BSP1 only saves the chest anchor. With a different pose on load
        // the forearm can lie wholly below the floor. A sweep that lifts
        // both links above the anchor also passes the next storey.
        expectLegacyHalfLift(22.f, -10.f, 14.f);
    }

    TEST_F(JoltWorld, OldTorsoAnchorDoesNotMoveAnAirborneHalfOntoAHigherFloor)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = { { -100, -100, 0 }, { 100, -100, 0 }, { 0, 100, 0 } };
        mesh.mIndexedTriangles.emplace_back(0, 1, 2);
        const auto floor = mesh.Create();
        ASSERT_FALSE(floor.HasError());
        for (float height : { 0.f, 49.f })
            add(floor.Get(), RVec3(0, 0, height), ObjectLayers::WORLD);
        expectLegacyHalfLift(32.f, 8.f, 0.f);
    }

    TEST_F(JoltWorld, LegacyCreatureFragmentsSleepOnlyOnSupportAndCanWakeIndependently)
    {
        add(new JPH::PlaneShape(JPH::Plane(Vec3::sAxisZ(), 0)), RVec3::sZero(), ObjectLayers::WORLD);
        const auto piece = [&](float x, float height) {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(3), RVec3(x, 0, height),
                Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* body = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(body);
            mScheduler.addRagdollBodies({ body }, {}, nullptr, Vec3(x, 0, height), RagdollStart::Saved);
            mScheduler.fitFragment({ body }, PhysicsTaskScheduler::FragmentFit::SleepOnSupport);
            return body;
        };
        auto* torso = piece(0, 1.5f);
        auto* resting = piece(40, 3.f);
        auto* falling = piece(-40, 24.f);
        EXPECT_FALSE(torso->IsActive());
        EXPECT_NEAR(torso->GetPosition().GetZ(), 3.f, .01);
        EXPECT_FALSE(resting->IsActive());
        EXPECT_TRUE(falling->IsActive());
        EXPECT_NEAR(falling->GetPosition().GetZ(), 24.f, .01);
        mScheduler.bodies().AddImpulse(resting->GetID(), Vec3(0, 0, 160));
        step(3);
        EXPECT_GT(resting->GetPosition().GetZ(), 3.);
        EXPECT_LT(falling->GetPosition().GetZ(), 24.);
        EXPECT_FALSE(torso->IsActive());
        mScheduler.removeRagdollBodies({ torso, resting, falling }, {}, nullptr);
    }

    TEST_F(JoltWorld, RestoredLinkAgainstANearlyVerticalWallFindsTheFloor)
    {
        add(new JPH::PlaneShape(JPH::Plane(Vec3::sAxisZ(), 0)), RVec3::sZero(), ObjectLayers::WORLD);
        const auto side = Vec3(1, 0, .06f).Normalized();
        add(new JPH::PlaneShape(JPH::Plane(side, 0)), RVec3::sZero(), ObjectLayers::WORLD);
        const float x = (3.01f - 11 * side.GetZ()) / side.GetX();
        JPH::BodyCreationSettings settings(new JPH::SphereShape(3), RVec3(x, 0, 11),
            Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
        configureDynamicBody(settings, 1.f);
        auto* body = mScheduler.createPhysicsBody(settings);
        mBodies.push_back(body);
        mScheduler.addRagdollBodies({ body }, {}, nullptr, Vec3(x, 0, 11), RagdollStart::RestoredWhole);
        mScheduler.sleepRagdollBodies({ body });
        step(12);
        EXPECT_FALSE(body->IsActive());
        EXPECT_NEAR(body->GetPosition().GetZ(), 3., .1);
        EXPECT_GE(Vec3(body->GetPosition()).Dot(side), 2.9f);
        mScheduler.removeRagdollBodies({ body }, {}, nullptr);
    }

    TEST_F(JoltWorld, PreplacedCorpseClearsTheStandingNeighbourWithoutSinkingOrClimbing)
    {
        add(new JPH::PlaneShape(JPH::Plane(Vec3::sAxisZ(), 0)), RVec3::sZero(), ObjectLayers::WORLD);
        add(new JPH::BoxShape(Vec3(6, 6, 20)), RVec3(10, 0, 20), ObjectLayers::ACTOR);
        JPH::BodyCreationSettings settings(new JPH::SphereShape(6), RVec3(0, 0, 11),
            Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
        configureDynamicBody(settings, 1.f);
        auto* body = mScheduler.createPhysicsBody(settings);
        mBodies.push_back(body);
        mScheduler.addRagdollBodies({ body }, {}, nullptr, Vec3(0, 0, 11), RagdollStart::Placed);
        mScheduler.sleepRagdollBodies({ body });
        step(12);
        EXPECT_FALSE(body->IsActive());
        EXPECT_NEAR(body->GetPosition().GetX(), -2. - mWorld.GetPhysicsSettings().mSpeculativeContactDistance, .02);
        EXPECT_NEAR(body->GetPosition().GetZ(), 6., .02);
        mScheduler.removeRagdollBodies({ body }, {}, nullptr);
    }

    TEST_F(JoltWorld, PlacedCorpseClearsTheFootprintOfAnActorEvenWhenTheContactNormalIsVertical)
    {
        add(new JPH::PlaneShape(JPH::Plane(Vec3::sAxisZ(), 0)), RVec3::sZero(), ObjectLayers::WORLD);
        add(new JPH::BoxShape(Vec3(14, 33, 25)), RVec3(1, 0, 25), ObjectLayers::ACTOR);
        JPH::BodyCreationSettings settings(new JPH::SphereShape(3), RVec3(0, 0, 3),
            Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
        configureDynamicBody(settings, 1.f);
        auto* body = mScheduler.createPhysicsBody(settings);
        mBodies.push_back(body);
        mScheduler.addRagdollBodies({ body }, {}, nullptr, Vec3(0, 0, 3), RagdollStart::Placed);
        mScheduler.sleepRagdollBodies({ body });
        step(12);
        EXPECT_FALSE(body->IsActive());
        EXPECT_NEAR(body->GetPosition().GetX(), -16. - mWorld.GetPhysicsSettings().mSpeculativeContactDistance, .02);
        EXPECT_NEAR(body->GetPosition().GetZ(), 3., .02);
        mScheduler.removeRagdollBodies({ body }, {}, nullptr);
    }

    TEST_F(JoltWorld, AShorterRestoredLimbClearsThePlayerWhenItIsLoweredButStaysPutOnReload)
    {
        add(new JPH::PlaneShape(JPH::Plane(Vec3::sAxisZ(), 0)), RVec3::sZero(), ObjectLayers::WORLD);
        add(new JPH::BoxShape(Vec3(20, 32, 54)), RVec3(1, 0, 54), ObjectLayers::ACTOR);
        const auto restore = [&](RVec3 position) {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(55), position, Quat::sIdentity(),
                JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* body = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(body);
            mScheduler.addRagdollBodies({ body }, {}, nullptr, Vec3::sZero(), RagdollStart::RestoredWhole, 0.f);
            mScheduler.sleepRagdollBodies({ body });
            step(12);
            EXPECT_FALSE(body->IsActive());
            const auto result = body->GetPosition();
            mScheduler.removeRagdollBodies({ body }, {}, nullptr);
            return result;
        };
        const auto placed = restore(RVec3(0, 0, 207));
        EXPECT_NEAR(placed.GetX(), -74. - mWorld.GetPhysicsSettings().mSpeculativeContactDistance, .02);
        EXPECT_NEAR(placed.GetZ(), 55., .02);
        add(new JPH::BoxShape(Vec3(20, 32, 54)), RVec3(placed.GetX(), 0, 54), ObjectLayers::ACTOR);
        EXPECT_NEAR((restore(placed) - placed).Length(), 0., .01);
    }

    TEST_F(JoltWorld, ImportedCorpseFindsTheNewSurfaceOnceWithoutFollowingTheStandingCollider)
    {
        add(new JPH::PlaneShape(JPH::Plane(Vec3::sAxisZ(), 0)), RVec3::sZero(), ObjectLayers::WORLD);
        add(new JPH::BoxShape(Vec3(6, 6, 20)), RVec3(10, 0, 20), ObjectLayers::ACTOR);
        for (const double oldBottom : { -1.375, 3.125 })
        {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(6), RVec3(0, 0, 6 + oldBottom),
                Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* body = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(body);
            mScheduler.addRagdollBodies({ body }, {}, nullptr, Vec3(0, 0, 6), RagdollStart::RestoredWhole);
            mScheduler.sleepRagdollBodies({ body });
            step(12);
            EXPECT_FALSE(body->IsActive());
            EXPECT_NEAR(body->GetPosition().GetX(), 0., .01);
            EXPECT_NEAR(body->GetPosition().GetZ(), 6., .01);
            EXPECT_NEAR(body->GetLinearVelocity().Length(), 0.f, .001f);
            mScheduler.removeRagdollBodies({ body }, {}, nullptr);
        }
    }

    TEST_F(JoltWorld, NewRigsClearLongTipsWhileSavedPosesKeepTheirOffsets)
    {
        add(new JPH::PlaneShape(JPH::Plane(Vec3::sAxisZ(), 0)), RVec3::sZero(), ObjectLayers::WORLD);
        JPH::BodyCreationSettings settings(new JPH::CapsuleShape(118, 2), RVec3(0, 0, 100),
            Quat::sRotation(Vec3::sAxisX(), JPH::JPH_PI / 2), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
        configureDynamicBody(settings, 1.f);
        for (const auto placement : { RagdollStart::Active, RagdollStart::Placed, RagdollStart::Saved })
        {
            auto* body = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(body);
            mScheduler.addRagdollBodies({ body }, {}, nullptr, Vec3(0, 0, 100), placement);
            if (placement == RagdollStart::Placed)
            {
                mScheduler.sleepRagdollBodies({ body });
                EXPECT_FALSE(body->IsActive());
                // A placed corpse is fitted to the surface before it goes to
                // sleep. It must not retain the free fall clearance.
                EXPECT_NEAR(body->GetPosition().GetZ(), 120., .01);
                EXPECT_NEAR(shapeBottom(*body->GetShape(), body->GetCenterOfMassTransform()), 0.f, .01f);
            }
            else if (placement == RagdollStart::Active)
            {
                EXPECT_NEAR(body->GetPosition().GetZ(), 120.5, .01);
                EXPECT_NEAR(shapeBottom(*body->GetShape(), body->GetCenterOfMassTransform()), .5f, .01f);
                step(12);
                EXPECT_GE(shapeBottom(*body->GetShape(), body->GetCenterOfMassTransform()), -.2f);
            }
            else
                EXPECT_DOUBLE_EQ(body->GetPosition().GetZ(), 100.);
            mScheduler.removeRagdollBodies({ body }, {}, nullptr);
        }
    }

    TEST_F(JoltWorld, BottleRollsDownhillAndComesToRestOnLevelGround)
    {
        JPH::ConvexHullShapeSettings hull;
        for (const auto& [height, radius] : { std::pair{ -12.f, 4.f }, { 5.f, 4.f }, { 8.f, 1.5f }, { 12.f, 1.5f } })
            for (int i = 0; i < 24; ++i)
            {
                const float angle = 2 * JPH::JPH_PI * i / 24;
                hull.mPoints.emplace_back(radius * std::cos(angle), height, radius * std::sin(angle));
            }
        const auto shape = hull.Create();
        ASSERT_FALSE(shape.HasError());
        auto* floor = add(new JPH::PlaneShape(JPH::Plane(Vec3::sAxisZ(), 0)), RVec3::sZero(), ObjectLayers::WORLD);
        floor->SetFriction(.75f);
        auto* bottle = add(shape.Get(), RVec3(0, 0, 8), ObjectLayers::PROP);
        for (bool slope : { true, false })
        {
            const auto rotation = Quat::sRotation(Vec3::sAxisY(), slope ? .16f : 0.f);
            mScheduler.bodies().SetRotation(floor->GetID(), rotation, JPH::EActivation::DontActivate);
            mScheduler.bodies().SetPositionRotationAndVelocity(bottle->GetID(), RVec3(0, 0, 8), Quat::sIdentity(),
                Vec3(20, 0, 0), Vec3(0, 5, 0));
            mScheduler.bodies().ActivateBody(bottle->GetID());
            step(240, 1.f / 60);
            const auto start = bottle->GetPosition();
            float turn = 0;
            for (int i = 0; i < 240; ++i)
            {
                step(1, 1.f / 60);
                turn += std::abs(bottle->GetAngularVelocity().GetY()) / 60;
            }
            if (slope)
            {
                EXPECT_GT((bottle->GetPosition() - start).Length(), 30.);
                EXPECT_GT(turn, 4.f);
            }
            else
            {
                step(1200, 1.f / 60);
                EXPECT_FALSE(bottle->IsActive());
            }
        }
    }

    TEST_F(JoltWorld, DeepSceneryContactCannotLaunchAnOverlappingHull)
    {
        add(new JPH::PlaneShape(JPH::Plane(Vec3::sAxisZ(), 0)), RVec3::sZero(), ObjectLayers::WORLD);
        auto* body = add(new JPH::BoxShape(Vec3::sReplicate(10)), RVec3::sZero(), ObjectLayers::RAGDOLL);
        // Position correction should not impart a large upward velocity, even
        // when an animation starts inside the floor on the first frame.
        for (const int hz : { 60, 120, 240 })
        {
            for (const int depth : { 5, 50, 150 })
            {
                mScheduler.bodies().SetPositionRotationAndVelocity(body->GetID(), RVec3(0, 0, 10 - depth),
                    Quat::sIdentity(), Vec3::sZero(), Vec3::sZero());
                mScheduler.bodies().ActivateBody(body->GetID());
                step(1, 1.f / hz);
                EXPECT_LT(body->GetLinearVelocity().GetZ(), 60.f);
                EXPECT_GT(body->GetPosition().GetZ(), 10 - depth);
            }
        }
    }

    TEST_F(JoltWorld, WedgedFragmentSleepsOnlyWithSupportAndWakesOnMotion)
    {
        auto* body = add(new JPH::BoxShape(Vec3::sReplicate(2)), RVec3(0, 0, 1600), ObjectLayers::RAGDOLL);
        for (const int sign : { -1, 1 })
            add(new JPH::BoxShape(Vec3(1, 50, 1200)), RVec3(sign * 3, 0, 1000), ObjectLayers::WORLD)->SetFriction(0);
        add(new JPH::BoxShape(Vec3(50, 50, 2)), RVec3(0, 0, -2), ObjectLayers::WORLD);
        step(180);
        EXPECT_TRUE(body->IsActive());
        EXPECT_LT(body->GetLinearVelocity().GetZ(), -500);
        step(480);
        EXPECT_FALSE(body->IsActive());
        EXPECT_NEAR(body->GetPosition().GetZ(), 2, .1);
        mScheduler.bodies().AddImpulse(body->GetID(), Vec3(0, 0, 80));
        EXPECT_TRUE(body->IsActive());
        step();
        EXPECT_GT(body->GetLinearVelocity().GetZ(), 70);
    }

    TEST_F(JoltWorld, DynamicPropsSweepThinSceneryInTheMovingTree)
    {
        auto* body = add(new JPH::BoxShape(Vec3(1, 2, 1)), RVec3(-10, 0, 2), ObjectLayers::PROP);
        add(new JPH::BoxShape(Vec3(.2f, 20, 20)), RVec3(0, 0, 2), ObjectLayers::WORLD);
        EXPECT_EQ(body->GetBroadPhaseLayer(), BroadPhaseLayers::MOVING);
        body->SetLinearVelocity(Vec3(1800, 0, 0));
        step(4, 1.f / 60);
        EXPECT_LT(body->GetPosition().GetX(), -.9);
        EXPECT_LE(body->GetLinearVelocity().GetX(), 1.f);
    }

    TEST_F(JoltWorld, OnlyOpenComponentsGetReverseTrianglesAndKeepSharedEdges)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = { { 0, 0, 0 }, { 0, 10, 0 }, { 0, 10, 10 }, { 0, 0, 10 }, { 20, 0, 0 }, { 20, 10, 0 },
            { 20, 0, 10 }, { 30, 0, 0 } };
        // Closed tetrahedron and a wall made of two triangles, interleaved.
        mesh.mIndexedTriangles
            = { { 4, 5, 6, 0 }, { 0, 1, 2, 0 }, { 4, 6, 7, 0 }, { 4, 7, 5, 0 }, { 0, 2, 3, 0 }, { 5, 7, 6, 0 } };
        PhysicsSystemHelpers::addBackFacesToOpenComponents(mesh);
        ASSERT_EQ(mesh.mIndexedTriangles.size(), 8u);
        EXPECT_EQ(mesh.mTriangleVertices.size(), 12u);
        const auto& a = mesh.mIndexedTriangles[6];
        const auto& b = mesh.mIndexedTriangles[7];
        EXPECT_EQ(a.mIdx[0], b.mIdx[0]);
        EXPECT_EQ(a.mIdx[1], b.mIdx[2]);
        EXPECT_GE(a.mIdx[0], 8u);
        EXPECT_FALSE(mesh.Create().HasError());
    }

    TEST_F(JoltWorld, BothSidesOfAnOpenStairKeepTheRiserEdgeActive)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices
            = { { -30, -30, 0 }, { 0, -30, 0 }, { 0, 30, 0 }, { -30, 30, 0 }, { 0, -30, -30 }, { 0, 30, -30 } };
        mesh.mIndexedTriangles = { { 0, 1, 2, 0 }, { 0, 2, 3, 0 }, { 1, 4, 5, 0 }, { 1, 5, 2, 0 } };
        PhysicsSystemHelpers::addBackFacesToOpenComponents(mesh);
        const auto shape = mesh.Create();
        ASSERT_FALSE(shape.HasError());
        add(shape.Get(), RVec3::sZero(), ObjectLayers::RIGID_SURFACE);

        // A calf rolling over the nose of a stair can touch the reverse of
        // the riser too. Projecting that contact along the riser's normal
        // instead of the edge normal pushes the entire calf sideways.
        JPH::SphereShape sphere(5);
        const RVec3 center(-.1, 0, 4.9);
        JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> contacts;
        mWorld.GetNarrowPhaseQuery().CollideShape(
            &sphere, Vec3::sReplicate(1), JPH::RMat44::sTranslation(center), {}, center, contacts);
        ASSERT_TRUE(contacts.HadHit());
        for (const auto& hit : contacts.mHits)
            EXPECT_LT(hit.mPenetrationAxis.Normalized().GetZ(), -.99f);
    }

    TEST_F(JoltWorld, NewlyAnimatedLimbCanReturnToTheActorSideOfAnOpenSurface)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = { { 0, -100, -100 }, { 0, 100, -100 }, { 0, 100, 100 }, { 0, -100, 100 } };
        mesh.mIndexedTriangles = { { 0, 1, 2, 0 }, { 0, 2, 3, 0 } };
        PhysicsSystemHelpers::addBackFacesToOpenComponents(mesh);
        const auto shape = mesh.Create();
        ASSERT_FALSE(shape.HasError());
        add(shape.Get(), RVec3::sZero(), ObjectLayers::RIGID_SURFACE);
        for (float side : { -1.f, 1.f })
        {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(2), RVec3(-side * 6, 0, 10), Quat::sIdentity(),
                JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* limb = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(limb);
            mScheduler.addRagdollBodies({ limb }, {}, nullptr, Vec3(side * 20, 0, 10), RagdollStart::Active);
            EXPECT_NEAR(side * limb->GetPosition().GetX(), 2., .02);
            mScheduler.removeRagdollBodies({ limb }, {}, nullptr);
        }
    }

    TEST_F(JoltWorld, APlacedBodyCanClearOverlappingRocksWithoutCrossingTheirCeiling)
    {
        JPH::MeshShapeSettings mesh;
        // Two overlapping sheets of rock and an overhang in one NIF.
        // The authored pose intersects both rocks, but not the ceiling.
        for (const float height : { 0.f, 6.f, 26.f })
        {
            const auto v = static_cast<JPH::uint32>(mesh.mTriangleVertices.size());
            mesh.mTriangleVertices.emplace_back(-100, -100, height);
            mesh.mTriangleVertices.emplace_back(100, -100, height);
            mesh.mTriangleVertices.emplace_back(0, 100, height);
            if (height == 26.f)
                mesh.mIndexedTriangles.emplace_back(v, v + 2, v + 1, 0);
            else
                mesh.mIndexedTriangles.emplace_back(v, v + 1, v + 2, 0);
        }
        PhysicsSystemHelpers::addBackFacesToOpenComponents(mesh);
        const auto shape = mesh.Create();
        ASSERT_FALSE(shape.HasError());
        add(shape.Get(), RVec3::sZero(), ObjectLayers::RIGID_SURFACE);
        JPH::BodyCreationSettings settings(new JPH::SphereShape(4), RVec3(0, 0, 3), Quat::sIdentity(),
            JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
        configureDynamicBody(settings, 1.f);
        auto* body = mScheduler.createPhysicsBody(settings);
        mBodies.push_back(body);
        mScheduler.addRagdollBodies({ body }, {}, nullptr, Vec3(0, 0, -1), RagdollStart::Placed);
        EXPECT_NEAR(body->GetPosition().GetZ(), 10., .1);
        mScheduler.removeRagdollBodies({ body }, {}, nullptr);
    }

    TEST_F(JoltWorld, APlacedBodyCanRestAgainstTheFloorAndUnderAnOverhang)
    {
        add(new JPH::BoxShape(Vec3(80, 80, 5)), RVec3(-55, 0, -5), ObjectLayers::WORLD);
        add(new JPH::BoxShape(Vec3(75, 80, 5)), RVec3(55, 0, 12), ObjectLayers::WORLD);
        std::vector<JPH::Body*> parts;
        for (const auto& center : { RVec3(-55, 0, 2), RVec3(55, 0, 4) })
        {
            JPH::BodyCreationSettings settings(
                new JPH::SphereShape(4), center, Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* body = mScheduler.createPhysicsBody(settings);
            parts.push_back(body);
            mBodies.push_back(body);
        }
        const auto span = (parts[0]->GetPosition() - parts[1]->GetPosition()).Length();
        mScheduler.addRagdollBodies(parts, {}, nullptr, Vec3(0, 0, 4), RagdollStart::Placed);
        mScheduler.sleepRagdollBodies(parts);
        EXPECT_NEAR(parts[0]->GetPosition().GetZ(), 4., .1);
        EXPECT_LE(parts[1]->GetPosition().GetZ(), 3.1);
        EXPECT_NEAR((parts[0]->GetPosition() - parts[1]->GetPosition()).Length(), span, .001);
        EXPECT_NEAR(parts[0]->GetRotation().Dot(parts[1]->GetRotation()), 1.f, 1.e-5f);
        mScheduler.removeRagdollBodies(parts, {}, nullptr);
    }

    TEST_F(JoltWorld, BothSidesOfADetailedWallBlockSlowContactAndContinuousCasts)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = { { 0, -100, -100 }, { 0, 100, -100 }, { 0, 100, 100 }, { 0, -100, 100 } };
        mesh.mIndexedTriangles = { { 0, 1, 2, 0 }, { 0, 2, 3, 0 } };
        PhysicsSystemHelpers::addBackFacesToOpenComponents(mesh);
        const auto shape = mesh.Create();
        ASSERT_FALSE(shape.HasError());
        add(shape.Get(), RVec3::sZero(), ObjectLayers::RIGID_SURFACE);
        mWorld.SetGravity(Vec3::sZero());
        int lane = -70;
        for (auto layer : { ObjectLayers::PROP, ObjectLayers::RAGDOLL })
            for (float speed : { 50.f, 2160.f })
                for (float side : { -1.f, 1.f })
                {
                    auto* body = add(new JPH::SphereShape(1), RVec3(side * 9, lane, lane), layer);
                    body->SetLinearVelocity(Vec3(-side * speed, 0, 0));
                    step(24, 1.f / 60);
                    EXPECT_GE(side * body->GetPosition().GetX(), .85);
                    EXPECT_GE(side * body->GetLinearVelocity().GetX(), -.01f);
                    lane += 20;
                }
    }

    TEST_F(JoltWorld, WakingBooksClearOnlyTheAuthoredSideOfTheWall)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = { { 0, -100, -100 }, { 0, 100, -100 }, { 0, 0, 100 } };
        mesh.mIndexedTriangles.emplace_back(0, 1, 2);
        for (auto layer : { ObjectLayers::WORLD, ObjectLayers::RIGID_SURFACE })
        {
            if (layer == ObjectLayers::RIGID_SURFACE)
            {
                mesh.ClearCachedResult();
                PhysicsSystemHelpers::addBackFacesToOpenComponents(mesh);
            }
            const auto shape = mesh.Create();
            ASSERT_FALSE(shape.HasError());
            const float x = layer == ObjectLayers::WORLD ? 10.f : 210.f;
            add(shape.Get(), RVec3(x, 0, 0), layer);
            if (layer == ObjectLayers::RIGID_SURFACE)
                add(shape.Get(), RVec3(x + .5f, 0, 0), ObjectLayers::MOVEMENT_HULL);
            auto* book = add(new JPH::BoxShape(Vec3(2, 4, 6)), RVec3(x - 1, 0, 0), ObjectLayers::PROP);
            const auto shift = authoredWallOffset(mWorld, *book, osg::Vec3f(x + 50, 0, 0));
            EXPECT_NEAR(shift.GetX(), 3.05f, .01f);
            EXPECT_NEAR(shift.GetY(), 0, .001f);
            EXPECT_NEAR(shift.GetZ(), 0, .001f);
            EXPECT_TRUE(authoredWallOffset(mWorld, *book, osg::Vec3f(x - 50, 0, 0)).IsNearZero());
            mScheduler.bodies().SetPosition(book->GetID(), book->GetPosition() + shift, JPH::EActivation::Activate);
            EXPECT_TRUE(authoredWallOffset(mWorld, *book, std::nullopt).IsNearZero());
        }
    }

    TEST_F(JoltWorld, AuthoredFloorOffsetLiftsTerrainBuriedWeaponAndIgnoresOverheadShelf)
    {
        // Sloped single-sided terrain mesh on HEIGHTMAP: z = 0.5 * x.
        JPH::MeshShapeSettings slope;
        slope.mTriangleVertices = { { -100, -100, -50 }, { 100, -100, 50 }, { 100, 100, 50 }, { -100, 100, -50 } };
        slope.mIndexedTriangles.emplace_back(0, 1, 2);
        slope.mIndexedTriangles.emplace_back(0, 2, 3);
        const auto slopeShape = slope.Create();
        ASSERT_FALSE(slopeShape.HasError());
        add(slopeShape.Get(), RVec3::sZero(), ObjectLayers::HEIGHTMAP);

        // Horizontal 120u battle axe placed at x=0, z=3 (bottom z=0): its uphill +x tip at x=+60
        // sits at z=0 while the terrain is at z=+30 (buried 30u underground).
        auto* axe = add(new JPH::BoxShape(Vec3(60, 4, 3)), RVec3(0, 0, 3), ObjectLayers::PROP);
        const auto shift = authoredFloorOffset(mWorld, *axe);
        EXPECT_NEAR(shift.GetX(), 0.f, 0.001f);
        EXPECT_NEAR(shift.GetY(), 0.f, 0.001f);
        EXPECT_NEAR(shift.GetZ(), 30.25f, 0.2f);
        mScheduler.bodies().SetPosition(axe->GetID(), axe->GetPosition() + shift, JPH::EActivation::Activate);
        EXPECT_TRUE(authoredFloorOffset(mWorld, *axe).IsNearZero());

        // Fast downward battle axe (innerRadius = 3 > 2, so not "thin") still escalates
        // collision substeps when closing on the slope and rolls back a floor crossing.
        mScheduler.bodies().SetPosition(axe->GetID(), RVec3(0, 0, 5), JPH::EActivation::Activate);
        axe->SetLinearVelocity(Vec3(0, 0, -1200));
        EXPECT_GT(propCollisionSteps(mWorld, *axe, 1.f / 60.f, 1), 1);
        const ThinPropSweep sweep{ axe, axe->GetCenterOfMassPosition(), axe->GetRotation() };
        mScheduler.bodies().SetPosition(axe->GetID(), RVec3(0, 0, -12), JPH::EActivation::Activate);
        EXPECT_TRUE(sweep.recoverFloorCrossing(mWorld));

        // Shelf overhead on WORLD must NOT pull a resting bottle upward.
        JPH::MeshShapeSettings shelf;
        shelf.mTriangleVertices = { { 200, -50, 20 }, { 300, -50, 20 }, { 300, 50, 20 }, { 200, 50, 20 } };
        shelf.mIndexedTriangles.emplace_back(0, 1, 2);
        shelf.mIndexedTriangles.emplace_back(0, 2, 3);
        const auto shelfShape = shelf.Create();
        ASSERT_FALSE(shelfShape.HasError());
        add(shelfShape.Get(), RVec3::sZero(), ObjectLayers::WORLD);
        auto* bottle = add(new JPH::BoxShape(Vec3(3, 3, 5)), RVec3(250, 0, 5), ObjectLayers::PROP);
        EXPECT_TRUE(authoredFloorOffset(mWorld, *bottle).IsNearZero());
    }

    TEST_F(JoltWorld, FallingLimbsFollowTheSurfaceAcrossWeldedEdges)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = { { -100, -100, 0 }, { 100, -100, 0 }, { 100, 100, 0 }, { -100, 100, 0 } };
        mesh.mIndexedTriangles.emplace_back(0, 2, 3);
        const auto ledge = mesh.Create();
        ASSERT_FALSE(ledge.HasError());
        mesh.ClearCachedResult();
        mesh.mIndexedTriangles.emplace_back(0, 1, 2);
        const auto floor = mesh.Create();
        ASSERT_FALSE(floor.HasError());

        auto* limb = add(new JPH::SphereShape(10), RVec3(3, -3, 8), ObjectLayers::RAGDOLL);
        limb->SetEnhancedInternalEdgeRemoval(false);
        limb->SetLinearVelocity(Vec3(0, 0, -180));
        for (auto layer : { ObjectLayers::WORLD, ObjectLayers::RIGID_SURFACE, ObjectLayers::HEIGHTMAP })
        {
            const bool held = layer == ObjectLayers::RIGID_SURFACE;
            mScheduler.bodies().SetObjectLayer(limb->GetID(), held ? ObjectLayers::HELD_RAGDOLL : ObjectLayers::RAGDOLL);
            for (const bool welded : { false, true })
            {
                auto* surface = add(welded ? floor.Get() : ledge.Get(), RVec3::sZero(), layer);
                JPH::CollideShapeSettings settings;
                settings.mActiveEdgeMovementDirection = limb->GetLinearVelocity();
                settings.mActiveEdgeMode = JPH::EActiveEdgeMode::CollideOnlyWithActive;
                JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> hits;
                mWorld.GetSimCollideBodyVsBody()(*limb, *surface, limb->GetCenterOfMassTransform().ToMat44(),
                    surface->GetCenterOfMassTransform().ToMat44(), settings, hits, JPH::ShapeFilter{});
                ASSERT_EQ(hits.mHits.size(), welded ? 2 : 1);
                for (const auto& hit : hits.mHits)
                {
                    const auto normal = hit.mPenetrationAxis.Normalized();
                    if (welded)
                        EXPECT_NEAR(normal.GetZ(), -1.f, 1e-5f);
                    else
                    {
                        EXPECT_LT(normal.GetX(), -.3f);
                        EXPECT_GT(normal.GetY(), .3f);
                    }
                }
            }
        }
    }

    TEST_F(JoltWorld, InvertedSpeculativeContactDoesNotDiscardOtherTriangles)
    {
        JPH::MeshShapeSettings mesh;
        mesh.mTriangleVertices = { { -20000, -20000, 0 }, { 20000, -20000, 0 }, { 0, 20000, 0 } };
        mesh.mIndexedTriangles.emplace_back(0, 1, 2);
        const auto shape = mesh.Create();
        ASSERT_FALSE(shape.HasError());
        auto* floor = add(shape.Get(), RVec3::sZero(), ObjectLayers::WORLD);
        auto* limb = add(new JPH::BoxShape(Vec3(5, 6, 8)), RVec3(0, 420, 8.12), ObjectLayers::RAGDOLL);
        JPH::RayCastResult ray;
        ASSERT_TRUE(mWorld.GetNarrowPhaseQuery().CastRay(
            JPH::RRayCast(limb->GetPosition(), Vec3(0, 0, -16)), ray, {}, MaskedObjectLayerFilter(Layers::WORLD)));
        JPH::CollideShapeResult hit(Vec3(0, 0, -8), Vec3(0, 0, -8.12f), Vec3(.001f, -.001f, 1.f),
            -.12f, JPH::SubShapeID(), ray.mSubShapeID2, floor->GetID());
        for (const auto& vertex : mesh.mTriangleVertices)
            hit.mShape2Face.push_back(Vec3(vertex.x, vertex.y, vertex.z) - Vec3(limb->GetPosition()));
        const auto validate = [&] {
            return mWorld.GetContactListener()->OnContactValidate(*limb, *floor, limb->GetPosition(), hit);
        };
        EXPECT_EQ(validate(), JPH::ValidateResult::RejectContact);
        hit.mPenetrationAxis = -Vec3::sAxisZ();
        EXPECT_EQ(validate(), JPH::ValidateResult::AcceptContact);
        hit.mPenetrationAxis = Vec3::sAxisX();
        EXPECT_EQ(validate(), JPH::ValidateResult::AcceptContact);
        step(240);
        EXPECT_FALSE(limb->IsActive());
        EXPECT_NEAR(limb->GetPosition().GetZ(), 8, .2);
    }

    TEST_F(JoltWorld, FailedHeightFieldLeavesCellInactiveForRetry)
    {
        ESM::Cell exterior;
        exterior.blank();
        MWWorld::ESMStore store;
        ESM::ReadersCache readers;
        MWWorld::CellStore cell(MWWorld::Cell(exterior), store, readers);
        MWWorld::Scene::CellStoreCollection active;
        std::unique_ptr<HeightField> field;
        auto load = [&](const float* heights) {
            MWWorld::Scene::activateCell(active, cell, [&] {
                EXPECT_FALSE(active.contains(&cell));
                const auto shape = HeightField::makeShape(heights, 128, 2, 0, 0);
                field = std::make_unique<HeightField>(*shape, 0, 0, 128, &mScheduler);
            });
        };

        EXPECT_THROW(load(nullptr), std::invalid_argument);
        EXPECT_TRUE(active.empty());
        const std::array<float, 4> flat{};
        load(flat.data());
        EXPECT_TRUE(active.contains(&cell));
        JPH::RayCastResult hit;
        EXPECT_TRUE(mWorld.GetNarrowPhaseQuery().CastRay(
            JPH::RRayCast(RVec3(32, 48, 32), Vec3(0, 0, -64)), hit, {}, MaskedObjectLayerFilter(Layers::HEIGHTMAP)));
    }

    TEST_F(JoltWorld, LandContactsFollowBothRenderedDiagonals)
    {
        constexpr std::array<float, 9> heights{ 0, 0, 0, 0, 16, 0, 0, 0, 0 };
        const auto shape = HeightField::makeShape(heights.data(), 128, 3, 0, 16);
        HeightField field(*shape, -2, 1, 128, &mScheduler);
        for (int y = 0; y < 2; ++y)
            for (int x = 0; x < 2; ++x)
                for (float u : { .25f, .5f, .75f })
                    for (float v : { .25f, .5f, .75f })
                    {
                        const JPH::RRayCast ray(RVec3(-256 + 64 * (x + u), 128 + 64 * (y + v), 32), Vec3(0, 0, -64));
                        JPH::RayCastResult hit;
                        ASSERT_TRUE(mWorld.GetNarrowPhaseQuery().CastRay(
                            ray, hit, {}, MaskedObjectLayerFilter(Layers::HEIGHTMAP)));
                        const auto i = x + 3 * y;
                        const float sampled = Terrain::interpolateLandHeight(x, y, u, v,
                            heights[i], heights[i + 1], heights[i + 3], heights[i + 4]);
                        const float expected = 16 * std::min(x ? 1 - u : u, y ? 1 - v : v);
                        EXPECT_FLOAT_EQ(sampled, expected);
                        EXPECT_NEAR(ray.GetPointOnRay(hit.mFraction).GetZ(), expected, .005f);
                    }
    }

    TEST_F(JoltWorld, WaterSurfaceFacesUpAndDoesNotStopSubmergingObjects)
    {
        MWWater water(&mScheduler, 25.f);
        JPH::RayCastResult hit;
        const JPH::RRayCast ray(RVec3(4000, -10000, 50), Vec3(0, 0, -50));
        ASSERT_TRUE(mWorld.GetNarrowPhaseQuery().CastRay(ray, hit, {}, MaskedObjectLayerFilter(Layers::WATER)));
        EXPECT_NEAR(hit.mFraction, .5f, .001f);
        const auto* plane = mWorld.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID);
        ASSERT_NE(plane, nullptr);
        EXPECT_GT(plane->GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, ray.GetPointOnRay(hit.mFraction)).GetZ(), .99f);
        auto* stone = add(new JPH::SphereShape(2), RVec3(0, 0, 30), ObjectLayers::PROP);
        step(24);
        EXPECT_LT(stone->GetPosition().GetZ(), 24);
        auto* wood = add(new JPH::SphereShape(2), RVec3(20, 0, 20), ObjectLayers::PROP);
        applyWaterForces(*wood, 25.f, .5f, mWorld.GetGravity(), 1.f / 120);
        step();
        EXPECT_GT(wood->GetLinearVelocity().GetZ(), 0);
    }

    TEST_F(JoltWorld, FluidDragFollowsTheSubmergedShapeAndDoesNotWakeRestingBodies)
    {
        const auto gravity = mWorld.GetGravity();
        const auto velocity = Vec3(150, 0, 0);
        const auto spin = Vec3(0, 0, 2);
        auto* broad = add(new JPH::BoxShape(Vec3(1, 8, 4)), RVec3(0, 0, -20), ObjectLayers::PROP);
        auto* narrow = add(new JPH::BoxShape(Vec3(8, 1, 4)), RVec3(40, 0, -20), ObjectLayers::PROP);
        auto* dry = add(new JPH::BoxShape(Vec3(1, 8, 4)), RVec3(0, 0, 20), ObjectLayers::PROP);
        auto* heavy = add(new JPH::SphereShape(2), RVec3(0, 40, -20), ObjectLayers::RAGDOLL);
        for (auto* body : { broad, narrow, dry, heavy })
        {
            body->SetLinearVelocity(velocity);
            body->SetAngularVelocity(spin);
            applyWaterForces(*body, 0.f, body == heavy ? 2.f : 1.f, gravity, 1.f / 120);
        }
        EXPECT_LT(broad->GetLinearVelocity().GetX(), narrow->GetLinearVelocity().GetX());
        EXPECT_LT(narrow->GetLinearVelocity().GetX(), velocity.GetX());
        EXPECT_LT(broad->GetAngularVelocity().GetZ(), spin.GetZ());
        EXPECT_LT(heavy->GetAngularVelocity().GetZ(), spin.GetZ());
        EXPECT_EQ(dry->GetLinearVelocity(), velocity);
        EXPECT_EQ(dry->GetAngularVelocity(), spin);
        step();
        EXPECT_NEAR(broad->GetLinearVelocity().GetZ(), 0.f, .02f);
        EXPECT_LT(heavy->GetLinearVelocity().GetZ(), 0.f);
        mWorld.GetBodyInterface().DeactivateBody(heavy->GetID());
        applyWaterForces(*heavy, 0.f, .5f, gravity, 1.f / 120);
        EXPECT_FALSE(heavy->IsActive());
        EXPECT_TRUE(heavy->GetLinearVelocity().IsNearZero());
    }

    TEST_F(JoltWorld, SweptLimbFindsTargetsInOrderButCannotReachThroughAWall)
    {
        auto* limb = add(new JPH::CapsuleShape(6, 4), RVec3(180, 0, 64), ObjectLayers::RAGDOLL);
        auto* first = add(new JPH::SphereShape(16), RVec3(50, 0, 64), ObjectLayers::ACTOR);
        auto* second = add(new JPH::SphereShape(16), RVec3(140, 0, 64), ObjectLayers::ACTOR);
        auto* aside = add(new JPH::SphereShape(16), RVec3(80, 35, 64), ObjectLayers::ACTOR);
        const auto sweep = [&] {
            return SuperKick::trace(mWorld, *limb, JPH::RMat44::sTranslation(RVec3(0, 0, 64)),
                limb->GetCenterOfMassTransform(), { first, second, aside });
        };
        auto trace = sweep();
        EXPECT_EQ(trace.hits.size(), 2);
        add(new JPH::BoxShape(Vec3(.5f, 40, 100)), RVec3(99, 0, 64), ObjectLayers::WORLD);
        trace = sweep();
        EXPECT_EQ(trace.blocked, 1);
        ASSERT_EQ(trace.hits.size(), 1);
        EXPECT_EQ(trace.hits.front().actor, first);
        EXPECT_NEAR(trace.hits.front().point.GetX(), 34, .1f);
        EXPECT_LT(trace.hits.front().normal.GetX(), -.9f);
        EXPECT_NEAR(trace.hits.front().fraction, 30.f / 180.f, .001f);
    }

    TEST_F(JoltWorld, RestoringSleepingRagdollBesideSleepingNeighborDoesNotWakeNeighbor)
    {
        add(new JPH::BoxShape(Vec3(128, 128, 4)), RVec3(0, 0, -4), ObjectLayers::WORLD);
        auto makeSaved = [&](float x) {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(4), RVec3(x, 0, 4), Quat::sIdentity(),
                JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* body = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(body);
            std::vector<JPH::Body*> parts{ body };
            mScheduler.addRagdollBodies(parts, {}, nullptr, Vec3(x, 0, 4), RagdollStart::Saved, std::nullopt, true);
            return body;
        };
        auto* first = makeSaved(0.f);
        auto* second = makeSaved(7.95f);
        EXPECT_FALSE(first->IsActive());
        EXPECT_FALSE(second->IsActive());

        for (int i = 0; i < 4; ++i)
            mScheduler.simulateDynamics(1.f / 60.f);
        EXPECT_FALSE(first->IsActive());
        EXPECT_FALSE(second->IsActive());

        mScheduler.removeRagdollBodies({ first }, {}, nullptr);
        mScheduler.removeRagdollBodies({ second }, {}, nullptr);
    }

    TEST_F(JoltWorld, FastSpinningPropDoesNotTunnelUnderHeavyRagdollLoad)
    {
        // Thin floor and thin vertical wall in the path of a fast spinning blade.
        add(new JPH::BoxShape(Vec3(256, 256, .2f)), RVec3(0, 0, -.2f), ObjectLayers::WORLD);
        add(new JPH::BoxShape(Vec3(.2f, 256, 256)), RVec3(0, 0, 128), ObjectLayers::WORLD);

        // Exceed heavyLoad (> 120 active ragdoll bodies) elsewhere in the scene.
        std::vector<JPH::Body*> crowd;
        crowd.reserve(130);
        for (int i = 0; i < 130; ++i)
        {
            const float x = 500.f + static_cast<float>(i % 13) * 14.f;
            const float y = static_cast<float>(i / 13) * 14.f;
            JPH::BodyCreationSettings settings(new JPH::SphereShape(4), RVec3(x, y, 60), Quat::sIdentity(),
                JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* body = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(body);
            crowd.push_back(body);
        }
        mScheduler.addRagdollBodies(crowd, {}, nullptr, Vec3(500, 0, 60), RagdollStart::Active);

        MWClass::Miscellaneous::registerSelf();
        ESM::Miscellaneous item;
        item.blank();
        item.mId = ESM::RefId::stringRefId("test_blade");
        ESM::CellRef ref;
        ref.blank();
        ref.mRefID = item.mId;
        ref.mPos.pos[0] = -40.f;
        ref.mPos.pos[1] = 0.f;
        ref.mPos.pos[2] = 18.f;
        MWWorld::LiveCellRef<ESM::Miscellaneous> live(ref, &item);
        auto source = std::make_shared<Resource::PhysicsShape>();
        source->mCollisionShape = new JPH::BoxShape(Vec3(12.f, .6f, .6f));
        auto object = std::make_shared<Object>(
            MWWorld::Ptr(&live), Resource::makeInstance(source), osg::Quat(), Layers::WORLD, &mScheduler);
        mScheduler.addSleepingProp(object, {}, 2.f);
        mScheduler.wakeDynamicProp(object);

        const auto id = object->getPhysicsBody();
        auto& bodies = mWorld.GetBodyInterface();
        bodies.SetPositionRotationAndVelocity(
            id, RVec3(-40, 0, 18), Quat::sIdentity(), Vec3(1800, 0, -400), Vec3(0, 60, 0));

        for (int i = 0; i < 10; ++i)
        {
            mScheduler.simulateDynamics(1.f / 60.f);
            const auto pos = bodies.GetCenterOfMassPosition(id);
            EXPECT_LT(pos.GetX(), 0.f);
            EXPECT_GT(pos.GetZ(), -.5f);
        }

        mScheduler.removeRagdollBodies(crowd, {}, nullptr);
    }

    TEST_F(JoltWorld, CalmRagdollMustSettleAgainAfterWakingInAPile)
    {
        RagdollController rig;
        auto* body = add(new JPH::SphereShape(4), RVec3(0, 0, 20), ObjectLayers::RAGDOLL);
        rig.mBodies = { body };
        rig.mWorld = &mWorld;
        constexpr float dt = 1.f / 60.f;
        const auto candidatesAfter = [&](int steps) {
            for (int i = 0; i < steps; ++i)
            {
                rig.beforeStep(dt);
                rig.afterStep(&mWorld, dt);
            }
            std::vector<JPH::Body*> candidates;
            rig.collectCalmBodies(candidates);
            return candidates;
        };
        ASSERT_EQ(candidatesAfter(160), rig.mBodies);

        auto& bodies = mWorld.GetBodyInterface();
        bodies.DeactivateBody(body->GetID());
        EXPECT_TRUE(candidatesAfter(60).empty());
        bodies.ActivateBody(body->GetID());
        EXPECT_EQ(candidatesAfter(60), rig.mBodies);

        bodies.DeactivateBody(body->GetID());
        EXPECT_TRUE(candidatesAfter(160).empty());
        bodies.ActivateBody(body->GetID());
        EXPECT_TRUE(candidatesAfter(60).empty());
        ASSERT_EQ(candidatesAfter(100), rig.mBodies);

        bodies.DeactivateBody(body->GetID());
        rig.beforeStep(dt);
        // Model a contact waking the body during Update. The fragment still has
        // its previous calm time because afterStep never saw it asleep.
        bodies.ActivateBody(body->GetID());
        rig.afterStep(&mWorld, dt);
        EXPECT_TRUE(candidatesAfter(0).empty());
        EXPECT_TRUE(candidatesAfter(60).empty());
        EXPECT_EQ(candidatesAfter(100), rig.mBodies);
    }

    TEST_F(JoltWorld, CrowdIsolationSuppressesGentleLateralWakeButPreservesFastImpactAndVerticalSupport)
    {
        add(new JPH::BoxShape(Vec3(1024, 1024, 4)), RVec3(0, 0, -4), ObjectLayers::WORLD);

        auto makeRagdollSphere = [&](float x, float y, float z, JPH::CollisionGroup::GroupID group, bool startActive) {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(4), RVec3(x, y, z), Quat::sIdentity(),
                JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            settings.mCollisionGroup = JPH::CollisionGroup(nullptr, group, 0);
            auto* body = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(body);
            std::vector<JPH::Body*> parts{ body };
            mScheduler.addRagdollBodies(
                parts, {}, nullptr, Vec3(x, y, z), startActive ? RagdollStart::Active : RagdollStart::Saved,
                std::nullopt, !startActive);
            return body;
        };

        // Populate > 160 sleeping ragdoll bodies far away so mCrowdIsolation engages.
        std::vector<JPH::Body*> background;
        background.reserve(165);
        for (int i = 0; i < 165; ++i)
        {
            const float x = 400.f + static_cast<float>(i % 15) * 14.f;
            const float y = static_cast<float>(i / 15) * 14.f;
            background.push_back(makeRagdollSphere(x, y, 4.f, 1000u + static_cast<JPH::CollisionGroup::GroupID>(i), false));
        }

        // Case A: gentle lateral nudge must NOT wake a sleeping lateral neighbour.
        auto* sleeperA = makeRagdollSphere(10.f, 0.f, 4.f, 1u, false);
        auto* nudger = makeRagdollSphere(1.5f, 0.f, 4.f, 2u, true);
        mWorld.GetBodyInterface().SetLinearVelocity(nudger->GetID(), Vec3(15.f, 0.f, 0.f));
        for (int i = 0; i < 4; ++i)
            mScheduler.simulateDynamics(1.f / 60.f);
        EXPECT_FALSE(sleeperA->IsActive());

        // Case B: fast impact (> 45 u/s) MUST wake the sleeping neighbour.
        auto* sleeperB = makeRagdollSphere(10.f, 40.f, 4.f, 3u, false);
        auto* striker = makeRagdollSphere(0.f, 40.f, 4.f, 4u, true);
        mWorld.GetBodyInterface().SetLinearVelocity(striker->GetID(), Vec3(120.f, 0.f, 0.f));
        for (int i = 0; i < 6; ++i)
            mScheduler.simulateDynamics(1.f / 60.f);
        EXPECT_TRUE(sleeperB->IsActive());

        // Case C: vertical drop onto a sleeping corpse must still be supported (not fall through).
        auto* support = makeRagdollSphere(0.f, 80.f, 4.f, 5u, false);
        auto* dropper = makeRagdollSphere(0.f, 80.f, 13.f, 6u, true);
        mWorld.GetBodyInterface().SetLinearVelocity(dropper->GetID(), Vec3(0.f, 0.f, -20.f));
        for (int i = 0; i < 15; ++i)
            mScheduler.simulateDynamics(1.f / 60.f);
        EXPECT_GT(dropper->GetCenterOfMassPosition().GetZ(), 10.f);

        for (auto* body : { sleeperA, nudger, sleeperB, striker, support, dropper })
            mScheduler.removeRagdollBodies({ body }, {}, nullptr);
        for (auto* body : background)
            mScheduler.removeRagdollBodies({ body }, {}, nullptr);
    }

    TEST_F(JoltWorld, WalkingActorWakesSleepingRagdollOnHeadWithoutWakingFloorCorpse)
    {
        add(new JPH::BoxShape(Vec3(512, 512, 4)), RVec3(0, 0, -4), ObjectLayers::WORLD);

        // Create a live kinematic actor hull (height 128, top at z=128).
        JPH::BodyCreationSettings actorSettings(new JPH::BoxShape(Vec3(22, 22, 64)), RVec3(0, 0, 64),
            Quat::sIdentity(), JPH::EMotionType::Kinematic, ObjectLayers::ACTOR);
        auto* actorBody = mScheduler.createPhysicsBody(actorSettings);
        mBodies.push_back(actorBody);
        mScheduler.addCollisionObject(actorBody, false);

        auto makeSleepingRagdoll = [&](float x, float y, float z, JPH::CollisionGroup::GroupID group) {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(6), RVec3(x, y, z), Quat::sIdentity(),
                JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            settings.mCollisionGroup = JPH::CollisionGroup(nullptr, group, 0);
            auto* body = mScheduler.createPhysicsBody(settings);
            mBodies.push_back(body);
            std::vector<JPH::Body*> parts{ body };
            mScheduler.addRagdollBodies(parts, {}, nullptr, Vec3(x, y, z), RagdollStart::Saved, std::nullopt, true);
            return body;
        };

        auto* onHead = makeSleepingRagdoll(0.f, 0.f, 134.f, 11u);
        auto* onFloor = makeSleepingRagdoll(18.f, 0.f, 6.f, 12u);
        ASSERT_FALSE(onHead->IsActive());
        ASSERT_FALSE(onFloor->IsActive());

        // Guard walks away laterally.
        auto& iface = mWorld.GetBodyInterface();
        const JPH::AABox oldBounds = actorBody->GetWorldSpaceBounds();
        iface.SetPositionAndRotationWhenChanged(
            actorBody->GetID(), RVec3(120, 0, 64), Quat::sIdentity(), JPH::EActivation::DontActivate);
        wakeActorOverheadSupport(iface, oldBounds);

        EXPECT_TRUE(onHead->IsActive());
        EXPECT_FALSE(onFloor->IsActive());

        // Step physics and verify the ragdoll that was on the guard's head falls cleanly to the ground.
        for (int i = 0; i < 45; ++i)
            mScheduler.simulateDynamics(1.f / 60.f);
        EXPECT_LT(onHead->GetCenterOfMassPosition().GetZ(), 40.f);
        EXPECT_FALSE(onFloor->IsActive());

        mScheduler.removeRagdollBodies({ onHead }, {}, nullptr);
        mScheduler.removeRagdollBodies({ onFloor }, {}, nullptr);
    }

    TEST_F(JoltWorld, StaticDoorsLiveInWorldBroadPhaseAndCollideWithDynamicsAndQueries)
    {
        auto* door = add(new JPH::BoxShape(Vec3(2, 32, 64)), RVec3(20, 0, 64), ObjectLayers::DOOR);
        auto* prop = add(new JPH::BoxShape(Vec3(4, 4, 4)), RVec3(0, 0, 64), ObjectLayers::PROP);
        EXPECT_EQ(door->GetBroadPhaseLayer(), BroadPhaseLayers::WORLD);
        EXPECT_EQ(prop->GetBroadPhaseLayer(), BroadPhaseLayers::MOVING);
        EXPECT_EQ(Layers::group(door->GetObjectLayer()), Layers::DOOR);

        // Dynamic prop collides with the static door in BroadPhaseLayers::WORLD.
        prop->SetLinearVelocity(Vec3(600, 0, 0));
        step(10, 1.f / 60);
        EXPECT_LT(prop->GetPosition().GetX(), 18.f);

        // Door-only and scenery raycasts find the door via MaskedBroadPhaseLayerFilter.
        const JPH::RRayCast ray(RVec3(0, 0, 64), Vec3(40, 0, 0));
        for (int mask : { static_cast<int>(Layers::DOOR), static_cast<int>(Layers::SCENERY),
                 static_cast<int>(CollisionMask_Default) })
        {
            JPH::RayCastResult hit;
            ASSERT_TRUE(mWorld.GetNarrowPhaseQuery().CastRay(
                ray, hit, MaskedBroadPhaseLayerFilter(mask), MaskedObjectLayerFilter(mask)));
            EXPECT_EQ(hit.mBodyID, door->GetID());
        }
    }

    TEST_F(JoltWorld, MaskedBroadPhaseAndObjectLayerFiltersAgreeAcrossAllLayers)
    {
        const JoltBPLayerInterface bp;
        const JoltObjectLayerPairFilter pairs;
        const JoltObjectVsBroadPhaseLayerFilter trees(bp, pairs);

        for (JPH::ObjectLayer a = 0; a < ObjectLayers::Count; ++a)
        {
            for (JPH::ObjectLayer b = 0; b < ObjectLayers::Count; ++b)
            {
                if (pairs.ShouldCollide(a, b))
                    EXPECT_TRUE(trees.ShouldCollide(a, bp.GetBroadPhaseLayer(b)));
            }
        }

        const int masks[] = {
            Layers::WORLD,
            Layers::DOOR,
            Layers::ACTOR,
            Layers::HEIGHTMAP,
            Layers::PROJECTILE,
            Layers::WATER,
            Layers::CAMERA_ONLY,
            Layers::VISUAL_ONLY,
            Layers::DYNAMIC_WORLD,
            Layers::PROP,
            Layers::SCENERY,
            CollisionMask_Default,
            CollisionMask_AnyPhysical,
            Layers::SCENERY | Layers::CAMERA_ONLY,
            Layers::WORLD | Layers::ACTOR,
        };
        const int groups[] = { 0, 0xffff, Layers::ACTOR, Layers::CAMERA_ONLY, Layers::PROJECTILE };
        for (int mask : masks)
        {
            for (int group : groups)
            {
                const MaskedBroadPhaseLayerFilter bpFilter(mask, group);
                const bool stepOnBodies = group == Layers::ACTOR && (mask & Layers::ACTOR) != 0;
                const MaskedObjectLayerFilter objFilter(mask, group, stepOnBodies);
                for (JPH::ObjectLayer layer = 0; layer < ObjectLayers::Count; ++layer)
                {
                    if (objFilter.ShouldCollide(layer))
                        EXPECT_TRUE(bpFilter.ShouldCollide(bp.GetBroadPhaseLayer(layer)))
                            << "mask=" << mask << " group=" << group << " layer=" << layer;
                }
            }
        }
    }

    TEST_F(JoltWorld, LoweringOrDisablingWaterWakesSleepingPartsAndLooseMeshes)
    {
        auto body = [&](float x, float z) {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(2.f), RVec3(x, 0, z), Quat::sIdentity(),
                JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* b = mScheduler.createPhysicsBody(settings);
            mScheduler.addCollisionObject(b, true);
            mBodies.push_back(b);
            return b;
        };
        auto* limb = body(0, 0);
        auto* loose = body(30, 0);
        auto* dry = body(60, 30);
        RagdollController rig;
        rig.mBodies = { limb };
        rig.mPartFragment = { 0 };
        rig.mWaterBodies = { { limb, .9f }, { loose, .9f }, { dry, .9f } };
        RagdollControlConfig config;
        config.waterEnabled = true;
        config.waterHeight = 1.f;
        rig.configure(config, &mWorld);
        for (bool disable : { false, true })
        {
            rig.configure(config, &mWorld);
            for (auto* b : { limb, loose, dry })
                mScheduler.bodies().DeactivateBody(b->GetID());
            auto lowered = config;
            lowered.waterEnabled = !disable;
            lowered.waterHeight = -10.f;
            rig.configure(lowered, &mWorld);
            EXPECT_TRUE(limb->IsActive());
            EXPECT_TRUE(loose->IsActive());
            EXPECT_FALSE(dry->IsActive());
        }
    }

    TEST_F(JoltWorld, WaterborneRagdollAndSeveredLimbFloatToSurfaceAndSettleWithinBound)
    {
        add(new JPH::BoxShape(Vec3(512, 512, 4)), RVec3(0, 0, -124), ObjectLayers::WORLD);
        // Underwater roof to verify a trapped buoyant limb still sleeps cleanly.
        add(new JPH::BoxShape(Vec3(40, 40, 2)), RVec3(120, 0, -40), ObjectLayers::WORLD);

        auto makeWaterBody = [&](const JPH::Shape* shape, RVec3 pos, float mass, float density, Vec3 vel) {
            JPH::BodyCreationSettings settings(shape, pos, Quat::sIdentity(),
                JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, mass);
            settings.mLinearDamping = -std::log1p(-.15f);
            settings.mAngularDamping = -std::log1p(-.7f);
            settings.mLinearVelocity = vel;
            auto* body = mScheduler.createPhysicsBody(settings);
            mScheduler.addCollisionObject(body, true);
            mBodies.push_back(body);
            return std::pair{ body, density };
        };

        auto [limb, limbDensity] = makeWaterBody(
            new JPH::CapsuleShape(7.f, 4.5f), RVec3(0, 0, -25), 3.f, 0.94f, Vec3(0, 0, -150));
        auto [sinker, sinkerDensity] = makeWaterBody(
            new JPH::SphereShape(6.f), RVec3(60, 0, -20), 8.f, 1.05f, Vec3(0, 0, -30));
        auto [trapped, trappedDensity] = makeWaterBody(
            new JPH::CapsuleShape(7.f, 4.5f), RVec3(120, 0, -60), 3.f, 0.94f, Vec3(0, 0, 10));

        RagdollController rig;
        rig.mWorld = &mWorld;
        rig.mBodies = { limb, sinker, trapped };
        rig.mPartFragment = { 1, 2, 3 };
        rig.mWaterBodies = { { limb, limbDensity }, { sinker, sinkerDensity }, { trapped, trappedDensity } };
        rig.mConfig.waterEnabled = true;
        rig.mConfig.waterHeight = 0.f;

        constexpr float dt = 1.f / 60.f;
        bool limbActiveAtOneSec = false;
        for (int i = 0; i < 480; ++i)
        {
            rig.beforeStep(dt);
            ASSERT_EQ(mWorld.Update(dt, 1, &mTemp, &mJobs), JPH::EPhysicsUpdateError::None);
            rig.afterStep(&mWorld, dt);
            if (i == 60)
                limbActiveAtOneSec = limb->IsActive();
        }

        // Severed limb must reverse its plunge and float all the way to the surface,
        // without freezing mid-water at 0.5s, and still sleep within the 8-second window.
        EXPECT_TRUE(limbActiveAtOneSec);
        EXPECT_GT(limb->GetWorldSpaceBounds().mMax.GetZ(), -1.f);
        EXPECT_FALSE(limb->IsActive());

        // Sinking body must reach the seabed (z = -120) and go to sleep cleanly.
        EXPECT_LT(sinker->GetPosition().GetZ(), -110.f);
        EXPECT_FALSE(sinker->IsActive());

        // Trapped buoyant limb under a submerged ceiling must still sleep instead of staying active forever.
        EXPECT_LT(trapped->GetPosition().GetZ(), -40.f);
        EXPECT_FALSE(trapped->IsActive());
    }

    TEST_F(JoltWorld, WaterborneRagdollCannotSupportJumpingActorAndYieldsToDockFloor)
    {
        // Solid dock above water at x=120 (top at z=4).
        add(new JPH::BoxShape(Vec3(30, 30, 2)), RVec3(120, 0, 2), ObjectLayers::WORLD);

        auto* actor = add(new JPH::BoxShape(Vec3(14, 14, 42)), RVec3(0, 0, 60), ObjectLayers::ACTOR);
        // Floating torso straddling waterLevel=0, plus an arm draped on top of it (above z=0, no floor beneath).
        auto* floating = add(new JPH::SphereShape(10.f), RVec3(0, 0, -4), ObjectLayers::RAGDOLL);
        auto* drapedArm = add(new JPH::SphereShape(5.f), RVec3(0, 0, 10), ObjectLayers::RAGDOLL);
        // Submerged corpse resting deep underwater.
        auto* submerged = add(new JPH::SphereShape(10.f), RVec3(0, 60, -80), ObjectLayers::RAGDOLL);
        // Dry corpse resting on the solid dock above water.
        auto* onDock = add(new JPH::SphereShape(8.f), RVec3(120, 0, 12), ObjectLayers::RAGDOLL);
        (void)floating;
        (void)drapedArm;
        (void)submerged;

        constexpr float waterLevel = 0.f;
        const Stepper stepper(&mWorld, actor->GetID(), waterLevel);

        // Jumping down onto a floating corpse or an arm draped on top of it must NOT find solid support.
        const auto waterSupport = stepper.findSupport({ 0, 0, 60 }, 80.f, CollisionMask_Default);
        EXPECT_EQ(waterSupport.mHitObject, nullptr);

        // Swimming horizontally into a submerged ragdoll underwater must NOT brick-wall the actor.
        ActorTracer swimTrace;
        swimTrace.doTrace(actor->GetID(), { 0, 0, -80 }, { 0, 120, -80 }, &mWorld, CollisionMask_Default, false,
            waterLevel);
        EXPECT_EQ(swimTrace.mHitObject, nullptr);

        // A corpse resting on a solid dock above water still behaves as a dry land ragdoll.
        const auto dockSupport = stepper.findSupport({ 120, 0, 65 }, 40.f, CollisionMask_Default);
        EXPECT_EQ(dockSupport.mHitObject, onDock);
    }

    TEST_F(JoltWorld, ThreeDimensionalBodyPushMovesSubmergedBodyWithoutCrushingThroughSeabed)
    {
        add(new JPH::BoxShape(Vec3(128, 128, 4)), RVec3(0, 0, -4), ObjectLayers::WORLD);
        auto* openBody = add(new JPH::SphereShape(6.f), RVec3(0, 0, 60), ObjectLayers::RAGDOLL);
        openBody->GetMotionProperties()->SetGravityFactor(0.f);
        mScheduler.bodies().DeactivateBody(openBody->GetID());

        {
            BodyPushes pushes(mWorld);
            pushes.add(openBody->GetID(), openBody->GetCenterOfMassPosition(), Vec3(0.f, 0.f, -1.f), 140.f, 64.f,
                0.f, 0.55f);
            EXPECT_TRUE(openBody->IsActive());
            step(4, 1.f / 60.f);
        }
        EXPECT_LT(openBody->GetLinearVelocity().GetZ(), -30.f);
        EXPECT_TRUE(std::isfinite(openBody->GetPosition().GetX()));
        EXPECT_TRUE(std::isfinite(openBody->GetPosition().GetZ()));

        // Pushing a seabed-resting ragdoll straight downward must not press it through the floor.
        auto* seabedBody = add(new JPH::SphereShape(6.f), RVec3(40, 0, 6), ObjectLayers::RAGDOLL);
        step(60, 1.f / 60.f);
        for (int i = 0; i < 30; ++i)
        {
            BodyPushes pushes(mWorld);
            pushes.add(seabedBody->GetID(), seabedBody->GetCenterOfMassPosition(), Vec3(0.f, 0.f, -1.f), 160.f, 64.f,
                0.f, 0.55f);
            step(1, 1.f / 60.f);
            EXPECT_GT(seabedBody->GetPosition().GetZ(), 5.f);
        }
    }

    TEST_F(JoltWorld, GlobalCrowdSleepRespectsWaterborneFragmentsAndFootWake)
    {
        RagdollController rig;
        // Fragment 0: submerged torso + connected above-water head.
        // Fragment 1 (detached): completely dry body.
        auto* torso = add(new JPH::SphereShape(4), RVec3(0, 0, -2), ObjectLayers::RAGDOLL);
        auto* head = add(new JPH::SphereShape(4), RVec3(0, 0, 20), ObjectLayers::RAGDOLL);
        auto* dryLimb = add(new JPH::SphereShape(4), RVec3(30, 0, 20), ObjectLayers::RAGDOLL);
        rig.mBodies = { torso, head, dryLimb };
        rig.mPartFragment = { 0u, 0u, 1u };
        rig.mWorld = &mWorld;
        constexpr float dt = 1.f / 60.f;
        for (int i = 0; i < 160; ++i)
        {
            rig.beforeStep(dt);
            rig.afterStep(&mWorld, dt);
        }

        // With water at Z=0, torso is submerged so neither torso nor its connected head may sleep,
        // while the detached dry fragment remains eligible.
        std::vector<JPH::Body*> eligible;
        rig.collectGlobalCrowdSleepBodies(eligible, true, 0.f);
        ASSERT_EQ(eligible.size(), 1u);
        EXPECT_EQ(eligible[0], dryLimb);

        // Foot-woken dry fragment is also exempted until its wake clears.
        rig.mFootWoken[1] = true;
        eligible.clear();
        rig.collectGlobalCrowdSleepBodies(eligible, true, 0.f);
        EXPECT_TRUE(eligible.empty());

        // Without water (and without foot-wake), all three bodies are eligible.
        rig.mFootWoken[1] = false;
        rig.collectGlobalCrowdSleepBodies(eligible, false, 0.f);
        EXPECT_EQ(eligible.size(), 3u);

        // Once settled, a briefly re-woken ragdoll is exempt during the 0.35s grace window
        // and becomes eligible again after 0.35s so bumped piles can return to sleep quickly.
        rig.mHasSettled = true;
        rig.mActiveAge = 0.10f;
        eligible.clear();
        rig.collectGlobalCrowdSleepBodies(eligible, false, 0.f);
        EXPECT_TRUE(eligible.empty());

        rig.mActiveAge = 0.40f;
        eligible.clear();
        rig.collectGlobalCrowdSleepBodies(eligible, false, 0.f);
        EXPECT_EQ(eligible.size(), 3u);
    }

    TEST_F(JoltWorld, RagdollConfigureClampsOutOfLimitsNeutralInsteadOfThrowing)
    {
        auto* parent = add(new JPH::SphereShape(2), RVec3(0, 0, 20), ObjectLayers::RAGDOLL);
        auto* child = add(new JPH::SphereShape(2), RVec3(0, 0, 30), ObjectLayers::RAGDOLL);
        const auto frameA = JPH::Mat44::sIdentity();
        const auto frameB = JPH::Mat44::sTranslation(Vec3(0, 0, 10));
        const Vec3 spans(JPH::DegreesToRadians(15.f), JPH::DegreesToRadians(15.f), JPH::DegreesToRadians(10.f));
        RagdollEnhancement::ConeTwist joint(*parent, *child, frameA, frameB);
        joint.configure(frameA, frameB, spans);

        RagdollController rig;
        rig.mWorld = &mWorld;
        rig.mBodies = { parent, child };
        rig.mAnatomy = new JPH::GroupFilterTable(2);
        RagdollJointControl link;
        link.joint = &joint;
        link.parent = 0;
        link.child = 1;
        link.baselineA = link.enhancedA = frameA;
        link.baselineB = link.enhancedB = frameB;
        link.baselineSpans = link.enhancedSpans = spans;
        link.neutral = Quat::sRotation(Vec3::sAxisZ(), JPH::DegreesToRadians(80.f));
        ASSERT_GT(joint.limitViolation(link.neutral), 1e-3f);
        rig.mLinks.push_back(link);

        RagdollControlConfig config;
        config.enabled = true;
        EXPECT_NO_THROW(rig.configure(config, &mWorld));
        EXPECT_LE(joint.limitViolation(rig.mLinks[0].neutral), 1e-3f);
    }

    TEST_F(JoltWorld, WallPinSleepSuppressionScopesToPinnedFragmentAndInheritCancelsCarry)
    {
        auto* torso = add(new JPH::SphereShape(4), RVec3(0, 0, 20), ObjectLayers::RAGDOLL);
        auto* head = add(new JPH::SphereShape(4), RVec3(30, 0, 20), ObjectLayers::RAGDOLL);
        RagdollController rig;
        rig.mWorld = &mWorld;
        rig.mBodies = { torso, head };
        rig.mPartFragment = { 0u, 1u };
        rig.mSimulatedAge = 5.f;
        rig.mCalmTime.fill(2.f);
        rig.setWallPinned(true, 0);

        std::vector<JPH::Body*> calm;
        rig.collectCalmBodies(calm);
        ASSERT_EQ(calm.size(), 1u);
        EXPECT_EQ(calm[0], head);

        std::vector<JPH::Body*> crowd;
        rig.collectGlobalCrowdSleepBodies(crowd, false, 0.f);
        ASSERT_EQ(crowd.size(), 1u);
        EXPECT_EQ(crowd[0], head);

        // Inheriting across dismemberment must cancel any in-flight wall-pin carry
        // while preserving which part is pinned.
        WallPinCarryParams params;
        params.part = 0;
        rig.mWallPinCarry.status = WallPinCarryStatus::Carrying;
        rig.mWallPinCarry.params = params;
        RagdollController detached;
        detached.mPartFragment = { 0u, 1u };
        detached.inherit(rig, nullptr, &mWorld);
        EXPECT_EQ(detached.mWallPinCarry.status, WallPinCarryStatus::None);
        EXPECT_TRUE(detached.mWallPinned);
        EXPECT_EQ(detached.mWallPinPart, 0u);
    }

    TEST_F(JoltWorld, ContactEventsExpiresSeparatedSleepingExclusion)
    {
        auto* a = add(new JPH::SphereShape(4), RVec3(0, 0, 20), ObjectLayers::PROP);
        auto* b = add(new JPH::SphereShape(4), RVec3(40, 0, 20), ObjectLayers::PROP);
        auto* c = add(new JPH::SphereShape(4), RVec3(2, 0, 20), ObjectLayers::PROP);
        auto& iface = mWorld.GetBodyInterfaceNoLock();
        iface.DeactivateBody(a->GetID());
        iface.DeactivateBody(b->GetID());
        iface.DeactivateBody(c->GetID());

        ContactEvents events;
        events.exclude(mWorld, *a, *b, 0.05f);
        events.exclude(mWorld, *a, *c, 0.05f);
        ASSERT_EQ(events.countExclusions(*a), 2);

        // Once minimumTime expires, separated sleeping pair (a, b) must expire while
        // overlapping sleeping pair (a, c) remains excluded.
        events.expireExclusions(mWorld, 0.10f);
        EXPECT_EQ(events.countExclusions(*b), 0);
        EXPECT_EQ(events.countExclusions(*c), 1);
        EXPECT_EQ(events.countExclusions(*a), 1);

        events.forget(mWorld, *c);
        EXPECT_EQ(events.countExclusions(*a), 0);
    }

    TEST_F(JoltWorld, ContactEventsExpiresWhenInactiveBodyMovesWithDontActivate)
    {
        auto* a = add(new JPH::SphereShape(4), RVec3(0, 0, 20), ObjectLayers::PROP);
        auto* c = add(new JPH::SphereShape(4), RVec3(2, 0, 20), ObjectLayers::ACTOR);
        auto& iface = mWorld.GetBodyInterfaceNoLock();
        iface.DeactivateBody(a->GetID());
        iface.DeactivateBody(c->GetID());

        ContactEvents events;
        events.exclude(mWorld, *a, *c, 0.05f);
        events.expireExclusions(mWorld, 0.10f);
        ASSERT_EQ(events.countExclusions(*a), 1);

        // Moving the inactive kinematic actor away with DontActivate must re-check and expire.
        iface.SetPosition(c->GetID(), RVec3(50, 0, 20), JPH::EActivation::DontActivate);
        ASSERT_FALSE(a->IsActive());
        ASSERT_FALSE(c->IsActive());
        events.expireExclusions(mWorld, 0.05f);
        EXPECT_EQ(events.countExclusions(*a), 0);
    }

    TEST_F(JoltWorld, SavedBottomDiscardsImplausibleGap)
    {
        JPH::BodyCreationSettings settings(
            new JPH::SphereShape(4), RVec3(0, 0, 20), Quat::sIdentity(), JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
        configureDynamicBody(settings, 1.f);
        auto* corruptBody = mScheduler.createPhysicsBody(settings);
        mBodies.push_back(corruptBody);

        // Bogus finite savedBottom (>512u gap) must be discarded rather than lifting 4096u skyward.
        mScheduler.addRagdollBodies(
            { corruptBody }, {}, nullptr, Vec3(0, 0, 20), RagdollStart::Saved, 1e9f, true);
        EXPECT_NEAR(static_cast<float>(corruptBody->GetPosition().GetZ()), 20.f, 0.5f);
        mScheduler.removeRagdollBodies({ corruptBody }, {}, nullptr);

        auto* validBody = mScheduler.createPhysicsBody(settings);
        mBodies.push_back(validBody);
        // Plausible savedBottom (bottom=16 -> savedBottom=30, +14u lift) is still applied.
        mScheduler.addRagdollBodies(
            { validBody }, {}, nullptr, Vec3(0, 0, 20), RagdollStart::Saved, 30.f, true);
        EXPECT_NEAR(static_cast<float>(validBody->GetPosition().GetZ()), 34.f, 0.5f);
        mScheduler.removeRagdollBodies({ validBody }, {}, nullptr);
    }

    TEST_F(JoltWorld, PerFragmentResetCalmDoesNotDelaySiblingFragmentSettling)
    {
        auto* torso = add(new JPH::SphereShape(4), RVec3(0, 0, 20), ObjectLayers::RAGDOLL);
        auto* head = add(new JPH::SphereShape(4), RVec3(30, 0, 20), ObjectLayers::RAGDOLL);
        RagdollController rig;
        rig.mWorld = &mWorld;
        rig.mBodies = { torso, head };
        rig.mPartFragment = { 0u, 1u };
        rig.mHasSettled = true;
        rig.mSimulatedAge = 6.f;
        rig.mActiveAge = 3.f;
        rig.mFragActiveAge[0] = 3.f;
        rig.mFragActiveAge[1] = 3.f;
        rig.mCalmTime[0] = 1.f;
        rig.mCalmTime[1] = 1.f;

        // Waking fragment 1 must not reset ragdoll-wide mActiveAge or fragment 0's settling age.
        rig.resetCalm(1);
        EXPECT_FLOAT_EQ(rig.mActiveAge, 3.f);
        EXPECT_FLOAT_EQ(rig.mFragActiveAge[0], 3.f);
        EXPECT_FLOAT_EQ(rig.mFragActiveAge[1], 0.f);

        std::vector<JPH::Body*> calm;
        rig.collectCalmBodies(calm);
        ASSERT_EQ(calm.size(), 1u);
        EXPECT_EQ(calm[0], torso);
    }

    TEST(PhysicsHelpersAabb, GetTransformedShapeGuardsDegenerateScalesAndMatrices)
    {
        const JPH::ShapeRefC box = new JPH::BoxShape(Vec3(10.f, 20.f, 30.f));
        const JPH::ShapeRefC offsetBox
            = new JPH::RotatedTranslatedShape(Vec3(5.f, -3.f, 2.f), Quat::sIdentity(), box);

        const auto expectFiniteBounds = [](const JPH::Shape& shape, const osg::Matrixd& transform, const char* label) {
            const JPH::TransformedShape transformed = PhysicsSystemHelpers::getTransformedShape(shape, transform);
            const JPH::Quat q = transformed.mShapeRotation;
            EXPECT_TRUE(std::isfinite(q.GetX()) && std::isfinite(q.GetY()) && std::isfinite(q.GetZ())
                && std::isfinite(q.GetW()))
                << label;
            EXPECT_NEAR(q.LengthSq(), 1.f, 1e-3f) << label;
            const JPH::Vec3 s = transformed.GetShapeScale();
            EXPECT_TRUE(std::isfinite(s.GetX()) && std::isfinite(s.GetY()) && std::isfinite(s.GetZ())) << label;
            EXPECT_GT(std::abs(s.GetX()), 0.f) << label;
            EXPECT_GT(std::abs(s.GetY()), 0.f) << label;
            EXPECT_GT(std::abs(s.GetZ()), 0.f) << label;

            const JPH::AABox bounds = transformed.GetWorldSpaceBounds();
            EXPECT_TRUE(bounds.IsValid()) << label;
            for (int axis = 0; axis < 3; ++axis)
            {
                EXPECT_TRUE(std::isfinite(bounds.mMin[axis])) << label << " min axis " << axis;
                EXPECT_TRUE(std::isfinite(bounds.mMax[axis])) << label << " max axis " << axis;
                EXPECT_LE(bounds.mMin[axis], bounds.mMax[axis]) << label << " axis " << axis;
            }
            return bounds;
        };

        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();
        const osg::Matrixd translate = osg::Matrixd::translate(10.0, 20.0, 30.0);
        const osg::Matrixd rotate = osg::Matrixd::rotate(0.7, osg::Vec3d(0.0, 0.0, 1.0));

        const std::pair<const char*, osg::Matrixd> cases[] = {
            { "zero_uniform", osg::Matrixd::scale(0.0, 0.0, 0.0) * translate },
            { "zero_single_axis", osg::Matrixd::scale(0.0, 2.0, 2.0) * rotate * translate },
            { "negative_uniform", osg::Matrixd::scale(-2.0, -2.0, -2.0) * rotate * translate },
            { "negative_reflection", osg::Matrixd::scale(-1.0, 2.0, 3.0) * rotate * translate },
            { "nan_scale", osg::Matrixd::scale(nan, nan, nan) * translate },
            { "inf_scale", osg::Matrixd::scale(inf, -inf, 1.0) * translate },
            { "sub_threshold_scale", osg::Matrixd::scale(1e-9, 1e-9, 1e-9) * translate },
        };

        for (const auto& [label, matrix] : cases)
        {
            (void)expectFiniteBounds(*box, matrix, label);
            (void)expectFiniteBounds(*offsetBox, matrix, label);
        }

        const JPH::AABox validBounds
            = expectFiniteBounds(*box, osg::Matrixd::scale(2.0, 2.0, 2.0) * translate, "valid_positive");
        EXPECT_NEAR(validBounds.mMin.GetX(), -10.f, 1e-3f);
        EXPECT_NEAR(validBounds.mMax.GetX(), 30.f, 1e-3f);
        EXPECT_NEAR(validBounds.mMin.GetY(), -20.f, 1e-3f);
        EXPECT_NEAR(validBounds.mMax.GetY(), 60.f, 1e-3f);
        EXPECT_NEAR(validBounds.mMin.GetZ(), -30.f, 1e-3f);
        EXPECT_NEAR(validBounds.mMax.GetZ(), 90.f, 1e-3f);

        // Verify exact world bounds for asymmetric shapes under reflections (det < 0),
        // ensuring reflected axes map to the true octant rather than flipping the wrong axes.
        const JPH::ShapeRefC smallBox = new JPH::BoxShape(Vec3(1.f, 2.f, 3.f));
        const JPH::ShapeRefC asymBox
            = new JPH::RotatedTranslatedShape(Vec3(10.f, 20.f, 30.f), Quat::sIdentity(), smallBox);
        const auto checkExactBoxBounds = [&](const osg::Matrixd& m, const char* label) {
            const JPH::AABox actual = expectFiniteBounds(*asymBox, m, label);
            osg::BoundingBoxd expected;
            for (double x : { 9.0, 11.0 })
                for (double y : { 18.0, 22.0 })
                    for (double z : { 27.0, 33.0 })
                        expected.expandBy(osg::Vec3d(x, y, z) * m);
            EXPECT_NEAR(actual.mMin.GetX(), expected.xMin(), 1e-2f) << label;
            EXPECT_NEAR(actual.mMax.GetX(), expected.xMax(), 1e-2f) << label;
            EXPECT_NEAR(actual.mMin.GetY(), expected.yMin(), 1e-2f) << label;
            EXPECT_NEAR(actual.mMax.GetY(), expected.yMax(), 1e-2f) << label;
            EXPECT_NEAR(actual.mMin.GetZ(), expected.zMin(), 1e-2f) << label;
            EXPECT_NEAR(actual.mMax.GetZ(), expected.zMax(), 1e-2f) << label;
        };
        checkExactBoxBounds(osg::Matrixd::scale(-1.0, 2.0, 3.0), "asym_reflect_x");
        checkExactBoxBounds(osg::Matrixd::scale(-2.0, -2.0, -2.0), "asym_invert_all");
        checkExactBoxBounds(
            osg::Matrixd::scale(-1.0, 2.0, 3.0) * osg::Matrixd::rotate(osg::PI_2, osg::Vec3d(0.0, 0.0, 1.0)) * translate,
            "asym_reflect_rot_trans");
    }

    TEST_F(JoltWorld, BroadPhaseReclaimsNodesOnRepeatedAddRemoveWithoutActiveDynamics)
    {
        ASSERT_FALSE(mScheduler.hasTrackedDynamics());
        const JPH::ShapeRefC shape = new JPH::BoxShape(Vec3(8.f, 8.f, 8.f));

        const auto addRemoveBatch = [&](std::size_t count, float offset) {
            std::vector<JPH::Body*> batch;
            batch.reserve(count);
            for (std::size_t i = 0; i < count; ++i)
            {
                const float x = static_cast<float>(i % 64) * 32.f + offset;
                const float y = static_cast<float>(i / 64) * 32.f;
                JPH::BodyCreationSettings settings(
                    shape, RVec3(x, y, 0.0), Quat::sIdentity(), JPH::EMotionType::Static, ObjectLayers::WORLD);
                auto* body = mScheduler.createPhysicsBody(settings);
                mScheduler.addCollisionObject(body, false);
                batch.push_back(body);
            }
            for (auto* body : batch)
                mScheduler.destroyCollisionObject(body);
        };

        addRemoveBatch(512, 0.f);
        EXPECT_EQ(mScheduler.broadPhaseRemovalsSinceOptimize(), 512u);
        mScheduler.simulateDynamics(1.f / 60.f);
        EXPECT_EQ(mScheduler.broadPhaseRemovalsSinceOptimize(), 512u);

        addRemoveBatch(512, 16.f);
        EXPECT_EQ(mScheduler.broadPhaseRemovalsSinceOptimize(), 1024u);
        mScheduler.simulateDynamics(1.f / 60.f);
        EXPECT_EQ(mScheduler.broadPhaseRemovalsSinceOptimize(), 0u);

        // Even without calling simulateDynamics(), sustained add/remove churn must reclaim nodes.
        for (int round = 0; round < 9; ++round)
            addRemoveBatch(512, static_cast<float>(round) * 4.f);
        EXPECT_LT(mScheduler.broadPhaseRemovalsSinceOptimize(), 4096u);

        auto* probe = add(shape, RVec3(0.0, 0.0, 0.0), ObjectLayers::WORLD);
        ASSERT_NE(probe, nullptr);
        JPH::RRayCast ray(RVec3(0.0, 0.0, 50.0), Vec3(0.f, 0.f, -100.f));
        JPH::RayCastResult hit;
        EXPECT_TRUE(mWorld.GetNarrowPhaseQuery().CastRay(ray, hit));
        EXPECT_EQ(hit.mBodyID, probe->GetID());
    }

    TEST_F(JoltWorld, EnablingWaterWakesSubmergedSleepingPartsAndLooseMeshes)
    {
        auto body = [&](float x, float z) {
            JPH::BodyCreationSettings settings(new JPH::SphereShape(2.f), RVec3(x, 0, z), Quat::sIdentity(),
                JPH::EMotionType::Dynamic, ObjectLayers::RAGDOLL);
            configureDynamicBody(settings, 1.f);
            auto* b = mScheduler.createPhysicsBody(settings);
            mScheduler.addCollisionObject(b, true);
            mBodies.push_back(b);
            return b;
        };
        auto* submergedLimb = body(0, 0);
        auto* submergedLoose = body(30, 0);
        auto* dryAbove = body(60, 30);
        RagdollController rig;
        rig.mBodies = { submergedLimb };
        rig.mPartFragment = { 0 };
        rig.mWaterBodies = { { submergedLimb, .9f }, { submergedLoose, .9f }, { dryAbove, .9f } };

        RagdollControlConfig dryConfig;
        dryConfig.waterEnabled = false;
        dryConfig.waterHeight = 0.f;
        rig.configure(dryConfig, &mWorld);
        for (auto* b : { submergedLimb, submergedLoose, dryAbove })
            mScheduler.bodies().DeactivateBody(b->GetID());
        ASSERT_FALSE(submergedLimb->IsActive());
        ASSERT_FALSE(submergedLoose->IsActive());
        ASSERT_FALSE(dryAbove->IsActive());

        RagdollControlConfig wetConfig = dryConfig;
        wetConfig.waterEnabled = true;
        wetConfig.waterHeight = 5.f;
        rig.configure(wetConfig, &mWorld);
        EXPECT_TRUE(submergedLimb->IsActive());
        EXPECT_TRUE(submergedLoose->IsActive());
        EXPECT_FALSE(dryAbove->IsActive());
    }

    TEST(SceneryShape, PartsBoxRejectsNonFiniteHalfExtentsAndCenter)
    {
        const float nan = std::numeric_limits<float>::quiet_NaN();
        const float inf = std::numeric_limits<float>::infinity();

        EXPECT_EQ(testSceneryBoxPart(osg::Vec3f(0.f, 0.f, 0.f), osg::Vec3f(nan, 2.f, 2.f)), nullptr);
        EXPECT_EQ(testSceneryBoxPart(osg::Vec3f(0.f, 0.f, 0.f), osg::Vec3f(2.f, nan, 2.f)), nullptr);
        EXPECT_EQ(testSceneryBoxPart(osg::Vec3f(0.f, 0.f, 0.f), osg::Vec3f(2.f, 2.f, inf)), nullptr);
        EXPECT_EQ(testSceneryBoxPart(osg::Vec3f(nan, 0.f, 0.f), osg::Vec3f(2.f, 2.f, 2.f)), nullptr);
        EXPECT_EQ(testSceneryBoxPart(osg::Vec3f(0.f, inf, 0.f), osg::Vec3f(2.f, 2.f, 2.f)), nullptr);
        EXPECT_EQ(testSceneryBoxPart(osg::Vec3f(0.f, 0.f, 0.f), osg::Vec3f(2.f, 2.f, 2.f), nan), nullptr);
        EXPECT_EQ(testSceneryBoxPart(osg::Vec3f(0.f, 0.f, 0.f), osg::Vec3f(0.1f, 2.f, 2.f)), nullptr);

        const JPH::ShapeRefC valid = testSceneryBoxPart(osg::Vec3f(1.f, 2.f, 3.f), osg::Vec3f(4.f, 5.f, 6.f));
        ASSERT_NE(valid, nullptr);
        EXPECT_GT(valid->GetVolume(), 0.f);
    }
}
