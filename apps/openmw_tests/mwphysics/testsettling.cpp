#include <gtest/gtest.h>

#include <apps/openmw/mwphysics/ragdollcontrol.hpp>
#include <apps/openmw/mwworld/surfacematerial.hpp>

#include <BulletCollision/BroadphaseCollision/btDbvtBroadphase.h>
#include <BulletCollision/CollisionDispatch/btDefaultCollisionConfiguration.h>
#include <BulletCollision/CollisionShapes/btBoxShape.h>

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

    TEST(RagdollSleep, DeepSceneryContactCannotLaunchAnOverlappingHull)
    {
        for (const int hz : { 60, 120, 240 })
        {
            const btScalar dt = btScalar(1) / hz;
            EXPECT_EQ(MWPhysics::ragdollSceneryErp(btScalar(.1), dt), btScalar(.2));
            for (const int depth : { 5, 50, 150 })
            {
                const auto speed = MWPhysics::ragdollSceneryErp(depth, dt) * depth / dt;
                EXPECT_NEAR(speed, 60, .001);
            }
        }
    }

    TEST(RagdollSleep, WedgedFragmentSleepsOnlyWithSupportAndWakesOnMotion)
    {
        using namespace MWPhysics;
        btDefaultCollisionConfiguration config;
        btCollisionDispatcher dispatcher(&config);
        btDbvtBroadphase broadphase;
        btCollisionWorld world(&dispatcher, &broadphase, &config);
        btBoxShape box(btVector3(2, 2, 2));
        btRigidBody body(1, nullptr, &box), other(1, nullptr, &box);
        world.addCollisionObject(&body, CollisionType_Dynamic);
        world.addCollisionObject(&other, CollisionType_Dynamic);
        // Keep a deep contact unresolved as it would be in a confined pile.
        auto* manifold = dispatcher.getNewManifold(&body, &other);
        const auto contact = [&](btVector3 normal) {
            manifold->clearManifold();
            manifold->addManifoldPoint(btManifoldPoint(btVector3(0, 0, 0), btVector3(0, 0, 0), normal, -2));
        };
        JointFriction control;
        control.mBodies = { &body };
        const auto tick = [&](int steps) {
            for (int i = 0; i < steps; ++i)
                control.updateAction(&world, btScalar(1) / 120);
        };
        contact(btVector3(1, 0, 0));
        tick(480);
        EXPECT_TRUE(body.isActive());
        contact(btVector3(0, 0, 1));
        tick(120);
        EXPECT_TRUE(body.isActive());
        tick(360);
        EXPECT_FALSE(body.isActive());
        body.activate(true);
        body.setLinearVelocity(btVector3(0, 0, 80));
        tick(1);
        EXPECT_TRUE(body.isActive());
        EXPECT_EQ(body.getLinearVelocity().z(), 80);
        dispatcher.releaseManifold(manifold);
        world.removeCollisionObject(&body);
        world.removeCollisionObject(&other);
    }
}
