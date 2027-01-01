#include "apps/openmw/mwclass/npc.hpp"
#include "apps/openmw/mwrender/liquiddiagnostics.hpp"
#include "apps/openmw/mwrender/liquidtargets.hpp"
#include "apps/openmw/mwworld/livecellref.hpp"

#include <components/esm3/loadnpc.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <osg/Geometry>

namespace
{
    using namespace MWPhysics;
    using namespace MWWorld;
    using namespace Liquid;

    struct SceneQueries : RayCastingInterface
    {
        Ptr actor;
        std::span<ActorCandidate> queryActorBounds(
            const Vec&, const Vec&, std::span<ActorCandidate> storage, bool& truncated) const override
        {
            truncated = false;
            storage.front() = { actor };
            return storage.first(1);
        }

        MOCK_METHOD(RayCastingResult, castRay,
            (const Vec&, const Vec&, const std::vector<ConstPtr>&, const std::vector<Ptr>&, int, int),
            (const, override));
        MOCK_METHOD(RayCastingResult, castSphere, (const Vec&, const Vec&, float, int, int, std::span<const ConstPtr>),
            (const, override));
        MOCK_METHOD(RayCastingResult, castEllipsoid,
            (const Vec&, const Vec&, const Vec&, float, float, int, int, std::span<const ConstPtr>), (const, override));
        MOCK_METHOD(bool, isActorPathClear, (const Ptr&, const Vec&, const Vec&), (const, override));
        MOCK_METHOD(std::optional<Vec>, findActorLanding, (const Ptr&, const Vec&, const Vec&), (const, override));
        MOCK_METHOD(bool, getLineOfSight, (const ConstPtr&, const ConstPtr&), (const, override));
    };

    TEST(LiquidTargets, SparseMeshAfterManyOffAxisPartsFitsTheReservedBudget)
    {
        MWClass::Npc::registerSelf();
        ESM::NPC npc;
        npc.blank();
        npc.mId = ESM::RefId::stringRefId("liquid-test");
        ESM::CellRef ref;
        ref.blank();
        ref.mRefID = npc.mId;
        ref.mRefNum = ESM::RefNum{ .mIndex = 42, .mContentFile = 0 };
        LiveCellRef<ESM::NPC> live(ref, &npc);
        SceneQueries scene;
        scene.actor = Ptr(&live);
        osg::ref_ptr<SceneUtil::PositionAttitudeTransform> root = new SceneUtil::PositionAttitudeTransform;
        root->setPosition({ 47400, -406610, 193 });
        root->setScale({ 1, 1, 2 });
        scene.actor.getRefData().setBaseNode(root);
        osg::ref_ptr<osg::Geometry> geom = new osg::Geometry;
        root->addChild(geom);
        // An outfit can refer to just a few vertices in a large shared array.
        osg::ref_ptr<osg::Vec3Array> positions = new osg::Vec3Array(65535);
        (*positions)[12] = { -5, -5, 1 };
        (*positions)[50000] = { 5, -5, 1 };
        (*positions)[65534] = { 0, 5, 1 };
        geom->setVertexArray(positions);
        constexpr unsigned indices[] = { 12, 50000, 65534 };
        geom->addPrimitiveSet(new osg::DrawElementsUInt(GL_TRIANGLES, 3, indices));

        MWRender::LiquidTargets targets;
        BufferUsage before, after;
        targets.measure(before);
        MWRender::LiquidCosts cost;
        SweepHit hit;
        const Vec centre = root->getPosition();
        targets.intersect(scene, {}, centre + Vec(0, 0, 10), centre, 0, false, {}, hit, cost);
        EXPECT_EQ(hit.surface, Surface::Actor);
        EXPECT_EQ(hit.receiver, 42u);
        EXPECT_FLOAT_EQ(hit.point.z(), 195);
        EXPECT_EQ(cost.poseLimit, 0u);
        EXPECT_EQ(cost.poseFaces, 1u);
        targets.finishFrame();

        // A densely dressed target in front of this triangle occupied
        // all 512 part records even when each part was outside the ray.
        osg::ref_ptr<osg::Geometry> away = new osg::Geometry;
        osg::ref_ptr<osg::Vec3Array> offAxis = new osg::Vec3Array;
        offAxis->push_back({ -5, 6, 1 });
        offAxis->push_back({ 5, 6, 1 });
        offAxis->push_back({ 0, 10, 1 });
        away->setVertexArray(offAxis);
        away->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, 3));
        for (int i = 0; i < 600; ++i)
        {
            osg::ref_ptr<osg::Group> group = new osg::Group;
            group->addChild(away);
            root->insertChild(0, group);
        }
        hit = {};
        cost = {};
        targets.intersect(scene, {}, centre + Vec(0, 0, 10), centre, 0, false, {}, hit, cost);
        EXPECT_EQ(hit.surface, Surface::Actor);
        EXPECT_EQ(hit.receiver, 42u);
        EXPECT_EQ(cost.poseLimit, 0u);
        EXPECT_EQ(cost.poseFaces, 1u);
        targets.finishFrame();
        targets.measure(after);
        EXPECT_EQ(before.reserved, after.reserved);
    }
}
