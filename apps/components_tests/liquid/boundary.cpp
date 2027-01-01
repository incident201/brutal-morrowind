#include <gtest/gtest.h>

#include <components/liquid/projection.hpp>
#include <components/misc/constants.hpp>

namespace
{
    using namespace Liquid;
    constexpr float meter = Constants::UnitsPerMeter;

    // Finite faces in a vertical section, extruded across Y.
    // Test against each face separately, just as a tread can have a plank
    // above it and a wall or an empty space below the lip.
    struct Course : Scene, Collector
    {
        struct Face
        {
            Vec a, direction, normal;
            float length;
            Id id;
            Surface type;
        };
        std::vector<Face> faces;
        Vec origin;
        bool twoSided = false;
        std::optional<SupportPose> pose;
        std::optional<SupportPose> supportPose(const Hit&) const override { return pose; }
        bool active(const Vec&) const override { return true; }
        void face(float x, float z, float endX, float endZ, Id id = 1, Surface type = Surface::Static)
        {
            Vec t(endX - x, 0, endZ - z);
            const float length = t.normalize() * meter;
            faces.push_back({ origin + Vec(x, 0, z) * meter, t, { -t.z(), 0, t.x() }, length, id, type });
        }

        Hit cast(const Vec& from, const Vec& to, float, bool) const override
        {
            Hit nearest;
            float best = 1;
            for (const auto& f : faces)
            {
                const float speed = f.normal * (from - to);
                if (speed == 0 || (!twoSided && speed < 0))
                    continue;
                const float time = (from - f.a) * f.normal / speed;
                if (time < 0 || time > best)
                    continue;
                const auto point = from + (to - from) * time;
                const auto along = (point - f.a) * f.direction;
                if (along < -.0001f || along > f.length + .0001f)
                    continue;
                best = time;
                nearest = { f.type, point, speed > 0 ? f.normal : -f.normal, f.id };
            }
            return nearest;
        }

        void collect(Area& area) override
        {
            for (const auto& f : faces)
            {
                if (f.id != area.hit.receiver)
                    continue;
                const Vec y(0, meter, 0), b = f.a + f.direction * f.length;
                area.add({ f.a - y, b - y, b + y }, false);
                area.add({ f.a - y, b + y, f.a + y }, false);
            }
        }

        Emission spill(float x, float z, std::string_view profileName = "water") const
        {
            const auto& f = faces.front();
            Emission e;
            e.material = std::make_shared<Material>(*profile(profileName));
            e.shape = Shape::Burst;
            e.volume = 500;
            e.position = origin + Vec(x, 0, z) * meter;
            e.target = { f.type, e.position, f.normal, f.id };
            e.velocity = -f.normal * (4 * meter);
            return e;
        }
    };

    void tick(Simulation& s, Course& scene, float dt, Projection* projection = nullptr)
    {
        s.advance(scene, dt);
        if (projection)
            projection->update(s, scene);
        const auto& c = s.counters();
        ASSERT_LE(c.support, Limits::supportRays);
        ASSERT_LE(c.rays, Limits::rays);
        ASSERT_LE(s.drops().size(), Limits::drops);
        ASSERT_LE(s.wettings().size(), Limits::changes);
        const auto water = s.inventory();
        ASSERT_LE(water.attached, water.pools + .00001);
        ASSERT_LE(water.total(), c.emitted + .00001);
        ASSERT_NEAR(water.surface(), c.deposited, .00001);
        ASSERT_NEAR(water.total() + c.dried + c.dispersed, c.emitted, .00001);
    }

    TEST(LiquidBoundary, InsideCornerRotatesTheFlowOntoTheFloorAndResumesOnItsOwnReceiver)
    {
        Course scene;
        scene.face(0, 1, 0, 0);
        scene.face(0, 0, 1, 0, 2);
        Simulation s;
        s.options.secondary = false;
        Projection projection;
        const auto id = s.emit(scene.spill(0, .28f));
        for (int i = 0; i < 150; ++i)
        {
            tick(s, scene, .02f, &projection);
            s.beginFrame();
        }
        ASSERT_EQ(s.patches().size(), 1u);
        const auto& p = s.patches().front();
        EXPECT_GT(p.end().x(), .015f * meter);
        EXPECT_NEAR(p.end().z(), 0, .001f);
        EXPECT_LE(p.distance, meter * p.material->flowLength + .01f);
        EXPECT_EQ(p.emission, id);
        auto verify = [&]() {
            unsigned horizontal = 0;
            for (const auto& d : projection.decals())
            {
                const auto& w = d.wetting;
                EXPECT_EQ(w.spot.id, p.id);
                if (w.spot.receiver == 2)
                {
                    ++horizontal;
                    EXPECT_NEAR(w.from.z(), 0, .01f);
                    EXPECT_GT(w.spot.normal.z(), .99f);
                    for (const auto& v : projection.vertices().subspan(d.first, d.count))
                        EXPECT_NEAR(v.position.z(), .075f, .01f);
                }
                else
                    EXPECT_NEAR(w.spot.point.x(), 0, .01f);
            }
            EXPECT_GT(horizontal, 0u);
        };
        verify();
        projection.resume(s);
        for (int i = 0; i < 4; ++i)
        {
            tick(s, scene, .01f, &projection);
            s.beginFrame();
        }
        verify();
    }

    TEST(LiquidBoundary, FollowsAnOutsideBendButNotAcrossAGap)
    {
        for (const float gap : { 0.f, .0036f, .15f })
        {
            SCOPED_TRACE(gap);
            Course scene;
            scene.face(-.8f, .6f, 0, 0);
            scene.face(0, -gap, 0, -1);
            Simulation s;
            s.options.secondary = false;
            s.emit(scene.spill(-.24f, .18f));
            for (int i = 0; i < 130; ++i)
            {
                tick(s, scene, .02f);
                s.beginFrame();
            }
            ASSERT_FALSE(s.patches().empty());
            const auto& p = s.patches().front();
            if (gap == 0)
            {
                EXPECT_LT(p.end().z(), -.12f * meter);
                EXPECT_NEAR(p.end().x(), 0, .001f);
                EXPECT_GT(p.endNormal().x(), .99f);
            }
            else
                EXPECT_GE(p.end().z(), -.001f);
        }
    }

    TEST(LiquidBoundary, ALevelFootprintCanFeedBothFacesOfAStepWithoutSpray)
    {
        for (const int hz : { 30, 60, 120 })
        {
            Course scene;
            scene.face(-1, 0, 0, 0);
            scene.face(0, 0, 0, -.2f);
            // The vanilla stair reports the previous riser at fraction zero
            // when the next clearance ray starts exactly in its plane.
            scene.twoSided = true;
            scene.face(0, -.2f, 1, -.2f);
            Simulation s;
            s.options.secondary = s.options.render = s.options.decals = false;
            s.emit(scene.spill(-.085f, 0));
            bool vertical = false, horizontal = false;
            for (int i = 0; i < 2 * hz; ++i)
            {
                tick(s, scene, 1.f / hz);
                for (const auto& w : s.wettings())
                {
                    if (!w.index)
                        continue;
                    if (w.spot.normal.x() > .99f)
                    {
                        vertical = true;
                        EXPECT_NEAR(w.from.x(), 0, .01f);
                        EXPECT_NEAR(w.spot.point.x(), 0, .01f);
                        EXPECT_LE(w.spot.point.z(), w.from.z());
                    }
                    if (w.spot.normal.z() > .99f && w.spot.point.z() < -.19f * meter)
                    {
                        horizontal = true;
                        EXPECT_TRUE(vertical);
                        EXPECT_GE(w.from.x(), -.01f);
                        EXPECT_NEAR(w.from.z(), -.2f * meter, .01f);
                    }
                }
                s.beginFrame();
            }
            EXPECT_TRUE(vertical);
            EXPECT_TRUE(horizontal);
        }
    }

    TEST(LiquidBoundary, AFlatPoolMustActuallyReachTheLedge)
    {
        for (const float distance : { .105f, .4f })
        {
            Course scene;
            scene.face(-1, 0, 0, 0);
            scene.face(0, 0, 0, -1);
            Simulation s;
            s.options.secondary = false;
            s.emit(scene.spill(-distance, 0));
            for (int i = 0; i < 100; ++i)
            {
                tick(s, scene, .02f);
                s.beginFrame();
            }
            ASSERT_FALSE(s.patches().empty());
            const auto& p = s.patches().front();
            if (distance < .2f)
                EXPECT_LT(p.end().z(), -.2f * meter);
            else
                EXPECT_EQ(p.end(), p.point);
        }
    }

    TEST(LiquidBoundary, FoldUsesTheSameCoordinatesOnEitherSideOfTheCrease)
    {
        Course scene;
        scene.origin = { 47400, -406610, 217 };
        scene.face(-1, 0, 0, 0);
        scene.face(0, 0, 0, -.2f);
        Simulation s;
        s.options.secondary = false;
        Projection projection;
        auto e = scene.spill(-.085f, 0);
        e.seed = 407;
        s.emit(e);
        tick(s, scene, .02f, &projection);
        ASSERT_EQ(s.patches().size(), 1u);
        EXPECT_DOUBLE_EQ(s.counters().deposited, 500);
        auto verify = [&]() {
            const auto decals = projection.decals();
            ASSERT_GE(decals.size(), 2u);
            const auto& a = decals[0];
            const auto& b = decals[1];
            ASSERT_TRUE(a.pool() && b.pool());
            EXPECT_EQ(a.wetting.spot.id, b.wetting.spot.id);
            EXPECT_EQ(a.radius(), b.radius());
            EXPECT_EQ(a.phase(), b.phase());
            EXPECT_GT(b.normal.x(), .99f);
            EXPECT_NEAR(b.centre.z(), scene.origin.z() + .085f * meter, .02f);
            for (float dy : { -4.f, 0.f, 4.f })
            {
                const auto point = scene.origin + Vec(0, dy, 0);
                const auto uv = [&](const Decal& d) {
                    const auto v = point - d.centre;
                    return osg::Vec2f(v * d.axis, v * (d.normal ^ d.axis));
                };
                EXPECT_NEAR((uv(a) - uv(b)).length(), 0, .02f);
            }
            const auto touches = [&](const Decal& d) {
                unsigned seam = 0;
                for (const auto& v : projection.vertices().subspan(d.first, d.count))
                {
                    Vec physical = v.position - d.normal * .075f;
                    if (std::abs(v.position.z() - scene.origin.z() - .075f) < .01f
                        && std::abs(v.position.x() - scene.origin.x() - .075f) < .01f)
                    {
                        // UVs refer to the unlifted surface. Both outer
                        // edges must meet after applying the depth bias.
                        physical.x() = scene.origin.x();
                        physical.z() = scene.origin.z();
                        ++seam;
                    }
                    if (&d == &b)
                    {
                        EXPECT_NEAR(v.position.x(), scene.origin.x() + .075f, .01f);
                        EXPECT_LE(physical.z(), scene.origin.z() + .01f);
                    }
                    EXPECT_NEAR(v.uv.x(), (physical - d.centre) * d.axis, .02f);
                }
                EXPECT_GE(seam, 2u);
            };
            touches(a);
            touches(b);
        };
        verify();
        s.beginFrame();
        s.emit(e);
        tick(s, scene, .02f, &projection);
        verify();
        s.beginFrame();
        projection.resume(s);
        tick(s, scene, .02f, &projection);
        verify();
    }
    TEST(LiquidBoundary, EdgeDrainsIntoRealBallisticDropsWithoutMintingVolume)
    {
        for (const int hz : { 30, 60, 120 })
        {
            SCOPED_TRACE(hz);
            Course scene;
            scene.face(-1, 0, 0, 0);
            scene.face(-1, -.4f, 1, -.4f, 2);
            Simulation s;
            s.options.secondary = s.options.decals = s.options.render = false;
            auto e = scene.spill(-.065f, 0);
            e.layer = Layer::Glow;
            const auto id = s.emit(e);
            double delivered = 0;
            unsigned hits = 0;
            for (int i = 0; i < 6 * hz; ++i)
            {
                tick(s, scene, 1.f / hz);
                for (const auto& d : s.drops())
                {
                    EXPECT_EQ(d.emission, id);
                    EXPECT_EQ(d.layer, Layer::Glow);
                    EXPECT_EQ(d.kind, Kind::Drip);
                    EXPECT_EQ(d.generation, 1u);
                    EXPECT_GT(d.position.x(), 0);
                    EXPECT_GT(d.size, 0);
                }
                for (const auto& c : s.contacts())
                    if (c.generation)
                    {
                        EXPECT_EQ(c.receiver, 2u);
                        EXPECT_GT(c.point.x(), 0);
                        EXPECT_LT(c.velocity.z(), -2.f * meter);
                        EXPECT_NEAR(c.point.z(), -.4f * meter, .01f);
                        EXPECT_GT(c.time, .30);
                        ++hits;
                        delivered += c.volume;
                    }
                s.beginFrame();
            }
            EXPECT_GE(hits, 2u);
            EXPECT_LT(hits, 20u);
            ASSERT_FALSE(s.patches().empty());
            EXPECT_NEAR(s.patches().front().volume + delivered, e.volume, .001f);
            EXPECT_GT(delivered, 1);
            EXPECT_LT(delivered, .4 * e.volume);
            EXPECT_TRUE(s.drops().empty());
            for (int i = 0; i < 150; ++i)
            {
                tick(s, scene, .1f);
                s.beginFrame();
            }
            EXPECT_TRUE(s.empty());
        }
    }

    TEST(LiquidBoundary, PinningAndClearancePreventUnsupportedSpawns)
    {
        for (const auto mode : { "pinned", "dry", "no_gravity", "distant", "tight", "blocked", "no_collision" })
        {
            SCOPED_TRACE(mode);
            const std::string_view test(mode);
            Course scene;
            scene.face(-1, 0, 0, 0);
            if (test == "tight")
                scene.face(.0036f, 0, 1, 0, 2);
            if (test == "blocked")
                scene.face(-1, -.008f, 1, -.008f, 2);
            Simulation s;
            s.options.secondary = false;
            s.options.collision = test != "no_collision";
            auto e = scene.spill(test == "distant" ? -.7f : -.02f, 0);
            auto m = std::make_shared<Material>(*e.material);
            if (test == "pinned")
                m->flowSpeed = 0;
            if (test == "no_gravity")
                m->gravity = 0;
            if (test == "dry")
                e.volume = .35f;
            e.material = m;
            s.emit(e);
            for (int i = 0; i < 120; ++i)
            {
                tick(s, scene, .03f);
                ASSERT_TRUE(s.drops().empty());
                s.beginFrame();
            }
            EXPECT_NEAR(s.counters().deposited, e.volume, .001);
        }
    }

    TEST(LiquidBoundary, PendantWaitsThroughPauseAndIsCancelledOnUnloadOrClear)
    {
        Course scene;
        scene.face(-1, 0, 0, 0);
        for (const bool unload : { false, true })
        {
            Simulation s;
            s.options.secondary = false;
            auto e = scene.spill(-.065f, 0, "viscous");
            s.emit(e);
            float largest = 0;
            unsigned probes = 0;
            for (int i = 0; i < 30; ++i)
            {
                tick(s, scene, .01f);
                probes += s.counters().support;
                if (!s.beads().empty())
                {
                    ASSERT_EQ(s.beads().size(), 1u);
                    const auto& bead = s.beads().front();
                    EXPECT_GT(bead.size, largest);
                    EXPECT_EQ(bead.material, e.material);
                    EXPECT_GT(bead.stretch, 1.f);
                    EXPECT_LT(bead.position.z(), 0);
                    EXPECT_DOUBLE_EQ(s.flying(), 0);
                    largest = bead.size;
                }
                s.beginFrame();
            }
            ASSERT_FALSE(s.beads().empty());
            const auto pose = s.beads().front().position;
            const auto now = s.time();
            tick(s, scene, 0);
            EXPECT_EQ(now, s.time());
            ASSERT_EQ(s.beads().size(), 1u);
            EXPECT_EQ(s.beads().front().position, pose);
            EXPECT_LE(probes, 20u) << "Holding a bead must not repeat all lip probes every frame";
            if (unload)
                s.unload(-2 * meter, -meter, 2 * meter, meter);
            else
                s.clear();
            EXPECT_TRUE(s.beads().empty());
            EXPECT_TRUE(s.empty());
            tick(s, scene, .3f);
            EXPECT_TRUE(s.releases().empty());
        }
    }

    TEST(LiquidBoundary, RenewingAStreamReusesOneOutletAndRestartsAfterAQuietInterval)
    {
        Course scene;
        scene.face(-1, 0, 0, 0);
        scene.face(-1, -.4f, 1, -.4f, 2);
        Simulation s;
        s.options.secondary = false;
        s.options.quality = Quality::High;
        auto e = scene.spill(-.04f, 0);
        e.shape = Shape::Stream;
        e.position.z() = .1f * meter;
        e.volume = 500;
        const auto id = s.start(e);
        ASSERT_NE(id, 0);
        unsigned first = 0, second = 0;
        for (unsigned i = 0; i < 600; ++i)
        {
            if (i == 180)
                s.stop(id);
            if (i == 420)
            {
                EXPECT_TRUE(s.beads().empty());
                EXPECT_TRUE(s.drops().empty());
                ASSERT_TRUE(s.start(e));
            }
            tick(s, scene, 1.f / 60);
            EXPECT_LE(s.beads().size(), 1u);
            EXPECT_LE(s.releases().size(), 1u);
            for (const auto& r : s.releases())
            {
                const auto* drop = s.find(r.drop);
                ASSERT_NE(drop, nullptr);
                ASSERT_LE(s.patches().size(), 2u);
                ASSERT_FALSE(s.patches().empty());
                if (s.patches().size() == 2)
                {
                    EXPECT_EQ(s.patches().back().receiver, 2u);
                    EXPECT_EQ(s.patches().back().outlet.lip.surface, Surface::None);
                }
                EXPECT_EQ(s.patches().front().id, r.patch);
                EXPECT_EQ(r.lip.receiver, 1u);
                EXPECT_LT(std::abs(r.lip.point.x()), .001f * meter);
                if (i < 180)
                    ++first;
                if (i >= 420)
                    ++second;
            }
            s.beginFrame();
        }
        EXPECT_GT(first, 6u);
        EXPECT_GT(second, 6u);
        EXPECT_LT(s.counters().dripped, s.counters().emitted * .3);
    }

    TEST(LiquidBoundary, InsideCornerMeetsAtTheRenderedFacesWhenCollisionSkinIsThicker)
    {
        struct Panels : Course
        {
            bool shortFace = false;

            Panels()
            {
                origin = { 47400, -406610, 280 };
                faces.push_back({ origin, { 0, 1, 0 }, { 1, 0, 0 }, meter, 1, Surface::Static });
                faces.push_back({ origin, { 1, 0, 0 }, { 0, 1, 0 }, meter, 2, Surface::Static });
            }

            void collect(Area& area) override
            {
                // Both collision skins are half a unit in front of the visible
                // wood, like two pieces of in_c_wall_plain in Narsis.
                const bool first = area.hit.receiver == 1;
                const auto& f = faces[first ? 0 : 1];
                const auto& g = faces[first ? 1 : 0];
                const Vec offset = origin - f.normal * .5f;
                const Vec a = offset - f.direction * (shortFace ? .1f : .8f);
                const Vec b = offset + f.direction * meter;
                const Vec v(0, 0, meter);
                area.add({ a - v, b - v, b + v }, true);
                area.add({ a - v, b + v, a + v }, true);
                area.barriers.add(area.hit, { g.type, origin, g.normal, g.id });
            }
        };
        for (const bool shortFace : { false, true })
        {
            Panels scene;
            scene.shortFace = shortFace;
            Simulation sim;
            sim.options.secondary = false;
            Projection projection;
            auto e = scene.spill(0, 0);
            e.target.point.y() += .08f * meter;
            e.position = e.target.point;
            sim.emit(e);
            tick(sim, scene, .02f, &projection);
            ASSERT_EQ(projection.decals().size(), 2u);
            for (const auto& d : projection.decals())
            {
                const Vec adjacent = scene.faces[d.wetting.spot.receiver == 1 ? 1 : 0].normal;
                unsigned shared = 0;
                for (const auto& vertex : projection.vertices().subspan(d.first, d.count))
                {
                    const float position = (vertex.position - scene.origin) * adjacent;
                    if (shortFace)
                    {
                        EXPECT_GE(position, -.125f);
                    }
                    else
                    {
                        // The inner joint needs clearance on both sides. A
                        // reversed companion panel can be 1/8 unit closer
                        // than the visible skin on the wet side.
                        EXPECT_GE(position, -.35f);
                        const float depth = (vertex.position - scene.origin) * d.normal;
                        if (position < -.125f && std::abs(position - depth) < .025f)
                            ++shared;
                    }
                }
                if (!shortFace)
                {
                    EXPECT_GE(shared, 2u);
                }
            }
        }
    }

    TEST(LiquidBoundary, TrackedSupportMovesOrDisappearsWhileADropIsHanging)
    {
        for (const int change : { 0, 1, 2, 3 })
        {
            Course scene;
            scene.face(-1, 0, 0, 0, 7, Surface::Prop);
            scene.pose.emplace();
            Simulation s;
            s.options.secondary = false;
            Projection projection;
            s.emit(scene.spill(-.04f, 0));
            for (int i = 0; i < 30 && s.beads().empty(); ++i)
            {
                tick(s, scene, .01f, &projection);
                s.beginFrame();
            }
            ASSERT_EQ(s.patches().size(), 1u);
            ASSERT_EQ(s.beads().size(), 1u);
            ASSERT_EQ(projection.decals().size(), 1u);
            const auto prior = s.patches().front().id;
            if (change == 0)
            {
                const auto edge = s.patches().front().outlet.lip.point;
                const auto vertex = projection.vertices().front().position;
                const auto bead = s.beads().front().position;
                scene.pose->position.y() += .25f;
                scene.faces.front().a.y() += .25f;
                tick(s, scene, .02f, &projection);
                ASSERT_TRUE(s.retained(prior, false));
                ASSERT_EQ(s.beads().size(), 1u);
                ASSERT_EQ(projection.decals().size(), 1u);
                EXPECT_NEAR(s.beads().front().position.y(), bead.y() + .25f, .001f);
                EXPECT_NEAR(s.patches().front().outlet.lip.point.y(), edge.y() + .25f, .001f);
                EXPECT_NEAR(projection.vertices().front().position.y(), vertex.y() + .25f, .001f);
                EXPECT_EQ(s.counters().dislodged, 0);
                s.beginFrame();
                scene.pose->position.x() += meter; // teleport
            }
            else if (change == 1)
                scene.pose->rotation = { 0, 0, .6, .8 };
            else if (change == 2)
                scene.pose->scale.z() *= .9f;
            else
                scene.pose.reset();
            tick(s, scene, .02f, &projection);
            EXPECT_FALSE(s.retained(prior, false));
            EXPECT_TRUE(s.beads().empty());
            EXPECT_TRUE(s.patches().empty());
            EXPECT_TRUE(projection.decals().empty());
            EXPECT_TRUE(projection.vertices().empty());
            EXPECT_DOUBLE_EQ(s.counters().dispersed, 500);
            s.beginFrame();
            // The next contact may use the same receiver and a nearby
            // position. Recollect the mesh, including after a turn in place.
            s.emit(scene.spill(-.04f, 0));
            tick(s, scene, .02f, &projection);
            EXPECT_EQ(projection.decals().size(), change == 3 ? 0u : 1u);
            EXPECT_EQ(projection.stats().cached, 0u);
        }
    }

    TEST(LiquidBoundary, WrapsOnlyInsideTheSameTrackedObject)
    {
        for (const auto side : { 7u, 8u })
        {
            Course scene;
            scene.pose.emplace();
            scene.face(-1, 0, 0, 0, 7, Surface::Prop);
            scene.face(0, 0, 0, -.8f, side, Surface::Prop);
            Simulation s;
            s.options.secondary = false;
            Projection projection;
            s.emit(scene.spill(-.085f, 0));
            for (int i = 0; i < 80; ++i)
            {
                tick(s, scene, .02f, &projection);
                s.beginFrame();
            }
            ASSERT_EQ(s.patches().size(), 1u);
            const auto& p = s.patches().front();
            ASSERT_FALSE(projection.decals().empty());
            if (side == 7)
            {
                EXPECT_GT(p.turns, 0u);
                EXPECT_LT(p.end().z(), -.12f * meter);
                EXPECT_GT(projection.decals().size(), 2u);
            }
            else
            {
                EXPECT_EQ(p.turns, 0u);
                EXPECT_EQ(p.end(), p.point);
            }
            for (const auto& d : projection.decals())
            {
                EXPECT_EQ(d.wetting.spot.receiver, 7);
            }
        }
    }

    TEST(LiquidBoundary, RunoffCollectsOnTheNextShelfWithoutLosingVolume)
    {
        Course scene;
        scene.pose.emplace();
        scene.face(-1, 0, 0, 0, 7, Surface::Prop);
        scene.face(-1, -.38f, 1, -.38f, 7, Surface::Prop);
        Simulation s;
        s.options.secondary = false;
        Projection projection;
        auto e = scene.spill(-.065f, 0);
        const auto id = s.emit(e);
        double delivered = 0;
        for (int i = 0; i < 320; ++i)
        {
            tick(s, scene, 1.f / 60, &projection);
            for (const auto& hit : s.contacts())
                if (hit.generation)
                    delivered += hit.volume;
            s.beginFrame();
        }
        EXPECT_GT(delivered, 10);
        EXPECT_NEAR(s.counters().dripped, delivered, .001);
        ASSERT_EQ(s.patches().size(), 2u);
        const auto& lower = s.patches().back();
        EXPECT_EQ(lower.receiver, 7);
        EXPECT_EQ(lower.emission, id);
        EXPECT_NEAR(lower.point.z(), -.38f * meter, .01f);
        EXPECT_NEAR(lower.volume, delivered, .001);
        EXPECT_DOUBLE_EQ(s.counters().dispersed, 0);
        EXPECT_TRUE(s.marks().empty());
        EXPECT_TRUE(
            std::ranges::any_of(projection.decals(), [&](const Decal& d) { return d.wetting.spot.id == lower.id; }));
        scene.pose.reset();
        tick(s, scene, 1.f / 60, &projection);
        EXPECT_TRUE(s.empty());
        EXPECT_TRUE(projection.decals().empty());
        EXPECT_NEAR(s.counters().dispersed, e.volume, .001);
    }

    TEST(LiquidBoundary, GrowingPoolFindsAnEdgeAfterAnEarlyTangentialFilm)
    {
        for (bool solid : { false, true })
        {
            Course scene;
            scene.face(-1, 0, 0, 0);
            if (solid)
                scene.face(0, 0, 0, -.8f);
            scene.face(-1, -.8f, 1, -.8f, 2);
            Simulation s;
            s.options.secondary = false;
            Projection projection;
            auto e = scene.spill(-.22f, 0);
            e.velocity += Vec(-5, 0, 0) * meter;
            e.volume = 12;
            const auto first = s.emit(e);
            for (int i = 0; i < 100; ++i)
            {
                tick(s, scene, 1.f / 60, &projection);
                s.beginFrame();
            }
            ASSERT_EQ(s.patches().size(), 1u);
            const auto& p = s.patches().front();
            ASSERT_GT(p.count, 0u);
            EXPECT_LT(p.end().x(), e.target.point.x());
            ASSERT_EQ(p.turns, 0u);
            ASSERT_EQ(s.counters().drips, 0u);
            const auto originalCount = p.count;
            unsigned searches = 0;
            for (int i = 0; i < 300; ++i)
            {
                if (i < 110)
                    s.emit(e);
                tick(s, scene, 1.f / 60, &projection);
                searches += s.counters().support;
                s.beginFrame();
            }
            EXPECT_LT(searches, 400u);
            ASSERT_EQ(s.patches().front().emission, first);
            EXPECT_GT(p.size, .26f * meter);
            if (!solid)
            {
                ASSERT_GT(s.counters().drips, 0u);
                EXPECT_NEAR(p.outlet.lip.point.x(), 0, .001f * meter);
            }
            else
            {
                ASSERT_GT(p.turns, 0u);
                EXPECT_LT(p.end().z(), -.12f * meter);
                EXPECT_EQ(s.counters().drips, 0u);
                projection.resume(s);
                for (int i = 0; i < 5; ++i)
                {
                    tick(s, scene, .01f, &projection);
                    s.beginFrame();
                }
                // Restoring decals may not draw a line diagonally through
                // the corner from the old in-plane trail to the new side.
                unsigned side = 0;
                for (const auto& d : projection.decals())
                {
                    if (d.wetting.index <= originalCount)
                        continue;
                    ++side;
                    EXPECT_NEAR(d.wetting.from.x(), 0, .02f);
                    EXPECT_NEAR(d.wetting.spot.point.x(), 0, .02f);
                    EXPECT_LT(d.halfLength, .04f * meter);
                }
                EXPECT_GT(side, 0u);
            }
        }
    }

    TEST(LiquidBoundary, AcuteInsideFoldKeepsTheSupportProbeInFrontOfTheFirstWall)
    {
        constexpr float c = .70710678f;
        for (const int hz : { 30, 60, 120 })
        {
            Course scene;
            scene.twoSided = true;
            scene.origin = { 47400, -406610, 280 };
            scene.faces.push_back({ scene.origin, { 0, 1, 0 }, { -1, 0, 0 }, meter, 1, Surface::Static });
            scene.faces.push_back({ scene.origin, { -c, c, 0 }, { c, c, 0 }, meter, 2, Surface::Static });
            auto e = scene.spill(0, 0, "oil");
            e.volume = 250;
            e.seed = 407;
            e.velocity = { 298.f, -579.f, -257.f };
            e.target.point.y() += .082f * meter;
            e.position = e.target.point;
            Simulation sim;
            sim.options.secondary = false;
            sim.emit(e);
            for (int i = 0; i < 3 * hz; ++i)
            {
                tick(sim, scene, 1.f / hz);
                sim.beginFrame();
            }
            ASSERT_EQ(sim.patches().size(), 1u);
            const auto& p = sim.patches().front();
            ASSERT_EQ(p.fold.receiver, 2u);
            EXPECT_EQ(p.turns, 1u);
            EXPECT_GT(p.count, 6u) << hz;
            EXPECT_LT(p.head.point.z(), scene.origin.z() - .18f * meter) << hz;
            for (unsigned i = 0; i < p.count; ++i)
            {
                EXPECT_EQ(p.trail[i].receiver, 2u);
                EXPECT_LT(p.trail[i].point.x(), scene.origin.x());
                EXPECT_NEAR((p.trail[i].point - scene.origin) * scene.faces[1].normal, 0, .04f);
            }
        }
    }
    TEST(LiquidBoundary, ALevelFootprintFollowsTheReceiverWhenTurnedAroundTheHit)
    {
        for (const auto surface : { Surface::Static, Surface::Prop })
        {
            for (const bool wall : { false, true })
            {
                for (const double yaw : { 0., .39, .7853981634, 1.14, 2.67 })
                {
                    SCOPED_TRACE(yaw);
                    SCOPED_TRACE(wall);
                    SCOPED_TRACE(static_cast<int>(surface));
                    Course scene;
                    scene.pose.emplace().rotation = { 0, 0, std::sin(yaw / 2), std::cos(yaw / 2) };
                    scene.face(-1, 0, 0, 0, 7, surface);
                    if (wall)
                        scene.face(0, 0, 0, -1, 7, surface);

                    auto e = scene.spill(-12.f / meter, 0);
                    e.volume = 350;
                    const auto rotate
                        = [yaw](const Vec& p) { return Vec(std::cos(yaw) * p.x(), std::sin(yaw) * p.x(), p.z()); };
                    for (auto& f : scene.faces)
                    {
                        f.a = rotate(f.a);
                        f.normal = rotate(f.normal);
                        f.direction = rotate(f.direction);
                    }
                    e.target.point = e.position = rotate(e.position);

                    Simulation sim;
                    sim.options.secondary = false;
                    sim.emit(e);
                    tick(sim, scene, .01f);
                    ASSERT_EQ(sim.patches().size(), 1u);
                    const auto& p = sim.patches().front();
                    const auto& edge = wall ? p.fold : p.outlet.lip;
                    EXPECT_EQ(edge.receiver, 7u);
                    EXPECT_LT(edge.point.length(), .001f * meter);
                    // Four axes, a side probe and two seam checks. The
                    // opposite edge must be queried even after a hit.
                    EXPECT_LE(sim.counters().support, wall ? 7u : 15u);
                    if (wall)
                        EXPECT_EQ(p.turns, 1u);
                    else
                        EXPECT_GT(p.outlet.pending, 0);
                }
            }
        }
    }

    TEST(LiquidBoundary, GrazingTheEndOfAnUnevenBoardDoesNotBypassTheThicknessOfTheBoard)
    {
        Course scene;
        // A shelf edge slopes three degrees inwards along its length.
        // The first pair of probes nearly skims it. The next pair sees
        // a proper side face, as on the lower shelf of a wooden bookcase.
        scene.pose.emplace().rotation.makeRotate(1.515, Vec(0, 0, 1));
        scene.twoSided = true;
        scene.face(-1, 0, 0, 0, 7, Surface::Prop);
        scene.face(0, 0, 0, -.055f, 7, Surface::Prop);
        Simulation sim;
        sim.options.secondary = false;
        sim.emit(scene.spill(-.003f, 0));
        tick(sim, scene, .01f);
        ASSERT_EQ(sim.patches().size(), 1u);
        const auto& p = sim.patches().front();
        ASSERT_EQ(p.turns, 1u);
        EXPECT_LT(p.fold.point.length(), .001f * meter);
        EXPECT_GT(p.fold.normal.x(), .99f);
        EXPECT_EQ(p.outlet.pending, 0);
        EXPECT_LE(sim.counters().support, 8u);
    }

    TEST(LiquidBoundary, RigidSupportCarriesTheClippedPoolWithoutRepeatedProjectionOrDrift)
    {
        Course scene;
        scene.origin = { 47400, -406610, 190 };
        scene.pose.emplace().position = scene.origin;
        scene.face(-.5f, 0, .5f, 0, 7, Surface::Prop);
        Simulation s;
        s.options.secondary = false;
        Projection projection;
        s.beginFrame();
        auto e = scene.spill(-.04f, 0);
        auto m = std::make_shared<Material>();
        m->flowSpeed = 0;
        e.material = m;
        s.emit(e);
        tick(s, scene, .01f, &projection);
        ASSERT_EQ(s.patches().size(), 1);
        ASSERT_EQ(projection.decals().size(), 1);
        const auto key = s.patches().front().id;
        const auto original = projection.vertices().front().position;
        const auto centre = projection.decals().front().centre;
        for (int i = 1; i <= 360; ++i)
        {
            s.beginFrame();
            const auto prior = projection.revision();
            const float theta = i * .009f;
            auto& pose = *scene.pose;
            pose.rotation = osg::Quat(theta, Vec(0, 0, 1)) * osg::Quat(.13f * std::sin(3 * theta), Vec(1, 0, 0));
            pose.position = scene.origin + Vec(i * .2f, std::sin(theta) * meter, .5f * std::cos(theta));
            tick(s, scene, .01f, &projection);
            ASSERT_EQ(s.patches().size(), 1u);
            const auto& p = s.patches().front();
            EXPECT_EQ(p.id, key);
            EXPECT_EQ(s.counters().dislodged, 0);
            EXPECT_NEAR(s.counters().deposited, 500, .001f);
            EXPECT_LT((p.point - (pose.position + pose.rotation * (e.position - scene.origin))).length(), .05);
            ASSERT_EQ(projection.decals().size(), 1u);
            EXPECT_GT(projection.revision(), prior);
            EXPECT_EQ(projection.stats().areas, 0);
            EXPECT_EQ(projection.stats().projected, 0);
            const auto v = Vec(projection.vertices().front().position);
            EXPECT_LT((projection.vertices().front().normal - pose.rotation * Vec(0, 0, 1)).length(), .001f);
            EXPECT_TRUE(projection.bounds().world.contains(v));
            EXPECT_TRUE(projection.bounds().diagonal.contains(WetBounds::rotate(v)));
            EXPECT_LT((v - (pose.position + pose.rotation * (Vec(original) - scene.origin))).length(), .05);
            EXPECT_LT((projection.decals().front().centre - (pose.position + pose.rotation * (centre - scene.origin)))
                          .length(),
                .05);
            // A second view in the same update must not apply the shift twice.
            projection.update(s, scene);
            EXPECT_EQ(projection.vertices().front().position, v);
        }
        scene.pose.reset();
        s.beginFrame();
        tick(s, scene, .01f, &projection);
        EXPECT_TRUE(s.patches().empty());
        EXPECT_TRUE(projection.vertices().empty());
        EXPECT_EQ(s.counters().dislodged, 1);
    }

    TEST(LiquidBoundary, TippingAReceiverRestartsFlowAndShedsThePoolOnlyOnce)
    {
        Course scene;
        scene.face(-.5f, 0, .5f, 0, 7, Surface::Prop);
        scene.pose.emplace();
        Simulation s;
        s.options.secondary = false;
        Projection projection;
        s.beginFrame();
        auto e = scene.spill(0, 0);
        e.velocity = {};
        s.emit(e);
        tick(s, scene, .02f, &projection);
        ASSERT_EQ(s.patches().size(), 1u);
        s.options.secondary = true;
        for (int i = 1; i <= 16; ++i)
        {
            s.beginFrame();
            const auto theta = i * .1;
            auto& pose = *scene.pose;
            pose.rotation.makeRotate(theta, Vec(0, 1, 0));
            auto& f = scene.faces.front();
            f.direction = pose.rotation * Vec(1, 0, 0);
            f.a = f.direction * (-.5f * meter);
            f.normal = pose.rotation * Vec(0, 0, 1);
            tick(s, scene, .01f, &projection);
            ASSERT_EQ(s.patches().size(), 1u);
            EXPECT_EQ(s.counters().dislodged, 0);
            if (i == 9)
            {
                EXPECT_EQ(s.patches().front().stop, FlowStop::Moving);
            }
        }
        EXPECT_GT(s.flying(), 150);
        EXPECT_GT(s.counters().deposited, 100);
        EXPECT_LT(s.counters().dispersed, .01);
        const auto count = s.drops().size();
        EXPECT_GT(count, 0);
        for (const auto& d : s.drops())
        {
            EXPECT_LT(d.velocity.z(), 0);
            EXPECT_EQ(d.kind, Kind::Drip);
        }
        s.beginFrame();
        tick(s, scene, .01f, &projection);
        EXPECT_EQ(s.drops().size(), count);
        EXPECT_FALSE(projection.vertices().empty());
    }

    TEST(LiquidBoundary, ReleasedDropsAlsoLeaveTheOpticalDepthOfTheSourceFilm)
    {
        Course scene;
        scene.face(-1, 0, 0, 0);
        scene.face(-1, -.4f, 1, -.4f, 2);
        Simulation s;
        s.options.secondary = false;
        Projection projection;
        const auto e = scene.spill(-.065f, 0);
        s.beginFrame();
        s.emit(e);
        unsigned departures = 0;
        for (int i = 0; i < 240; ++i)
        {
            tick(s, scene, .02f, &projection);
            if (!s.releases().empty())
            {
                ++departures;
                const auto& p = s.patches().front();
                const auto find = std::ranges::find_if(projection.decals(),
                    [&](const auto& d) { return d.pool() && d.wetting.spot.id == p.id && !d.wetting.folded(); });
                ASSERT_NE(find, projection.decals().end());
                EXPECT_EQ(find->wetting.spot.wetted, p.birth);
                ASSERT_NEAR(find->wetting.spot.volume, p.volume, 1.e-5);
                EXPECT_NEAR(find->wetting.spot.volume + s.counters().dripped, e.volume, .001);
            }
            s.beginFrame();
        }
        EXPECT_GT(departures, 2u);
    }

    TEST(LiquidBoundary, NarrowShelfDrainsBothEdgesFromOneFiniteReservoir)
    {
        for (const int hz : { 15, 60, 120 })
        {
            Course shelf;
            shelf.face(-.11f, 0, .12f, 0);
            shelf.face(-1, -.65f, 1, -.65f, 2);
            Simulation sim;
            sim.options.secondary = false;
            auto e = shelf.spill(0, 0);
            e.volume = 1000;
            const auto id = sim.emit(e);
            double left = 0, right = 0;
            Id pool = 0;
            for (int i = 0; i < 5 * hz; ++i)
            {
                if (i == hz)
                {
                    ASSERT_NE(sim.emit(e), 0);
                }
                tick(sim, shelf, 1.f / hz);
                if (i == 0)
                {
                    ASSERT_FALSE(sim.patches().empty());
                    pool = sim.patches().front().id;
                }
                for (const auto& release : sim.releases())
                {
                    ASSERT_EQ(release.patch, pool);
                    const auto* d = sim.find(release.drop);
                    ASSERT_NE(d, nullptr);
                    EXPECT_EQ(d->emission, id);
                    const float x = release.lip.point.x();
                    EXPECT_NEAR(x, (x > 0 ? .12f : -.11f) * meter, .001f * meter);
                    (x < 0 ? left : right) += d->volume;
                }
                sim.beginFrame();
            }
            EXPECT_GT(left, 4);
            EXPECT_GT(right, 4);
            EXPECT_NEAR(left + right, sim.counters().dripped, .001);
            EXPECT_LE(left + right, 500);
            EXPECT_FALSE(sim.patches().empty());
            EXPECT_NEAR(sim.patches().front().volume + left + right, 2000, .001);
            EXPECT_TRUE(sim.beads().empty());
        }
    }

    TEST(LiquidBoundary, OppositeFoldedFacesKeepDistinctStampsAcrossProjectionResume)
    {
        Course shelf;
        shelf.face(-.11f, 0, .12f, 0);
        shelf.face(.12f, 0, .12f, -.5f);
        shelf.face(-.11f, -.5f, -.11f, 0);
        Simulation s;
        s.options.secondary = false;
        Projection view;
        auto e = shelf.spill(0, 0);
        e.volume = 800;
        s.emit(e);
        for (unsigned i = 0; i < 90; ++i)
        {
            tick(s, shelf, .016f, &view);
            s.beginFrame();
        }
        ASSERT_EQ(s.patches().size(), 1u);
        EXPECT_NEAR(s.inventory().pools, 800, .001);
        EXPECT_EQ(s.counters().wraps, 2);
        for (unsigned pass = 0; pass < 2; ++pass)
        {
            unsigned positive = 0, negative = 0, roots = 0;
            for (const auto& decal : view.decals())
            {
                if (decal.wetting.folded())
                {
                    positive += decal.normal.x() > .99f;
                    negative += decal.normal.x() < -.99f;
                }
                else if (decal.pool())
                    ++roots;
            }
            EXPECT_EQ(positive, 1);
            EXPECT_EQ(negative, 1);
            EXPECT_EQ(roots, 1);
            view.resume(s);
            for (unsigned k = 0; k < 8; ++k)
            {
                tick(s, shelf, .016f, &view);
                s.beginFrame();
            }
        }
    }

    TEST(LiquidBoundary, RefillingAOneSidedPoolReachesTheFarEdge)
    {
        Course shelf;
        shelf.face(-.06f, 0, .24f, 0);
        Simulation s;
        s.options.secondary = false;
        auto e = shelf.spill(0, 0);
        e.volume = 96;
        s.emit(e);
        tick(s, shelf, .02f);
        ASSERT_EQ(s.patches().size(), 1u);
        EXPECT_EQ(s.patches().front().branches, 0u);
        EXPECT_LT(s.patches().front().outlet.outward.x(), -.9f);
        bool crossed = false;
        for (int i = 0; i < 200; ++i)
        {
            s.beginFrame();
            if (i < 15)
                s.emit(e);
            tick(s, shelf, .02f);
            for (const auto& release : s.releases())
                crossed |= release.lip.point.x() > .20f * meter;
        }
        EXPECT_TRUE(crossed);
        ASSERT_EQ(s.patches().size(), 1u);
        const auto& p = s.patches().front();
        ASSERT_EQ(p.branches, 1u);
        EXPECT_NEAR(p.share + p.path(1).share, 1.f, .00001f);
        EXPECT_NEAR(p.volume + s.counters().dripped, s.counters().emitted, .001);
        EXPECT_LE(s.counters().dripped, s.counters().emitted * .4);
    }

    TEST(LiquidBoundary, RefillCannotCreateACrosswiseOutletAboveAKnownBevel)
    {
        Course shelf;
        shelf.pose.emplace().rotation.makeRotate(1.515, Vec(0, 0, 1));
        shelf.twoSided = true;
        shelf.face(-1, 0, 0, 0, 7, Surface::Prop);
        shelf.face(0, 0, 0, -.055f, 7, Surface::Prop);
        Simulation s;
        s.options.secondary = false;
        auto e = shelf.spill(-.003f, 0);
        e.volume = 12;
        s.emit(e);
        tick(s, shelf, .015f);
        ASSERT_EQ(s.patches().front().turns, 1u);
        s.beginFrame();
        e.volume = 180;
        s.emit(e);
        tick(s, shelf, .015f);
        ASSERT_EQ(s.patches().size(), 1u);
        EXPECT_EQ(s.patches().front().branches, 0u);
        EXPECT_LE(s.counters().support, 10u);
    }

    TEST(LiquidBoundary, TwoOutletsFollowTheirShelfAndDisappearTogetherOnRemoval)
    {
        Course shelf;
        shelf.pose.emplace();
        shelf.face(-.09f, 0, .1f, 0, 7, Surface::Prop);
        Simulation s;
        s.options.secondary = false;
        s.emit(shelf.spill(0, 0));
        tick(s, shelf, .10f);
        ASSERT_EQ(s.patches().size(), 1u);
        ASSERT_EQ(s.patches().front().branches, 1u);
        s.beginFrame();
        shelf.pose->position.y() += .25f;
        tick(s, shelf, .025f);
        ASSERT_EQ(s.patches().size(), 1u);
        for (unsigned i = 0; i < 2; ++i)
            EXPECT_NEAR(s.patches().front().path(i).outlet.lip.point.y(), .25f, .0001f);
        s.beginFrame();
        shelf.pose.reset();
        tick(s, shelf, .02f);
        EXPECT_TRUE(s.patches().empty());
        EXPECT_TRUE(s.beads().empty());
        EXPECT_TRUE(s.releases().empty());
        EXPECT_NEAR(s.counters().dispersed, 500, .001);
    }

    TEST(LiquidBoundary, OverlappingDepositsSettleIntoOneFiniteFootprint)
    {
        for (bool sameFrame : { true, false })
        {
            Course shelf;
            shelf.face(-2, 0, 2, 0);
            Projection view;
            Simulation s;
            s.options.secondary = false;
            auto left = shelf.spill(-.155f, 0), right = shelf.spill(.155f, 0);
            left.volume = right.volume = 250;
            s.emit(left);
            if (!sameFrame)
            {
                tick(s, shelf, .05f, &view);
                s.beginFrame();
            }
            s.emit(right);
            tick(s, shelf, .05f, &view);
            ASSERT_EQ(s.patches().size(), 1u);
            const auto& wet = s.patches().front();
            EXPECT_NEAR(wet.volume, 500, .0001);
            EXPECT_NEAR(wet.point.x(), 0, .01f);
            EXPECT_EQ(s.counters().merged, 1);
            EXPECT_EQ(view.decals().size(), 1u);
            ASSERT_FALSE(view.decals().empty());
            const auto& stamp = view.decals().front();
            EXPECT_NEAR(stamp.centre.x(), wet.point.x(), .01f);
            EXPECT_NEAR(stamp.wetting.spot.volume, wet.volume, .001);
            EXPECT_GT(stamp.majorRadius(), stamp.minorRadius() * 1.2f);
            EXPECT_NEAR(stamp.minorRadius() * stamp.majorRadius(), wet.size * wet.size, .001f);
            EXPECT_NEAR(wet.radiusAlong(Vec(1, 0, 0)), stamp.majorRadius(), .001f);
            EXPECT_NEAR(wet.radiusAlong(Vec(0, 1, 0)), stamp.minorRadius(), .001f);
            EXPECT_GT(stamp.axis.x(), .99f);
            EXPECT_NEAR(wet.head.point.x(), wet.point.x(), .01f);
            EXPECT_NEAR(s.inventory().pools, 500, .0001);
        }
    }

    TEST(LiquidBoundary, JoiningPreservesTheCentreOfMassInEitherOrder)
    {
        for (bool reverse : { true, false })
        {
            Course shelf;
            shelf.face(-2, 0, 2, 0, 6, Surface::Prop);
            shelf.pose.emplace();
            Simulation s;
            s.options.secondary = false;
            auto left = shelf.spill(-.165f, 0), right = shelf.spill(.165f, 0);
            left.volume = 300;
            right.volume = 500;
            s.emit(reverse ? right : left);
            s.emit(reverse ? left : right);
            tick(s, shelf, .05f);
            ASSERT_EQ(s.patches().size(), 1u);
            const auto& wet = s.patches().front();
            const Vec centroid = (left.position * 300 + right.position * 500) / 800;
            EXPECT_NEAR((wet.point - centroid).length(), 0, .002f);
            EXPECT_NEAR((wet.localOrigin - centroid).length(), 0, .002f);
            s.beginFrame();
            shelf.pose->position.y() += .25f;
            tick(s, shelf, .02f);
            ASSERT_EQ(s.patches().size(), 1u);
            EXPECT_NEAR((s.patches().front().point - centroid - shelf.pose->position).length(), 0, .002f);
        }
    }

    TEST(LiquidBoundary, NoPoolJoinsAcrossAGapPartitionOrSeparateReceiver)
    {
        for (int kind = 0; kind < 5; ++kind)
        {
            Course split;
            split.face(-2, 0, kind == 0 ? -.03f : 0, 0);
            split.face(kind == 0 ? .03f : 0, 0, 2, 0, kind == 2 ? 2 : 1);
            if (kind == 1)
                split.face(0, 0, 0, .4f);
            Simulation s;
            s.options.secondary = false;
            auto a = split.spill(-.155f, 0), b = split.spill(.155f, 0, kind == 3 ? "oil" : "water");
            if (kind == 2)
                b.target.receiver = 2;
            if (kind == 4)
                b.position.x() = b.target.point.x() = .3f * meter;
            a.volume = b.volume = 250;
            s.emit(a);
            s.emit(b);
            tick(s, split, .04f);
            EXPECT_EQ(s.patches().size(), 2u) << kind;
            EXPECT_NEAR(s.inventory().pools, 500, .0001);
        }
    }

    TEST(LiquidBoundary, ThreeFacesMeetAtOneVisibleWetCorner)
    {
        struct Box final : Course
        {
            Hit cast(const Vec& from, const Vec& to, float radius, bool ignore) const override
            {
                const auto swap = [](const Vec& p) { return Vec(p.y(), p.x(), p.z()); };
                Hit nearest = Course::cast(from, to, radius, ignore);
                if (nearest.point.y() > .0001f)
                    nearest = {};
                Hit other = Course::cast(swap(from), swap(to), radius, ignore);
                if (other.surface != Surface::None && other.point.y() <= .0001f
                    && (nearest.surface == Surface::None
                        || (swap(from) - other.point).length2() < (from - nearest.point).length2()))
                {
                    other.point = swap(other.point);
                    other.normal = swap(other.normal);
                    return other;
                }
                return nearest;
            }
            void collect(Area& area) override
            {
                const Vec x(-meter, 0, 0), y(0, -meter, 0), z(0, 0, -meter);
                for (const auto& [a, b] : { std::pair{ x, y }, std::pair{ y, z }, std::pair{ z, x } })
                {
                    area.add({ Vec{}, a, a + b }, false);
                    area.add({ Vec{}, a + b, b }, false);
                }
            }
        } box;
        box.face(-1, 0, 0, 0);
        box.face(0, 0, 0, -1);
        auto e = box.spill(-.1f, 0);
        e.target.point.y() = e.position.y() = -.1f * meter;
        Projection view;
        Simulation s;
        s.options.secondary = false;
        s.emit(e);
        tick(s, box, .012f, &view);
        ASSERT_EQ(view.decals().size(), 3u);
        Vec corner;
        for (const auto& decal : view.decals())
        {
            auto vertices = view.vertices().subspan(decal.first, decal.count);
            const auto peak
                = std::ranges::min_element(vertices, {}, [](const DecalVertex& v) { return v.position.length2(); });
            ASSERT_NE(peak, vertices.end());
            if (!decal.wetting.folded())
                corner = peak->position;
            for (unsigned axis = 0; axis < 3; ++axis)
                EXPECT_GT(corner[axis], 0.f);
            EXPECT_LT((peak->position - corner).length(), .001f);
        }
    }

    TEST(LiquidBoundary, OnlyCompatiblePoolsMixByVolumeAndLeaveTheirSourcesUnchanged)
    {
        for (int variant = 0; variant < 6; ++variant)
        {
            Course shelf;
            shelf.face(-2, 0, 2, 0);
            Projection view;
            Simulation s;
            s.options.secondary = false;
            Material red, blue;
            red.color = { 1, 0, 0 };
            red.mixGroup = variant == 0 ? 0 : 3;
            red.viscosity = .18f;
            red.density = 1.2f;
            blue.color = { 0, 0, 1 };
            blue.mixGroup = variant == 1 ? 4 : red.mixGroup;
            blue.viscosity = .62f;
            blue.density = .8f;
            auto a = shelf.spill(0, 0), b = shelf.spill(variant == 3 ? .28f : 0, 0);
            if (variant == 2)
                b.layer = Layer::Glow;
            a.volume = 250;
            b.volume = 750;
            a.material = std::make_shared<const Material>(red);
            b.material = std::make_shared<const Material>(blue);
            if (variant == 5)
                std::swap(a, b);
            s.emit(a);
            tick(s, shelf, .02f, &view);
            const auto prior = s.patches().front().material;
            s.beginFrame();
            s.emit(b);
            tick(s, shelf, .02f, &view);
            EXPECT_NEAR(s.inventory().pools, 1000, .001);
            EXPECT_EQ(*prior, variant == 5 ? blue : red);
            if (variant <= 2)
            {
                EXPECT_EQ(s.patches().size(), 2u);
                continue;
            }
            ASSERT_EQ(s.patches().size(), 1u);
            const auto& mixed = *s.patches().front().material;
            EXPECT_TRUE(mixed.valid());
            EXPECT_EQ(mixed.mixGroup, 3u);
            EXPECT_NEAR(mixed.density, .9, .0001);
            EXPECT_NEAR(mixed.viscosity, .51, .0001);
            EXPECT_NEAR(mixed.color.x(), .5371, .0002);
            EXPECT_EQ(mixed.color.y(), 0.f);
            EXPECT_NEAR(mixed.color.z(), .8808, .0002);
            ASSERT_EQ(view.decals().size(), 1u);
            EXPECT_EQ(*view.decals().front().wetting.spot.material, mixed);
        }
    }

    TEST(LiquidBoundary, ARefillChangesTheFilmEvenWhenItsRadiusHasSaturated)
    {
        Course shelf;
        shelf.face(-2, 0, 2, 0);
        Projection view;
        Simulation s;
        s.options.secondary = false;
        Material m;
        m.mixGroup = 1;
        auto e = shelf.spill(0, 0);
        e.volume = 4000;
        e.material = std::make_shared<const Material>(m);
        s.emit(e);
        tick(s, shelf, .01f, &view);
        const auto radius = s.patches().front().size;
        s.beginFrame();
        m.color = { 1, 1, 1 };
        e.material = std::make_shared<const Material>(m);
        s.emit(e);
        tick(s, shelf, .01f, &view);
        ASSERT_EQ(s.patches().size(), 1u);
        EXPECT_EQ(s.patches().front().size, radius);
        ASSERT_EQ(view.decals().size(), 1u);
        EXPECT_GT(view.decals().front().wetting.spot.material->color.x(), .66f);
        EXPECT_EQ(view.decals().front().wetting.spot.volume, 8000);
    }

    TEST(LiquidBoundary, DyeBreaksOldOverlapMasksAndLeavesOtherPoolsUntouched)
    {
        Course shelf;
        shelf.face(-2, 0, 2, 0);
        Projection view;
        Simulation s;
        s.options.secondary = false;
        Material m;
        m.mixGroup = 3;
        auto left = shelf.spill(0, 0), right = shelf.spill(.39f, 0);
        left.volume = right.volume = 250;
        left.material = right.material = std::make_shared<const Material>(m);
        s.emit(left);
        s.emit(right);
        tick(s, shelf, .01f, &view);
        ASSERT_EQ(view.decals().size(), 2u);
        EXPECT_EQ(view.decals()[0].covers[0].index, 1u);
        EXPECT_EQ(view.decals()[1].covers[0].index, 0u);
        s.beginFrame();
        m.color = { 1, 0, 0 };
        left.material = std::make_shared<const Material>(m);
        left.volume = 10;
        s.emit(left);
        tick(s, shelf, .01f, &view);
        ASSERT_EQ(view.decals().size(), 2u);
        EXPECT_EQ(view.decals()[0].covers[0].index, Decal::none);
        EXPECT_EQ(view.decals()[1].covers[0].index, Decal::none);
        EXPECT_EQ(view.decals()[1].wetting.spot.material, right.material);
    }

    TEST(LiquidBoundary, ProjectionResumeKeepsLocalDryingTimesAfterRefill)
    {
        Course scene;
        scene.face(0, 2, 0, -2);
        for (bool fastFirst : { true, false })
        {
            Simulation s;
            s.options.secondary = false;
            Projection draw;
            auto e = scene.spill(0, 0);
            e.dryTime = fastFirst ? 1.6f : 10.f;
            const auto update = [&](int n) {
                for (int i = 0; i < n; ++i)
                {
                    s.beginFrame();
                    tick(s, scene, .01f, &draw);
                }
            };
            s.emit(e);
            update(125);
            ASSERT_EQ(s.patches().size(), 1u);
            const auto before = s.patches().front().count;
            ASSERT_GT(before, 5u);
            const float original = e.dryTime;
            e.dryTime = fastFirst ? 10.f : 1.6f;
            s.emit(e);
            update(280);
            ASSERT_EQ(s.patches().size(), 1u);
            const auto inspect = [&] {
                unsigned old = 0;
                for (const auto& d : draw.decals())
                    if (d.wetting.index > 0 && d.wetting.index <= before)
                    {
                        ++old;
                        EXPECT_FLOAT_EQ(d.wetting.spot.effectiveDryTime(), original);
                    }
                EXPECT_EQ(old, fastFirst ? 0u : before);
            };
            inspect();
            const auto visible = draw.decals().size();
            draw.resume(s);
            update(8);
            EXPECT_EQ(draw.decals().size(), visible);
            inspect();
            update(365);
            if (!fastFirst)
            {
                ASSERT_EQ(s.patches().size(), 1u);
                inspect();
                EXPECT_NEAR(s.inventory().pools, 1000, .001);
            }
            update(440);
            EXPECT_TRUE(draw.decals().empty());
            EXPECT_TRUE(s.empty());
            EXPECT_NEAR(s.counters().dried, 1000, .001);
        }
    }

    TEST(LiquidBoundary, SwitchingOffGlowReleasesAlreadyDryWater)
    {
        Course scene;
        scene.face(-1, 0, 1, 0);
        Simulation s;
        s.options.secondary = false;
        Projection draw;
        auto e = scene.spill(0, 0);
        e.dryTime = .5f;
        e.layer = Layer::Glow;
        auto mat = std::make_shared<Material>(*e.material);
        mat->layerLife = 20;
        e.material = mat;
        s.options.layerOverride = Layer::Glow;
        s.emit(e);
        for (int i = 0; i < 80; ++i)
        {
            s.beginFrame();
            tick(s, scene, .02f, &draw);
        }
        ASSERT_EQ(s.patches().size(), 1u);
        ASSERT_EQ(draw.decals().size(), 1u);
        s.options.layerOverride = Layer::None;
        s.beginFrame();
        tick(s, scene, .02f, &draw);
        EXPECT_TRUE(s.patches().empty());
        EXPECT_TRUE(draw.decals().empty());
        EXPECT_DOUBLE_EQ(s.counters().dried, 500);
        s.options.layerOverride = Layer::Glow;
        draw.resume(s);
        s.beginFrame();
        tick(s, scene, .02f, &draw);
        EXPECT_TRUE(draw.decals().empty());
    }
}
