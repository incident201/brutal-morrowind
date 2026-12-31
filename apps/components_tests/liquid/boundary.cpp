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
    struct Course final : Scene, Collector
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
        ASSERT_NEAR(s.flying() + c.deposited + c.dried + c.dispersed, c.emitted, .001 + c.emitted * 1.e-6);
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
}
