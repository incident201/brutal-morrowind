#include <gtest/gtest.h>

#include <components/liquid/projection.hpp>
#include <components/misc/constants.hpp>

namespace
{
    using namespace Liquid;
    constexpr float meter = Constants::UnitsPerMeter;

    // Finite one-sided faces in a vertical section, extruded across Y.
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
                if (speed <= 0)
                    continue;
                const float time = (from - f.a) * f.normal / speed;
                if (time < 0 || time > best)
                    continue;
                const auto point = from + (to - from) * time;
                const auto along = (point - f.a) * f.direction;
                if (along < -.0001f || along > f.length + .0001f)
                    continue;
                best = time;
                nearest = { f.type, point, f.normal, f.id };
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
}
