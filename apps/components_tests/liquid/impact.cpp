#include <gtest/gtest.h>

#include <cmath>

#include <components/liquid/simulation.hpp>
#include <components/misc/constants.hpp>

namespace
{
    using namespace Liquid;
    constexpr float meter = Constants::UnitsPerMeter;

    // Semi-infinite shelves at z = 0 and a floor. A vertical sweep
    // overhanging a lip hits the edge of the disc with a sloping normal.
    struct Shelf : Scene
    {
        Vec across{ 1, 0, 0 };
        float floor = -meter;
        float gap = 2 * meter;
        Surface type = Surface::Static;
        bool active(const Vec&) const override { return true; }
        std::optional<SupportPose> supportPose(const Hit&) const override { return SupportPose{}; }

        Hit cast(const Vec& from, const Vec& to, float size, bool) const override
        {
            Hit nearest;
            float best = 1;
            const auto consider = [&](float t, Vec p, Vec normal, Id id) {
                if (t >= 0 && t <= best)
                {
                    best = t;
                    nearest = { id == 3 ? Surface::Static : type, p, normal, id };
                }
            };
            const Vec v = to - from;
            if (v.z() >= -1e-7f)
                return {};
            for (float sign : { 1.f, -1.f })
            {
                const float base = sign > 0 ? 0 : gap;
                const Vec outward = across * sign;
                const auto x = [&](const Vec& p) { return p * outward - base * sign; };
                const Id id = sign > 0 ? 1 : 2;
                float t = (size - from.z()) / v.z();
                Vec p = from + v * t;
                if (x(p) <= 0.f)
                    consider(t, { p.x(), p.y(), 0 }, { 0, 0, 1 }, id);
                else if (size > 0)
                {
                    const float dx = v * outward;
                    const float a = dx * dx + v.z() * v.z();
                    const float b = dx * x(from) + v.z() * from.z();
                    const float c = x(from) * x(from) + from.z() * from.z() - size * size;
                    if (b * b < a * c)
                        continue;
                    t = (-b - std::sqrt(b * b - a * c)) / a;
                    p = from + v * t;
                    if (x(p) >= 0 && p.z() >= 0)
                    {
                        const Vec n = outward * x(p) + Vec(0, 0, p.z());
                        consider(t, p - n, n / size, id);
                    }
                }
            }
            const float t = (floor + size - from.z()) / v.z();
            consider(t, from + v * t - Vec(0, 0, size), { 0, 0, 1 }, 3);
            return nearest;
        }
    };

    Emission fall(float x = 0, float volume = 1000)
    {
        auto m = std::make_shared<Material>();
        m->drag = m->gravity = m->breakup = 0;
        return { { x, 0, .35f * meter }, { 0, 0, -3 * meter }, volume, m };
    }

    TEST(LiquidImpact, OnlyTheSupportedVolumeLandsAndTheRestKeepsFalling)
    {
        for (auto type : { Surface::Static, Surface::Prop })
            for (int fps : { 24, 30, 60, 120, 480 })
            {
                SCOPED_TRACE(fps);
                Shelf scene;
                scene.type = type;
                Simulation sim;
                sim.options.secondary = false;
                const auto emit = fall();
                const auto id = sim.emit(emit);
                const auto first = sim.drops().front().id;
                std::vector<Contact> hits;
                for (int i = 0; i < fps; ++i)
                {
                    sim.beginFrame();
                    sim.advance(scene, 1.f / fps);
                    EXPECT_NEAR(sim.counters().deposited + sim.flying(), 1000, .001);
                    for (const auto& c : sim.contacts())
                    {
                        hits.push_back(c);
                        EXPECT_EQ(c.emission, id);
                        EXPECT_EQ(c.generation, 0);
                        EXPECT_FLOAT_EQ(c.velocity.z(), emit.velocity.z());
                        EXPECT_NEAR(c.volume, 500, 10);
                        if (hits.size() == 1)
                        {
                            const auto* d = sim.find(first);
                            ASSERT_NE(d, nullptr);
                            EXPECT_EQ(d->kind, Kind::Blob);
                            EXPECT_NEAR(d->volume, 500, 10);
                            EXPECT_NEAR(d->age, sim.time(), 1.e-5);
                            EXPECT_NEAR(d->position.z(), emit.position.z() + sim.time() * emit.velocity.z(), .001);
                            EXPECT_EQ(d->material, emit.material);
                            ASSERT_EQ(sim.crowns().size(), 1);
                            EXPECT_NEAR(sim.crowns().front().size, radius(c.volume), .001);
                            EXPECT_EQ(sim.counters().drips, 0);
                        }
                    }
                }
                ASSERT_EQ(hits.size(), 2);
                EXPECT_EQ(hits.front().receiver, 1);
                EXPECT_EQ(hits.back().receiver, 3);
                EXPECT_NEAR(hits.back().time, (emit.position.z() - scene.floor - radius(500)) / (3 * meter), .001);
                EXPECT_EQ(sim.counters().dispersed, 0);
            }
    }

    TEST(LiquidImpact, HalfSpaceCutsASphereByVolumeOnRotatedEdges)
    {
        for (float angle : { 0.f, .42f, .7854f, 1.7f })
            for (float distance : { -.5f, 0.f, .5f, .92f })
            {
                SCOPED_TRACE(angle);
                SCOPED_TRACE(distance);
                Shelf scene;
                scene.across = { std::cos(angle), std::sin(angle), 0 };
                Simulation sim;
                sim.options.deformation = sim.options.secondary = false;
                auto e = fall();
                e.position += scene.across * (distance * radius(e.volume));
                sim.emit(e);
                sim.beginFrame();
                sim.advance(scene, .14f);
                const float f = .5f - .75f * distance + .25f * distance * distance * distance;
                EXPECT_NEAR(sim.counters().deposited, 1000 * f, 18);
                EXPECT_NEAR(sim.flying(), 1000 * (1 - f), 18);
                ASSERT_EQ(sim.contacts().size(), 1);
                EXPECT_GT(sim.contacts()[0].normal.z(), .99f);
                EXPECT_LT(sim.contacts()[0].point * scene.across, 0);
            }
    }

    TEST(LiquidImpact, ContinuousSupportsThinSeamsAndSmallDropletsDoNotDivide)
    {
        for (float gap : { 0.f, .004f * meter, .015f * meter })
        {
            Shelf scene;
            scene.gap = gap;
            Simulation sim;
            sim.options.secondary = false;
            sim.emit(fall());
            sim.emit(fall(-2.f * radius(1000)));
            sim.emit(fall(0, 5));
            sim.beginFrame();
            sim.advance(scene, .15f);
            EXPECT_EQ(sim.contacts().size(), 3);
            EXPECT_EQ(sim.counters().deposited, 2005);
            EXPECT_EQ(sim.flying(), 0);
        }
    }
    TEST(LiquidImpact, NearVerticalEdgeNormalCanPointAlongASlightlyTiltedShelf)
    {
        struct Rim final : Shelf
        {
            Hit cast(const Vec& from, const Vec& to, float size, bool ignore) const override
            {
                Hit h = Shelf::cast(from, to, size, ignore);
                if (size > 0 && h.receiver == 1)
                {
                    h.point.x() = 0;
                    h.normal = { -.0015f, -.0274f, .99962f };
                }
                return h;
            }
        };
        Simulation sim;
        sim.options.secondary = false;
        sim.emit(fall());
        sim.beginFrame();
        sim.advance(Rim{}, .14f);
        EXPECT_NEAR(sim.flying(), 500, 10);
        EXPECT_NEAR(sim.counters().deposited, 500, 10);
    }
}
