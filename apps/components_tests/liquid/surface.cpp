#include <gtest/gtest.h>

#include <components/liquid/simulation.hpp>
#include <components/misc/constants.hpp>

namespace
{
    using namespace Liquid;
    constexpr float meter = Constants::UnitsPerMeter;

    struct Slope final : Scene
    {
        Vec normal{ 0, .6f, .8f };
        float edge = 100 * meter;
        bool obstacle = false;
        Surface receiver = Surface::Static;
        bool active(const Vec&) const override { return true; }
        Hit cast(const Vec& from, const Vec& to, float, bool) const override
        {
            if (obstacle && from.y() < edge && to.y() >= edge)
                return { Surface::Door, from, { 0, -1, 0 }, 3 };
            if (to * normal >= 0 || from * normal <= 0)
                return {};
            const Vec contact = from + (to - from) * ((from * normal) / ((from - to) * normal));
            if (contact.y() > edge)
                return {};
            return { receiver, contact, normal, 11 };
        }
        Emission burst(float x = 0, std::string_view material = "oil") const
        {
            Emission e;
            e.material = std::make_shared<Material>(*profile(material));
            e.shape = Shape::Burst;
            e.volume = 500;
            e.position = { x, 0, 0 };
            e.target = { receiver, e.position, normal, 11 };
            e.velocity = normal * (-8 * meter);
            return e;
        }
    };

    void update(Simulation& s, const Scene& scene, unsigned frames, float dt = 1.f / 60)
    {
        for (unsigned i = 0; i < frames; ++i)
        {
            s.advance(scene, dt);
            const auto& c = s.counters();
            ASSERT_LE(c.support, Limits::supportRays);
            ASSERT_LE(c.rays, Limits::rays);
            ASSERT_NEAR(s.flying() + c.deposited + c.dried + c.dispersed, c.emitted, .001 + c.emitted * 1.e-6);
            s.beginFrame();
        }
    }

    TEST(LiquidSurfaces, HorizontalInertiaAndSlope)
    {
        Slope floor;
        floor.normal.set(0, 0, 1);
        Simulation s;
        s.options.secondary = s.options.surface = false;
        const auto id = s.emit(floor.burst());
        update(s, floor, 60);
        ASSERT_EQ(s.patches().size(), 1);
        const auto& p = s.patches()[0];
        EXPECT_EQ(p.emission, id);
        EXPECT_EQ(p.stop, FlowStop::Rest);
        EXPECT_EQ(p.point, p.end());
        EXPECT_EQ(s.counters().deposited, 500);
        auto oblique = floor.burst(2 * meter, "water");
        oblique.velocity.x() = 8 * meter;
        s.emit(oblique);
        update(s, floor, 120);
        ASSERT_EQ(s.patches().size(), 2);
        EXPECT_GT(s.patches()[1].end().x(), 2.03f * meter);
        EXPECT_EQ(s.patches()[1].stop, FlowStop::Rest);

        Slope slope;
        s.clear();
        s.emit(slope.burst());
        update(s, slope, 60);
        ASSERT_EQ(s.patches().size(), 1);
        const auto& q = s.patches()[0];
        EXPECT_GT(q.count, 1);
        EXPECT_LT(q.end().z(), -.03f * meter);
        EXPECT_NEAR(q.end() * slope.normal, 0, .001);
        EXPECT_GT(s.counters().transferred, 0);
        EXPECT_LT(s.counters().transferred, s.counters().deposited);
        const float initial = q.distance;
        update(s, slope, 600);
        EXPECT_GT(q.distance, initial);
        EXPECT_LE(q.distance, q.material->flowLength * meter + .001f);
        EXPECT_EQ(q.stop, FlowStop::Spent);
        update(s, slope, 1800);
        EXPECT_TRUE(s.empty());
        EXPECT_DOUBLE_EQ(s.counters().dried, 500);
    }

    TEST(LiquidSurfaces, DrainingFilmTapersEvenOnShortRuns)
    {
        Slope wall;
        wall.normal = { 0, .8f, .6f };
        for (const float length : { .12f, .62f })
        {
            Simulation sim;
            sim.options.secondary = false;
            auto emission = wall.burst();
            auto oil = std::make_shared<Material>(*emission.material);
            oil->flowLength = length;
            emission.material = oil;
            sim.emit(emission);
            update(sim, wall, 300);
            ASSERT_EQ(sim.patches().size(), 1);
            const auto& p = sim.patches()[0];
            ASSERT_EQ(p.stop, FlowStop::Spent);
            ASSERT_GT(p.count, 3u);
            for (unsigned i = 1; i < p.count; ++i)
            {
                EXPECT_GT(p.trail[i].size, 0);
                EXPECT_LE(p.trail[i].size, p.trail[i - 1].size);
            }
            EXPECT_LT(p.trail[p.count - 1].size, .38f * p.trail[0].size);
            EXPECT_NEAR(p.distance, p.reach, .05f);
        }
    }

    TEST(LiquidSurfaces, RestOnLedgeOrBlocker)
    {
        for (bool obstacle : { true, false })
        {
            Slope slope;
            slope.edge = .09f * meter;
            slope.obstacle = obstacle;
            Simulation s;
            s.options.secondary = false;
            s.emit(slope.burst());
            update(s, slope, 100);
            ASSERT_EQ(s.patches().size(), 1);
            const auto& p = s.patches()[0];
            EXPECT_EQ(p.stop, obstacle ? FlowStop::Obstacle : FlowStop::Edge);
            EXPECT_GT(p.count, 0);
            EXPECT_LT(p.end().y(), slope.edge);
            const auto last = p.end();
            update(s, slope, 100);
            EXPECT_EQ(last, p.end());
        }
    }

    TEST(LiquidSurfaces, TipStaysInFrontOfTheObstacle)
    {
        Slope wall;
        wall.edge = .26f * meter;
        wall.obstacle = true;
        Simulation s;
        s.options.secondary = false;
        s.emit(wall.burst());
        update(s, wall, 150);
        ASSERT_EQ(s.patches().size(), 1);
        const auto& p = s.patches().front();
        ASSERT_EQ(p.stop, FlowStop::Obstacle);
        ASSERT_GT(p.count, 1u);
        const auto& tip = p.trail[p.count - 1];
        EXPECT_LE(tip.point.y() + wall.normal.z() * tip.size, wall.edge);
        EXPECT_GT(tip.point.y() + wall.normal.z() * tip.size, wall.edge - .06f * meter);
    }

    TEST(LiquidSurfaces, LocalClockAndIndependentLayer)
    {
        Slope slope;
        Simulation s;
        s.options.secondary = s.options.decals = s.options.render = false;
        auto e = slope.burst();
        const auto first = s.emit(e);
        e.layer = Layer::Glow;
        const auto second = s.emit(e);
        update(s, slope, 140);
        ASSERT_EQ(s.patches().size(), 2);
        const auto& p = s.patches()[0];
        const auto& q = s.patches()[1];
        EXPECT_NE(first, second);
        EXPECT_NE(p.layer, q.layer);
        ASSERT_GT(q.count, 1);
        ASSERT_EQ(p.count, q.count);
        EXPECT_GT(s.time() - q.wetted, q.material->layerLife);
        EXPECT_GT(q.wetness(s.time()), .8f);
        EXPECT_LT(s.time() - q.lastWet(), q.material->layerLife);
        for (unsigned i = 0; i < q.count; ++i)
        {
            EXPECT_EQ(p.trail[i].point, q.trail[i].point);
            EXPECT_EQ(p.trail[i].wetted, q.trail[i].wetted);
        }
        const auto earlier = q.trail[0].wetted;
        const auto last = q.end();
        s.advance(slope, 0);
        EXPECT_EQ(q.end(), last);
        s.options.layerOverride = Layer::None;
        s.emit(e);
        update(s, slope, 1);
        EXPECT_EQ(s.patches().size(), 2);
        EXPECT_EQ(s.counters().merged, 1);
        EXPECT_GT(q.wetted, p.wetted);
        EXPECT_DOUBLE_EQ(earlier, q.trail[0].wetted);
        EXPECT_EQ(p.end(), q.end());
    }

    TEST(LiquidSurfaces, OnlyConfirmedStaticReceivers)
    {
        Slope slope;
        Simulation s;
        s.options.secondary = false;
        for (auto type : { Surface::Actor, Surface::Ragdoll, Surface::Door, Surface::Prop, Surface::Water })
        {
            slope.receiver = type;
            s.emit(slope.burst());
        }
        update(s, slope, 1);
        EXPECT_TRUE(s.patches().empty());
        EXPECT_TRUE(s.marks().empty());
        slope.receiver = Surface::Terrain;
        s.emit(slope.burst());
        auto other = slope.burst();
        other.target.receiver = 12;
        s.emit(other);
        update(s, slope, 1);
        EXPECT_EQ(s.patches().size(), 2);
    }

    TEST(LiquidSurfaces, GlobalBudgetsAndUnload)
    {
        Simulation s;
        Slope slope;
        s.options.secondary = s.options.surface = false;
        s.options.quality = Quality::High;
        for (unsigned group = 0; group < 15; ++group)
        {
            for (unsigned i = 0; i < Limits::bursts; ++i)
            {
                auto e = slope.burst(float(i + group * Limits::bursts) * meter);
                e.volume = group < 2 ? 200.f : 1.f;
                ASSERT_TRUE(s.emit(e));
            }
            update(s, slope, 1, .05f);
        }
        EXPECT_EQ(s.patches().size(), Limits::patches);
        EXPECT_EQ(s.marks().size(), Limits::marks);
        EXPECT_GT(s.counters().patchLimit, 0);
        EXPECT_GT(s.counters().markLimit, 0);
        EXPECT_GT(s.counters().supportLimit, 0);
        const auto id = std::ranges::min_element(s.patches(), {}, &SurfacePatch::lastWet)->id;
        s.emit(slope.burst(-5 * meter));
        update(s, slope, 1);
        EXPECT_EQ(s.counters().evicted, 1);
        EXPECT_TRUE(std::ranges::none_of(s.patches(), [&](const SurfacePatch& p) { return p.id == id; }));
        s.unload(-6 * meter, -meter, 500 * meter, meter);
        EXPECT_TRUE(s.patches().empty());
        EXPECT_FALSE(s.marks().empty());
        s.unload(500 * meter, -meter, 2000 * meter, meter);
        EXPECT_TRUE(s.empty());
        EXPECT_NEAR(s.counters().emitted, s.counters().dispersed, .001);
    }

    TEST(LiquidSurfaces, CoalesceAcrossTheWettedAreaOnly)
    {
        Slope floor;
        floor.normal.set(0, 0, 1);
        Simulation s;
        s.options.secondary = false;
        s.options.quality = Quality::High;
        s.emit(floor.burst(0, "water"));
        update(s, floor, 30);
        const auto start = s.patches().front();
        s.emit(floor.burst(.14f * meter, "water"));
        update(s, floor, 1);
        ASSERT_EQ(s.patches().size(), 1);
        EXPECT_EQ(s.patches()[0].id, start.id);
        EXPECT_GT(s.patches()[0].size, start.size);
        EXPECT_DOUBLE_EQ(s.patches()[0].volume, 1000);
        EXPECT_DOUBLE_EQ(s.patches()[0].birth, start.birth);
        // A later speck on wet ground adds to the film, even if the source has stopped.
        auto bead = floor.burst(-.14f * meter, "water");
        bead.volume = 1.f;
        update(s, floor, 60);
        s.emit(bead);
        update(s, floor, 1);
        EXPECT_TRUE(s.marks().empty());
        EXPECT_DOUBLE_EQ(s.patches()[0].volume, 1001);
        // Do not join unrelated liquids, or wet separate receivers across a barrier.
        s.emit(floor.burst(.13f * meter, "oil"));
        floor.obstacle = true;
        floor.edge = .055f * meter;
        auto across = floor.burst(0, "water");
        across.target.point.y() = across.position.y() = .12f * meter;
        s.emit(across);
        update(s, floor, 1);
        ASSERT_EQ(s.patches().size(), 3);
        EXPECT_DOUBLE_EQ(s.patches()[0].volume, 1001);
    }

    TEST(LiquidSurfaces, PerBlobEvaporationInheritedByPoolsMarksAndBlendedOnMerge)
    {
        Slope floor;
        floor.normal.set(0, 0, 1);
        Simulation s;
        s.options.quality = Quality::High;
        auto water = std::make_shared<Material>(*profile("water"));

        // Invalid evaporation parameters are rejected.
        auto bad = floor.burst(0, "water");
        bad.material = water;
        bad.dryTime = -1.f;
        EXPECT_EQ(s.emit(bad), 0u);
        bad.dryTime = 0.f;
        bad.evaporationRate = 0.f;
        EXPECT_EQ(s.emit(bad), 0u);
        bad.evaporationRate = 25.f;
        EXPECT_EQ(s.emit(bad), 0u);

        // Two water bursts sharing the exact same Material with different evaporation speeds.
        auto fast = floor.burst(0, "water");
        fast.material = water;
        fast.dryTime = 1.2f;
        fast.volume = 200.f;
        auto slow = floor.burst(2.f * meter, "water");
        slow.material = water;
        slow.evaporationRate = .4f; // 12s / 0.4 = 30s
        slow.volume = 200.f;
        const Id fastId = s.emit(fast);
        const Id slowId = s.emit(slow);
        ASSERT_TRUE(fastId && slowId);
        update(s, floor, 30, .02f); // t = 0.6s
        ASSERT_EQ(s.patches().size(), 2u);
        EXPECT_EQ(s.patches()[0].material, water);
        EXPECT_EQ(s.patches()[1].material, water);
        EXPECT_NEAR(s.patches()[0].effectiveDryTime(), 1.2f, 1e-4f);
        EXPECT_NEAR(s.patches()[1].effectiveDryTime(), 30.f, 1e-4f);
        // Any secondary marks also inherit their parent emission's drying time.
        for (const auto& mark : s.marks())
            EXPECT_NEAR(mark.effectiveDryTime(), mark.emission == fastId ? 1.2f : 30.f, 1e-4f);

        // Advance past fast dryTime (t = 1.8s): fast pool and fast marks dry out while slow remains wet.
        update(s, floor, 60, .02f);
        ASSERT_EQ(s.patches().size(), 1u);
        EXPECT_EQ(s.patches().front().emission, slowId);
        EXPECT_GT(s.patches().front().wetness(s.time()), .9f);
        EXPECT_GT(s.counters().dried, 0.);
        for (const auto& mark : s.marks())
            EXPECT_EQ(mark.emission, slowId);

        // Merging a fast water parcel into the slow water pool blends dryTime by volume without cloning Material.
        const double beforeVol = s.patches().front().volume;
        const float beforeDry = s.patches().front().effectiveDryTime();
        auto topup = floor.burst(2.f * meter, "water");
        topup.material = water;
        topup.dryTime = 2.f;
        topup.volume = float(beforeVol);
        s.options.secondary = false;
        ASSERT_TRUE(s.emit(topup));
        update(s, floor, 1, .02f);
        ASSERT_EQ(s.patches().size(), 1u);
        EXPECT_EQ(s.patches().front().material, water);
        EXPECT_NEAR(s.patches().front().effectiveDryTime(), (beforeDry + 2.f) * .5f, .05f);
    }

    TEST(LiquidSurfaces, ClampExtremeEvaporationOnceAndFreezeOnPause)
    {
        Slope floor;
        floor.normal.set(0, 0, 1);
        auto water = std::make_shared<Material>();
        water->flowSpeed = 0;
        Simulation s;
        s.options.secondary = false;
        auto e = floor.burst(0, "water");
        e.material = water;
        e.dryTime = Material::minDryTime;
        e.evaporationRate = Material::maxEvaporationRate;
        EXPECT_FLOAT_EQ(e.resolvedDryTime(), Material::minDryTime);
        ASSERT_TRUE(s.emit(e));
        update(s, floor, 9, .01f);
        ASSERT_EQ(s.patches().size(), 1u);
        const auto freeze = s.time();
        update(s, floor, 60, 0);
        ASSERT_EQ(s.time(), freeze);
        EXPECT_NEAR(s.inventory().pools, e.volume, .001);
        update(s, floor, 2, .01f);
        ASSERT_TRUE(s.patches().empty());
        e.dryTime = Material::maxDryTime;
        e.evaporationRate = Material::minEvaporationRate;
        EXPECT_FLOAT_EQ(e.resolvedDryTime(), Material::maxDryTime);
        ASSERT_TRUE(s.emit(e));
        update(s, floor, 4799, .125f);
        EXPECT_EQ(s.patches().size(), 1u);
        update(s, floor, 1, .125f);
        EXPECT_TRUE(s.patches().empty());
        EXPECT_NEAR(s.counters().dried, 2 * e.volume, .001);
    }

    TEST(LiquidSurfaces, ResidualLightCannotRehydrateOrDiluteFreshWater)
    {
        for (auto layer : { Layer::None, Layer::Glow })
        {
            Slope floor;
            floor.normal.set(0, 0, 1);
            Simulation s;
            s.options.secondary = false;
            auto water = std::make_shared<Material>();
            water->flowSpeed = 0;
            water->layerLife = 20;
            auto e = floor.burst(0, "water");
            e.material = water;
            e.layer = layer;
            e.dryTime = .5f;
            e.volume = 250;
            ASSERT_TRUE(s.emit(e));
            update(s, floor, 12, .125f);
            EXPECT_EQ(s.patches().size(), layer == Layer::Glow ? 1u : 0u);
            EXPECT_DOUBLE_EQ(s.counters().dried, 250);
            EXPECT_DOUBLE_EQ(s.inventory().pools, 0);
            e.dryTime = 4;
            e.volume = 50;
            ASSERT_TRUE(s.emit(e));
            update(s, floor, 2, .125f);
            EXPECT_DOUBLE_EQ(s.inventory().pools, 50);
            ASSERT_FALSE(s.patches().empty());
            EXPECT_FLOAT_EQ(s.patches().back().effectiveDryTime(), 4);
            s.options.layerOverride = Layer::None;
            update(s, floor, 29, .125f);
            EXPECT_DOUBLE_EQ(s.inventory().pools, 50);
            update(s, floor, 1, .125f);
            EXPECT_TRUE(s.patches().empty());
            EXPECT_DOUBLE_EQ(s.counters().dried, 300);
        }
    }

    TEST(LiquidSurfaces, NoOneFramePuddleWhenAWholeDryingIntervalHasPassed)
    {
        Slope floor;
        floor.normal.set(0, 0, 1);
        Simulation s;
        s.options.secondary = false;
        auto e = floor.burst(0, "water");
        e.dryTime = .1f;
        s.emit(e);
        update(s, floor, 1, .125f);
        EXPECT_TRUE(s.patches().empty());
        EXPECT_DOUBLE_EQ(s.counters().dried, e.volume);
    }
}
