#include <gtest/gtest.h>
#include <limits>

#include <components/liquid/simulation.hpp>
#include <components/misc/constants.hpp>

namespace
{
    using namespace Liquid;
    constexpr float meter = Constants::UnitsPerMeter;

    struct Plane : Scene
    {
        bool active(const Vec&) const override { return true; }
        Hit cast(const Vec& from, const Vec& to, float size, bool) const override
        {
            if (to.z() > size)
                return {};
            Vec p = from + (to - from) * ((size - from.z()) / (to.z() - from.z()));
            p.z() = 0;
            return { Surface::Static, p, { 0, 0, 1 } };
        }
    };

    TEST(Liquid, SizeAndVacuum)
    {
        EXPECT_NEAR(radius(1) / meter, .006204, .000001);
        EXPECT_NEAR(radius(250) / meter, .03908, .00001);
        auto m = std::make_shared<Material>();
        m->drag = 0;
        m->breakup = 0;
        for (int fps : { 30, 60, 120 })
        {
            Simulation s;
            s.emit({ { 200000, 0, 10 * meter }, { 10 * meter, 0, 0 }, 250, m });
            for (int i = 0; i < fps; ++i)
            {
                s.beginFrame();
                s.advance(Plane{}, 1.f / fps);
            }
            ASSERT_EQ(s.drops().size(), 1);
            const auto& d = s.drops().front();
            EXPECT_NEAR(d.position.x(), 200000.0 + 10 * meter, meter * .001);
            EXPECT_NEAR(d.position.z(), 10 * meter - .5 * Constants::GravityUnits, meter * .001);
            const auto p = d.position;
            s.advance(Plane{}, 0);
            EXPECT_EQ(p, d.position);
        }
    }

    TEST(Liquid, ShapeAtRelease)
    {
        auto m = std::make_shared<Material>();
        m->breakup = 0;
        const auto launch = [&](float speed, bool deform) {
            Simulation sim;
            sim.options.deformation = deform;
            sim.emit({ { 0, 0, 4 * meter }, { speed * meter, 0, 0 }, 250, m });
            return sim.drops().front();
        };
        const auto thrown = launch(10, true);
        const auto disabled = launch(10, false);
        EXPECT_GT(thrown.stretch, 1.4f);
        EXPECT_EQ(disabled.stretch, 1);
        EXPECT_EQ(launch(0, true).stretch, 1);
        EXPECT_EQ(thrown.velocity, disabled.velocity);
        EXPECT_EQ(thrown.size, disabled.size);
        EXPECT_EQ(thrown.volume, disabled.volume);
        m->deformation = 0;
        EXPECT_EQ(launch(10, true).stretch, 1);
    }

    TEST(Liquid, SweptFirstImpact)
    {
        float location = 0;
        for (int fps : { 30, 60, 120 })
        {
            Simulation s;
            auto material = std::make_shared<Material>();
            material->breakup = 0;
            s.options.secondary = s.options.surface = false;
            s.emit({ { 0, 0, 2 * meter }, { 10 * meter, 0, 0 }, 250, material });
            for (int i = 0; i < fps && !s.drops().empty(); ++i)
            {
                s.beginFrame();
                s.advance(Plane{}, 1.f / fps);
            }
            ASSERT_FALSE(s.patches().empty());
            ASSERT_EQ(s.contacts().size(), 1);
            const auto& c = s.contacts().front();
            EXPECT_EQ(c.point.z(), 0);
            if (location != 0)
            {
                EXPECT_NEAR(c.point.x(), location, meter * .02);
            }
            location = c.point.x();
            s.beginFrame();
            s.advance(Plane{}, .2f);
            EXPECT_TRUE(s.contacts().empty());
        }
    }
}

TEST(Liquid, MaterialRanges)
{
    using namespace Liquid;
    for (auto name : { "water", "oil", "viscous", "slime", "opaque", "luminous" })
    {
        ASSERT_TRUE(profile(name));
        EXPECT_TRUE(profile(name)->valid());
    }
    EXPECT_FALSE(profile("healing"));
    Material m;
    for (const auto& p : parameters())
    {
        m = Material{};
        m.*p.member = p.max + 1.f;
        EXPECT_FALSE(m.valid()) << p.name;
        m.*p.member = std::numeric_limits<float>::quiet_NaN();
        EXPECT_FALSE(m.valid()) << p.name;
    }
    m = Material{};
    m.minRadius = m.maxRadius + 1;
    EXPECT_FALSE(m.valid());
    m = Material{};
    m.color.x() = -1;
    EXPECT_FALSE(m.valid());
}

namespace
{
    Emission shot(Shape shape = Shape::Blob, std::string_view name = "water")
    {
        Emission e{ { 0, 0, 2 * meter }, { 10 * meter, 0, 0 }, 250, std::make_shared<Material>(*profile(name)), 407 };
        e.shape = shape;
        if (shape == Shape::Burst)
        {
            e.velocity.set(0, 0, -10 * meter);
            e.target = { Surface::Static, { 0, 0, 0 }, { 0, 0, 1 } };
        }
        return e;
    }

    void balanced(const Simulation& s)
    {
        const auto& c = s.counters();
        const auto water = s.inventory();
        const double tolerance = 1.e-6 + c.emitted * 1.e-10;
        EXPECT_LE(water.attached, water.pools + tolerance);
        EXPECT_NEAR(c.deposited, water.surface(), tolerance);
        EXPECT_LE(water.total(), c.emitted + tolerance);
        double losses = 0;
        for (const auto loss : c.losses)
        {
            EXPECT_GE(loss, 0);
            losses += loss;
        }
        EXPECT_NEAR(c.dispersed, losses, tolerance);
        EXPECT_NEAR(c.emitted, water.total() + losses + c.dried, tolerance);
        EXPECT_LE(c.spheres, Limits::spheres);
        EXPECT_LE(c.rays, Limits::rays);
        EXPECT_LE(s.drops().size(), Limits::drops);
        EXPECT_LE(s.mist().size(), Limits::mist);
        EXPECT_LE(s.fine().size(), Limits::fine);
        EXPECT_LE(s.crowns().size(), Limits::crowns);
        EXPECT_LE(s.links().size(), Limits::links);
    }

    TEST(Liquid, InventoryCountsLiveOwnersOnceAcrossRefillsPressureAndDrying)
    {
        for (auto material : { "water", "oil", "viscous" })
            for (auto quality : { Quality::Auto, Quality::High, Quality::Low })
                for (int fps : { 24, 60, 144 })
                {
                    SCOPED_TRACE(material);
                    SCOPED_TRACE(fps);
                    Simulation s;
                    s.options.quality = quality;
                    s.beginFrame();
                    auto e = shot(Shape::Burst, material);
                    e.volume = 10000;
                    s.emit(e);
                    ASSERT_GT(s.inventory().pending, 0);
                    balanced(s);
                    e.shape = Shape::Blob;
                    e.volume = 683.174f;
                    e.velocity = { 0, 0, -6 * meter };
                    s.emit(e);
                    e.shape = Shape::Stream;
                    e.volume = 741.3125f;
                    ASSERT_NE(s.start(e), 0);
                    for (int i = 0; i < fps * 2; ++i)
                    {
                        if (i == fps)
                            s.stop();
                        s.advance(Plane{}, 1.f / fps);
                        balanced(s);
                        ASSERT_EQ(s.inventory().pending, 0);
                        s.beginFrame({}, i % 8 ? .8 : .3);
                    }
                    ASSERT_GT(s.inventory().pools, 0);
                    ASSERT_NE(s.counters().merged, 0);
                    s.unload(.2f * meter, -meter, 40 * meter, meter);
                    balanced(s);
                    for (int i = 0; i < 300 && !s.empty(); ++i)
                    {
                        s.beginFrame();
                        s.advance(Plane{}, .15f);
                        balanced(s);
                    }
                    EXPECT_TRUE(s.empty());
                    EXPECT_EQ(s.inventory().total(), 0);
                    EXPECT_GT(s.counters().dried, 0);
                }
    }

    TEST(Liquid, StraightSprayKeepsItsRayBudgetAcrossLongFrames)
    {
        Simulation s;
        s.beginFrame();
        auto e = shot(Shape::Cone);
        auto material = std::make_shared<Material>();
        material->gravity = 0;
        material->drag = 6;
        material->breakup = 0;
        material->lifetime = 30;
        e.material = material;
        e.volume = 1000;
        e.velocity.set(2 * meter, 0, 0);
        for (unsigned i = 0; i < 26; ++i)
            s.emit(e);
        const auto count = s.drops().size();
        ASSERT_EQ(count, Limits::drops - Limits::primaryReserve);
        for (const float dt : { .015f, .034f, .050f, .2f, .016f })
        {
            s.beginFrame();
            s.advance(Plane{}, dt);
            EXPECT_EQ(s.counters().rayLimit, 0);
            ASSERT_EQ(s.drops().size(), count);
            EXPECT_LE(s.counters().rays, count);
            balanced(s);
        }
    }

    TEST(Liquid, BallisticSprayChecksEveryDropBeforeSpendingRaysOnFinerCurvature)
    {
        for (const float dt : { .034f, 1.f / 15, .1f, .2f })
        {
            SCOPED_TRACE(dt);
            Simulation sim;
            sim.options.quality = Quality::High;
            auto e = shot(Shape::Cone);
            e.velocity.set(2 * meter, 0, 0);
            e.volume = 1000;
            sim.beginFrame();
            for (unsigned i = 0; i < 26; ++i)
                sim.emit(e);
            const auto drops = sim.drops().size();
            ASSERT_EQ(drops, Limits::drops - Limits::primaryReserve);
            const double before = sim.flying();
            const double lost = sim.counters().lost(Loss::Budget);

            // Leave exactly one ray per drop after earlier scene queries.
            sim.beginFrame();
            for (unsigned i = 0; i < Limits::rays - drops; ++i)
                sim.cast(Plane{}, { 0, 0, 1 }, { 0, 0, 2 }, 0, true);
            sim.advance(Plane{}, dt);
            EXPECT_EQ(sim.counters().rays, Limits::rays);
            EXPECT_GT(sim.counters().rayLimit, 0);
            EXPECT_EQ(sim.counters().lost(Loss::Budget), lost);
            EXPECT_EQ(sim.flying(), before);
            ASSERT_EQ(sim.drops().size(), drops);
            for (const auto& d : sim.drops())
                ASSERT_NEAR(d.age, dt, 1.e-6f);
            balanced(sim);
        }
    }

    TEST(Liquid, StraightSweepsTimeTheImpactWithDrag)
    {
        auto m = std::make_shared<Material>();
        m->gravity = 0;
        m->drag = 10;
        m->breakup = 0;
        Simulation s;
        s.options.secondary = false;
        s.beginFrame();
        s.emit({ { 0, 0, .5f * meter + radius(250) }, { 0, 0, -10 * meter }, 250, m });
        s.advance(Plane{}, .2f);
        ASSERT_EQ(s.contacts().size(), 1);
        EXPECT_EQ(s.counters().spheres, 1);
        EXPECT_NEAR(s.contacts().front().time, std::log(2.) / 10., 1e-5);
        EXPECT_NEAR(s.contacts().front().velocity.z(), -5 * meter, 1e-3);
    }

    TEST(Liquid, FlightSpeedAndViscosityControlFirstSeparation)
    {
        const auto count = [](float speed, std::string_view material) {
            Simulation sim;
            auto e = shot(Shape::Blob, material);
            e.velocity.set(speed * meter, 0, 0);
            sim.emit(e);
            for (int i = 0; i < 10; ++i)
            {
                sim.beginFrame();
                sim.advance(Plane{}, .005f);
                balanced(sim);
            }
            return sim.links().size();
        };
        EXPECT_EQ(count(10, "water"), 1);
        EXPECT_EQ(count(1, "water"), 0);
        EXPECT_EQ(count(10, "viscous"), 0);
    }

    TEST(Liquid, ControlledBreakupAndReuse)
    {
        Simulation s;
        const auto id = s.emit(shot());
        for (int i = 0; i < 10; ++i)
        {
            s.beginFrame();
            s.advance(Plane{}, .01f);
            balanced(s);
        }
        ASSERT_FALSE(s.links().empty());
        auto link = s.links()[0];
        ASSERT_NE(s.find(link.first), nullptr);
        EXPECT_EQ(s.find(link.first)->emission, id);
        EXPECT_EQ(s.find(link.second)->emission, id);
        for (const auto& d : s.drops())
        {
            EXPECT_GT(d.stretch, 1.f);
            EXPECT_NEAR(d.axis.length(), 1., 1.e-5);
            const float width = 1.f / std::sqrt(d.stretch);
            EXPECT_NEAR(width * width * d.stretch, 1., 1.e-5);
        }
        s.clear();
        s.emit(shot(Shape::Blob, "slime"));
        s.beginFrame();
        s.advance(Plane{}, .1f);
        ASSERT_EQ(s.drops().size(), 1);
        EXPECT_GT(s.drops()[0].stretch, 1);
        EXPECT_EQ(s.find(link.second), nullptr);
        EXPECT_TRUE(s.links().empty());
    }

    TEST(Liquid, LongFrameThinWall)
    {
        struct Wall final : Plane
        {
            Hit cast(const Vec& from, const Vec& to, float r, bool) const override
            {
                if (from.x() < meter - r && to.x() >= meter - r)
                    return { Surface::Door, { meter, 0, from.z() }, { 1, 0, 0 } };
                return {};
            }
        };
        Simulation s;
        auto e = shot();
        e.velocity *= 4;
        s.emit(e);
        s.beginFrame();
        s.advance(Wall{}, .2f);
        ASSERT_EQ(s.contacts().size(), 1);
        EXPECT_EQ(s.contacts()[0].surface, Surface::Door);
        EXPECT_LT(s.contacts()[0].normal.x(), 0);
        EXPECT_GE(s.contacts()[0].time, 0);
        EXPECT_LT(s.contacts()[0].time, .03);
        for (const auto& d : s.drops())
        {
            EXPECT_LT(d.position.x(), meter);
            EXPECT_LT(d.velocity.x(), 0);
        }
        EXPECT_LE(s.counters().spheres, Limits::segments);
        balanced(s);
        s.beginFrame();
        s.advance(Wall{}, .2f);
        EXPECT_TRUE(s.contacts().empty());
    }

    TEST(Liquid, ImpactStrengthAndDirection)
    {
        Simulation s;
        s.options.quality = Quality::High;
        s.beginFrame();
        auto e = shot(Shape::Burst);
        s.emit(e);
        EXPECT_GE(s.drops().size(), 20);
        EXPECT_LE(s.drops().size(), 40);
        EXPECT_GE(s.fine().size(), 50);
        EXPECT_GE(s.mist().size(), 8);
        ASSERT_EQ(s.crowns().size(), 1);
        EXPECT_NEAR(s.flying() / 250., .30, .04);
        balanced(s);
        for (const auto& d : s.drops())
        {
            EXPECT_GT(d.velocity.z(), 0);
            EXPECT_LE(d.size, e.material->maxRadius * meter / 1000.f + .001);
        }
        s.clear();
        e.velocity.set(10 * meter, 0, -6 * meter);
        s.emit(e);
        ASSERT_FALSE(s.drops().empty());
        EXPECT_GT(s.crowns()[0].drift.x(), 2 * meter);
        for (const auto& d : s.drops())
        {
            EXPECT_GT(d.velocity.x(), 0);
        }
        s.clear();
        e.velocity.set(0, 0, -.4f * meter);
        s.emit(e);
        EXPECT_TRUE(s.drops().empty());
        EXPECT_TRUE(s.fine().empty());
        EXPECT_TRUE(s.mist().empty());
        balanced(s);
        s.clear();
        e = shot(Shape::Burst);
        e.target = {};
        s.emit(e);
        EXPECT_TRUE(s.contacts().empty());
        EXPECT_TRUE(s.crowns().empty());
        EXPECT_FALSE(s.drops().empty());
        balanced(s);
    }

    TEST(Liquid, NoStationarySheetsOnMovingReceiversOrContinuousJets)
    {
        Simulation s;
        s.options.quality = Quality::High;
        for (auto type : { Surface::Actor, Surface::Ragdoll, Surface::Door, Surface::Prop })
        {
            s.clear();
            s.beginFrame();
            auto e = shot(Shape::Burst);
            e.target.surface = type;
            ASSERT_TRUE(s.emit(e));
            EXPECT_TRUE(s.crowns().empty());
            EXPECT_FALSE(s.drops().empty());
            EXPECT_FALSE(s.fine().empty());
            EXPECT_TRUE(s.patches().empty());
            balanced(s);
        }
        s.clear();
        auto e = shot(Shape::Stream);
        e.velocity.set(0, 0, -6 * meter);
        e.volume = 500;
        ASSERT_TRUE(s.start(e));
        unsigned sheets = 0;
        for (int i = 0; i < 80; ++i)
        {
            s.beginFrame();
            s.advance(Plane{}, 1.f / 60);
            sheets += s.crowns().size();
            balanced(s);
        }
        EXPECT_FALSE(s.patches().empty());
        EXPECT_EQ(sheets, 0);
    }

    TEST(Liquid, SteadyStreamPauseAndFrameRate)
    {
        for (int fps : { 30, 60, 120 })
        {
            Simulation s;
            s.options.quality = Quality::High;
            auto e = shot(Shape::Stream);
            e.volume = 500;
            const auto source = s.start(e);
            ASSERT_NE(source, 0);
            for (int i = 0; i < fps * 10; ++i)
            {
                s.beginFrame();
                s.advance(Plane{}, 1.f / fps);
                const auto t = s.time();
                const auto emitted = s.counters().emitted;
                s.advance(Plane{}, 0);
                EXPECT_EQ(s.time(), t);
                EXPECT_EQ(s.counters().emitted, emitted);
                balanced(s);
            }
            EXPECT_NEAR(s.counters().emitted, 5000., .002);
            EXPECT_NEAR(s.counters().rejected, 0, .001);
            EXPECT_FALSE(s.links().empty());
            const auto emitted = s.counters().emitted;
            s.stop(source);
            s.stop(source);
            EXPECT_TRUE(s.sources().empty());
            for (int i = 0; i < fps * 16; ++i)
            {
                s.beginFrame();
                s.advance(Plane{}, 1.f / fps);
            }
            EXPECT_TRUE(s.empty());
            EXPECT_EQ(s.counters().emitted, emitted);
            balanced(s);
        }
    }

    TEST(Liquid, StreamDiscontinuityAndTail)
    {
        Simulation s;
        s.options.quality = Quality::High;
        const auto e = shot(Shape::Stream);
        const auto id = s.start(e);
        ASSERT_NE(id, 0);
        const auto tick = [&] {
            s.beginFrame();
            s.advance(Plane{}, .05f);
            balanced(s);
        };
        tick();
        ASSERT_GE(s.drops().size(), 3);
        ASSERT_FALSE(s.links().empty());
        const auto checkSplit = [&](Id boundary) {
            bool after = false;
            for (const auto& link : s.links())
            {
                EXPECT_EQ(link.first > boundary, link.second > boundary);
                after |= link.first > boundary;
            }
            EXPECT_TRUE(after);
        };
        const auto forward = s.drops().back().id;
        ASSERT_TRUE(s.reposition(id, e.position, -e.velocity));
        tick();
        checkSplit(forward);
        EXPECT_LT(s.drops().back().velocity.x(), 0);

        const auto backward = s.drops().back().id;
        const auto emitted = s.counters().emitted;
        ASSERT_TRUE(s.reposition(id, e.position, -e.velocity, false));
        tick();
        EXPECT_EQ(s.counters().emitted, emitted);
        EXPECT_FALSE(s.sources().front().connected);
        ASSERT_TRUE(s.reposition(id, e.position, -e.velocity));
        tick();
        checkSplit(backward);

        const auto resumed = s.drops().back().id;
        const auto displaced = e.position + Vec(0, 3 * meter, 0);
        ASSERT_TRUE(s.reposition(id, displaced, -e.velocity));
        tick();
        checkSplit(resumed);
        for (const auto& d : s.drops())
            if (d.id > resumed)
            {
                EXPECT_NEAR(d.position.y(), displaced.y(), .02f * meter);
            }
        const auto tail = s.drops().back();
        s.stop(id);
        tick();
        ASSERT_NE(s.find(tail.id), nullptr);
        EXPECT_LT(s.find(tail.id)->position.x(), tail.position.x());
        EXPECT_LT(s.find(tail.id)->position.z(), tail.position.z());
        EXPECT_TRUE(s.sources().empty());
    }

    TEST(Liquid, LayerAndSeedIsolation)
    {
        Simulation a, b;
        a.options.quality = b.options.quality = Quality::High;
        auto e = shot(Shape::Stream);
        const Id plain = a.start(e);
        e.layer = Layer::Glow;
        b.start(e);
        for (int i = 0; i < 200; ++i)
        {
            for (auto* s : { &a, &b })
            {
                s->beginFrame();
                s->advance(Plane{}, .01f);
            }
            ASSERT_EQ(a.drops().size(), b.drops().size());
            ASSERT_EQ(a.contacts().size(), b.contacts().size());
            for (std::size_t k = 0; k < a.drops().size(); ++k)
            {
                EXPECT_EQ(a.drops()[k].position, b.drops()[k].position);
                EXPECT_EQ(a.drops()[k].layer, Layer::None);
                EXPECT_EQ(b.drops()[k].layer, Layer::Glow);
            }
            for (std::size_t k = 0; k < a.contacts().size(); ++k)
                EXPECT_EQ(a.contacts()[k].point, b.contacts()[k].point);
        }
        const Id illuminated = a.start(e);
        ASSERT_NE(plain, illuminated);
        a.beginFrame();
        a.advance(Plane{}, .04f);
        unsigned glowing = 0;
        for (const auto& d : a.drops())
        {
            ASSERT_TRUE(d.emission == illuminated || d.emission == plain);
            EXPECT_EQ(d.layer, d.emission == illuminated ? Layer::Glow : Layer::None);
            glowing += d.layer == Layer::Glow;
        }
        EXPECT_GT(glowing, 0);
        EXPECT_LT(glowing, a.drops().size());
    }

    TEST(Liquid, BoundedStormAndCleanup)
    {
        Simulation s;
        s.options.quality = Quality::High;
        s.beginFrame();
        auto request = shot(Shape::Burst);
        for (unsigned i = 0; i < Limits::bursts; ++i)
        {
            request.seed = mix(i);
            EXPECT_NE(s.emit(request), 0);
        }
        EXPECT_GT(s.counters().fineLimit, 0);
        EXPECT_GT(s.counters().mistLimit, 0);
        EXPECT_GT(s.counters().crownLimit, 0);
        EXPECT_GT(s.counters().dropLimit, 0);
        EXPECT_EQ(s.emit(request), 0);
        balanced(s);
        for (unsigned i = 0; i < Limits::primaryReserve; ++i)
            EXPECT_NE(s.emit(shot()), 0);
        EXPECT_EQ(s.emit(shot()), 0);
        s.advance(Plane{}, .2f);
        EXPECT_GT(s.counters().rayLimit, 0);
        EXPECT_GT(s.counters().sphereLimit, 0);
        EXPECT_EQ(s.counters().invalid, 0);
        balanced(s);
        s.clear();
        auto e = shot(Shape::Rain);
        e.rate = 1000;
        for (unsigned i = 0; i < Limits::sources; ++i)
            EXPECT_NE(s.start(e), 0);
        EXPECT_EQ(s.start(e), 0);
        s.beginFrame();
        s.advance(Plane{}, .2f);
        EXPECT_GT(s.counters().portionLimit, 0);
        EXPECT_GT(s.counters().sourceLimit, 0);
        EXPECT_GT(s.counters().rejected, 0);
        balanced(s);
        s.clear();
        EXPECT_TRUE(s.empty());
        EXPECT_TRUE(s.contacts().empty());
        EXPECT_TRUE(s.links().empty());
        EXPECT_EQ(s.counters().emitted, 0);
    }

    TEST(Liquid, PrescribedFormRoundsOutBeforeFollowingFlight)
    {
        auto m = std::make_shared<Material>();
        m->breakup = 0;
        m->drag = 0;
        for (const float ratio : { .4f, 1.f, 3.f, 4.f })
        {
            for (const int hz : { 30, 60, 120, 480 })
            {
                Simulation s;
                Emission e{ { 0, 0, 4 * meter }, { 0, 0, 0 }, 250, m };
                e.form = BlobForm{ { 2, 0, 0 }, ratio };
                ASSERT_NE(s.emit(e), 0);
                const auto& d = s.drops().front();
                EXPECT_NEAR(std::pow(d.stretch, 1.5f), ratio, 1e-5f);
                EXPECT_NEAR(d.axis.length(), 1.f, 1e-6f);
                EXPECT_EQ(d.size, radius(e.volume));
                EXPECT_EQ(d.volume, e.volume);
                EXPECT_EQ(s.counters().emitted, e.volume);
                const float original = d.stretch;
                s.advance(Plane{}, 0.f);
                EXPECT_EQ(d.stretch, original);
                for (int i = 1; i <= hz / 2; ++i)
                {
                    const auto previous = d;
                    s.beginFrame();
                    s.advance(Plane{}, 1.f / hz);
                    ASSERT_EQ(s.drops().size(), 1);
                    EXPECT_FLOAT_EQ(d.volume, e.volume);
                    EXPECT_NEAR(d.axis.length(), 1.f, 1.e-6f);
                    EXPECT_NEAR(
                        d.position.z(), e.position.z() - .5 * Constants::GravityUnits * i * i / (hz * hz), .001);
                    if (i == 1 && ratio != 1)
                    {
                        EXPECT_LT(std::abs(d.stretch - 1), std::abs(original - 1));
                        EXPECT_GT(d.axis.x(), .99f);
                    }
                    if (hz == 480 && previous.axis * d.axis < .9f)
                    {
                        EXPECT_NEAR(previous.stretch, 1.f, .075f);
                        EXPECT_NEAR(d.stretch, 1.f, .075f);
                    }
                }
                EXPECT_LT(d.axis.z(), -.99f);
                EXPECT_GT(d.stretch, 1.2f);
                EXPECT_LE(s.counters().spheres, 1);
            }
        }
    }

    TEST(Liquid, PrescribedFormIsStableAcrossFramesAndRejectsBadAxes)
    {
        auto m = std::make_shared<Material>();
        m->gravity = m->breakup = m->drag = 0;
        Emission e{ { 0, 0, 4 * meter }, { 0, 4 * meter, 0 }, 1000, m };
        Simulation s;
        const float nan = std::numeric_limits<float>::quiet_NaN();
        for (auto form : { BlobForm{ {}, 1 }, BlobForm{ { 0, 1, nan }, 1 }, BlobForm{ { 1, 0, 0 }, nan },
                 BlobForm{ { 1, 0, 0 }, 0 }, BlobForm{ { 1, 0, 0 }, 4.1f }, BlobForm{ { 1.e30f, 0, 0 }, 2 } })
        {
            e.form = form;
            EXPECT_EQ(s.emit(e), 0);
        }
        EXPECT_TRUE(s.empty());
        EXPECT_EQ(s.counters().emitted, 0);
        e.form = BlobForm{ { 1, 0, 1 }, 3.5f };
        const auto launch = [&](int steps) {
            s.clear();
            EXPECT_NE(s.emit(e), 0);
            for (int i = 0; i < steps; ++i)
            {
                s.beginFrame();
                s.advance(Plane{}, .2f / steps);
            }
            return s.drops().front();
        };
        const Drop single = launch(1);
        for (int steps : { 2, 6, 12, 24, 96 })
        {
            const Drop d = launch(steps);
            EXPECT_EQ(d.axis, single.axis);
            EXPECT_NEAR(d.stretch, single.stretch, 1e-5f);
            EXPECT_NEAR(d.stretchRate, single.stretchRate, .001f);
        }
        s.options.deformation = false;
        EXPECT_EQ(launch(2).stretch, 1);
        s.options.deformation = true;
        m->deformation = 0;
        EXPECT_EQ(launch(2).stretch, 1);
    }

    TEST(Liquid, TrackedFurnitureCarriesTheSplashAndFilmUntilItTeleports)
    {
        struct Shelf final : Plane
        {
            std::optional<SupportPose> pose;
            std::optional<SupportPose> supportPose(const Hit& h) const override
            {
                return h.receiver == 19 ? pose : std::nullopt;
            }
            Hit cast(const Vec& from, const Vec& to, float size, bool ignore) const override
            {
                Hit h = Plane::cast(from, to, size, ignore);
                if (h.surface != Surface::None)
                {
                    h.surface = Surface::Prop;
                    h.receiver = 19;
                }
                return h;
            }
        } shelf;
        Simulation s;
        const auto drop = [&] {
            s.clear();
            s.options.secondary = false;
            Emission e{ { 0, 0, radius(350) + .002f * meter }, { 0, 0, -2.4f * meter }, 350,
                std::make_shared<Material>() };
            s.beginFrame();
            ASSERT_TRUE(s.emit(e));
            s.advance(shelf, .005f);
            ASSERT_EQ(s.contacts().size(), 1);
            EXPECT_EQ(s.counters().spheres, 1);
            EXPECT_TRUE(s.drops().empty());
            balanced(s);
        };
        drop();
        // An untracked hit may flatten briefly but never anchor a sheet.
        ASSERT_EQ(s.crowns().size(), 1);
        EXPECT_TRUE(s.crowns().front().carrierVelocity);
        EXPECT_EQ(s.crowns().front().support, 0);
        EXPECT_TRUE(s.patches().empty());
        s.beginFrame();
        s.advance(shelf, .06f);
        EXPECT_TRUE(s.empty());
        shelf.pose.emplace();
        drop();
        ASSERT_EQ(s.patches().size(), 1);
        ASSERT_EQ(s.crowns().size(), 1);
        const auto birth = s.crowns().front().birth;
        const auto axis = s.crowns().front().axis;
        shelf.pose->position = Vec(.25f, -.3f, .05f);
        shelf.pose->rotation.makeRotate(.04, Vec(1, 0, 0));
        s.beginFrame();
        s.advance(shelf, .008f);
        ASSERT_EQ(s.crowns().size(), 1);
        ASSERT_EQ(s.patches().size(), 1);
        const auto& crown = s.crowns().front();
        EXPECT_EQ(crown.birth, birth);
        EXPECT_TRUE(crown.cap(s.time()));
        EXPECT_LT((crown.normal - s.patches().front().normal).length(), .0001f);
        EXPECT_LT((crown.point - s.patches().front().point).length(), .0001f);
        EXPECT_LT((crown.axis - shelf.pose->rotation * axis).length(), .0001f);
        shelf.pose->position.x() += meter;
        s.beginFrame();
        s.advance(shelf, .008f);
        EXPECT_TRUE(s.crowns().empty());
        EXPECT_TRUE(s.patches().empty());
        EXPECT_TRUE(s.empty());
        balanced(s);
    }

    TEST(Liquid, LandingKeepsTheIncidentMeshWhileItsBaseSpreads)
    {
        float waterDuration = 0;
        for (auto profileName : { "water", "viscous" })
        {
            auto m = std::make_shared<Material>(*profile(profileName));
            m->breakup = 0;
            Simulation s;
            Emission e{ { 0, 0, .35f * meter }, {}, 350, m, 407 };
            s.beginFrame();
            ASSERT_TRUE(s.emit(e));
            s.advance(Plane{}, .15f);
            s.beginFrame();
            s.advance(Plane{}, .1f);
            ASSERT_EQ(s.drops().size(), 1);
            const auto prior = s.drops().front();
            s.beginFrame();
            s.advance(Plane{}, .025f);
            ASSERT_EQ(s.contacts().size(), 1);
            ASSERT_EQ(s.crowns().size(), 1);
            const auto& c = s.crowns().front();
            EXPECT_EQ(c.birth, s.contacts().front().time);
            EXPECT_GE(c.collapse, .04f);
            EXPECT_GT(c.life, c.collapse);
            EXPECT_GT(c.collapse, waterDuration);
            waterDuration = c.collapse;
            const auto initial = c.cap(c.birth);
            ASSERT_TRUE(initial);
            EXPECT_EQ(initial->drop.axis, prior.axis);
            EXPECT_FLOAT_EQ(initial->drop.stretch, prior.stretch);
            EXPECT_FLOAT_EQ(initial->drop.size, prior.size);
            EXPECT_NEAR(initial->drop.age, c.birth, .00001);
            EXPECT_NEAR(initial->drop.position.z(), prior.size, .00001);
            EXPECT_EQ(initial->coverage, 1);
            EXPECT_EQ(initial->compression, 0);
            EXPECT_NEAR(initial->support.z(), 1, .00001);
            ASSERT_FALSE(s.patches().empty());
            const float width = prior.size / std::sqrt(prior.stretch);
            float top = 2 * float(initial->drop.position.z());
            float priorPress = 0;
            for (int i = 1; i < 10; ++i)
            {
                const auto cap = c.cap(c.birth + c.collapse * (i * .1f));
                ASSERT_TRUE(cap);
                const auto& d = cap->drop;
                // The incident mesh stays intact. The instance carries
                // the continuous stroke and surface for the vertex shader.
                const float press = cap->compression;
                EXPECT_GT(press, priorPress);
                EXPECT_LE(press, 1);
                EXPECT_FLOAT_EQ(d.stretch, prior.stretch);
                const float half = d.size * cap->support.z() * (1 - press);
                EXPECT_NEAR(d.position.z() - half, 0, .00001);
                EXPECT_LT(d.position.z() + half, top);
                const float middle = 1 + .32f * press * (2 - press);
                EXPECT_GT(middle * d.size / std::sqrt(d.stretch), width);
                EXPECT_NEAR(d.axis.length(), 1, 1e-5);
                EXPECT_GT(cap->coverage, 0);
                EXPECT_EQ(d.volume, 0);
                top = float(d.position.z()) + half;
                priorPress = press;
            }
            EXPECT_LT(top, .25f * prior.size);
            EXPECT_FALSE(c.cap(c.birth + c.collapse * 1.01f));
            balanced(s);
            s.beginFrame();
            s.advance(Plane{}, 0);
            EXPECT_EQ(s.crowns().size(), 1);
            s.advance(Plane{}, .2f);
            EXPECT_TRUE(s.crowns().empty());
            balanced(s);
            s.clear();
            ASSERT_TRUE(s.emit(shot(Shape::Burst)));
            ASSERT_FALSE(s.crowns().empty());
            EXPECT_FALSE(s.crowns().front().cap(0));
        }
    }

    TEST(Liquid, LowWaterDropSendsAThinSprayAboveTheSpreadingRim)
    {
        Simulation s;
        s.options.quality = Quality::High;
        s.beginFrame();
        auto m = std::make_shared<Material>();
        m->breakup = 0;
        ASSERT_TRUE(s.emit({ { 0, 0, .35f * meter }, {}, 350, m, 407 }));
        for (int i = 0; i < 40 && s.contacts().empty(); ++i)
        {
            s.beginFrame();
            s.advance(Plane{}, .01f);
        }
        ASSERT_EQ(s.contacts().size(), 1);
        ASSERT_EQ(s.crowns().size(), 1);
        EXPECT_GE(s.drops().size(), 5);
        EXPECT_LT(s.drops().size(), 15);
        EXPECT_GT(s.fine().size(), 12);
        // Finer breakup under a modest impact does not require more water.
        EXPECT_GT(s.counters().deposited, .94 * 350);
        unsigned raised = 0;
        for (const auto& d : s.drops())
        {
            if (d.velocity.z() * d.velocity.z() > 2 * Constants::GravityUnits * radius(350))
                ++raised;
            EXPECT_GT(d.velocity.z(), 0);
            EXPECT_LT(d.velocity.length(), s.contacts().front().velocity.length());
        }
        EXPECT_GE(raised, 2);
        balanced(s);
    }

    TEST(Liquid, FlightBreakupKeepsTheResolvedLifetimeAcrossRatesAndFrameSteps)
    {
        for (int hz : { 15, 30, 60, 120 })
            for (float dry : { .6f, 55.f })
            {
                Simulation s;
                s.options.secondary = false;
                s.options.quality = Quality::High;
                auto e = shot();
                e.dryTime = dry * 2;
                e.evaporationRate = 2;
                const auto id = s.emit(e);
                ASSERT_NE(id, 0);
                for (int step = 0; step < hz / 3; ++step)
                {
                    s.beginFrame();
                    s.advance(Plane{}, 1.f / hz);
                    balanced(s);
                    for (const auto& d : s.drops())
                    {
                        ASSERT_EQ(d.emission, id);
                        ASSERT_FLOAT_EQ(d.effectiveDryTime(), dry);
                    }
                }
                ASSERT_GT(s.counters().splits, 0u);
                for (int step = 0; step < 2 * hz; ++step)
                {
                    s.beginFrame();
                    s.advance(Plane{}, 1.f / hz);
                    balanced(s);
                }
                if (dry < 1)
                {
                    EXPECT_TRUE(s.empty());
                    EXPECT_NEAR(s.counters().dried, e.volume, .001);
                }
                else
                {
                    EXPECT_NEAR(s.inventory().surface(), e.volume, .001);
                    for (const auto& p : s.patches())
                        EXPECT_NEAR(p.effectiveDryTime(), dry, .0001f);
                    for (const auto& m : s.marks())
                        EXPECT_NEAR(m.effectiveDryTime(), dry, .0001f);
                }
            }
    }
}
