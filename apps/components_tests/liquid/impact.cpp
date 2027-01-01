#include <gtest/gtest.h>

#include <cmath>

#include <components/liquid/simulation.hpp>
#include <components/liquid/splash.hpp>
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

    TEST(LiquidImpact, FreeSurfaceMeetsTheLowerTipBeforeTheCentreOrShallowBed)
    {
        const Vec a{ 0, 0, 10 }, b{ 8, 0, 2 };
        SweepHit first;
        intersectWater(first, a, b, 3, {}, 1, -1);
        ASSERT_EQ(first.surface, Surface::Water);
        EXPECT_FLOAT_EQ(first.fraction, .75f);
        EXPECT_EQ(first.point, Vec(6, 0, 1));

        // A tilted ellipsoid touches to one side of the centre line.
        // Its support is A² n / |A n|, where A scales the unit sphere.
        const Spheroid tilted{ { .6f, 0, .8f }, 2.f, std::sqrt(.5f) };
        const float reach = 2 * std::sqrt(2.74f);
        SweepHit bed{ { Surface::Terrain, { 6, 0, .75f }, { 0, 0, 1 } } };
        intersectWater(bed, a, b, 2, tilted, 1, .85f);
        ASSERT_EQ(bed.surface, Surface::Water);
        EXPECT_NEAR(bed.fraction, (9 - reach) / 8, 1e-6);
        EXPECT_NEAR(bed.point.x(), 9 - reach - 6.72f / reach, 1e-5);
        EXPECT_FLOAT_EQ(bed.point.z(), 1);

        SweepHit pier{ { Surface::Static, { 3, 0, 5 }, { 0, 0, 1 } } };
        intersectWater(pier, a, { 8, 0, -2 }, 2, tilted, 1, .25f);
        EXPECT_EQ(pier.surface, Surface::Static);
        SweepHit ray;
        intersectWater(ray, { 0, 0, 4 }, { 4, 0, -4 }, 0, {}, -1, -1);
        EXPECT_FLOAT_EQ(ray.fraction, .625f);
        EXPECT_EQ(ray.point, Vec(2.5f, 0, -1));
        SweepHit submerged;
        intersectWater(submerged, { 0, 0, -5 }, b, 1, {}, 0, -1);
        EXPECT_EQ(submerged.surface, Surface::Water);
        EXPECT_FLOAT_EQ(submerged.point.z(), -5);
        EXPECT_FLOAT_EQ(submerged.fraction, 0);
    }

    TEST(LiquidImpact, OpenWaterThrowsAShortCrownAndSprayWithoutAnyDeposits)
    {
        for (const int hz : { 15, 60, 120 })
        {
            SCOPED_TRACE(hz);
            Simulation sim;
            sim.options.quality = Quality::High;
            Shelf sea;
            sea.type = Surface::Water;
            sea.gap = 20 * meter;
            auto e = fall(-10 * meter);
            auto m = std::make_shared<Material>();
            m->breakup = 0;
            e.material = m;
            e.velocity.z() = -8 * meter;
            e.dryTime = 27;
            ASSERT_TRUE(sim.emit(e));
            sim.beginFrame();
            sim.advance(sea, .05f);
            ASSERT_EQ(sim.contacts().size(), 1);
            ASSERT_EQ(sim.contacts().front().surface, Surface::Water);
            EXPECT_TRUE(sim.contacts().front().waterEntry);
            ASSERT_EQ(sim.crowns().size(), 1);
            EXPECT_TRUE(sim.crowns().front().water);
            EXPECT_FALSE(sim.fine().empty());
            EXPECT_FALSE(sim.mist().empty());
            EXPECT_GT(sim.flying(), 0);
            EXPECT_LT(sim.flying(), e.volume * .5f);
            for (const Drop& child : sim.drops())
            {
                EXPECT_GT(child.velocity.z(), 0);
                EXPECT_EQ(child.generation, 1);
                EXPECT_EQ(child.effectiveDryTime(), 27);
            }
            for (int i = 0; i < 3 * hz; ++i)
            {
                sim.beginFrame();
                sim.advance(sea, 1.f / hz);
                const auto inventory = sim.inventory();
                EXPECT_DOUBLE_EQ(inventory.surface(), 0);
                EXPECT_NEAR(inventory.total() + sim.counters().dispersed, e.volume, .001);
                for (const auto& hit : sim.contacts())
                {
                    EXPECT_EQ(hit.surface, Surface::Water);
                    EXPECT_EQ(hit.generation, 1);
                }
                if (sim.time() > .35)
                {
                    EXPECT_TRUE(sim.crowns().empty());
                }
            }
            EXPECT_TRUE(sim.empty());
            EXPECT_EQ(sim.counters().deposited, 0);
            EXPECT_EQ(sim.counters().lost(Loss::Budget), 0);
            EXPECT_EQ(sim.counters().lost(Loss::Removed), 0);
            EXPECT_NEAR(sim.counters().lost(Loss::Immersed) + sim.counters().lost(Loss::Mist), e.volume, .001);
        }
    }

    TEST(LiquidImpact, ImmersionIsSilentUnderwaterAndDoesNotRequireVisualEffects)
    {
        struct Sea final : Scene
        {
            bool active(const Vec&) const override { return true; }
            Hit cast(const Vec& from, const Vec& to, float size, bool) const override
            {
                if (from.z() < 0)
                    return { Surface::Water, from, { 0, 0, 1 } };
                if (to.z() <= size)
                    return { Surface::Water, {}, { 0, 0, 1 } };
                return {};
            }
        } sea;
        for (bool submerged : { false, true })
        {
            Simulation sim;
            sim.options.surface = sim.options.secondary = submerged;
            auto e = fall();
            if (submerged)
                e.position.z() = -meter;
            ASSERT_TRUE(sim.emit(e));
            sim.beginFrame();
            sim.advance(sea, .15f);
            ASSERT_EQ(sim.contacts().size(), 1);
            EXPECT_EQ(sim.contacts().front().waterEntry, !submerged);
            EXPECT_DOUBLE_EQ(sim.counters().lost(Loss::Immersed), e.volume);
            EXPECT_TRUE(sim.empty());
            EXPECT_DOUBLE_EQ(sim.inventory().total(), 0);
        }
    }

    TEST(LiquidImpact, DeepSpillsLeaveANarrowLidWithoutCreatingWater)
    {
        struct Lid final : Scene
        {
            Surface type = Surface::Prop;
            bool adjoining = false;
            bool active(const Vec&) const override { return true; }
            std::optional<SupportPose> supportPose(const Hit&) const override { return SupportPose{}; }
            Hit cast(const Vec& a, const Vec& b, float r, bool) const override
            {
                if (b.z() >= a.z())
                    return {};
                const Vec up(0, 0, 1);
                const auto point = [&](float z) {
                    const float t = (a.z() - r - z) / (a.z() - b.z());
                    return a + (b - a) * t - up * r;
                };
                if (a.z() >= r && b.z() <= r)
                {
                    const auto p = point(0);
                    if (std::max(std::abs(p.x()), std::abs(p.y())) <= .45f * meter)
                        return { type, p, up, 1 };
                    if (adjoining)
                        return { Surface::Static, p, up, 2 };
                }
                if (a.z() >= r - meter && b.z() <= r - meter)
                    return { Surface::Terrain, point(-meter), up };
                return {};
            }
        } scene;
        auto material = std::make_shared<Material>();
        material->breakup = 0;
        for (auto type : { Surface::Static, Surface::Prop })
            for (float ml : { 50'000.f, 200'000.f, 1'000'000.f })
                for (int hz : { 15, 60 })
                    for (int mode : { 0, 1, 2 })
                    {
                        SCOPED_TRACE(int(type));
                        SCOPED_TRACE(ml);
                        SCOPED_TRACE(hz);
                        SCOPED_TRACE(mode);
                        scene.type = type;
                        scene.adjoining = mode == 2;
                        Simulation s;
                        s.options.quality = Quality::High;
                        Emission e{ { 0, 0, 2 * meter }, {}, ml, material, 407 };
                        if (mode == 1)
                        {
                            // A fast, grazing throw starts just above the top.
                            e.position = { -.15f * meter, 0, radius(ml) + .01f * meter };
                            e.velocity = { 10 * meter, 0, -.75f * meter };
                        }
                        e.dryTime = 27;
                        ASSERT_NE(s.emit(e), 0);
                        bool overflow = false;
                        for (int frame = 0; frame < 3 * hz; ++frame)
                        {
                            s.beginFrame();
                            s.advance(scene, 1.f / hz);
                            const auto& c = s.counters();
                            ASSERT_LE(c.support, Limits::supportRays);
                            ASSERT_LE(c.rays, Limits::rays);
                            ASSERT_NEAR(s.inventory().total() + c.dried + c.dispersed, ml, .005);
                            for (const auto& sheet : s.crowns())
                            {
                                if (!sheet.overflow)
                                    continue;
                                overflow = true;
                                EXPECT_GT(sheet.rimSpray, 0);
                                EXPECT_GT(sheet.lobeCount, 0u);
                                EXPECT_LE(sheet.lobeCount, Limits::lobes);
                            }
                            for (const auto& d : s.drops())
                                EXPECT_FLOAT_EQ(d.effectiveDryTime(), 27);
                        }
                        EXPECT_EQ(overflow, !scene.adjoining);
                        double below = 0;
                        for (const auto& p : s.patches())
                            if (p.surface == Surface::Terrain)
                                below += p.volume;
                        if (scene.adjoining)
                            EXPECT_EQ(below, 0);
                        else
                            EXPECT_GT(below, .6 * ml);
                        EXPECT_GT(s.inventory().surface(), .95 * ml);
                    }
    }

    TEST(LiquidImpact, BulkSpillCarriesWaterDownhillWithoutDuplicatingTheDeposit)
    {
        struct Ground final : Scene
        {
            Vec n;
            bool active(const Vec&) const override { return true; }
            Hit cast(const Vec& a, const Vec& b, float r, bool) const override
            {
                const float start = a * n - r, end = b * n - r;
                if (end > 0 || start <= end)
                    return {};
                Vec centre = a + (b - a) * std::clamp(start / (start - end), 0.f, 1.f);
                return { Surface::Terrain, centre - n * (centre * n), n };
            }
        } ground;
        auto material = std::make_shared<Material>();
        material->breakup = 0;
        for (int hz : { 15, 30, 60, 120 })
            for (float volume : { 50000.f, 100000.f, 200000.f, 1000000.f })
                for (float rise : { 0.f, .63f })
                    for (bool secondary : { false, true })
                    {
                        SCOPED_TRACE(hz);
                        SCOPED_TRACE(rise);
                        SCOPED_TRACE(volume);
                        SCOPED_TRACE(secondary);
                        ground.n = { 0, rise, std::sqrt(1 - rise * rise) };
                        Simulation s;
                        s.options.secondary = secondary;
                        s.options.quality = Quality::High;
                        Emission e{ { 0, 0, 2 * meter }, {}, volume, material, 407 };
                        e.dryTime = 27;
                        ASSERT_TRUE(s.emit(e));
                        float downstream = 0, farthest = 0;
                        Vec origin;
                        unsigned impacts = 0;
                        for (int i = 0; i < 4 * hz; ++i)
                        {
                            s.beginFrame();
                            s.advance(ground, 1.f / hz);
                            for (const auto& c : s.contacts())
                            {
                                EXPECT_EQ(c.surface, Surface::Terrain);
                                if (impacts++ == 0)
                                {
                                    EXPECT_EQ(c.volume, e.volume);
                                    // A large sphere touches a slope uphill of
                                    // its vertical axis. Start at the actual hit.
                                    origin = c.point;
                                }
                                const Vec travel = c.point - origin;
                                if (travel.y() > .6f * meter && travel.z() < -.3f * meter)
                                    downstream += c.volume;
                                farthest = std::max(farthest, travel.length());
                            }
                            for (const auto& d : s.drops())
                            {
                                EXPECT_EQ(d.effectiveDryTime(), 27);
                                EXPECT_EQ(d.material, material);
                            }
                            EXPECT_LE(s.drops().size(), Limits::children);
                            const auto& counts = s.counters();
                            EXPECT_LE(counts.spheres, Limits::spheres);
                            EXPECT_LE(counts.rays, Limits::rays);
                            EXPECT_NEAR(s.inventory().total() + counts.dispersed, e.volume, .001);
                        }
                        ASSERT_FALSE(s.patches().empty());
                        EXPECT_GT(s.patches().front().size / meter, .5f);
                        EXPECT_GT(s.inventory().surface(), .96f * volume);
                        EXPECT_DOUBLE_EQ(s.counters().lost(Loss::Budget), 0);
                        EXPECT_DOUBLE_EQ(s.flying(), 0);
                        if (rise == 0)
                        {
                            // Reuniting the moving parts with the footprint
                            // must also restore its nominal area. A larger
                            // spill cannot hide mass in the first small disk.
                            const auto& pool = s.patches().front();
                            const double depth = pool.volume * 1e-6 * meter * meter / (osg::PI * pool.size * pool.size);
                            EXPECT_LE(depth, .018);
                        }
                        if (secondary && rise > 0)
                        {
                            EXPECT_GT(downstream, .10f * volume);
                            EXPECT_GT(farthest, meter);
                            // Count real surface owners after settling.
                            // A returning portion must not merge uphill
                            // simply because the footprint is very large.
                            double below = 0;
                            for (const auto& p : s.patches())
                                if (p.point.z() < origin.z() - .3f * meter)
                                    below += p.volume;
                            EXPECT_GT(below, .10 * volume);
                        }
                        if (!secondary)
                        {
                            EXPECT_EQ(impacts, 1);
                            EXPECT_GT(s.patches().front().size / meter, .92f);
                        }
                    }
    }

    TEST(LiquidImpact, ThickLandingStartsAtTheSweptCentreAndKeepsItsIncidentSpeed)
    {
        struct Floor final : Scene
        {
            bool active(const Vec&) const override { return true; }
            Hit cast(const Vec& a, const Vec& b, float r, bool) const override
            {
                if (b.z() <= r && a.z() > b.z())
                    return { Surface::Terrain, { b.x(), b.y(), 0 }, { 0, 0, 1 } };
                return {};
            }
            SweepHit sweep(const Vec& a, const Vec& b, float r, bool, const Sweep& interval) const override
            {
                SweepHit hit;
                intersectWater(hit, a, b, r, interval.shape, 0, -1);
                if (hit.surface == Surface::Water)
                    hit.surface = Surface::Terrain;
                return hit;
            }
        } floor;
        auto m = std::make_shared<Material>();
        m->breakup = 0;
        for (const int hz : { 30, 60, 120 })
            for (float ml : { 50000.f, 100000.f, 200000.f, 1000000.f })
            {
                SCOPED_TRACE(hz);
                SCOPED_TRACE(ml);
                Simulation s;
                ASSERT_TRUE(s.emit({ { 0, 0, 2 * meter }, {}, ml, m, 407 }));
                for (int i = 0; i < hz && !s.drops().empty(); ++i)
                {
                    s.beginFrame();
                    const auto prior = s.drops().front();
                    const double time = s.time();
                    s.advance(floor, 1.f / hz);
                    if (s.contacts().empty())
                        continue;
                    ASSERT_EQ(s.crowns().size(), 1);
                    const auto& c = s.crowns().front();
                    const auto& hit = s.contacts().front();
                    const float speed = -hit.velocity.z();
                    const float expected = prior.position.z() + (hit.time - time) * (prior.velocity.z() - speed) * .5;
                    const auto first = c.cap(c.birth);
                    const auto next = c.cap(c.birth + .01);
                    ASSERT_TRUE(first && next);
                    EXPECT_NEAR(first->drop.position.z(), expected, .003f * meter);
                    EXPECT_NEAR(2 * (first->drop.position.z() - next->drop.position.z()), speed * .01f, .005f * meter);
                    EXPECT_GE(c.collapse, 1.25f * expected / speed);
                    EXPECT_GT(next->coverage, .98f);
                    break;
                }
                EXPECT_FALSE(s.crowns().empty());
            }
    }

    TEST(LiquidImpact, DeepSplashThrowsSprayClearOfTheIncomingBody)
    {
        Shelf floor;
        auto m = std::make_shared<Material>();
        m->breakup = 0;
        Simulation s;
        s.options.quality = Quality::High;
        const auto id = s.emit({ { -10 * meter, 0, 2 * meter }, {}, 1000000, m, 407 });
        ASSERT_TRUE(id);
        for (int i = 0; i < 120 && s.contacts().empty(); ++i)
        {
            s.beginFrame();
            s.advance(floor, 1.f / 120);
        }
        ASSERT_FALSE(s.crowns().empty());
        const auto& c = s.crowns()[0];
        unsigned visible = 0;
        for (const auto& fine : s.fine())
        {
            const auto time = c.birth + .18;
            if (fine.birth <= time && time < fine.birth + fine.life)
            {
                const Vec delta = fine.position(time) - c.point;
                visible += delta.z() > 0 && std::hypot(delta.x(), delta.y()) > c.size;
            }
        }
        EXPECT_GE(visible, 8u);
        EXPECT_LE(s.drops().size(), Limits::children);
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
            Vec separation;

            Hit cast(const Vec& from, const Vec& to, float size, bool ignore) const override
            {
                Hit h = Shelf::cast(from, to, size, ignore);
                if (size > 0 && h.receiver == 1)
                {
                    h.point.x() = 0;
                    h.normal = separation;
                }
                return h;
            }
        } scene;
        // The swept shape can return an edge normal pointing along, just
        // inside, or just outside the supporting plane. Point probes still
        // return its actual normal. The volume cut depends on the latter.
        const auto check = [&](const Vec& normal, float x, float volume) {
            SCOPED_TRACE(x);
            scene.separation = normal;
            Simulation sim;
            sim.options.secondary = false;
            sim.emit(fall(x * radius(volume), volume));
            sim.beginFrame();
            sim.advance(scene, .14f);
            const float caught = volume * (.5f - .75f * x + .25f * x * x * x);
            EXPECT_NEAR(sim.flying(), volume - caught, .01f * volume);
            EXPECT_NEAR(sim.counters().deposited, caught, .01f * volume);
        };
        check({ -.0015f, -.0274f, .99962f }, 0, 1000);
        check({ -.02448961f, -.02737882f, .99932516f }, 0, 1400);
        check({ .06329f, -.0274f, .99762f }, .05f, 1400);
    }

    TEST(LiquidImpact, ClearanceAccountsForTheProjectionOntoARisingShelf)
    {
        struct Ramp final : Shelf
        {
            Hit cast(const Vec& from, const Vec& to, float size, bool ignore) const override
            {
                const osg::Quat tilt(-.06, Vec(0, 1, 0));
                Hit h = Shelf::cast(tilt.inverse() * from, tilt.inverse() * to, size, ignore);
                h.point = tilt * h.point;
                h.normal = tilt * h.normal;
                return h;
            }
        };
        Simulation sim;
        sim.options.deformation = sim.options.secondary = false;
        sim.emit(fall(0, 1400));
        sim.beginFrame();
        sim.advance(Ramp{}, .14f);
        EXPECT_NEAR(sim.flying(), 700, 14);
        EXPECT_NEAR(sim.counters().deposited, 700, 14);
    }

    TEST(LiquidImpact, TheFreeLobeStretchesAlongFlightWhileSeparatingFromTheShelf)
    {
        for (int fps : { 30, 60, 120, 480 })
        {
            SCOPED_TRACE(fps);
            Simulation sim;
            sim.options.secondary = false;
            sim.emit(fall());
            double contact = 0;
            float peak = 0;
            for (int i = 0; i < fps / 3; ++i)
            {
                sim.beginFrame();
                sim.advance(Shelf{}, 1.f / fps);
                if (!sim.contacts().empty())
                    contact = sim.contacts()[0].time;
                if (!contact)
                    continue;
                ASSERT_EQ(sim.drops().size(), 1);
                const auto& d = sim.drops()[0];
                const double time = sim.time() - contact;
                EXPECT_LT(d.axis.z(), -.96f);
                if (time > .02 && time < .074)
                {
                    EXPECT_GT(d.stretch, 1.53f);
                }
                if (time > .15)
                {
                    EXPECT_LT(d.stretch, 1.4f);
                }
                peak = std::max(peak, d.stretch);
            }
            EXPECT_GT(peak, 1.65f);
            EXPECT_LT(peak, 2.45f);
        }
    }

    TEST(LiquidImpact, FirstContactSharesOneSilhouetteBeforeThePartsDiverge)
    {
        Simulation sim;
        sim.options.secondary = false;
        const auto e = fall();
        sim.emit(e);
        const auto source = sim.drops().front();
        const float time = (e.position.z() - source.size) / -e.velocity.z();
        sim.beginFrame();
        sim.advance(Shelf{}, time + .00001f);
        ASSERT_EQ(sim.crowns().size(), 1);
        ASSERT_EQ(sim.drops().size(), 1);
        const auto& c = sim.crowns().front();
        const auto& d = sim.drops().front();
        const auto before = d.position;
        ASSERT_TRUE(c.separation);
        const auto at = c.departing(d, c.birth);
        ASSERT_TRUE(at);
        EXPECT_NEAR(at->position.x(), 0, .005);
        EXPECT_NEAR(at->position.z(), source.size, .005);
        EXPECT_FLOAT_EQ(at->size, source.size);
        EXPECT_NEAR(at->stretch, source.stretch, .001f);
        ASSERT_TRUE(c.cap(c.birth));
        EXPECT_FLOAT_EQ(c.cap(c.birth)->coverage, 0.f);
        EXPECT_GT(c.cap(c.birth + .4 * c.collapse)->coverage, .98f);
        const auto later = c.departing(d, c.birth + .5 * c.life);
        ASSERT_TRUE(later);
        EXPECT_EQ(later->position, before);
        EXPECT_FLOAT_EQ(later->size, d.size);
        EXPECT_FALSE(c.departing(d, c.birth + 2 * c.life));
        EXPECT_EQ(d.position, before);
        EXPECT_FLOAT_EQ(d.size, radius(d.volume));
        EXPECT_NEAR(sim.flying() + sim.counters().deposited, 1000, .001);
    }

    TEST(LiquidImpact, PartialContactIsIndependentOfSecondarySprayAndPresentation)
    {
        for (auto quality : { Quality::Low, Quality::High })
            for (bool secondary : { false, true })
                for (bool render : { false, true })
                {
                    Simulation s;
                    s.options.quality = quality;
                    s.options.secondary = secondary;
                    s.options.render = s.options.surface = s.options.decals = render;
                    const auto e = fall(-.5f * radius(1000));
                    s.emit(e);
                    s.beginFrame();
                    s.advance(Shelf{}, .14f);
                    ASSERT_EQ(s.contacts().size(), 1);
                    const auto& c = s.contacts()[0];
                    EXPECT_NEAR(c.volume + c.passing, 1000, .001);
                    EXPECT_NEAR(c.passing, 125, 18);
                    ASSERT_FALSE(s.drops().empty());
                    EXPECT_FLOAT_EQ(s.drops()[0].volume, c.passing);
                    EXPECT_EQ(s.counters().cuts, 1);
                    EXPECT_NEAR(s.counters().deposited + s.counters().dispersed + s.flying(), 1000, .005);
                }
    }

    TEST(LiquidImpact, CrossingAnEdgeDoesNotSkipASecondHitInTheSameFrame)
    {
        Shelf scene;
        scene.floor = -.15f * meter;
        Simulation s;
        auto e = fall();
        e.position.z() = .1f * meter;
        e.velocity.z() = -6 * meter;
        e.velocity.x() = 2 * meter;
        e.position.x() = -.1f * meter / 3;
        s.options.secondary = s.options.deformation = false;
        s.emit(e);
        s.beginFrame();
        s.advance(scene, .06f);
        ASSERT_EQ(s.contacts().size(), 2);
        const Contact& upper = s.contacts().front();
        const Contact& lower = s.contacts().back();
        EXPECT_NEAR(upper.volume, 500, 12);
        EXPECT_FLOAT_EQ(upper.passing, lower.volume);
        EXPECT_EQ(lower.velocity, e.velocity);
        EXPECT_GT(lower.time, upper.time);
        EXPECT_LT(lower.time, s.time());
        EXPECT_FLOAT_EQ(lower.passing, 0);
        EXPECT_EQ(s.flying(), 0);
        EXPECT_NEAR(s.counters().deposited, 1000, .005);
    }

    TEST(LiquidImpact, APartialStrikeUsesTheActualWidthAtContact)
    {
        for (bool transverse : { false, true })
        {
            Simulation s;
            auto e = fall(-.5f * radius(1000));
            e.position.z() = radius(1000) + .002f * meter;
            e.form = BlobForm{ transverse ? Vec(1, 0, 0) : Vec(0, 1, 0), 3 };
            s.options.secondary = false;
            s.emit(e);
            s.beginFrame();
            s.advance(Shelf{}, .01f);
            ASSERT_EQ(s.contacts().size(), 1);
            EXPECT_NEAR(s.contacts().front().volume, transverse ? 677.f : 947.f, 14);
        }
    }

    TEST(LiquidImpact, ClearanceAndQueryLimitsFailClosedWithoutLosingVolume)
    {
        for (int reason = 0; reason < 3; ++reason)
        {
            struct Obstacle final : Shelf
            {
                Hit cast(const Vec& from, const Vec& to, float size, bool ignore) const override
                {
                    if (size > 0 && to.x() > from.x())
                        return { Surface::Prop, (from + to) * .5f, { -1, 0, 0 }, 4 };
                    return Shelf::cast(from, to, size, ignore);
                }
            };
            Simulation s;
            s.options.secondary = false;
            s.beginFrame();
            if (reason == 0)
                for (unsigned j = 0; j < Limits::rays; ++j)
                    s.cast(Shelf{}, { 0, 0, 1 }, { 0, 0, 2 }, 0, true);
            if (reason == 1)
                for (unsigned j = 0; j < Limits::spheres - 1; ++j)
                    s.cast(Shelf{}, { 0, 0, 1 }, { 0, 0, 2 }, 1, true);
            s.emit(fall());
            const Shelf plain;
            const Obstacle blocker;
            s.advance(reason == 2 ? static_cast<const Shelf&>(blocker) : plain, .14f);
            EXPECT_EQ(s.counters().deposited, 1000);
            EXPECT_EQ(s.counters().cuts, 0);
            EXPECT_LE(s.counters().support, Limits::supportRays);
            EXPECT_LE(s.counters().spheres, Limits::spheres);
            EXPECT_LE(s.counters().rays, Limits::rays);
        }
    }
    TEST(LiquidImpact, BoundedProbeWorkWhenManyLargeDropsStraddleTheSameLip)
    {
        Simulation s;
        s.options.secondary = false;
        s.beginFrame();
        for (unsigned i = 0; i < 32; ++i)
        {
            auto e = fall();
            e.position.y() = i * .12f * meter;
            ASSERT_TRUE(s.emit(e));
        }
        s.advance(Shelf{}, .14f);
        EXPECT_GT(s.counters().cuts, 0);
        EXPECT_GT(s.counters().supportLimit, 0);
        EXPECT_EQ(s.contacts().size(), 32);
        EXPECT_LE(s.counters().support, Limits::supportRays);
        EXPECT_LE(s.counters().spheres, Limits::spheres);
        EXPECT_EQ(s.counters().dispersed, 0);
        EXPECT_NEAR(s.counters().deposited + s.flying(), 32000, .01);
    }

    TEST(LiquidImpact, AGapNarrowerThanTheRemainderCannotBounceItBetweenBothLips)
    {
        Shelf scene;
        scene.gap = 1.6f * radius(1000);
        Simulation s;
        s.options.secondary = s.options.deformation = false;
        s.emit(fall(.35f * radius(1000)));
        s.beginFrame();
        s.advance(scene, .2f);
        EXPECT_EQ(s.counters().cuts, 0);
        EXPECT_EQ(s.contacts().size(), 1);
        EXPECT_EQ(s.counters().deposited, 1000);
    }
}
