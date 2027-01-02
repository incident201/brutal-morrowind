#include <components/liquid/projection.hpp>
#include <components/misc/constants.hpp>
#include <components/sceneutil/decalprojector.hpp>
#include <components/terrain/landgrid.hpp>
#include <gtest/gtest.h>

namespace
{
    using namespace Liquid;
    constexpr float meter = Constants::UnitsPerMeter;

    struct Receiver : Scene, Collector
    {
        unsigned calls = 0;
        bool active(const Vec&) const override { return true; }
        Hit cast(const Vec& from, const Vec& to, float, bool) const override
        {
            if (from.z() > 0 && to.z() < 0)
                return { Surface::Static, { from.x(), from.y(), 0 }, { 0, 0, 1 }, 1 };
            return {};
        }
        void collect(Area& area) override
        {
            ++calls;
            // A table ending just beyond contact, a gap to another table,
            // and a second plane just behind the top.
            for (float z : { 0.f, -.5f })
                for (float offset : { -2.f * meter, .1f * meter })
                {
                    Vec a = area.hit.point + Vec(offset, -meter, z);
                    const Vec b = a + Vec(2.04f * meter, 0, 0);
                    const Vec c = b + Vec(0, 2 * meter, 0);
                    const Vec d = a + Vec(0, 2 * meter, 0);
                    area.add({ a, b, c });
                    area.add({ a, c, d });
                }
        }
        Emission burst(float x = 0)
        {
            Emission e;
            e.material = std::make_shared<Material>();
            e.shape = Shape::Burst;
            e.target = { Surface::Static, { x, 0, 0 }, { 0, 0, 1 }, 1 };
            return e;
        }
    };

    TEST(LiquidDecals, ClippedAnchorsSurviveReusingTheProjectionArena)
    {
        using Projector = SceneUtil::DecalProjector;
        const std::vector<osg::Vec3d> positions{ { -6, -6, 0 }, { 6, -6, 0 }, { 6, 6, 0 }, { -6, 6, 0 } };
        const std::vector<Projector::Triangle> triangles{ { 0, 1, 2 }, { 0, 2, 3 } };
        const std::array<osg::Plane, 2> planes{ { { 1, 0, 0, 1 }, { 0, -1, 0, 2 } } };
        const auto project = [&](std::pmr::memory_resource* scratch) {
            return Projector::project(
                positions, triangles, { 0, 0, 0 }, { 0, 0, 1 }, { 1, .2, 0 }, 7, 9, 1, 1, false, planes, scratch);
        };
        const auto reference = project(nullptr);
        ASSERT_GT(reference.vertices.size(), 6u);
        std::array<std::byte, Limits::projectionScratchBytes> storage;
        std::pmr::monotonic_buffer_resource arena(storage.data(), storage.size(), std::pmr::null_memory_resource());
        const auto result = project(&arena);
        arena.release();
        storage.fill(std::byte{ 0xee });
        ASSERT_EQ(result.vertices.size(), reference.vertices.size());
        for (std::size_t i = 0; i < reference.vertices.size(); ++i)
        {
            const auto& a = result.vertices[i];
            const auto& b = reference.vertices[i];
            EXPECT_EQ(a.indices, b.indices);
            EXPECT_EQ(a.weights, b.weights);
            EXPECT_EQ(a.uv, b.uv);
        }
    }

    TEST(LiquidDecals, OverlapFollowsGrowthAndRetirement)
    {
        struct Plane final : Receiver
        {
            void collect(Area& area) override
            {
                const Vec x(3 * meter, 0, 0), y(0, 3 * meter, 0);
                area.add({ -x - y, x - y, x + y });
                area.add({ -x - y, x + y, -x + y });
            }
        } floor;
        Simulation s;
        Projection p;
        s.options.secondary = false;
        const auto step = [&]() {
            s.advance(floor, .02f);
            p.update(s, floor);
            s.beginFrame();
        };
        auto left = floor.burst();
        // The irregular borders overlap but the cores must remain
        // separate so retirement exercises both neighbour indices.
        auto right = floor.burst(.39f * meter);
        auto other = left;
        other.layer = Layer::Glow;
        s.emit(other);
        s.emit(left);
        s.emit(right);
        step();
        ASSERT_EQ(p.decals().size(), 3);
        const auto linked = [&](unsigned a, unsigned b) {
            return std::ranges::any_of(p.decals()[a].covers, [=](auto c) { return c.index == b; });
        };
        EXPECT_FALSE(linked(0, 1));
        EXPECT_FALSE(linked(1, 0));
        EXPECT_TRUE(linked(1, 2));
        EXPECT_TRUE(linked(2, 1));
        s.unload(.38f * meter, -1, .40f * meter, 1);
        p.invalidate(s);
        ASSERT_EQ(p.decals().size(), 2);
        EXPECT_FALSE(linked(1, 2));
        auto bead = floor.burst(.34f * meter);
        bead.volume = 1;
        s.emit(bead);
        step();
        ASSERT_EQ(p.decals().size(), 3);
        EXPECT_FALSE(linked(2, 1));
        const auto beforeGrowth = p.revision();
        left.volume = 1300.f;
        s.emit(left);
        step();
        EXPECT_FALSE(p.changed(p.decals()[0], beforeGrowth));
        EXPECT_TRUE(p.changed(p.decals()[1], beforeGrowth));
        EXPECT_TRUE(p.changed(p.decals()[2], beforeGrowth));
        EXPECT_TRUE(linked(2, 1));
        EXPECT_FALSE(linked(1, 2));
        EXPECT_FALSE(linked(2, 0));
        const auto beforeUnload = p.revision();
        s.unload(-1, -1, 1, 1);
        p.invalidate(s);
        ASSERT_EQ(p.decals().size(), 1);
        EXPECT_TRUE(p.changed(p.decals()[0], beforeUnload));
        for (auto c : p.decals()[0].covers)
            EXPECT_EQ(c.index, Decal::none);
    }

    TEST(LiquidDecals, ChannelStartsInItsOwnFilm)
    {
        struct Wall final : Receiver
        {
            Hit cast(const Vec& from, const Vec& to, float, bool) const override
            {
                if (from.y() > 0 && to.y() < 0)
                    return { Surface::Static, { from.x(), 0, from.z() }, { 0, 1, 0 }, 1 };
                return {};
            }
            void collect(Area& area) override
            {
                const Vec x(meter, 0, 0), y(0, 0, -meter);
                area.add({ -x - y, x - y, x + y });
                area.add({ -x - y, x + y, -x + y });
            }
        } wall;
        Simulation sim;
        Projection projection;
        sim.options.secondary = false;
        auto e = wall.burst();
        e.target.normal.set(0, 1, 0);
        sim.emit(e);
        for (int i = 0; i < 30; ++i)
        {
            const auto before = projection.revision();
            const auto count = projection.decals().size();
            sim.beginFrame();
            sim.advance(wall, .02f);
            projection.update(sim, wall);
            if (count > 1 && count < projection.decals().size())
            {
                EXPECT_TRUE(projection.changed(projection.decals()[count - 1], before));
                EXPECT_TRUE(projection.changed(projection.decals()[count], before));
            }
        }
        const auto decals = projection.decals();
        ASSERT_GT(decals.size(), 2u);
        ASSERT_TRUE(decals.front().pool());
        // The channel shader reconstructs the transition from the first
        // cover's UV frame, including after a neighbouring pool spreads.
        EXPECT_EQ(decals[1].covers[0].index, 0u);
        e.target.point.z() = -.26f * meter;
        e.volume = 1800;
        sim.beginFrame();
        sim.emit(e);
        sim.advance(wall, .02f);
        projection.update(sim, wall);
        const auto& start = projection.decals()[1];
        EXPECT_EQ(start.covers[0].index, 0u);
        EXPECT_NE(start.covers[1].index, Decal::none);
    }

    TEST(LiquidDecals, SampleTheSupportedChannelInTheImpactFrame)
    {
        SurfacePatch patch{};
        patch.point.set(42, -105, 70);
        patch.id = 7;
        patch.birth = 4;
        patch.size = 10;
        patch.normal.set(0, 1, 0);
        Decal root{};
        root.wetting.spot = patch;
        root.scale = 20;
        root.drainage = 1;
        root.axis.set(0, 0, -1);
        root.normal = patch.normal;
        FlowProfile profile;
        root.wetting.spot.dryTime = 5.f;
        EXPECT_FALSE(profile.build(patch, root, 4.5));
        patch.count = 2;
        patch.trail[0] = { patch.point + Vec(-1, 0, -4), patch.normal, {}, 5.f, 4.2, 2 };
        patch.trail[1] = { patch.point + Vec(-2, 0, -10), patch.normal, {}, 5.f, 4.4, 1 };
        ASSERT_TRUE(profile.build(patch, root, 4.5));
        const auto& s = profile.sections;
        EXPECT_EQ(s.front(), osg::Vec4f(0, .2f, 0, 0));
        const float u = 13 * FlowProfile::reach / (s.size() - 1);
        const float t = (u - .4f) / .6f;
        EXPECT_NEAR(s[13].x(), .1f + .1f * t, 1.e-5f);
        EXPECT_NEAR(s[13].y(), .2f - .1f * t, 1.e-5f);
        EXPECT_NEAR(s[13].z(), .2f + .2f * t, 1.e-5f);
        EXPECT_NEAR(s[13].w(), 1 + t, 1.e-5f);
        EXPECT_EQ(s.back(), osg::Vec4f(.2f, .1f, .4f, 2));
        EXPECT_NEAR(profile.front - profile.speed * (profile.arrival - 4.4), .4, 1.e-5);
        EXPECT_FLOAT_EQ(profile.front, 1.f);
        EXPECT_FALSE(profile.build(patch, root, 9.3));
        root.wetting.spot.dryTime = 10.f;
        EXPECT_FALSE(profile.build(patch, root, 4.5));
        root.wetting.spot.dryTime = 5.f;
        patch.trail[1].point.y() += 1;
        EXPECT_FALSE(profile.build(patch, root, 4.5));
        patch.trail[1].point = patch.point;
        EXPECT_FALSE(profile.build(patch, root, 4.5));
        patch.trail[1].point.z() -= 6;
        patch.trail[1].normal.set(0, 0, 1);
        EXPECT_FALSE(profile.build(patch, root, 4.5));
    }

    TEST(LiquidDecals, WetNormalsBridgeShallowFacetsButKeepSharpCorners)
    {
        struct Ridge final : Receiver
        {
            float slope = 0;
            void collect(Area& area) override
            {
                const Vec a(2, -meter, 0), b(2, meter, 0);
                area.add({ a, b, Vec(-meter, 0, 0) });
                area.add({ b, a, Vec(meter + 2, 0, -slope * meter) });
            }
        } floor;
        for (const float slope : { .4f, 1.25f })
        {
            floor.slope = slope;
            Simulation sim;
            Projection p;
            sim.options.secondary = false;
            sim.emit(floor.burst());
            sim.advance(floor, .02f);
            p.update(sim, floor);
            ASSERT_EQ(p.decals().size(), 1);
            unsigned seam = 0;
            bool beyond = false;
            for (const auto& v : p.vertices())
            {
                EXPECT_NEAR(v.normal.length(), 1.f, 1.e-5f);
                EXPECT_NEAR(v.position.z(), .075f - std::max(0.f, v.position.x() - 2) * slope, .001f);
                beyond |= v.position.x() > 2.1f;
                if (std::abs(v.position.x() - 2) > .001f)
                    continue;
                ++seam;
                if (slope < 1.f)
                    EXPECT_NEAR(v.normal.x(), std::sin(.5f * std::atan(slope)), .001f);
                else
                    EXPECT_TRUE(v.normal.x() < .001f || v.normal.x() > .78f);
            }
            EXPECT_TRUE(beyond);
            EXPECT_GE(seam, slope < 1.f ? 2u : 4u);
        }
    }

    TEST(LiquidDecals, SlopingFilmHasADownhillFrameIndependentOfSeed)
    {
        struct Ramp final : Receiver
        {
            void collect(Area& area) override
            {
                const Vec x(meter, 0, 0), y(0, .6f * meter, -.8f * meter);
                area.add({ -x - y, x - y, x + y });
                area.add({ -x - y, x + y, -x + y });
            }
        } ramp;
        const Vec down(0, .6f, -.8f);
        for (auto seed : { 407u, 991u, 182u })
        {
            Simulation sim;
            Projection p;
            sim.options.secondary = false;
            auto e = ramp.burst();
            e.target.normal.set(0, .8f, .6f);
            e.seed = seed;
            sim.emit(e);
            sim.advance(ramp, .02f);
            p.update(sim, ramp);
            ASSERT_EQ(p.decals().size(), 1);
            const auto& d = p.decals()[0];
            EXPECT_GT(d.axis * down, .9999f);
            EXPECT_GT(d.drainage, .99f);
            for (const auto& v : p.vertices())
                EXPECT_NEAR(v.uv.x(), (v.position - d.centre) * d.axis, .0001f);
        }
    }

    TEST(LiquidDecals, BulkRefillReplacesOneSmallMeshAndKeepsItsOwner)
    {
        struct Land final : Receiver
        {
            Hit cast(const Vec& from, const Vec& to, float size, bool) const override
            {
                if (from.z() > 0 && to.z() <= size)
                    return { Surface::Terrain, { from.x(), from.y(), 0 }, { 0, 0, 1 } };
                return {};
            }
            void collect(Area& area) override
            {
                ++calls;
                collectTerrain(area, 128, [](const Vec&) -> std::optional<float> { return 0; });
            }
        } floor;
        Simulation sim;
        Projection p;
        sim.options.secondary = false;
        auto e = floor.burst();
        e.target.surface = Surface::Terrain;
        e.target.receiver = 0;
        ASSERT_TRUE(sim.emit(e));
        sim.advance(floor, .01f);
        p.update(sim, floor);
        ASSERT_EQ(p.decals().size(), 1);
        const auto id = p.decals()[0].wetting.spot.id;
        sim.beginFrame();
        e.shape = Shape::Blob;
        e.position.z() = .32f * meter;
        e.velocity.z() = -4 * meter;
        e.volume = 50000;
        ASSERT_TRUE(sim.emit(e));
        sim.advance(floor, .05f);
        p.update(sim, floor);
        ASSERT_EQ(sim.patches().size(), 1);
        ASSERT_EQ(p.decals().size(), 1);
        EXPECT_EQ(p.decals()[0].wetting.spot.id, id);
        EXPECT_GT(p.decals()[0].radius(), .92f * meter);
        EXPECT_EQ(p.decals()[0].radius(), sim.patches()[0].size);
        EXPECT_EQ(sim.inventory().pools, 50250);
        EXPECT_EQ(floor.calls, 2);
        const auto version = p.revision();
        for (int i = 0; i < 80; ++i)
        {
            sim.beginFrame();
            sim.advance(floor, .016f);
            p.update(sim, floor);
        }
        EXPECT_EQ(p.revision(), version);
        EXPECT_EQ(floor.calls, 2);
        EXPECT_EQ(p.stats().queued, 0);
    }

    TEST(LiquidDecals, LargeSpillFollowsARidgeAndKeepsTheGridBounded)
    {
        struct Ridge final : Receiver
        {
            unsigned samples = 0;
            Hit cast(const Vec& from, const Vec& to, float size, bool) const override
            {
                if (from.z() > 0 && to.z() <= size)
                    return { Surface::Terrain, { from.x(), from.y(), 0 }, { 0, 0, 1 } };
                return {};
            }
            void collect(Area& area) override
            {
                ++calls;
                collectTerrain(area, 128, [&](const Vec& p) -> std::optional<float> {
                    ++samples;
                    return std::min(0.f, p.x()) * .72f;
                });
            }
        };
        for (const float volume : { 10000.f, 50000.f, 100000.f, 200000.f, 1000000.f })
        {
            SCOPED_TRACE(volume);
            Ridge ridge;
            Simulation s;
            Projection p;
            s.options.secondary = false;
            auto material = std::make_shared<Material>();
            material->breakup = 0;
            auto e = ridge.burst();
            e.shape = Shape::Blob;
            e.volume = volume;
            e.material = material;
            e.position = { 12, 49, radius(volume) + .28f * meter };
            e.velocity.z() = -4 * meter;
            ASSERT_TRUE(s.emit(e));
            s.advance(ridge, .13f);
            p.update(s, ridge);
            ASSERT_EQ(p.decals().size(), 1);
            const auto& d = p.decals().front();
            EXPECT_GT(d.radius(), .92f * meter * std::sqrt(volume / 50000));
            float left = 0;
            for (const auto& v : p.vertices())
            {
                left = std::min(left, v.position.x());
                EXPECT_NEAR(v.position.z(), std::min(0.f, v.position.x()) * .72f + .075f, .002f);
                EXPECT_NEAR(v.uv.length(), (v.position - d.centre).length(), .01f);
            }
            EXPECT_LT(left, -.55f * d.radius());
            EXPECT_LE(ridge.samples, 36u * p.stats().areaWork);
            EXPECT_LE(p.stats().areaWork, Limits::areasPerFrame);
            EXPECT_LE(p.stats().projectionWork, Limits::projectPerFrame);
            EXPECT_EQ(p.stats().triangleLimit, 0);
            EXPECT_EQ(p.stats().vertexLimit, 0);
        }
    }

    TEST(LiquidDecals, SimultaneousWideSpillsShareTheExistingPerFrameLimits)
    {
        struct Land final : Receiver
        {
            unsigned samples = 0;
            Hit cast(const Vec& from, const Vec& to, float size, bool) const override
            {
                if (from.z() > 0 && to.z() <= size)
                    return { Surface::Terrain, { from.x(), from.y(), 0 }, { 0, 0, 1 } };
                return {};
            }
            void collect(Area& area) override
            {
                collectTerrain(area, 128, [&](const Vec&) -> std::optional<float> {
                    ++samples;
                    return 0;
                });
            }
        } floor;
        auto m = std::make_shared<Material>();
        m->viscosity = m->breakup = 0;
        for (const Vec& offset : { Vec(), Vec(64, 64, 0), Vec(-513, 255, 0), Vec(47001, -406625, 0) })
        {
            Simulation s;
            Projection p;
            s.options.secondary = false;
            for (int i = 0; i < 6; ++i)
                ASSERT_TRUE(s.emit({ offset + Vec(1024 * i, 0, meter), { 0, 0, -4 * meter }, 1000000, m, 407u + i }));
            for (int i = 0; i < 4; ++i)
            {
                floor.samples = 0;
                s.beginFrame();
                s.advance(floor, i ? .016f : .11f);
                p.update(s, floor);
                EXPECT_LE(floor.samples, 36 * Limits::areasPerFrame);
                EXPECT_LE(p.stats().areaWork, Limits::areasPerFrame);
                EXPECT_LE(p.stats().projectionWork, Limits::projectPerFrame);
                EXPECT_EQ(p.stats().triangleLimit, 0);
                EXPECT_EQ(p.stats().vertexLimit, 0);
                EXPECT_EQ(p.stats().skipped, 0);
                EXPECT_EQ(p.stats().stale, 0);
            }
            EXPECT_EQ(p.stats().queued, 0);
            EXPECT_EQ(p.decals().size(), 6u);
            EXPECT_EQ(s.inventory().pools, 6000000);
        }
    }

    TEST(LiquidDecals, NearbyPrimarySpillsShareTerrainBeforeTheirProjectionDeadline)
    {
        struct Land final : Receiver
        {
            unsigned samples = 0;
            Hit cast(const Vec& a, const Vec& b, float, bool) const override
            {
                if (a.z() > 0 && b.z() <= 0)
                    return { Surface::Terrain, { a.x(), a.y(), 0 }, { 0, 0, 1 } };
                return {};
            }
            void collect(Area& area) override
            {
                collectTerrain(area, 128, [&](const Vec&) -> std::optional<float> {
                    ++samples;
                    return 0;
                });
            }
        } floor;
        Simulation s;
        Projection p;
        s.options.secondary = false;
        s.options.quality = Quality::High;
        s.beginFrame();
        for (int i = 0; i < 72; ++i)
        {
            auto e = floor.burst();
            e.volume = 10'000;
            e.position = { 47001 + (i % 9) * .28f * meter, -406625 + (i / 9) * .28f * meter, 0 };
            e.target = { Surface::Terrain, e.position, { 0, 0, 1 } };
            ASSERT_NE(s.emit(e, &floor), 0);
        }
        unsigned reuse = 0;
        for (int frame = 0; frame < 8; ++frame)
        {
            floor.samples = 0;
            s.advance(floor, .025f);
            p.update(s, floor);
            EXPECT_LE(floor.samples, 36u * p.stats().areaWork);
            EXPECT_LE(p.stats().areaWork, Limits::areasPerFrame);
            EXPECT_LE(p.stats().projectionWork, Limits::projectPerFrame);
            reuse += p.stats().cached;
            s.beginFrame();
        }
        EXPECT_DOUBLE_EQ(s.inventory().pools, 720'000);
        // The large, dense grid must not spend all support rays on
        // recentering the first few deposits, then stamp every other one.
        EXPECT_LE(s.patches().size(), 32u);
        EXPECT_GT(reuse, 0u);
        EXPECT_EQ(p.stats().queued, 0);
        EXPECT_EQ(p.stats().stale, 0);
        EXPECT_EQ(p.decals().size(), s.patches().size());
    }

    TEST(LiquidDecals, DenseLandingsStillCheckBothTheObstacleAndTheGap)
    {
        struct Partition final : Receiver
        {
            enum class Kind
            {
                Open,
                Wall,
                Gap
            } kind = Kind::Open;
            Hit cast(const Vec& from, const Vec& to, float size, bool ignore) const override
            {
                if (kind == Kind::Wall && from.x() * to.x() < 0 && from.z() > 0 && to.z() > 0)
                    return { Surface::Static, (from + to) * .5f, { -1, 0, 0 }, 2 };
                if (kind == Kind::Gap && std::abs(from.x()) < .02f * meter && to.z() < 0)
                    return {};
                return Receiver::cast(from, to, size, ignore);
            }
        } floor;
        for (auto kind : { Partition::Kind::Open, Partition::Kind::Wall, Partition::Kind::Gap })
        {
            SCOPED_TRACE(int(kind));
            floor.kind = kind;
            Simulation s;
            s.options.secondary = false;
            s.beginFrame();
            for (int i = 0; i < 9; ++i)
                for (float sign : { -1.f, 1.f })
                {
                    auto e = floor.burst(sign * .14f * meter);
                    e.volume = 10'000;
                    e.target.point.y() = i * 2 * meter;
                    ASSERT_TRUE(s.emit(e, &floor));
                }
            s.advance(floor, .02f);
            EXPECT_EQ(s.patches().size(), kind == Partition::Kind::Open ? 9 : 18);
            EXPECT_DOUBLE_EQ(s.inventory().pools, 180'000);
            EXPECT_LE(s.counters().support, Limits::supportRays);
        }
    }

    TEST(LiquidDecals, DenseStaticLandingsShareAStableFloorAcrossThirtyHertzFrames)
    {
        struct Hall final : Receiver
        {
            void collect(Area& area) override
            {
                const Vec x(6 * meter, 0, 0), y(0, 6 * meter, 0);
                area.add({ -x - y, x - y, x + y });
                area.add({ -x - y, x + y, -x + y });
            }
        } floor;
        Simulation s;
        s.options.secondary = false;
        s.options.quality = Quality::High;
        s.beginFrame();
        for (int i = 0; i < 100; ++i)
        {
            auto e = floor.burst((i % 10) * .28f * meter);
            e.target.point.y() = (i / 10) * .28f * meter;
            e.volume = 10'000;
            ASSERT_TRUE(s.emit(e, &floor));
        }
        Projection p;
        for (int frame = 0; frame < 6; ++frame)
        {
            s.advance(floor, 1.f / 30);
            p.update(s, floor);
            EXPECT_LE(p.stats().areaWork, Limits::areasPerFrame);
            EXPECT_LE(p.stats().projectionWork, Limits::projectPerFrame);
            s.beginFrame();
        }
        EXPECT_DOUBLE_EQ(s.inventory().pools, 1'000'000);
        EXPECT_EQ(p.stats().queued, 0);
        EXPECT_EQ(p.stats().stale, 0);
        EXPECT_EQ(p.decals().size(), s.patches().size());
    }

    TEST(LiquidDecals, ClipAndReuse)
    {
        Simulation sim;
        Receiver world;
        Projection p;
        sim.options.secondary = false;
        sim.beginFrame();
        sim.emit(world.burst());
        sim.emit(world.burst());
        sim.advance(world, .02f);
        p.update(sim, world);
        ASSERT_EQ(sim.patches().size(), 1);
        ASSERT_EQ(p.decals().size(), 1);
        EXPECT_EQ(p.decals()[0].drainage, 0.f);
        ASSERT_FALSE(p.vertices().empty());
        const auto v = p.vertices()[0];
        for (const auto& vertex : p.vertices())
        {
            EXPECT_LE(vertex.position.x(), .04f * meter + .001f);
            EXPECT_GT(vertex.position.z(), 0);
        }
        const auto revision = p.revision();
        for (unsigned i = 0; i < 10; ++i)
        {
            sim.beginFrame();
            sim.advance(world, .02f);
            p.update(sim, world);
        }
        EXPECT_EQ(revision, p.revision());
        sim.beginFrame();
        sim.emit(world.burst());
        sim.advance(world, .02f);
        p.update(sim, world);
        EXPECT_NE(revision, p.revision());
        EXPECT_EQ(p.decals().size(), 1);
        EXPECT_EQ(p.vertices()[0].position, v.position);
        EXPECT_EQ(world.calls, 1);
        sim.unload(-meter, -meter, meter, meter);
        p.invalidate(sim);
        EXPECT_TRUE(p.decals().empty());
        EXPECT_TRUE(p.vertices().empty());
    }

    TEST(LiquidDecals, ShareVerticesWithinFootprintAndRetireMiddle)
    {
        Simulation sim;
        Receiver world;
        Projection p;
        sim.options.secondary = false;
        sim.beginFrame();
        for (int i = 0; i < 3; ++i)
            sim.emit(world.burst(3 * meter * i));
        sim.advance(world, .02f);
        p.update(sim, world);
        ASSERT_EQ(p.decals().size(), 3);
        ASSERT_EQ(p.samples().size(), 3);
        const auto checkBounds = [&] {
            WetBounds box;
            for (const auto& v : p.vertices())
                box.expandBy(v.position);
            EXPECT_EQ(p.bounds().world._min, box.world._min);
            EXPECT_EQ(p.bounds().world._max, box.world._max);
            EXPECT_EQ(p.bounds().diagonal._min, box.diagonal._min);
            EXPECT_EQ(p.bounds().diagonal._max, box.diagonal._max);
        };
        checkBounds();
        for (unsigned i = 0; i < 3; ++i)
            EXPECT_LT(p.decals()[i].count, p.samples()[i].vertices);
        const auto last = p.vertices()[p.decals().back().first];
        const auto before = p.revision();
        sim.unload(meter * 2, -meter, meter * 4, meter);
        p.invalidate(sim);
        ASSERT_EQ(p.decals().size(), 2);
        EXPECT_TRUE(p.changed(p.decals().back(), before));
        EXPECT_EQ(p.decals().back().first, p.decals().front().count);
        EXPECT_EQ(p.vertices()[p.decals().back().first].position, last.position);
        EXPECT_EQ(p.decals().back().firstIndex, p.decals().front().indexCount);
        for (const auto& d : p.decals())
        {
            EXPECT_EQ(d.indexCount % 3, 0);
            for (auto index : p.indices().subspan(d.firstIndex, d.indexCount))
                EXPECT_LT(index, d.count);
        }
        sim.unload(meter * 5, -meter, meter * 7, meter);
        p.invalidate(sim);
        ASSERT_EQ(p.decals().size(), 1);
        checkBounds();
        p.clear();
        EXPECT_FALSE(p.bounds().world.valid());
        EXPECT_FALSE(p.bounds().diagonal.valid());
        EXPECT_TRUE(p.indices().empty());
    }

    TEST(LiquidDecals, UseTheVisibleFacingUnderTheImpact)
    {
        struct Detailed : Receiver
        {
            float top = 4.1f;
            float offset = -meter;
            bool reversed = false;
            void collect(Area& area) override
            {
                const auto panel = [&](float z, float x, bool reverse) {
                    const Vec a(x, -meter, z), b(meter, -meter, z), c(meter, meter, z), d(x, meter, z);
                    area.add(reverse ? Area::Triangle{ a, c, b } : Area::Triangle{ a, b, c });
                    area.add(reverse ? Area::Triangle{ a, d, c } : Area::Triangle{ a, c, d });
                };
                panel(-.5f, -meter, false); // Simplified collision plane is just in front of this wall.
                panel(top, offset, reversed);
            }
        } wall;

        const auto verify = [&](float z) {
            Simulation s;
            Projection p;
            s.options.secondary = false;
            s.emit(wall.burst());
            s.advance(wall, .02f);
            p.update(s, wall);
            ASSERT_FALSE(p.vertices().empty());
            for (const auto& v : p.vertices())
                EXPECT_NEAR(v.position.z(), z + .075f, .001f);
            ASSERT_FALSE(p.samples().empty());
            EXPECT_NEAR(p.samples().front().distance, std::abs(z), .001f);
        };
        verify(wall.top);
        wall.reversed = true;
        verify(-.5f);
        wall.reversed = false;
        wall.offset = 1.f;
        verify(-.5f);
        wall.offset = -meter;
        wall.top = .2f * meter;
        verify(-.5f);
    }

    TEST(LiquidDecals, HiddenBackfacesCannotSupportFilm)
    {
        Area area;
        area.hit = { Surface::Static, {}, { 0, 0, 1 }, 1 };
        area.reach = meter;
        const Vec a(-meter, -meter, 0), b(meter, -meter, 0), c(0, meter, 0);
        area.add({ a, c, b }, false);
        EXPECT_TRUE(area.triangles.empty());
        area.add({ a, b, c }, false);
        EXPECT_EQ(area.triangles.size(), 1);
        area.add({ a, c, b }, true);
        EXPECT_EQ(area.triangles.size(), 2);
    }

    struct Joint final : Receiver
    {
        float gap = 0, slope = 0;
        bool along = true;
        bool flipLeft = false, flipRight = false;
        void collect(Area& area) override
        {
            // Different references on each side. The two triangles touching
            // the common edge have opposite edge winding, as in a wall kit.
            const auto part = [&](float x0, float x1, float z, bool reverse) {
                const Vec a(x0, -meter, 0), b(x1, -meter, z), c(x1, meter, z), d(x0, meter, 0);
                area.add(reverse ? Area::Triangle{ a, c, b } : Area::Triangle{ a, b, c });
                area.add(reverse ? Area::Triangle{ a, d, c } : Area::Triangle{ a, c, d });
            };
            const auto left = [&]() { part(-meter, 0, 0, flipLeft); };
            const auto right = [&]() { part(gap, gap + meter, slope * meter, flipRight); };
            const bool first = area.hit.receiver == 1;
            if (first)
                left();
            else
                right();
            if (!along)
                return;
            area.neighbours[0] = { first ? 2u : 1u, unsigned(area.triangles.size()) };
            if (first)
                right();
            else
                left();
        }
    };

    TEST(LiquidDecals, FollowAnExactFlatJointOnly)
    {
        Joint joint;
        const auto verify = [&](bool crosses) {
            Simulation s;
            Projection p;
            s.options.secondary = false;
            s.emit(joint.burst(-5.f));
            s.advance(joint, .02f);
            p.update(s, joint);
            ASSERT_EQ(p.decals().size(), 1);
            ASSERT_FALSE(p.vertices().empty());
            const auto xmax = std::max_element(p.vertices().begin(), p.vertices().end(),
                [](const auto& a, const auto& b) { return a.position.x() < b.position.x(); });
            for (unsigned j = 0; j < p.indices().size(); j += 3)
            {
                const Vec a = p.vertices()[p.indices()[j]].position;
                const Vec b = p.vertices()[p.indices()[j + 1]].position;
                const Vec c = p.vertices()[p.indices()[j + 2]].position;
                EXPECT_GT(((b - a) ^ (c - a)).z(), 0.f);
            }
            if (crosses)
                EXPECT_GT(xmax->position.x(), 5);
            else
                EXPECT_LE(xmax->position.x(), .001f);
        };
        verify(true);
        // A two-sided kit may be used upside down. Both faces must
        // still agree on the winding of the common surface.
        joint.flipLeft = true;
        verify(false);
        joint.flipRight = true;
        verify(true);
        joint.flipRight = joint.flipLeft = false;
        joint.gap = .03125f;
        verify(false);
        joint.gap = 0;
        joint.slope = .5f;
        verify(false);
        joint.slope = 0;
        joint.along = false;
        verify(false);
    }

    TEST(LiquidDecals, OverlapAcrossReceiversRequiresAClippedCommonFace)
    {
        Joint joint;
        const auto verify = [&](bool continuous) {
            Simulation s;
            Projection p;
            s.options.secondary = false;
            auto right = joint.burst(5);
            right.target.receiver = 2;
            s.emit(joint.burst(-5));
            s.emit(right);
            s.advance(joint, .02f);
            p.update(s, joint);
            ASSERT_EQ(p.decals().size(), 2);
            EXPECT_EQ(p.decals()[0].covers[0].index, continuous ? 1u : Decal::none);
            EXPECT_EQ(p.decals()[1].covers[0].index, continuous ? 0u : Decal::none);
        };
        verify(true);
        joint.gap = .03125f;
        verify(false);
    }

    TEST(LiquidDecals, APartitionDividesOneContinuousReceiver)
    {
        struct Room : Receiver
        {
            Hit cast(const Vec& from, const Vec& to, float size, bool ignorePlayer) const override
            {
                if (from.x() * to.x() <= 0 && from.x() != to.x())
                    return { Surface::Static, {}, { -1, 0, 0 }, 2 };
                return Receiver::cast(from, to, size, ignorePlayer);
            }
            void collect(Area& area) override
            {
                ++calls;
                const Vec x(2 * meter, 0, 0), y(0, 2 * meter, 0);
                area.add({ -x - y, x - y, x + y });
                area.add({ -x - y, x + y, -x + y });
                area.barriers.add(area.hit, { Surface::Static, {}, { 1, 0, 0 }, 2 });
                area.barriers.add(area.hit, { Surface::Static, { 0, 6, 0 }, { 0, -1, 0 }, 3 });
                area.barriers.add(area.hit, { Surface::Static, { 0, 2, 0 }, { 0, -1, 0 }, 3 });
                area.barriers.add(area.hit, { Surface::Static, { 0, -7, 0 }, { 0, 1, 0 }, 4 });
                EXPECT_EQ(area.barriers.count, 2u);
            }
        } floor;
        Simulation s;
        Projection p;
        s.options.secondary = false;
        s.emit(floor.burst(-4));
        s.advance(floor, .02f);
        p.update(s, floor);
        s.beginFrame();
        s.emit(floor.burst(4));
        s.advance(floor, .02f);
        p.update(s, floor);
        ASSERT_EQ(p.decals().size(), 2);
        EXPECT_EQ(floor.calls, 2u);
        for (const auto& d : p.decals())
        {
            EXPECT_EQ(d.covers[0].index, Decal::none);
            ASSERT_GT(d.count, 2u);
            for (const auto& vertex : p.vertices().subspan(d.first, d.count))
            {
                EXPECT_GE(vertex.position.x() * d.centre.x(), -.001f);
                EXPECT_LE(vertex.position.y(), 2.001f);
                EXPECT_NEAR(vertex.uv.x(), (vertex.position - d.centre) * d.axis, .001f);
            }
        }
    }

    TEST(LiquidDecals, SlantedDividersMeetAtTheSurface)
    {
        const Hit receiver{ Surface::Static, { -4, 0, 0 }, { 0, 0, 1 }, 1 };
        for (const float slope : { -1.f, -.5f, 0.f, .5f, 1.f })
        {
            SCOPED_TRACE(slope);
            Barriers barriers;
            Vec n(-1, 0, slope);
            n.normalize();
            // The probe runs above the floor. Every tilted wall has a
            // different probe contact, but its edge on the floor is x = 0.
            barriers.add(receiver, { Surface::Static, { slope, 0, 1 }, n, 2 });
            ASSERT_EQ(barriers.count, 1u);
            EXPECT_TRUE(barriers.contains(receiver.point));
            EXPECT_TRUE(barriers.contains({ -.01f, 0, 0 }));
            EXPECT_FALSE(barriers.contains({ .01f, 0, 0 }));
            EXPECT_NEAR(barriers.planes[0].distance(osg::Vec3d()), 0., 1e-5);
        }
        Barriers barriers;
        Vec slight(-.12f, 0, 1);
        slight.normalize();
        barriers.add(receiver, { Surface::Terrain, {}, slight });
        EXPECT_FALSE(barriers.count);
    }

    TEST(LiquidDecals, HiddenGeometryDoesNotReceiveProjectedFilm)
    {
        struct Hidden : Receiver
        {
            void collect(Area& area) override
            {
                // A coarse collision box is still present, but none of the
                // object's visible triangles are available to anchor a mark.
                const Vec offset(0, 0, 6);
                area.add({ offset - Vec(3, 5, 0), offset + Vec(3, -5, 0), offset + Vec(0, 5, 0) });
            }
        } scene;
        Simulation sim;
        Projection p;
        sim.options.secondary = false;
        sim.beginFrame();
        sim.emit(scene.burst());
        sim.advance(scene, .02f);
        ASSERT_FALSE(sim.patches().empty());
        p.update(sim, scene);
        EXPECT_TRUE(p.decals().empty());
        ASSERT_EQ(p.samples().size(), 1u);
        EXPECT_EQ(p.samples()[0].type, Area::Type::Unavailable);
        EXPECT_TRUE(p.vertices().empty());
        EXPECT_EQ(p.stats().queued, 0u);
    }

    TEST(LiquidDecals, MatchBothLandDiagonalsIncludingNegativeWorldCoordinates)
    {
        constexpr float spacing = 128;
        const auto height = [](const Vec& p) {
            const float x = p.x() / spacing;
            const float y = p.y() / spacing;
            const int i = std::floor(x), j = std::floor(y);
            const float a = Terrain::hasNorthWestDiagonal(i, j) ? 58.f : 0.f;
            return Terrain::interpolateLandHeight(i, j, x - i, y - j, a, 58 - a, 58 - a, a);
        };
        for (int tile : { -9, -4, 0, 3 })
        {
            Area area;
            Vec p((tile + .38f) * spacing, -.57f * spacing, 0);
            p.z() = height(p);
            area.hit = { Surface::Terrain, p, { 0, 0, 1 } };
            area.reach = 48;
            unsigned samples = 0;
            collectTerrain(area, spacing, [&](const Vec& v) {
                ++samples;
                return std::optional(height(v));
            });
            ASSERT_TRUE(area.covers(p, .005f));
            float error = 0;
            for (const auto& tri : area.triangles)
            {
                const Vec centre = (tri[0] + tri[1] + tri[2]) / 3.f;
                error = std::max(error, std::abs(height(centre) - centre.z()));
            }
            EXPECT_LT(error, .005f);
            EXPECT_LE(samples, 9u);
        }
    }

    TEST(LiquidDecals, PressureDoesNotReplayLate)
    {
        Receiver world;
        Simulation s;
        s.options.secondary = false;
        s.options.quality = Quality::High;
        Projection p;
        for (int frame = 0; frame < 5; ++frame)
        {
            s.beginFrame();
            for (unsigned i = 0; i < 100; ++i)
            {
                auto e = world.burst((100 * frame + i) * 2 * meter);
                e.volume = 1;
                s.emit(e);
            }
            s.advance(world, .02f);
            p.update(s, world);
            EXPECT_LE(p.stats().queued, Limits::projections);
            EXPECT_LE(p.stats().areas, Limits::areasPerFrame);
            EXPECT_LE(p.stats().projected, Limits::projectPerFrame);
            EXPECT_LE(p.vertices().size(), Limits::decalVertices);
        }
        EXPECT_GT(p.stats().queueLimit, 0);
        EXPECT_GT(p.stats().areaLimit, 0);
        s.beginFrame();
        s.advance(world, .2f);
        p.update(s, world);
        EXPECT_EQ(p.stats().areas, 0);
        EXPECT_EQ(p.stats().queued, 0);
        EXPECT_GT(p.stats().stale, 0);
        for (unsigned i = 0; i < 70; ++i)
        {
            s.beginFrame();
            s.advance(world, .2f);
            p.update(s, world);
        }
        EXPECT_TRUE(p.vertices().empty());
        EXPECT_TRUE(p.decals().empty());
    }

    TEST(LiquidDecals, SweptSphereOnAShelfSeedsTheSupportingFaceAndSkipsUnsupportedHits)
    {
        struct Shelf : Receiver
        {
            bool top = true;
            void collect(Area& area) override
            {
                const Vec edge(0, meter, 0), down(0, 0, -meter), back(-meter, 0, 0);
                // The two planes meet exactly at the contact. The end
                // face comes first in the model, like an open bookshelf.
                area.add({ -edge, -edge + down, edge });
                if (top)
                    area.add({ -edge, edge, -edge + back });
            }
        };
        for (const bool top : { false, true })
        {
            Shelf shelf;
            shelf.top = top;
            Simulation sim;
            Projection projection;
            sim.options.secondary = false;
            auto e = shelf.burst();
            e.target.normal = { .6f, 0, .8f };
            e.target.normal.normalize();
            sim.emit(e);
            sim.advance(shelf, .01f);
            projection.update(sim, shelf);
            ASSERT_EQ(projection.samples().size(), 1u);
            const auto& sample = projection.samples().front();
            if (top)
            {
                ASSERT_EQ(projection.decals().size(), 1u);
                EXPECT_NEAR(sample.alignment, .8f, .001f);
                EXPECT_EQ(sample.vertices, projection.indices().size());
                for (const auto& v : projection.vertices())
                    EXPECT_NEAR(v.position.z(), .075f, .001f);
            }
            else
            {
                EXPECT_TRUE(projection.decals().empty());
                EXPECT_TRUE(projection.vertices().empty());
                EXPECT_EQ(sample.vertices, 0u);
            }
        }
    }
}
