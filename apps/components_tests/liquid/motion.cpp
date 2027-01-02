#include <gtest/gtest.h>

#include <cmath>

#include <components/liquid/simulation.hpp>
#include <components/misc/constants.hpp>

namespace
{
    using namespace Liquid;
    constexpr float meter = Constants::UnitsPerMeter;

    // Planes whose origins move in world space over one update. Only the
    // primary should ask for motion. Other queries are instantaneous.
    struct MovingPlanes : Scene
    {
        float speed = 0, mass = .25f, first = .30f * meter, wall = 10 * meter;
        Surface receiver = Surface::Prop;
        bool active(const Vec&) const override { return true; }
        Hit cast(const Vec&, const Vec&, float, bool) const override { return {}; }

        SweepHit sweep(const Vec& a, const Vec& b, float r, bool, const Sweep& s) const override
        {
            if (!s.dt)
                return { cast(a, b, r, false) };
            EXPECT_GT(r, 0);
            EXPECT_GE(s.first, 0);
            EXPECT_LE(s.last, 1.00001f);
            EXPECT_LT(s.first, s.last);
            const auto time = [&](float t) { return first + speed * t * s.dt; };
            if (std::ranges::find(s.ignored, Id(7)) == s.ignored.end())
            {
                const float start = time(s.first) - a.x() - r;
                const float end = time(s.last) - b.x() - r;
                if (start >= 0 && end <= 0 && start > end)
                {
                    const float t = start / (start - end);
                    return { { receiver, { std::lerp(time(s.first), time(s.last), t), 0, 0 }, { -1, 0, 0 }, 7 },
                        { speed, 0, 0 }, mass, t };
                }
            }
            if (a.x() + r < wall && b.x() + r >= wall)
                return { { Surface::Static, { wall, 0, 0 }, { -1, 0, 0 }, 8 } };
            return {};
        }
    };

    Emission parcel(float volume = 1000, float speed = 10, float density = 1)
    {
        auto m = std::make_shared<Material>();
        m->density = density;
        m->gravity = m->drag = m->breakup = 0;
        return { {}, { speed * meter, 0, 0 }, volume, m, 28 };
    }

    TEST(LiquidMotion, LightObjectReceivesNormalMomentumOnceAndRemainderKeepsFlying)
    {
        MovingPlanes scene;
        Simulation s;
        s.options.push = true;
        s.options.secondary = false;
        s.beginFrame();
        const auto e = parcel();
        s.emit(e);
        s.advance(scene, .06f);
        ASSERT_EQ(s.contacts().size(), 1);
        const auto& c = s.contacts()[0];
        EXPECT_EQ(c.receiver, 7);
        EXPECT_NEAR(c.impulse.x(), 2 * meter, .01);
        EXPECT_FLOAT_EQ(c.impulseMass, .25f);
        EXPECT_GT(c.passing, 500);
        EXPECT_LT(c.passing, 950);
        EXPECT_NEAR(c.volume + c.passing, 1000, .001);
        ASSERT_EQ(s.drops().size(), 1);
        const auto& d = s.drops().front();
        EXPECT_NEAR(d.velocity.x(), 8 * meter, .01);
        EXPECT_NEAR(d.position.x(), scene.first - radius(e.volume) + d.velocity.x() * (.06 - c.time), .001);
        EXPECT_NEAR(s.flying() + s.counters().dispersed, 1000, .001);
        EXPECT_TRUE(s.patches().empty());
        s.beginFrame();
        s.advance(scene, .025f);
        EXPECT_TRUE(s.contacts().empty());
        EXPECT_EQ(s.counters().pushes, 1);
    }

    TEST(LiquidMotion, RecastUnusedTimeAgainstWallEvenWithGraphicsDisabled)
    {
        MovingPlanes scene;
        scene.wall = .38f * meter;
        for (bool visible : { false, true })
        {
            Simulation s;
            s.options.push = true;
            s.options.render = s.options.secondary = s.options.deformation = visible;
            s.beginFrame({ 5 * meter, 0, 0 });
            s.emit(parcel());
            s.advance(scene, .10f);
            ASSERT_EQ(s.contacts().size(), 2);
            const auto a = s.contacts()[0], b = s.contacts()[1];
            EXPECT_NEAR(a.impulse.x(), 2 * meter, .01);
            EXPECT_EQ(b.receiver, 8);
            EXPECT_GT(b.time, a.time);
            EXPECT_NEAR(b.volume + a.volume, 1000, .001);
            EXPECT_EQ(b.impulse.length2(), 0);
            EXPECT_EQ(s.counters().pushes, 1);
            EXPECT_NEAR(s.flying() + s.counters().dispersed + s.counters().deposited, 1000, .005);
        }
    }

    TEST(LiquidMotion, CrossStationaryVolumeInReceiverFrameAndCarrySpray)
    {
        MovingPlanes scene;
        scene.receiver = Surface::Actor;
        scene.speed = -6 * meter;
        Simulation s;
        s.options.push = true;
        s.beginFrame();
        s.emit(parcel(1000, 0));
        s.advance(scene, .08f);
        ASSERT_EQ(s.contacts().size(), 1);
        const auto& c = s.contacts()[0];
        EXPECT_NEAR(c.time, (scene.first - radius(1000)) / -scene.speed, .0001);
        EXPECT_EQ(c.velocity.length2(), 0);
        EXPECT_EQ(c.surfaceVelocity.x(), scene.speed);
        EXPECT_EQ(c.impulse.length2(), 0);
        EXPECT_FALSE(s.fine().empty());
        ASSERT_FALSE(s.drops().empty());
        for (const auto& d : s.drops())
            EXPECT_LT(d.velocity.x(), scene.speed);
        EXPECT_TRUE(s.patches().empty());
    }

    TEST(LiquidMotion, ClosingSpeedAndMassControlImpulseWithoutPromotingEveryTouch)
    {
        const auto collide = [](float mass, float speed, bool push, float volume, float density) {
            MovingPlanes scene;
            scene.mass = mass;
            scene.speed = speed * meter;
            Simulation s;
            s.options.push = push;
            s.beginFrame();
            s.emit(parcel(volume, 10, density));
            s.advance(scene, .08f);
            if (s.contacts().size() != 1)
                ADD_FAILURE() << s.contacts().size();
            return s.contacts().empty() ? Contact{} : s.contacts()[0];
        };
        auto light = collide(.25f, 0, true, 1000, 1);
        auto heavy = collide(25, 0, true, 1000, 1);
        EXPECT_FLOAT_EQ(heavy.passing, 0);
        EXPECT_NEAR(heavy.impulse.x() / (25 * meter), 10.f / 26, .0001);
        EXPECT_LT(collide(.25f, 4, true, 1000, 1).impulse.x(), light.impulse.x());
        EXPECT_LT(collide(.25f, 0, true, 1000, .5f).impulse.x(), light.impulse.x());
        EXPECT_EQ(collide(.25f, 0, true, 2, 1).impulse.length2(), 0);
        EXPECT_EQ(collide(.25f, 0, false, 1000, 1).impulse.length2(), 0);
        EXPECT_EQ(collide(0, 0, true, 1000, 1).impulse.length2(), 0);
    }
    TEST(LiquidMotion, NewbornSprayOnlyClearsItsMovingSourceForTheSeparationInterval)
    {
        struct SceneWithWall : MovingPlanes
        {
            mutable unsigned clearing = 0, bulk = 0;
            SweepHit sweep(const Vec& a, const Vec& b, float r, bool ignore, const Sweep& s) const override
            {
                if (s.dt)
                    return MovingPlanes::sweep(a, b, r, ignore, s);
                EXPECT_EQ(s.ignored.size(), 1);
                EXPECT_EQ(s.ignored.front(), 7);
                if (r > 0)
                {
                    EXPECT_GE(r, radius(20));
                    ++bulk;
                }
                ++clearing;
                return {};
            }
        } scene;
        scene.receiver = Surface::Actor;
        scene.speed = -6 * meter;
        Simulation s;
        s.beginFrame();
        s.emit(parcel(1000, 0));
        s.advance(scene, .05f);
        const auto count = s.drops().size();
        ASSERT_GT(count, 0);
        for (int i = 0; i < 5; ++i)
        {
            s.beginFrame();
            s.advance(scene, .02f);
        }
        EXPECT_EQ(scene.clearing, count * 3);
        EXPECT_GT(scene.bulk, 0);
        EXPECT_LT(scene.bulk, scene.clearing);
        EXPECT_TRUE(s.patches().empty());
    }

    TEST(LiquidMotion, ContactVolumeFlattensWithReceiverInsteadOfLeavingAStationarySheet)
    {
        MovingPlanes scene;
        scene.receiver = Surface::Actor;
        scene.speed = -6 * meter;
        Simulation s;
        s.beginFrame();
        s.emit(parcel(1000, 0));
        s.advance(scene, .042f);
        ASSERT_EQ(s.contacts().size(), 1);
        ASSERT_EQ(s.crowns().size(), 1);
        const auto& c = s.crowns().front();
        ASSERT_GT(c.collapse, 0);
        EXPECT_LE(c.life, .055f);
        const auto start = c.cap(c.birth), mid = c.cap(c.birth + c.collapse * .5);
        ASSERT_TRUE(start && mid);
        EXPECT_NEAR(start->drop.position.x(), 0, .002);
        EXPECT_NEAR(start->drop.size, radius(1000), .001);
        EXPECT_LT(mid->drop.stretch, start->drop.stretch);
        const float plane = c.point.x() + scene.speed * c.collapse * .5f;
        EXPECT_LT(mid->drop.position.x(), plane);
        EXPECT_GT(mid->drop.position.x(), plane - radius(1000));
        EXPECT_FALSE(c.cap(c.birth + .056));
        EXPECT_TRUE(s.patches().empty());
        s.beginFrame();
        s.advance(scene, .056f);
        EXPECT_TRUE(s.crowns().empty());
    }
    TEST(LiquidMotion, SlowContactsShedFiniteVolumeWithoutInventingAnotherPrimary)
    {
        for (auto type : { Surface::Actor, Surface::Ragdoll, Surface::Prop })
        {
            MovingPlanes scene;
            scene.receiver = type;
            scene.mass = 25;
            scene.speed = -1.6f * meter;
            Simulation s;
            s.options.push = true;
            s.beginFrame();
            s.emit(parcel(1000, 0));
            s.advance(scene, .16f);
            ASSERT_EQ(s.contacts().size(), 1);
            EXPECT_GT(s.flying(), 450);
            EXPECT_LE(s.drops().size(), Limits::children);
            EXPECT_TRUE(s.patches().empty());
            for (const auto& d : s.drops())
            {
                EXPECT_GT(d.generation, 0);
                EXPECT_NE(d.kind, Kind::Blob);
                EXPECT_LT(d.velocity.x(), 0);
            }
            EXPECT_NEAR(s.flying() + s.counters().dispersed, 1000, .005);
        }
    }

    TEST(LiquidMotion, BucketOfWaterStrikingAHeavyObjectMustReachTheGround)
    {
        struct Table : MovingPlanes
        {
            SweepHit sweep(const Vec& a, const Vec& b, float r, bool ignore, const Sweep& s) const override
            {
                if (b.z() <= -meter + r || !s.dt)
                    return { cast(a, b, r, ignore) };
                return MovingPlanes::sweep(a, b, r, ignore, s);
            }

            Hit cast(const Vec& a, const Vec& b, float r, bool) const override
            {
                if (b.z() <= -meter + r && a.z() > -meter + r)
                    return { Surface::Terrain, a + (b - a) * ((a.z() + meter - r) / (a.z() - b.z())) - Vec(0, 0, r),
                        { 0, 0, 1 }, 0 };
                return {};
            }
        } scene;
        scene.mass = 25;
        Simulation s;
        s.options.push = true;
        s.options.quality = Quality::High;
        s.beginFrame();
        auto e = parcel(8000, 12);
        e.material = std::make_shared<Material>();
        s.emit(e);
        s.advance(scene, .025f);
        EXPECT_GT(s.flying(), 6000);
        ASSERT_EQ(s.contacts().size(), 1);
        EXPECT_LE(s.drops().size(), Limits::children + 1);
        bool secondSplash = false;
        for (int i = 0; i < 100; ++i)
        {
            s.beginFrame();
            s.advance(scene, .02f);
            for (const auto& waves : s.crowns())
                secondSplash |= !waves.carrierVelocity && std::abs(waves.point.z() + meter) < .001f
                    && waves.collapse > 0 && waves.size > radius(600);
        }
        EXPECT_TRUE(secondSplash);
        EXPECT_GT(s.counters().deposited, 4000);
        EXPECT_EQ(s.counters().pushes, 1);
        EXPECT_NEAR(s.flying() + s.counters().dispersed + s.counters().deposited, 8000, .02);
    }

    TEST(LiquidMotion, LargeStrandsKeepTheirNeckStrainBeyondTheFirstRoundTrip)
    {
        MovingPlanes scene;
        scene.mass = 25;
        Simulation s;
        s.options.push = true;
        s.beginFrame();
        s.emit(parcel(4000, 12));
        s.advance(scene, .025f);
        for (int i = 0; i < 10; ++i)
        {
            s.beginFrame();
            s.advance(scene, .012f);
        }
        unsigned strands = 0;
        for (const auto& d : s.drops())
        {
            if (d.volume < 80 || d.velocity.length() < meter)
                continue;
            ++strands;
            EXPECT_GT(d.stretch, 1.45f);
            EXPECT_GT(d.axis * Vec(d.velocity), d.velocity.length() * .95f);
        }
        EXPECT_GE(strands, 4);
        for (int i = 0; i < 30; ++i)
        {
            s.beginFrame();
            s.advance(scene, .012f);
        }
        for (const auto& d : s.drops())
            EXPECT_EQ(d.pullTime, 0);
    }

    TEST(LiquidMotion, HeavyRunoffCanGlanceOffAnotherMobileSurfaceWithoutPushingIt)
    {
        struct Deflector : MovingPlanes
        {
            Hit cast(const Vec& a, const Vec& b, float r, bool) const override
            {
                if (r > 0 && a.x() > -.25f * meter && b.x() <= -.25f * meter)
                    return { Surface::Prop, { -.25f * meter - r, b.y(), b.z() }, { 1, 0, 0 }, 9 };
                return {};
            }
        } scene;
        scene.receiver = Surface::Actor;
        scene.speed = -1.6f * meter;
        Simulation s;
        s.options.push = true;
        s.beginFrame();
        s.emit(parcel(1000, 0));
        s.advance(scene, .16f);
        const auto initial = s.flying();
        unsigned deflected = 0;
        for (int i = 0; i < 20; ++i)
        {
            s.beginFrame();
            s.advance(scene, .01f);
            for (const auto& hit : s.contacts())
                if (hit.receiver == 9)
                {
                    EXPECT_EQ(hit.impulse.length2(), 0);
                    EXPECT_EQ(hit.generation, 1);
                    EXPECT_TRUE(hit.transient);
                    ++deflected;
                }
        }
        EXPECT_GT(deflected, 2);
        EXPECT_GT(s.flying(), .70 * initial);
        EXPECT_LE(std::ranges::count_if(s.drops(), [](const Drop& d) { return d.generation == 2; }), deflected);
        EXPECT_EQ(s.counters().pushes, 0);
        EXPECT_NEAR(s.flying() + s.counters().dispersed, 1000, .005);
    }

    TEST(LiquidMotion, SprayPressureDoesNotChangeTheVolumeOrImpulseAtTheObstacle)
    {
        MovingPlanes scene;
        scene.first = 1.5f * meter;
        std::optional<Contact> baseline;
        for (const bool loaded : { false, true })
        {
            Simulation s;
            s.options.push = true;
            s.beginFrame();
            auto e = parcel();
            auto m = std::make_shared<Material>(*e.material);
            m->breakup = 1;
            e.material = m;
            const auto id = s.emit(e);
            ASSERT_NE(id, 0);
            if (loaded)
            {
                auto spray = parcel(1000, 1);
                spray.shape = Shape::Cone;
                for (int i = 0; i < 25; ++i)
                    s.emit(spray);
                ASSERT_GT(s.counters().dropLimit, 0);
            }
            for (int i = 0; i < 10 && s.contacts().empty(); ++i)
            {
                s.beginFrame();
                s.advance(scene, .02f);
                const auto& c = s.counters();
                EXPECT_NEAR(s.flying() + c.deposited + c.dispersed, c.emitted, .01);
            }
            ASSERT_FALSE(s.contacts().empty());
            const auto& hit = s.contacts().front();
            ASSERT_EQ(hit.emission, id);
            if (!loaded)
            {
                ASSERT_LT(hit.volume + hit.passing, e.volume);
                baseline = hit;
            }
            else
            {
                EXPECT_FLOAT_EQ(hit.volume, baseline->volume);
                EXPECT_FLOAT_EQ(hit.passing, baseline->passing);
                EXPECT_FLOAT_EQ(hit.impulse.x(), baseline->impulse.x());
                EXPECT_DOUBLE_EQ(hit.time, baseline->time);
            }
        }
    }

    TEST(LiquidMotion, AFullSprayBudgetCanStillReturnOneBulkPortionPerTerminatingBlob)
    {
        MovingPlanes scene;
        scene.mass = 50;
        Simulation s;
        s.options.push = true;
        s.options.quality = Quality::High;
        s.beginFrame();
        auto spray = parcel(1, 1);
        spray.shape = Shape::Cone;
        for (int i = 0; i < 500; ++i)
            s.emit(spray);
        ASSERT_EQ(s.drops().size(), Limits::drops - Limits::primaryReserve);
        const Id first = s.emit(parcel(8000, 12));
        ASSERT_NE(first, 0);
        for (unsigned i = 1; i < Limits::primaryReserve; ++i)
            ASSERT_NE(s.emit(parcel(8000, 12)), 0);
        ASSERT_EQ(s.drops().size(), Limits::drops);
        s.advance(scene, .025f);
        EXPECT_LE(s.drops().size(), Limits::drops);
        EXPECT_LE(s.counters().peakDrops, Limits::drops);
        ASSERT_EQ(s.contacts().size(), Limits::primaryReserve);
        unsigned carried = 0;
        Id previous = 0;
        for (const auto& d : s.drops())
        {
            EXPECT_GT(d.id, previous);
            previous = d.id;
            if (d.emission >= first)
            {
                EXPECT_GT(d.volume, 7200);
                EXPECT_EQ(d.kind, Kind::Drip);
                EXPECT_EQ(d.generation, 1);
                ++carried;
            }
        }
        EXPECT_EQ(carried, Limits::primaryReserve);
        EXPECT_EQ(s.counters().coalesced, carried);
        EXPECT_NEAR(s.counters().emitted, s.flying() + s.counters().dispersed, .1);
    }

    TEST(LiquidMotion, LargeVolumesDoNotLoseLitresToAnUnresolvedFilmOrMist)
    {
        for (auto target : { Surface::Static, Surface::Prop, Surface::Actor })
        {
            MovingPlanes scene;
            scene.mass = target == Surface::Prop ? 50 : 0;
            scene.receiver = target;
            Simulation s;
            s.options.push = true;
            s.beginFrame();
            s.emit(parcel(10000, 12));
            s.advance(scene, .025f);
            ASSERT_EQ(s.contacts().size(), 1);
            const auto& c = s.counters();
            EXPECT_LT(c.dispersed, 500);
            EXPECT_GT(c.deposited + s.flying(), 9500);
            EXPECT_NEAR(c.emitted, s.flying() + c.deposited + c.dispersed, .01);
        }
    }

    TEST(LiquidMotion, ADeepMovingSplashSharesTheSheetWithoutChangingTheBallisticPaths)
    {
        MovingPlanes scene;
        scene.receiver = Surface::Actor;
        scene.mass = 0;
        scene.first = 3.f * meter;
        Simulation s;
        const auto e = parcel(1'000'000, 10);
        std::vector<Drop> control;
        for (bool visible : { false, true })
        {
            s.clear();
            s.options.quality = Quality::High;
            s.options.surface = visible;
            s.options.render = visible;
            s.beginFrame();
            ASSERT_NE(s.emit(e), 0);
            s.advance(scene, .25f);
            ASSERT_EQ(s.contacts().size(), 1);
            ASSERT_EQ(s.contacts().front().receiver, 7);
            ASSERT_GT(std::ranges::count_if(s.drops(), &Drop::largeDrip), 4);
            if (!visible)
            {
                control.assign(s.drops().begin(), s.drops().end());
                EXPECT_TRUE(s.crowns().empty());
                continue;
            }
            ASSERT_EQ(s.drops().size(), control.size());
            ASSERT_EQ(s.crowns().size(), 1);
            const auto& sheet = s.crowns().front();
            ASSERT_TRUE(sheet.carrierVelocity);
            EXPECT_TRUE(sheet.overflow);
            EXPECT_GT(sheet.life, .40f);
            EXPECT_EQ(sheet.lobeCount, std::ranges::count_if(s.drops(), &Drop::largeDrip));
            for (size_t i = 0; i < control.size(); ++i)
            {
                const auto& d = s.drops()[i];
                EXPECT_EQ(d.volume, control[i].volume);
                EXPECT_EQ(d.position, control[i].position);
                EXPECT_EQ(d.velocity, control[i].velocity);
                if (d.largeDrip())
                {
                    const auto parts = std::span(sheet.lobes).first(sheet.lobeCount);
                    EXPECT_EQ(std::ranges::count(parts, d.id, &Crown::Lobe::drop), 1);
                }
            }
        }
    }

    TEST(LiquidMotion, ShedStrandsShareTheirSecondarySplashBudget)
    {
        struct Landing final : Scene
        {
            bool active(const Vec&) const override { return true; }
            Hit cast(const Vec&, const Vec&, float, bool) const override { return {}; }

            // All the strands shed from a single moving receiver reach
            // different solid faces during the following frame.
            SweepHit sweep(const Vec& a, const Vec& b, float r, bool, const Sweep& sweep) const override
            {
                Vec normal = a - b;
                normal.normalize();
                const Vec hit = (a + b) * .5f - normal * r;
                return { { sweep.dt ? Surface::Actor : Surface::Terrain, hit, normal, 7 }, {}, 0, .5f };
            }
        } scene;
        Simulation s;
        s.options.quality = Quality::High;
        s.beginFrame();
        ASSERT_NE(s.emit(parcel(1'000'000, 12)), 0);
        s.advance(scene, .025f);
        EXPECT_LE(s.drops().size(), Limits::children);
        ASSERT_GT(std::ranges::count_if(s.drops(), &Drop::largeDrip), 4);
        const auto initialFine = s.fine().size();
        s.beginFrame();
        s.advance(scene, .025f);
        EXPECT_LE(s.drops().size(), Limits::children);
        EXPECT_LE(s.fine().size(), initialFine + 250);
        EXPECT_GT(s.counters().deposited, 950'000);
        EXPECT_NEAR(s.inventory().total() + s.counters().dispersed, 1'000'000, .005);
    }

    TEST(LiquidMotion, TerminalStrandsCanSlidePastMoreThanOneMovingSurface)
    {
        struct Crowd : Scene
        {
            bool active(const Vec&) const override { return true; }
            Hit cast(const Vec&, const Vec&, float, bool) const override { return {}; }

            // Script successive contacts with three moving surfaces before
            // the floor. Ignoring the last receiver must leave the next one
            // solid. Ordinary spray is outside this chain.
            SweepHit sweep(const Vec& a, const Vec& b, float r, bool, const Sweep& sweep) const override
            {
                if (!r)
                    return {};
                const Id last = sweep.ignored.empty() ? 0 : sweep.ignored.front();
                const Surface type = last == 3 ? Surface::Static : last == 2 ? Surface::Ragdoll : Surface::Actor;
                const Vec n = last == 0 ? Vec(-1, 0, 0) : Vec(0, 0, 1);
                return { { type, (a + b) * .5f - n * r, n, last + 1 }, {}, 0, .5f };
            }
        } scene;
        Simulation s;
        const auto e = parcel(1'000'000, 10);
        s.beginFrame();
        ASSERT_NE(s.emit(e), 0);
        unsigned last = 0;
        for (unsigned i = 0; i < 4; ++i)
        {
            if (i)
                s.beginFrame();
            s.advance(scene, .025f);
            for (const auto& hit : s.contacts())
            {
                EXPECT_EQ(hit.impulse.length2(), 0);
                if (hit.volume + hit.passing > 100)
                    last = std::max(last, unsigned(hit.receiver));
            }
            for (const auto& drop : s.drops())
                EXPECT_LE(drop.generation, Limits::generations);
            EXPECT_NEAR(s.inventory().total() + s.counters().dispersed, e.volume, .005);
        }
        EXPECT_EQ(last, 4);
        EXPECT_GT(s.counters().deposited, .98 * e.volume);
        EXPECT_LT(s.counters().dispersed, .02 * e.volume);
    }

    TEST(LiquidMotion, APerfectlySheddingTargetCannotCreateAResidualOrNegativeLoss)
    {
        MovingPlanes scene;
        scene.mass = 0;
        scene.receiver = Surface::Actor;
        Simulation s;
        auto e = parcel(10000, 12);
        auto m = std::make_shared<Material>(*e.material);
        m->adhesion = m->splash = 0;
        e.material = m;
        for (unsigned i = 1; i < 128; ++i)
        {
            s.clear();
            s.beginFrame();
            e.seed = mix(i);
            s.emit(e);
            s.advance(scene, .025f);
            ASSERT_EQ(s.contacts().size(), 1);
            ASSERT_GE(s.counters().dispersed, 0) << i;
            ASSERT_LE(s.flying(), e.volume + .00001) << i;
        }
    }

    struct WetTarget : MovingPlanes
    {
        struct Skin : FilmBinding
        {
            Vec offset{};
            bool present = true;
            unsigned samples = 0, meshes = 0;
            unsigned revision = 0, region = 0;
            FilmPiece piece{};
            std::optional<FilmPose> sample(bool mesh) override
            {
                ++samples;
                meshes += mesh;
                if (!present)
                    return {};
                FilmPose result;
                result.revision = revision;
                result.region = region;
                result.piece = piece;
                result.centre = Vec(.3f * meter, 0, 0) + offset;
                for (auto& tip : result.tips)
                    tip = { Surface::Actor, result.centre - Vec(0, 0, 10), { -1, 0, 0 }, 7 };
                return result;
            }
            std::span<const FilmVertex> vertices() const override { return {}; }
            std::span<const std::uint16_t> indices() const override { return {}; }
        };
        std::shared_ptr<Skin> skin = std::make_shared<Skin>();
        WetTarget()
        {
            receiver = Surface::Actor;
            mass = 0;
        }
        std::shared_ptr<FilmBinding> bindFilm(const Hit&, float) const override { return skin; }
    };

    TEST(LiquidMotion, DeformingFilmTracksItsOutletAndSpendsOnlyRetainedLiquid)
    {
        for (auto surface : { Surface::Actor, Surface::Ragdoll })
            for (const int hz : { 24, 60, 144 })
            {
                WetTarget target;
                target.receiver = surface;
                Simulation s;
                s.options.secondary = s.options.render = false;
                auto e = parcel(2000, 12);
                auto m = std::make_shared<Material>();
                m->breakup = 0;
                e.material = m;
                s.beginFrame();
                const auto id = s.emit(e);
                s.advance(target, .04f);
                ASSERT_EQ(s.coatings().size(), 1);
                ASSERT_TRUE(s.patches().empty());
                const double held = s.inventory().skins;
                ASSERT_GT(held, 100);
                ASSERT_LT(held, 1000);
                EXPECT_NEAR(held + s.counters().dispersed, 2000, 1.e-6);
                const auto calls = target.skin->samples;
                s.advance(target, 0);
                EXPECT_EQ(target.skin->samples, calls);
                EXPECT_DOUBLE_EQ(held, s.inventory().skins);
                bool hanging = false;
                for (int i = 1; i < 4 * hz; ++i)
                {
                    target.skin->offset.y() = meter * i / hz;
                    s.beginFrame();
                    s.advance(target, 1.f / hz);
                    ASSERT_EQ(s.coatings().size(), 1);
                    const auto& c = s.counters();
                    EXPECT_DOUBLE_EQ(s.inventory().skins + c.filmDripped, held);
                    EXPECT_NEAR(s.inventory().total() + c.dispersed, 2000, 1.e-6);
                    EXPECT_EQ(s.coatings()[0].point.y(), target.skin->offset.y());
                    hanging |= !s.beads().empty();
                    for (auto& r : s.releases())
                    {
                        const auto* drop = s.find(r.drop);
                        ASSERT_NE(drop, nullptr);
                        ASSERT_EQ(s.coatings().front().lastDrop, drop->id);
                        ASSERT_EQ(s.coatings().front().pose.tips[s.coatings().front().lastTip].point, r.lip.point);
                        EXPECT_EQ(drop->emission, id);
                        EXPECT_NEAR(drop->position.y(), target.skin->offset.y(), .001);
                        EXPECT_NEAR(drop->velocity.y(), meter, .1);
                        EXPECT_LT(drop->velocity.z(), 0);
                        EXPECT_EQ(drop->displaced[0], 7);
                    }
                }
                EXPECT_TRUE(hanging);
                EXPECT_GT(s.counters().filmDrips, 5);
                EXPECT_GT(s.counters().filmDripped, 5);
                EXPECT_TRUE(s.patches().empty());
                for (int i = 0; i < 120; ++i)
                {
                    s.beginFrame();
                    s.advance(target, .1f);
                }
                EXPECT_TRUE(s.empty());
                EXPECT_NEAR(s.counters().dried + s.counters().dispersed, 2000, .00001);
            }
    }

    TEST(LiquidMotion, RewetTheSameSkinAndDropItsAnchorsOnReplacementOrUnload)
    {
        for (int mode = 0; mode < 3; ++mode)
        {
            WetTarget target;
            Simulation s;
            s.options.secondary = false;
            for (int i = 0; i < 5; ++i)
            {
                s.beginFrame();
                s.emit(parcel(500));
                s.advance(target, .05f);
                ASSERT_EQ(s.coatings().size(), 1);
                EXPECT_EQ(s.counters().bindings, i == 0 ? 1 : 0);
                EXPECT_LE(s.inventory().skins, s.coatings()[0].capacity() + .001f);
            }
            if (mode == 0)
                target.skin->present = false;
            else if (mode == 1)
                target.skin->offset.x() = 50 * meter;
            else
                s.unload(-meter, -meter, meter, meter);
            s.beginFrame();
            s.advance(target, .2f);
            EXPECT_TRUE(s.empty());
            EXPECT_EQ(s.inventory().total(), 0);
            EXPECT_EQ(s.counters().dispersed, 2500);
            EXPECT_EQ(target.skin.use_count(), 1);
        }
    }

    TEST(LiquidMotion, ARebuiltSurfaceResetsTheNeckAndCannotWetAnotherNearbyPiece)
    {
        struct Pieces : WetTarget
        {
            unsigned region = 0;
            std::shared_ptr<Skin> separated = std::make_shared<Skin>();
            std::shared_ptr<FilmBinding> bindFilm(const Hit& hit, float) const override
            {
                return hit.region ? separated : skin;
            }
            SweepHit sweep(const Vec& a, const Vec& b, float r, bool ignore, const Sweep& interval) const override
            {
                auto h = MovingPlanes::sweep(a, b, r, ignore, interval);
                h.region = region;
                return h;
            }
        } target;
        Simulation s;
        s.options.secondary = false;
        auto e = parcel(2000, 12);
        e.material = std::make_shared<Material>();
        s.beginFrame();
        s.emit(e);
        s.advance(target, .04f);
        ASSERT_EQ(s.coatings().size(), 1u);
        for (int i = 0; i < 100 && !s.coatings().front().lastDrop; ++i)
        {
            s.beginFrame();
            s.advance(target, .01f);
        }
        const auto free = s.coatings().front().lastDrop;
        ASSERT_TRUE(s.find(free));
        const double amount = s.inventory().skins;
        const double launch = s.coatings().front().birth;
        target.skin->revision = 1;
        target.skin->offset.y() = .07f * meter;
        s.beginFrame();
        s.advance(target, .01f);
        EXPECT_TRUE(s.find(free));
        EXPECT_EQ(s.counters().rebindings, 1u);
        ASSERT_EQ(s.coatings().size(), 1u);
        EXPECT_EQ(s.coatings().front().lastDrop, 0);
        EXPECT_EQ(s.coatings().front().birth, launch);
        EXPECT_EQ(s.inventory().skins, amount);
        for (const auto& v : s.coatings().front().velocities)
            EXPECT_EQ(v.length2(), 0);
        target.region = target.separated->region = 16;
        s.beginFrame();
        s.emit(e);
        s.advance(target, .04f);
        ASSERT_EQ(s.coatings().size(), 2u);
        EXPECT_NE(s.coatings()[0].pose.region, s.coatings()[1].pose.region);
        EXPECT_NE(s.coatings()[0].id, s.coatings()[1].id);
        target.separated->present = false;
        s.beginFrame();
        s.advance(target, .01f);
        ASSERT_EQ(s.coatings().size(), 1u);
        EXPECT_EQ(s.coatings().front().birth, launch);
        EXPECT_EQ(s.coatings().front().pose.region, 0);
        EXPECT_NEAR(s.inventory().total() + s.counters().dispersed, 4000, 1.e-6);
    }

    TEST(LiquidMotion, ASeparatedPieceCarriesOnlyItsShareOfAnExistingCoating)
    {
        for (int situation = 0; situation < 4; ++situation)
        {
            struct SplitTarget : WetTarget
            {
                std::shared_ptr<Skin> separated = std::make_shared<Skin>();
                std::shared_ptr<FilmBinding> bindFilm(const Hit& hit, float) const override
                {
                    return hit.region ? separated : skin;
                }
            } target;
            Simulation s;
            s.options.secondary = false;
            auto e = parcel(2000, 12);
            e.material = std::make_shared<Material>();
            s.emit(e);
            s.advance(target, .04f);
            ASSERT_EQ(s.coatings().size(), 1u);
            const auto prior = s.coatings().front();
            const auto removed = s.counters().lost(Loss::Removed);
            target.skin->revision = 1;
            target.separated->region = 8;
            target.separated->offset.y() = .18f * meter;
            target.skin->piece = { 8, prior.point + target.separated->offset, .32f };
            if (situation == 1)
                target.separated->present = false;
            if (situation == 2)
                target.skin->piece.share = 1.1f;
            if (situation == 3)
                target.separated->region = 4;
            s.beginFrame();
            s.advance(target, .01f);
            EXPECT_EQ(s.inventory().skins, prior.volume);
            if (situation)
            {
                EXPECT_EQ(s.coatings().size(), 1u);
                continue;
            }
            ASSERT_EQ(s.coatings().size(), 2u);
            const auto& a = s.coatings()[0];
            const auto& b = s.coatings()[1];
            EXPECT_EQ(a.id, prior.id);
            EXPECT_NE(a.id, b.id);
            EXPECT_EQ(a.emission, b.emission);
            EXPECT_EQ(b.pose.region, 8u);
            EXPECT_EQ(b.wetted, prior.wetted);
            EXPECT_NEAR(b.volume, prior.volume * .32, .0001);
            EXPECT_NEAR(a.draining + b.draining, prior.draining, .0001f);
            EXPECT_NEAR(a.capacity() + b.capacity(), prior.capacity(), .001f);
            for (unsigned k = 0; k < 4; ++k)
            {
                s.beginFrame();
                s.advance(target, .01f);
                ASSERT_EQ(s.coatings().size(), 2u);
            }
            const auto retained = b.volume;
            target.skin->present = false;
            s.beginFrame();
            s.advance(target, .01f);
            ASSERT_EQ(s.coatings().size(), 1u);
            EXPECT_EQ(s.inventory().skins, retained);
            EXPECT_NEAR(s.inventory().skins + s.counters().lost(Loss::Removed) - removed, prior.volume, .00001);
        }
    }

    TEST(LiquidMotion, TurningAwaySkipsOnlyTheMeshAndKeepsTheSameMovingOutlets)
    {
        struct Partial : WetTarget
        {
            bool visible = true;
            bool visibleFilm(const Vec&, float) const override { return visible; }
        } a, b;
        Simulation full, turning;
        auto e = parcel(2000, 12);
        e.material = std::make_shared<Material>();
        for (auto* s : { &full, &turning })
        {
            s->options.secondary = false;
            s->emit(e);
        }
        unsigned behind = 0;
        for (int frame = 0; frame < 220; ++frame)
        {
            b.visible = frame < 18 || frame > 161;
            a.skin->offset.y() = b.skin->offset.y() = .04f * meter * std::sin(frame * .05f);
            full.beginFrame();
            turning.beginFrame();
            full.advance(a, .016f);
            turning.advance(b, .016f);
            ASSERT_EQ(full.releases().size(), turning.releases().size());
            EXPECT_EQ(full.inventory().skins, turning.inventory().skins);
            for (std::size_t i = 0; i < full.releases().size(); ++i)
            {
                const auto* x = full.find(full.releases()[i].drop);
                const auto* y = turning.find(turning.releases()[i].drop);
                ASSERT_TRUE(x && y);
                EXPECT_EQ(x->velocity, y->velocity);
                EXPECT_EQ(x->position, y->position);
                EXPECT_EQ(x->volume, y->volume);
                behind += !b.visible;
            }
        }
        EXPECT_GT(behind, 4);
        EXPECT_EQ(a.skin->meshes, a.skin->samples);
        EXPECT_LT(b.skin->meshes, a.skin->meshes / 2);
        EXPECT_EQ(a.skin->samples, b.skin->samples);
    }

    TEST(LiquidMotion, CoatingDripsAndSplitPiecesInheritPerBlobEvaporation)
    {
        struct SplitTarget : WetTarget
        {
            std::shared_ptr<Skin> separated = std::make_shared<Skin>();
            std::shared_ptr<FilmBinding> bindFilm(const Hit& hit, float) const override
            {
                return hit.region ? separated : skin;
            }
        } fastTarget, slowTarget;
        Simulation sFast, sSlow;
        auto water = std::make_shared<Material>();
        auto fast = parcel(2000, 12);
        fast.material = water;
        fast.dryTime = 1.4f;
        auto slow = parcel(2000, 12);
        slow.material = water;
        slow.evaporationRate = .25f; // 12s / 0.25 = 48s
        sFast.options.secondary = false;
        sSlow.options.secondary = false;
        ASSERT_TRUE(sFast.emit(fast));
        ASSERT_TRUE(sSlow.emit(slow));

        bool sawFastDrip = false, sawSlowDrip = false;
        for (int frame = 0; frame < 45; ++frame)
        {
            sFast.beginFrame();
            sSlow.beginFrame();
            sFast.advance(fastTarget, .02f);
            sSlow.advance(slowTarget, .02f);
            for (const auto& r : sFast.releases())
                if (const auto* d = sFast.find(r.drop))
                {
                    EXPECT_NEAR(d->effectiveDryTime(), 1.4f, 1e-4f);
                    sawFastDrip = true;
                }
            for (const auto& r : sSlow.releases())
                if (const auto* d = sSlow.find(r.drop))
                {
                    EXPECT_NEAR(d->effectiveDryTime(), 48.f, 1e-4f);
                    sawSlowDrip = true;
                }
        }
        ASSERT_EQ(sFast.coatings().size(), 1u);
        ASSERT_EQ(sSlow.coatings().size(), 1u);
        EXPECT_NEAR(sFast.coatings().front().effectiveDryTime(), 1.4f, 1e-4f);
        EXPECT_NEAR(sSlow.coatings().front().effectiveDryTime(), 48.f, 1e-4f);
        EXPECT_TRUE(sawFastDrip && sawSlowDrip);

        // Split the slow coating and verify the detached piece inherits the same 48s dryTime.
        const auto prior = sSlow.coatings().front();
        ++slowTarget.skin->revision;
        slowTarget.separated->region = 8;
        slowTarget.separated->offset.y() = .18f * meter;
        slowTarget.skin->piece = { 8, prior.point + slowTarget.separated->offset, .32f };
        sSlow.beginFrame();
        sSlow.advance(slowTarget, .02f);
        ASSERT_EQ(sSlow.coatings().size(), 2u);
        EXPECT_NEAR(sSlow.coatings()[0].effectiveDryTime(), 48.f, 1e-4f);
        EXPECT_NEAR(sSlow.coatings()[1].effectiveDryTime(), 48.f, 1e-4f);

        // Advance past fast dryTime (total ~1.8s): fast coating dries cleanly while slow coatings remain wet.
        for (int frame = 0; frame < 50; ++frame)
        {
            sFast.beginFrame();
            sSlow.beginFrame();
            sFast.advance(fastTarget, .02f);
            sSlow.advance(slowTarget, .02f);
        }
        EXPECT_TRUE(sFast.coatings().empty());
        EXPECT_GT(sFast.counters().dried, 0.);
        EXPECT_EQ(sSlow.coatings().size(), 2u);
        EXPECT_GT(sSlow.coatings()[0].moisture(sSlow.time()), .5f);
    }

    TEST(LiquidMotion, ATransientRigidReceiverCanCarryBoundFilmWithoutAWorldStamp)
    {
        for (auto kind : { Surface::Prop, Surface::Door })
        {
            WetTarget target;
            target.receiver = kind;
            target.mass = kind == Surface::Prop ? .25f : 0;
            Simulation s;
            s.options.push = true;
            s.options.secondary = false;
            auto e = parcel(1000, 12);
            e.dryTime = 4;
            e.evaporationRate = 2;
            s.emit(e);
            s.advance(target, .04f);
            ASSERT_FALSE(s.contacts().empty());
            const auto& hit = s.contacts().front();
            ASSERT_EQ(hit.surface, kind);
            ASSERT_TRUE(hit.transient);
            EXPECT_EQ(hit.passing > 0, kind == Surface::Prop);
            ASSERT_EQ(s.coatings().size(), 1u);
            const auto& wet = s.coatings().front();
            EXPECT_EQ(wet.surface, kind);
            EXPECT_FLOAT_EQ(wet.effectiveDryTime(), 2.f);
            EXPECT_GT(wet.volume, 0);
            EXPECT_LT(wet.volume, 100);
            EXPECT_LE(wet.volume, hit.volume);
            EXPECT_TRUE(s.patches().empty());
            const auto retained = wet.volume;
            target.skin->offset.y() += .09f * meter;
            s.beginFrame();
            s.advance(target, .016f);
            ASSERT_EQ(s.coatings().size(), 1u);
            EXPECT_FLOAT_EQ(s.coatings().front().point.y(), target.skin->offset.y());
            target.skin->present = false;
            const auto removed = s.counters().lost(Loss::Removed);
            s.beginFrame();
            s.advance(target, .016f);
            EXPECT_TRUE(s.coatings().empty());
            EXPECT_NEAR(s.counters().lost(Loss::Removed) - removed, retained, .001);
            EXPECT_NEAR(s.inventory().total() + s.counters().dispersed, e.volume, .001);
        }
    }

    TEST(LiquidMotion, ACoatingCanLeaveLightWithoutLeavingAnyWater)
    {
        for (auto kind : { Surface::Actor, Surface::Ragdoll, Surface::Prop, Surface::Door })
        {
            WetTarget target;
            target.receiver = kind;
            Simulation s;
            s.options.secondary = false;
            auto e = parcel(2000, 12);
            auto m = std::make_shared<Material>();
            m->breakup = 0;
            m->wetness = 0;
            m->layerLife = 3;
            e.material = m;
            e.layer = Layer::Glow;
            e.dryTime = .2f;
            s.emit(e);
            s.advance(target, .04f);
            ASSERT_EQ(s.coatings().size(), 1u);
            const auto prior = s.inventory().skins;
            ASSERT_GT(prior, 0);
            EXPECT_GT(s.coatings().front().moisture(s.time()), .5f);
            for (int i = 0; i < 10; ++i)
            {
                s.beginFrame();
                s.advance(target, .05f);
            }
            ASSERT_EQ(s.coatings().size(), 1u);
            EXPECT_DOUBLE_EQ(s.inventory().skins, 0);
            EXPECT_DOUBLE_EQ(s.counters().dried, prior);
            EXPECT_TRUE(s.beads().empty());
            EXPECT_FLOAT_EQ(s.coatings().front().moisture(s.time()), 0);
            s.beginFrame();
            e.dryTime = 4;
            e.volume = 500;
            ASSERT_TRUE(s.emit(e));
            s.advance(target, .04f);
            EXPECT_GT(s.inventory().skins, 0);
            ASSERT_FALSE(s.coatings().empty());
            EXPECT_FLOAT_EQ(s.coatings().back().effectiveDryTime(), 4);
            s.options.layerOverride = Layer::None;
            s.beginFrame();
            s.advance(target, .04f);
            ASSERT_EQ(s.coatings().size(), 1u);
            EXPECT_DOUBLE_EQ(s.counters().dried, prior);
            EXPECT_NEAR(
                s.inventory().total() + s.counters().dried + s.counters().dispersed, s.counters().emitted, .001);
        }
    }

    TEST(LiquidMotion, AFullFilmAndAFullPuddleStayWetUntilTheLastStreamContact)
    {
        struct Target final : WetTarget
        {
            Hit cast(const Vec& a, const Vec& b, float r, bool) const override
            {
                if (a.x() + r < first && b.x() + r >= first)
                    return { receiver, { first, 0, 0 }, { -1, 0, 0 }, 7 };
                return {};
            }
        };
        for (auto kind : { Surface::Actor, Surface::Static, Surface::Door })
            for (float dry : { .1f, .5f })
                for (int hz : { 10, 30, 120 })
                {
                    SCOPED_TRACE(testing::Message() << "surface " << int(kind) << ", dry " << dry << ", rate " << hz);
                    Target target;
                    target.receiver = kind;
                    Simulation s;
                    s.options.secondary = false;
                    s.options.quality = Quality::High;
                    auto e = parcel(5000, 10);
                    e.shape = Shape::Stream;
                    e.dryTime = dry;
                    const float dt = 1.f / hz;
                    ASSERT_TRUE(s.start(e));
                    Id spot = 0;
                    double last = 0;
                    for (int i = 0; i < hz * 2; ++i)
                    {
                        s.beginFrame();
                        s.advance(target, dt);
                        auto hits = s.contacts();
                        for (const auto& c : hits)
                            last = std::max(last, c.time);
                        if (!last)
                            continue;
                        const bool flat = kind == Surface::Static;
                        ASSERT_EQ(flat ? s.patches().size() : s.coatings().size(), 1u);
                        const WetSpot& f = flat ? static_cast<const WetSpot&>(s.patches().front())
                                                : static_cast<const WetSpot&>(s.coatings().front());
                        if (!spot)
                            spot = f.id;
                        ASSERT_EQ(f.id, spot);
                        ASSERT_NEAR(f.wetted, last, 1.e-6);
                        ASSERT_DOUBLE_EQ(s.counters().dried, 0);
                        ASSERT_NEAR(s.inventory().total() + s.counters().dispersed, s.counters().emitted, .001);
                    }
                    ASSERT_GT(last, 1.94);
                    s.stop();
                    for (int i = 0; i < hz; ++i)
                    {
                        s.beginFrame();
                        s.advance(target, dt);
                        for (const auto& c : s.contacts())
                            last = std::max(last, c.time);
                        if (s.counters().dried)
                            break;
                    }
                    EXPECT_GE(s.time(), last + dry - .0001);
                    EXPECT_LE(s.time(), last + dry + dt + .0001);
                    EXPECT_GT(s.counters().dried, 0);
                    EXPECT_TRUE(s.patches().empty());
                    EXPECT_TRUE(s.coatings().empty());
                    EXPECT_NEAR(s.inventory().total() + s.counters().dried + s.counters().dispersed,
                        s.counters().emitted, .001);
                }
    }

    TEST(LiquidMotion, ADetachedAnchorCarriesItsSurfaceNormalAndKeepsABoundedFallback)
    {
        struct TurningTarget final : WetTarget
        {
            std::shared_ptr<Skin> separated = std::make_shared<Skin>();
            mutable unsigned attempts = 0;
            Vec expected;

            std::shared_ptr<FilmBinding> bindFilm(const Hit& hit, float) const override
            {
                if (!hit.region)
                    return skin;
                ++attempts;
                if (hit.region != 16 || (hit.normal - expected).length2() > 1.e-6f)
                    return {};
                return separated;
            }
        };
        for (const bool rotated : { false, true })
        {
            TurningTarget target;
            Simulation s;
            s.options.secondary = false;
            auto e = parcel(2000, 12);
            e.dryTime = 3;
            s.emit(e);
            s.advance(target, .04f);
            ASSERT_EQ(s.coatings().size(), 1u);
            const auto prior = s.coatings().front();
            target.skin->revision = 1;
            target.separated->region = 16;
            target.separated->offset.y() = .15f * meter;
            target.expected = rotated ? Vec(0, 1, 0) : prior.normal;
            auto& piece = target.skin->piece;
            piece = { 16, prior.point + target.separated->offset, .15f };
            piece.normal = Vec(0, 1, 0);
            s.beginFrame();
            s.advance(target, .01f);
            EXPECT_EQ(target.attempts, rotated ? 1u : 2u);
            EXPECT_EQ(s.counters().bindings, target.attempts);
            EXPECT_NEAR(s.inventory().skins, prior.volume, 1.e-6);
            ASSERT_EQ(s.coatings().size(), 2u);
            const auto& child = s.coatings().back();
            EXPECT_EQ(child.region, 16u);
            EXPECT_EQ(child.normal, target.expected);
            EXPECT_EQ(child.wetted, prior.wetted);
            EXPECT_EQ(child.effectiveDryTime(), prior.effectiveDryTime());
            EXPECT_DOUBLE_EQ(child.volume, prior.volume * piece.share);
        }
    }

    TEST(LiquidMotion, AStaleAnchorCanRetryOnlyOnTheSameVisiblePiece)
    {
        enum class Case
        {
            Bound,
            Moved,
            OtherPiece,
            Missing,
            TooFar
        };
        for (auto mode : { Case::Bound, Case::Moved, Case::OtherPiece, Case::Missing, Case::TooFar })
        {
            struct SplitTarget : WetTarget
            {
                std::shared_ptr<Skin> separated = std::make_shared<Skin>();
                mutable unsigned attempts = 0;
                std::shared_ptr<FilmBinding> bindFilm(const Hit& hit, float) const override
                {
                    if (!hit.region)
                        return skin;
                    ++attempts;
                    return separated;
                }
            } target;
            Simulation s;
            s.options.secondary = false;
            auto e = parcel(2000, 12);
            e.dryTime = 3;
            s.emit(e);
            s.advance(target, .04f);
            ASSERT_EQ(s.coatings().size(), 1u);
            const auto prior = s.coatings().front();
            target.skin->revision = 1;
            target.separated->region = mode == Case::OtherPiece ? 4 : 8;
            target.separated->offset.y() = .18f * meter;
            const Vec confirmed = prior.point + target.separated->offset;
            auto& piece = target.skin->piece;
            piece = { 8, confirmed, .32f };
            if (mode != Case::Bound)
                piece.point.x() += .30f * prior.size;
            if (mode != Case::Missing)
                piece.meshPoint = mode == Case::TooFar ? confirmed + Vec(0, 0, 2 * meter) : confirmed;
            s.beginFrame();
            s.advance(target, .01f);
            EXPECT_DOUBLE_EQ(s.inventory().skins, prior.volume);
            if (mode != Case::Bound && mode != Case::Moved)
            {
                EXPECT_EQ(s.coatings().size(), 1u);
                EXPECT_EQ(target.attempts, mode == Case::OtherPiece ? 2u : 1u);
                continue;
            }
            ASSERT_EQ(s.coatings().size(), 2u);
            const auto& child = s.coatings().back();
            EXPECT_EQ(child.point, confirmed);
            EXPECT_EQ(child.region, 8u);
            EXPECT_EQ(child.wetted, prior.wetted);
            EXPECT_EQ(child.effectiveDryTime(), prior.effectiveDryTime());
            EXPECT_DOUBLE_EQ(child.volume, prior.volume * piece.share);
            EXPECT_EQ(target.attempts, mode == Case::Moved ? 2u : 1u);
            EXPECT_EQ(s.counters().bindings, target.attempts);
        }
    }
}
