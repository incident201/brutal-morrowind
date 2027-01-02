#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include <components/liquid/experiment.hpp>
#include <components/misc/constants.hpp>

namespace
{
    using namespace Liquid;
    constexpr float meter = Constants::UnitsPerMeter;

    struct Room final : Scene
    {
        Surface floor = Surface::Static;
        bool wall = false;
        bool loaded = true;
        bool active(const Vec&) const override { return loaded; }
        Hit cast(const Vec& from, const Vec& to, float size, bool) const override
        {
            if (wall && to.y() + size > .18f * meter && from.y() < to.y())
                return { Surface::Static, { 0, .18f * meter, from.z() }, { 0, -1, 0 } };
            if (to.z() <= size && to.z() < from.z())
            {
                Vec p = from + (to - from) * ((from.z() - size) / (from.z() - to.z()));
                p.z() = 0;
                return { floor, p, { 0, 0, 1 } };
            }
            return {};
        }
    };
    const Aim straight{ { 0, 0, 2 * meter }, { 0, 1, 0 }, 2 };
    const Aim down{ { 0, 0, 2 * meter }, { 0, .6f, -.8f }, 2 };

    TEST(LiquidCommands, AWaterPlaneAcceptsADropRainAndPointSplash)
    {
        Room room;
        room.floor = Surface::Water;
        for (const char* command : { "drop 1000 1.5", "rain 30 1", "burst 500 .2", "stress 5 100" })
        {
            SCOPED_TRACE(command);
            Experiment x;
            x.execute(command, down);
            for (unsigned i = 0; i < 80; ++i)
                x.update(room, down, .016f, 0);
            const auto& s = x.simulation();
            EXPECT_GT(s.counters().emitted, 0);
            EXPECT_GT(s.counters().hits[static_cast<unsigned>(Surface::Water)], 0);
            EXPECT_EQ(s.inventory().surface(), 0);
        }
    }

    TEST(LiquidCommands, LargeBlobsRespectClearanceAndDoNotRaiseContinuousOrBurstLimits)
    {
        Room room;
        for (int litres : { 50, 100, 200, 1000 })
            for (const auto& command : { "drop " + std::to_string(litres * 1000) + " 1.25",
                     "throw " + std::to_string(litres * 1000) + " 8", "spawn " + std::to_string(litres * 1000) + " 1" })
            {
                SCOPED_TRACE(command);
                Experiment x;
                x.execute("seed 407", down);
                x.execute("set breakup 0", down);
                x.execute(command, down);
                auto& s = x.simulation();
                x.update(room, down, .005f, 0);
                ASSERT_EQ(s.drops().size(), 1);
                EXPECT_FLOAT_EQ(s.drops().front().size, radius(litres * 1000));
                EXPECT_NEAR(2 * s.drops().front().size / meter, .45708f * std::cbrt(litres / 50.f), .0001f);
                EXPECT_DOUBLE_EQ(s.counters().emitted, litres * 1000);
                x.execute("clear", down);
                x.execute("repeat", down);
                x.update(room, down, .005f, 0);
                EXPECT_DOUBLE_EQ(s.counters().emitted, litres * 1000);
            }
        Experiment x;
        x.execute("drop 50000 .2", down);
        EXPECT_FALSE(x.update(room, down, .016f, 0).empty());
        EXPECT_EQ(x.simulation().counters().emitted, 0);
        for (const char* command : { "drop 1000001", "throw 1000001 6", "spawn 1000001", "burst 10001", "spray 10001",
                 "stress 1 10001", "rain 3 10001", "stream 10001" })
        {
            EXPECT_THROW(x.execute(command, down), std::invalid_argument) << command;
        }
    }

    TEST(LiquidCommands, FilmReflectionAndTransmissionAreIndependent)
    {
        Experiment e;
        const auto& options = e.simulation().options;
        EXPECT_TRUE(options.reflection && options.refraction);
        EXPECT_NE(Experiment::help("reflection").find("reflection on|off"), std::string::npos);
        e.execute("reflection off", down);
        EXPECT_FALSE(options.reflection);
        EXPECT_TRUE(options.refraction);
        e.execute("refraction off", down);
        e.execute("reflection on", down);
        EXPECT_TRUE(options.reflection);
        EXPECT_FALSE(options.refraction);
        EXPECT_THROW(e.execute("reflection off extra", down), std::invalid_argument);
        EXPECT_TRUE(options.reflection);
    }

    TEST(LiquidCommands, StrictInput)
    {
        Experiment x;
        x.execute("seed 4294967295", straight);
        x.execute("stream 500", straight);
        const auto initial = x.execute("show", straight);
        for (auto args : { "throw 1", "throw 1 4 extra", "throw 1 0", "drop 1000001", "spray 3 6 181", "stress 101",
                 "stress -1", "stress 3.2", "spawn 1 inf", "rain nan", "rain 9999999999999999999", "set gravity 1,5",
                 "set drag -1", "set color 0 0 -1", "set color 0 0", "set fake 1", "set minRadius 21",
                 "set maxradius .01", "profile nope", "stop 1 extra", "clear extra", "layer glow extra",
                 "profile oil y", "quality med", "set viscosity nan", "stats on extra", "collision of", "seed -1",
                 "seed 4294967296", "debug all", "repeat", "throw 0.1 1e99", "set drag 1.5junk",
                 "set gravity +1", "set gravity 1e-9999", "set gravity 2e", "throw 1.2.3 2" })
        {
            EXPECT_THROW(x.execute(args, straight), std::invalid_argument) << args;
            EXPECT_EQ(initial, x.execute("show", straight));
            EXPECT_EQ(x.pending(), 1);
        }
        EXPECT_THROW(x.execute("throw 1 2", std::nullopt), std::invalid_argument);
        EXPECT_TRUE(x.update(Room{}, straight, 0, 0).empty());
        EXPECT_EQ(x.pending(), 1);
        EXPECT_TRUE(x.simulation().empty());
        x.execute("stop 1", straight);
        x.execute("stop 1", straight);
        EXPECT_TRUE(x.idle());
        EXPECT_FALSE(Experiment::help("set").empty());
    }

    TEST(LiquidCommands, FloatingPointTokensAreBoundedByTheInputView)
    {
        Experiment x;
        x.execute("set drag 0e-1", straight);
        x.execute("set gravity .5", straight);
        constexpr std::string_view command = "throw 2.5e2 1E+1trailing";
        x.execute(command.substr(0, command.find("trailing")), straight);
        x.update(Room{}, straight, .001f, 0);
        ASSERT_EQ(x.simulation().drops().size(), 1);
        const auto& drop = x.simulation().drops().front();
        EXPECT_DOUBLE_EQ(x.simulation().counters().emitted, 250);
        EXPECT_FLOAT_EQ(drop.material->gravity, .5f);
        EXPECT_FLOAT_EQ(drop.material->drag, 0.f);
    }

    TEST(LiquidCommands, RefractionOnlyChangesTheView)
    {
        Experiment x;
        x.execute("throw 250 10", straight);
        const auto initial = x.execute("show", straight);
        EXPECT_TRUE(x.simulation().options.refraction);
        x.execute("refraction off", straight);
        EXPECT_FALSE(x.simulation().options.refraction);
        EXPECT_THROW(x.execute("refraction none", straight), std::invalid_argument);
        x.execute("refraction on", straight);
        EXPECT_EQ(x.execute("show", straight), initial);
        EXPECT_EQ(x.pending(), 1);
    }

    TEST(LiquidCommands, PausedSnapshotAndReplay)
    {
        Experiment x;
        x.execute("seed auto", straight);
        x.execute("profile viscous", straight);
        x.execute("set color 1 .5 0", straight);
        x.execute("set mixGroup 12", straight);
        EXPECT_THROW(x.execute("set mixGroup 2.5", straight), std::invalid_argument);
        EXPECT_THROW(x.execute("set mixGroup 256", straight), std::invalid_argument);
        x.execute("throw 250 10", straight);
        const auto seed = x.seed();
        x.execute("profile oil", down);
        x.execute("seed 42", down);
        x.update(Room{}, down, 0, 0);
        ASSERT_TRUE(x.simulation().drops().empty());
        x.update(Room{}, down, .01f, 0);
        ASSERT_EQ(x.simulation().drops().size(), 1);
        const auto copy = x.simulation().drops()[0];
        EXPECT_NEAR(copy.position.y(), meter * .55f, .001f * meter);
        EXPECT_GT(copy.position.x(), .15f * meter);
        EXPECT_LT(copy.position.z(), straight.eye.z() - .18f * meter);
        EXPECT_LT(copy.velocity.x(), 0);
        EXPECT_NEAR(copy.velocity.length(), meter * 10.f, meter * .04f);
        EXPECT_EQ(copy.material->color, Vec(1, .5f, 0));
        EXPECT_EQ(copy.material->mixGroup, 12u);
        EXPECT_EQ(seed, copy.seed);
        x.execute("clear", down);
        x.execute("layer glow", down);
        x.execute("repeat", down);
        x.update(Room{}, straight, .01f, 0);
        ASSERT_EQ(x.simulation().drops().size(), 1);
        const auto repeated = x.simulation().drops()[0];
        EXPECT_EQ(repeated.material, copy.material);
        EXPECT_LT(repeated.velocity.z(), -5 * meter);
        EXPECT_EQ(repeated.seed, copy.seed);
        EXPECT_EQ(x.simulation().options.layerOverride, Layer::Glow);
        x.clear();
        EXPECT_TRUE(x.idle());
    }

    TEST(LiquidCommands, BlockedOrUnloaded)
    {
        Room room;
        Experiment x;
        for (auto command :
            { "throw 250 10", "spray 100 8", "stream 500 6", "spawn 100", "burst 200", "rain 100", "drop 100" })
        {
            room.wall = false;
            x.execute(command, straight);
            room.wall = true;
            if (std::string_view(command).starts_with("burst"))
                room.wall = false;
            EXPECT_FALSE(x.update(room, straight, .01f, 0).empty());
            EXPECT_TRUE(x.idle());
        }
        room.loaded = false;
        x.execute("throw 250 10", straight);
        EXPECT_FALSE(x.update(room, straight, .01f, 0).empty());
        EXPECT_TRUE(x.idle());
    }

    TEST(LiquidCommands, StreamFollowsTheFirstLiveView)
    {
        Experiment x;
        // A startup script can queue a jet before the camera reaches the loaded cell.
        auto loading = straight;
        loading.eye = {};
        x.execute("stream 500 6", loading);
        Room room;
        x.update(room, loading, 0, 0);
        ASSERT_EQ(x.pending(), 1);
        EXPECT_TRUE(x.update(room, down, .02f, 0).empty());
        const auto& sources = x.simulation().sources();
        ASSERT_EQ(sources.size(), 1);
        const auto& jet = sources.front().emission;
        EXPECT_LT((jet.position - down.eye).length(), .5f * meter);
        EXPECT_LT(jet.velocity.z(), -4 * meter);
        EXPECT_NEAR(jet.velocity.length(), 6 * meter, .001f);

        x.execute("clear", down);
        x.execute("stream 500 6", down);
        room.wall = true;
        EXPECT_FALSE(x.update(room, straight, .02f, 0).empty());
        EXPECT_TRUE(x.idle());
    }

    TEST(LiquidCommands, SourcesAndBudgets)
    {
        Experiment x;
        x.execute("profile water", straight);
        x.execute("stream 500", straight);
        x.execute("profile oil", straight);
        x.execute("rain 100", down);
        x.update(Room{}, straight, .05f, 0);
        const auto& s = x.simulation();
        ASSERT_EQ(s.sources().size(), 2);
        const auto origin = s.sources().front().emission.position - straight.eye;
        EXPECT_GT(origin * straight.direction, straight.nearClip);
        EXPECT_GT(-origin.z(), .85f * (origin * straight.direction));
        EXPECT_EQ(s.sources().front().emission.material->viscosity, profile("water")->viscosity);
        EXPECT_EQ(s.sources().back().emission.material->viscosity, profile("oil")->viscosity);
        x.execute("stop 1", straight);
        EXPECT_EQ(s.sources().size(), 1);
        x.execute("stop", straight);
        EXPECT_TRUE(s.sources().empty());
        EXPECT_FALSE(s.drops().empty());
        x.execute("clear", straight);
        for (unsigned i = 0; i < Limits::commands; ++i)
            x.execute("throw 250 10", straight);
        EXPECT_THROW(x.execute("throw 250 10", straight), std::runtime_error);
        x.clear();
        x.execute("stress 100", down);
        const auto feedback = x.update(Room{}, straight, .01f, 0);
        EXPECT_NE(feedback.find("100 accepted"), std::string::npos) << feedback;
        EXPECT_LE(s.counters().spheres, Limits::spheres);
        EXPECT_LE(s.counters().rays, Limits::rays);
        EXPECT_EQ(x.pending(), 0);
    }

    TEST(LiquidCommands, InitialFormIsIndependentOfVelocityAndFollowsTheNewViewOnRepeat)
    {
        Experiment x;
        const Aim front{ straight.eye, straight.direction, 2, { 1, 0, 0 } };
        const Aim turned{ straight.eye, { 1, 0, 0 }, 2, { 0, -1, 0 } };
        x.execute("form 3 side", front);
        x.execute("spawn 250 .8", front);
        x.execute("form auto", front);
        x.update(Room{}, turned, .01f, 0);
        ASSERT_EQ(x.simulation().drops().size(), 1);
        auto d = x.simulation().drops().front();
        EXPECT_GT(d.stretch, 1.8f);
        EXPECT_GT(d.axis.x(), .99f);
        EXPECT_LT(d.velocity.z(), 0.f);
        x.clear();
        x.execute("repeat", turned);
        x.update(Room{}, front, .01f, 0);
        ASSERT_EQ(x.simulation().drops().size(), 1);
        const auto repeated = x.simulation().drops().front();
        EXPECT_EQ(repeated.stretch, d.stretch);
        EXPECT_LT(repeated.axis.y(), -.99f);
        EXPECT_EQ(repeated.velocity, d.velocity);
        x.clear();
        x.execute("form .4 up", down);
        x.execute("drop 250 1", down);
        x.update(Room{}, front, .01f, 0);
        ASSERT_EQ(x.simulation().drops().size(), 1);
        EXPECT_LT(x.simulation().drops().front().stretch, .7f);
        EXPECT_GT(x.simulation().drops().front().axis.z(), .99f);
        x.clear();
        x.execute("form 1", front);
        x.execute("throw 250 10", front);
        x.update(Room{}, front, .001f, 0);
        ASSERT_EQ(x.simulation().drops().size(), 1);
        EXPECT_NEAR(x.simulation().drops().front().stretch, 1.f, .005f);
        x.clear();
        x.execute("form auto", front);
        x.execute("throw 250 10", front);
        x.update(Room{}, front, .001f, 0);
        ASSERT_EQ(x.simulation().drops().size(), 1);
        EXPECT_GT(x.simulation().drops().front().stretch, 1.5f);
    }

    TEST(LiquidCommands, FormValidationAndClearance)
    {
        Experiment x;
        x.execute("form 4 forward", straight);
        for (auto args : { "form", "form banana", "form 1 ups", "form .399", "form 4.1", "form nan", "form 0",
                 "form auto side", "form 2 side 1" })
        {
            EXPECT_THROW(x.execute(args, straight), std::invalid_argument) << args;
            EXPECT_NE(x.execute("show", straight).find("form 4 forward"), std::string::npos);
        }
        Room room;
        room.wall = true;
        x.execute("spawn 1000 .11", straight);
        EXPECT_FALSE(x.update(room, straight, .01f, 0).empty());
        EXPECT_TRUE(x.simulation().empty());
        x.execute("deformation off", straight);
        x.execute("spawn 1000 .11", straight);
        EXPECT_TRUE(x.update(room, straight, .01f, 0).empty());
        ASSERT_EQ(x.simulation().drops().size(), 1);
        EXPECT_EQ(x.simulation().drops().front().stretch, 1.f);
    }

    TEST(LiquidCommands, BatchPreservesEveryPrimaryAcrossLongFrames)
    {
        for (const int rate : { 60, 30, 24, 15, 10, 5 })
        {
            SCOPED_TRACE(rate);
            Experiment x;
            x.execute("seed 407", straight);
            x.execute("set breakup 0", straight);
            x.execute("secondary off", straight);
            for (unsigned i = 0; i < Limits::commands; ++i)
                x.execute("throw 250 10", straight);
            const auto& s = x.simulation();
            double primary = 0;
            unsigned contacts = 0;
            for (int i = 0; i < rate; ++i)
            {
                ASSERT_TRUE(x.update(Room{}, straight, 1.f / rate, 0).empty());
                ASSERT_LE(s.counters().spheres, Limits::spheres);
                for (const auto& hit : s.contacts())
                    if (!hit.generation)
                    {
                        ++contacts;
                        primary += hit.volume;
                    }
                ASSERT_NEAR(primary + s.flying(), Limits::commands * 250, 1.e-4);
            }
            EXPECT_EQ(contacts, Limits::commands);
            EXPECT_EQ(primary, Limits::commands * 250);
        }
    }

    TEST(LiquidCommands, SweepSaturationPreservesAndRotatesPendingBulk)
    {
        Simulation s;
        const Room scene;
        auto material = std::make_shared<Material>();
        material->breakup = 0;
        s.options.secondary = false;
        constexpr unsigned n = 2 * Limits::spheres + 5;
        for (unsigned i = 0; i < n; ++i)
            ASSERT_NE(s.emit({ straight.eye, straight.direction * meter, 250, material }), 0);
        const auto initial = s.drops().front().position;
        s.beginFrame();
        for (unsigned i = 0; i < Limits::spheres; ++i)
            s.cast(scene, straight.eye, straight.eye + straight.direction, 1, true);
        s.advance(scene, .05f);
        ASSERT_EQ(s.drops().size(), n);
        for (const auto& d : s.drops())
        {
            EXPECT_EQ(d.position, initial);
            EXPECT_EQ(d.age, 0);
        }
        for (unsigned i = 0; i < 3; ++i)
        {
            s.beginFrame();
            s.advance(scene, .05f);
            ASSERT_LE(s.counters().spheres, Limits::spheres);
            ASSERT_EQ(s.drops().size(), n);
        }
        for (const auto& d : s.drops())
            EXPECT_GT(d.position.y(), initial.y());
        EXPECT_EQ(s.counters().dispersed, 0);
        EXPECT_EQ(s.flying(), n * 250);
        unsigned hits = 0;
        for (int i = 0; i < 90; ++i)
        {
            s.beginFrame();
            s.advance(scene, .05f);
            for (const auto& hit : s.contacts())
                if (!hit.generation)
                    ++hits;
            ASSERT_LE(s.counters().spheres, Limits::spheres);
        }
        EXPECT_EQ(hits, n);
    }

    TEST(LiquidCommands, PerEmissionDryAndEvapCommandsApplyWithoutMutatingProfile)
    {
        Experiment x;
        Room room;
        x.execute("profile water", straight);
        x.execute("dry 3.5", straight);
        x.execute("evap 2", straight);
        EXPECT_NE(x.execute("show", straight).find("dry 3.5 s"), std::string::npos);
        EXPECT_NE(x.execute("show", straight).find("evap 2 x"), std::string::npos);
        x.execute("spawn 250 1.5", straight);
        x.execute("dry auto", straight);
        x.execute("evap auto", straight);
        x.execute("spawn 250 1.5", straight);
        EXPECT_TRUE(x.update(room, straight, .01f, 0).empty());
        ASSERT_EQ(x.simulation().drops().size(), 2u);
        EXPECT_EQ(x.simulation().drops()[0].material, x.simulation().drops()[1].material);
        EXPECT_NEAR(x.simulation().drops()[0].effectiveDryTime(), 1.75f, 1e-4f);
        EXPECT_NEAR(x.simulation().drops()[1].effectiveDryTime(), 12.f, 1e-4f);
        EXPECT_THROW(x.execute("dry 0", straight), std::invalid_argument);
        EXPECT_THROW(x.execute("evap 0", straight), std::invalid_argument);
    }

    TEST(LiquidCommands, InvalidDryingCommandLeavesTheRecipeUnchanged)
    {
        Experiment x;
        x.execute("dry 2", straight);
        x.execute("evap .5", straight);
        const auto initial = x.execute("show", straight);
        for (auto args : { "dry 3 typo", "evap 4 typo", "dry auto x", "evap auto x", "dry nan", "evap 0" })
        {
            EXPECT_THROW(x.execute(args, straight), std::invalid_argument);
            EXPECT_EQ(initial, x.execute("show", straight)) << args;
        }
    }

    TEST(LiquidCommands, StockWaterRatesAreCapturedAndOnlyAppliedOnce)
    {
        Experiment x;
        x.execute("profile water", straight);
        x.execute("evap 5", straight);
        x.execute("throw 250 10", straight);
        x.execute("evap 0.4", straight);
        x.execute("repeat", straight);
        x.execute("throw 250 10", straight);
        x.execute("evap auto", straight);
        x.update(Room{}, straight, .01f, 0);
        const auto drops = x.simulation().drops();
        ASSERT_EQ(drops.size(), 3u);
        EXPECT_FLOAT_EQ(drops[0].effectiveDryTime(), 2.4f);
        EXPECT_FLOAT_EQ(drops[1].effectiveDryTime(), 2.4f);
        EXPECT_FLOAT_EQ(drops[2].effectiveDryTime(), 30.f);
    }

    TEST(LiquidCommands, APointBurstAttachesToTheSameMovingSurfaceAsAThrow)
    {
        struct Skin final : FilmBinding
        {
            Hit target;
            explicit Skin(Hit p)
                : target(p)
            {
            }
            std::optional<FilmPose> sample(bool) override
            {
                FilmPose result;
                result.centre = target.point;
                result.region = target.region;
                result.tips.fill(target);
                return result;
            }
            std::span<const FilmVertex> vertices() const override { return {}; }
            std::span<const std::uint16_t> indices() const override { return {}; }
        };
        struct SceneWithSkin final : Scene
        {
            Surface receiver = Surface::Actor;
            bool active(const Vec&) const override { return true; }
            Hit cast(const Vec& from, const Vec& to, float, bool) const override
            {
                if (from.y() <= meter && to.y() >= meter)
                    return { receiver, Vec(0, meter, 2 * meter), Vec(0, -1, 0), 17, 8 };
                return {};
            }
            std::shared_ptr<FilmBinding> bindFilm(const Hit& h, float) const override
            {
                return std::make_shared<Skin>(h);
            }
        } model;
        for (auto surface : { Surface::Actor, Surface::Ragdoll })
            for (bool splash : { false, true })
            {
                model.receiver = surface;
                Experiment x;
                x.execute("profile water", straight);
                x.execute("dry 3", straight);
                x.execute("evap 2", straight);
                x.execute("seed 407", straight);
                if (!splash)
                    x.execute("secondary off", straight);
                x.execute("burst 2000 10", straight);
                const auto& s = x.simulation();
                ASSERT_TRUE(x.update(model, straight, .01f, 0).empty());
                ASSERT_FALSE(s.contacts().empty());
                EXPECT_EQ(s.contacts()[0].receiver, 17u);
                EXPECT_EQ(s.contacts()[0].region, 8u);
                EXPECT_TRUE(s.contacts()[0].transient);
                EXPECT_EQ(s.counters().pushes, 0u);
                EXPECT_TRUE(s.patches().empty());
                EXPECT_TRUE(s.crowns().empty());
                ASSERT_EQ(s.coatings().size(), 1u);
                EXPECT_EQ(s.coatings().front().pose.region, 8u);
                EXPECT_FLOAT_EQ(s.coatings().front().effectiveDryTime(), 1.5f);
                EXPECT_GT(s.inventory().skins, 100.);
                EXPECT_NEAR(s.inventory().total() + s.counters().dispersed, 2000., .001);
                if (splash)
                {
                    EXPECT_LT(s.counters().lost(Loss::Residue), .01);
                }
                for (int i = 0; i < 100; ++i)
                    x.update(model, straight, .02f, 0);
                EXPECT_TRUE(s.coatings().empty());
                EXPECT_NEAR(s.inventory().total() + s.counters().dried + s.counters().dispersed, 2000., .001);
            }
    }

    TEST(LiquidCommands, PointBurstPicksVisibleItemBeforeWallWithoutEnablingPush)
    {
        struct Partition final : Scene
        {
            bool active(const Vec&) const override { return true; }
            Hit cast(const Vec&, const Vec&, float, bool) const override
            {
                return { Surface::Static, { 0, 4 * meter, 2 * meter }, { 0, -1, 0 }, 9 };
            }
            SweepHit sweep(const Vec& from, const Vec& to, float r, bool ignore, const Sweep& s) const override
            {
                EXPECT_TRUE(ignore);
                EXPECT_TRUE(s.pickItems);
                EXPECT_FALSE(s.push);
                EXPECT_EQ(s.dt, 0);
                EXPECT_EQ(r, 0);
                EXPECT_NEAR(to.y(), 4 * meter, .2f);
                return { { Surface::Prop, { 0, 2 * meter, 2 * meter }, { 0, -1, 0 }, 6 } };
            }
        } room;
        Experiment x;
        x.execute("secondary off", straight);
        x.execute("burst 250", straight);
        EXPECT_TRUE(x.update(room, straight, .01f, 0).empty());
        auto& sim = x.simulation();
        ASSERT_EQ(sim.contacts().size(), 1u);
        EXPECT_EQ(sim.contacts().front().receiver, 6u);
        EXPECT_EQ(sim.counters().pushes, 0u);
        EXPECT_EQ(sim.counters().rays, 2u);
        EXPECT_TRUE(sim.patches().empty());
    }

    TEST(LiquidCommands, ALooseProxyCannotShortenThePickBeforeTheVisibleMesh)
    {
        struct Proxy final : Scene
        {
            bool open = false;
            bool active(const Vec&) const override { return true; }
            Hit cast(const Vec&, const Vec&, float, bool) const override
            {
                return { Surface::Prop, { 0, 100, 0 }, { 0, -1, 0 }, 3 };
            }
            SweepHit sweep(const Vec&, const Vec& to, float size, bool ignore, const Sweep& s) const override
            {
                EXPECT_TRUE(ignore);
                EXPECT_TRUE(s.pickItems);
                EXPECT_FALSE(s.push);
                EXPECT_EQ(s.dt, 0);
                EXPECT_EQ(size, 0);
                const float y = open ? 210 : 104;
                if (to.y() < y)
                    return {};
                return { { open ? Surface::Static : Surface::Prop, { 0, y, 0 }, { 0, -1, 0 }, open ? 4u : 3u } };
            }
        } scene;
        Simulation s;
        for (const bool open : { false, true })
        {
            scene.open = open;
            s.beginFrame();
            const auto hit = s.pick(scene, {}, { 0, 450, 0 });
            EXPECT_EQ(hit.surface, open ? Surface::Static : Surface::Prop);
            EXPECT_EQ(hit.receiver, open ? 4u : 3u);
            EXPECT_EQ(s.counters().rays, 3u);
        }
        // No additional intersection may escape the shared per-frame cap.
        s.beginFrame();
        for (unsigned i = 0; i < Limits::rays - 2; ++i)
            s.cast(scene, {}, { 0, 1, 0 }, 0, true);
        EXPECT_EQ(s.pick(scene, {}, { 0, 450, 0 }).surface, Surface::Budget);
        EXPECT_EQ(s.counters().rays, Limits::rays);
    }
}
