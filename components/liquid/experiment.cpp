#include "experiment.hpp"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <format>
#include <limits>
#include <locale>
#include <numbers>
#include <sstream>
#include <stdexcept>

#include <components/misc/constants.hpp>
#include <components/misc/strings/algorithm.hpp>

namespace Liquid
{
    namespace
    {
        constexpr float meter = Constants::UnitsPerMeter;
        constexpr std::string_view qualityNames[]{ "auto", "low", "medium", "high" };
        constexpr std::string_view axisNames[]{ "up", "side", "forward" };
        constexpr std::string_view debugNames[]{ "off", "on", "flow" };
        struct Switch
        {
            std::string_view name;
            bool Options::*flag;
        };
        constexpr Switch switches[]{ { "collision", &Options::collision }, { "deformation", &Options::deformation },
            { "secondary", &Options::secondary }, { "surface", &Options::surface }, { "decals", &Options::decals },
            { "render", &Options::render }, { "refraction", &Options::refraction },
            { "reflection", &Options::reflection }, { "push", &Options::push } };

        struct Usage
        {
            std::string_view name, args;
        };
        constexpr Usage commands[]{
            { "on", "" },
            { "off", "" },
            { "help", "[command]" },
            { "clear", "" },
            { "repeat", "" },
            { "throw", "<ml> <speed m/s>" },
            { "spawn", "<ml> [distance m=1.5]" },
            { "drop", "<ml> [height m=1]" },
            { "form", "auto | <length/width 0.4..4> [up|side|forward] (spawn, drop, throw)" },
            { "burst", "<ml> [speed m/s=10]" },
            { "spray", "<ml> [speed m/s=8] [degrees=spread]" },
            { "stream", "<ml/s 1..10000> [speed m/s=6]" },
            { "rain", "<drops/s 1..1000> [ml=1]" },
            { "stop", "[source id]" },
            { "stress", "<1..100> [ml=250]" },
            { "bind", "<free key|off>" },
            { "profile", "water|viscous|oil|slime|opaque|luminous" },
            { "dry", "auto | <seconds 0.1..600> (per-emission override)" },
            { "evap", "auto | <rate 0.05..20> (evaporation speed multiplier)" },
            { "show", "" },
            { "seed", "auto|0..4294967295" },
            { "quality", "auto|low|medium|high" },
            { "layer", "glow|off" },
            { "debug", "on|flow|off" },
            { "stats", "[on|off]" },
            { "set", "<parameter> <value> or color <r> <g> <b>" },
        };

        // Floating-point from_chars is missing from some supported libc++
        // versions. Parse just the console token, with a locale-independent
        // decimal point. In particular, never turn an underflow into "off".
        bool parseNumber(std::string_view word, float& value)
        {
            std::istringstream input{ std::string(word) };
            input.imbue(std::locale::classic());
            input >> std::noskipws >> value;
            if (!input || !input.eof() || word.starts_with('+'))
                return false;
            const auto significand = word.substr(0, word.find_first_of("eE"));
            return value != 0.f || significand.find_first_of("123456789") == std::string_view::npos;
        }

        template <class T>
        bool parseNumber(std::string_view word, T& value)
        {
            const auto [end, error] = std::from_chars(word.data(), word.data() + word.size(), value);
            return error == std::errc{} && end == word.data() + word.size();
        }

        struct Args
        {
            std::string_view text;
            std::string_view take()
            {
                const auto n = text.find_first_of(" \t");
                auto word = text.substr(0, n);
                const auto end = text.find_first_not_of(" \t", n);
                text = end == text.npos ? std::string_view{} : text.substr(end);
                return word;
            }
            void end() const
            {
                if (!text.empty())
                    throw std::invalid_argument("Extra argument. See liq help");
            }
            template <class T>
            T number(T min, T max, std::string_view name)
            {
                const auto word = take();
                if (word.empty())
                    throw std::invalid_argument(std::format("Missing {}", name));
                T value{};
                if (!parseNumber(word, value) || !(value >= min && value <= max))
                    throw std::invalid_argument(std::format("Expected {} in [{}, {}]", name, min, max));
                return value;
            }
            bool toggle()
            {
                const auto word = take();
                end();
                if (word != "on" && word != "off")
                    throw std::invalid_argument("Expected on or off");
                return word == "on";
            }
        };

        bool settable(const Hit& h, const Vec& eye)
        {
            if (h.surface == Surface::Water)
                return eye.z() > h.point.z();
            return h.surface != Surface::None && h.surface < Surface::Water;
        }

        bool supportingSurface(const Scene& scene, const Hit& h)
        {
            return h.surface == Surface::Static || h.surface == Surface::Terrain || h.surface == Surface::Water
                || (h.surface == Surface::Prop && h.receiver && scene.supportPose(h));
        }

        std::string_view toggleName(bool on)
        {
            return on ? "on" : "off";
        }
    }

    Experiment::Experiment()
        : mSequence(static_cast<std::uint32_t>(std::chrono::steady_clock::now().time_since_epoch().count()))
    {
        mPending.reserve(Limits::commands);
        mSimulation.options.push = true;
    }

    void Experiment::clear()
    {
        mPending.clear();
        mSimulation.clear();
    }

    void Experiment::unload(float minX, float minY, float maxX, float maxY)
    {
        std::erase_if(mPending, [&](const Command& cmd) {
            const auto& p = cmd.aim.eye;
            return p.x() >= minX && p.x() < maxX && p.y() >= minY && p.y() < maxY;
        });
        mSimulation.unload(minX, minY, maxX, maxY);
    }

    std::string Experiment::help(std::string_view command)
    {
        std::string result;
        for (const auto& usage : commands)
            if (command.empty() || command == usage.name)
                result += std::format("liq {} {}\n", usage.name, usage.args);
        for (const auto& sw : switches)
            if (command.empty() || command == sw.name)
                result += std::format("liq {} on|off\n", sw.name);
        if (result.empty())
            throw std::invalid_argument("Unknown command. See liq help");
        if (command == "set")
        {
            result
                += "color 0..1 sRGB, minRadius <= maxRadius\nmixGroup 0..255 (0 keeps distinct materials separate)\n";
            for (const auto& p : parameters())
                result += std::format("{} {}..{} {}\n", p.name, p.min, p.max, p.unit);
        }
        result += std::format(
            "0.1..{} ml ({} for spawn/drop/throw), 0 < speed <= 40 m/s, 0.1..30 m, 0..180 deg. "
            "Use a decimal point.",
            Emission::maxVolume(Shape::Burst), Emission::maxVolume(Shape::Blob));
        return result;
    }

    std::string Experiment::show() const
    {
        const auto& m = *mMaterial;
        const auto& o = mSimulation.options;
        std::string out = std::format("{}  seed {}{}  quality {}  layer {}  debug {}  stats {}\ncolor {} {} {} sRGB",
            mName, mSeed ? "" : "auto / last ", seed(), qualityNames[static_cast<unsigned>(o.quality)],
            o.layerOverride == Layer::Glow ? "glow" : "off", debugNames[static_cast<unsigned>(o.debug)],
            toggleName(mOverlay), m.color.x(), m.color.y(), m.color.z());
        out += std::format("\nmixGroup {}", m.mixGroup);
        for (const auto& p : parameters())
            out += std::format("\n{} {} {}", p.name, m.*p.member, p.unit);
        for (const auto& sw : switches)
            out += std::format("\n{} {}", sw.name, toggleName(o.*sw.flag));
        out += mForm.aspect ? std::format("\nform {} {}", mForm.aspect, axisNames[mForm.axis]) : "\nform auto";
        out += mDryTime > 0 ? std::format("\ndry {} s", mDryTime) : "\ndry auto";
        out += mEvaporationRate != 1.f ? std::format("\nevap {} x", mEvaporationRate) : "\nevap auto";
        for (const auto& s : mSimulation.sources())
            out += std::format("\nsource {} {} {}", s.id, s.emission.shape == Shape::Rain ? "rain" : "stream",
                s.enabled ? "active" : "blocked");
        for (const auto& p : mPending)
            if (p.source)
                out += std::format("\nsource {} pending", p.source);
        return out;
    }

    std::string Experiment::stats() const
    {
        const auto& s = mSimulation;
        const auto& c = s.counters();
        const auto water = s.inventory();
        std::string result = std::format(
            "{} drops, {} spray, {} mist, {} links, {} crowns, {} sources, {} pending\n"
            "{} pools / {} marks, {} merged / {} evicted, {} flow samples\n"
            "{:.1f} ml emitted, {:.1f} flying, {:.1f} on surfaces, {:.1f} dried, {:.1f} dispersed, {:.1f} rejected\n"
            "{} spheres, {} rays ({} support), {:.3f} ms, {} query limits\n"
            "Contacts (static / terrain / door / prop / actor / ragdoll / water / invalid)",
            s.drops().size(), s.fine().size(), s.mist().size(), s.links().size(), s.crowns().size(), s.sources().size(),
            pending(), s.patches().size(), s.marks().size(), c.merged, c.evicted, c.flowSamples, c.emitted,
            water.airborne, water.surface(), c.dried, c.dispersed, c.rejected, c.spheres, c.rays, c.support, c.queryMs,
            c.sphereLimit + c.rayLimit + c.supportLimit);
        for (std::size_t i = 1; i <= static_cast<unsigned>(Surface::Invalid); ++i)
            result += std::format(" {}", c.hits[i]);
        result += std::format("\n{} bends, {} hanging, {} detached ({:.2f} ml), {} over budget", c.wraps,
            s.beads().size(), c.drips, c.dripped, c.beadLimit);
        result += std::format(
            "\n{} edge cuts ({:.1f} ml passed), {} pushes ({:.1f} ml carried)", c.cuts, c.passed, c.pushes, c.carried);
        result += std::format(
            "\nSurface ml   {:.2f} pools (incl. {:.2f} hanging), {:.2f} marks, {:.2f} pending"
            "\nDispersed ml   {:.2f} mist, {:.2f} limits, {:.2f} removed, {:.2f} residue, {:.2f} immersed"
            "\nBalance error {:.6f} ml, {} coalesced splashes",
            water.pools, water.attached, water.marks, water.pending, c.lost(Loss::Mist), c.lost(Loss::Budget),
            c.lost(Loss::Removed), c.lost(Loss::Residue), c.lost(Loss::Immersed),
            water.total() + c.dried + c.dispersed - c.emitted, c.coalesced);
        result += std::format("\n{} moving films, {:.2f} ml retained, {} drops released ({:.2f} ml)",
            s.coatings().size(), water.skins, c.filmDrips, c.filmDripped);
        return result;
    }

    std::string Experiment::execute(std::string_view args, std::optional<Aim> aim)
    {
        if (args.size() > 256)
            throw std::invalid_argument("Liquid command too long");
        Args in{ args };
        const auto key = in.take();
        auto& options = mSimulation.options;
        if (key == "stats")
        {
            if (!in.text.empty())
                mOverlay = in.toggle();
            return stats();
        }
        if (key == "show")
        {
            in.end();
            return show();
        }
        if (key == "clear")
        {
            in.end();
            clear();
            return "Liquid cleared";
        }
        if (key == "stop")
        {
            const Id source = in.text.empty() ? 0 : in.number<Id>(1, std::numeric_limits<Id>::max(), "source");
            in.end();
            std::erase_if(mPending, [source](const Command& p) { return p.source && (!source || p.source == source); });
            mSimulation.stop(source);
            return "Liquid source stopped";
        }
        for (const auto& sw : switches)
            if (key == sw.name)
            {
                options.*sw.flag = in.toggle();
                return std::string(args);
            }
        if (key == "form")
        {
            FormSetting form;
            if (in.text != "auto")
            {
                form.aspect = in.number(BlobForm::minAspect, BlobForm::maxAspect, "length/width");
                if (!in.text.empty())
                {
                    const auto axis = std::ranges::find(axisNames, in.take());
                    if (axis == std::end(axisNames))
                        throw std::invalid_argument(help(key));
                    form.axis = FormSetting::Axis(axis - axisNames);
                }
                in.end();
            }
            mForm = form;
            return std::string(args);
        }
        if (key == "dry" || key == "evap")
        {
            const bool duration = key == "dry";
            float value = duration ? 0.f : 1.f;
            if (in.text == "auto")
                in.take();
            else if (duration)
                value = in.number(Material::minDryTime, Material::maxDryTime, key);
            else
                value = in.number(Material::minEvaporationRate, Material::maxEvaporationRate, key);
            in.end();
            if (duration)
                mDryTime = value;
            else
                mEvaporationRate = value;
            return std::string(args);
        }
        if (key == "profile")
        {
            const auto name = in.take();
            in.end();
            const auto material = profile(name);
            if (!material)
                throw std::invalid_argument(help(key));
            mMaterial = std::make_shared<const Material>(*material);
            mName = name;
            return std::string(args);
        }
        if (key == "set")
        {
            Material m = *mMaterial;
            const auto name = in.take();
            if (name == "color")
            {
                for (int i = 0; i < 3; ++i)
                    m.color[i] = in.number(0.f, 1.f, "sRGB");
            }
            else if (Misc::StringUtils::ciEqual(name, "mixGroup"))
                m.mixGroup = in.number(0u, 255u, "mixGroup");
            else
            {
                const auto params = parameters();
                const auto it = std::ranges::find_if(
                    params, [&](const Parameter& p) { return Misc::StringUtils::ciEqual(name, p.name); });
                if (it == params.end())
                    throw std::invalid_argument("Unknown material setting. See liq help set");
                m.*it->member = in.number(it->min, it->max, it->name);
            }
            in.end();
            if (!m.valid())
                throw std::invalid_argument("Expected minRadius <= maxRadius");
            mMaterial = std::make_shared<const Material>(m);
            return std::string(args);
        }
        if (key == "seed")
        {
            std::optional<std::uint32_t> seed;
            if (in.text == "auto")
                in.take();
            else
                seed = in.number<std::uint32_t>(0, std::numeric_limits<std::uint32_t>::max(), "seed");
            in.end();
            mSeed = seed;
            return std::string(args);
        }
        if (key == "layer" || key == "quality" || key == "debug")
        {
            const auto value = in.take();
            in.end();
            if (key == "layer" && (value == "glow" || value == "off"))
                options.layerOverride = value == "glow" ? Layer::Glow : Layer::None;
            else if (key == "quality" && std::ranges::find(qualityNames, value) != std::end(qualityNames))
                options.quality = Quality(std::ranges::find(qualityNames, value) - qualityNames);
            else if (key == "debug" && std::ranges::find(debugNames, value) != std::end(debugNames))
                options.debug = Debug(std::ranges::find(debugNames, value) - debugNames);
            else
                throw std::invalid_argument(help(key));
            return std::string(args);
        }
        if (!aim || !(aim->direction.normalize() > .5f))
            throw std::invalid_argument("Liquid emission requires an active game and camera");
        if (mPending.size() >= Limits::commands)
            throw std::runtime_error("Liquid command queue full");

        Recipe recipe{};
        auto& e = recipe.emission;
        const auto volume = [&] { return in.number(.1f, Emission::maxVolume(e.shape), "ml"); };
        const auto speed = [&](float fallback) {
            return in.text.empty() && fallback > 0 ? fallback : in.number(.001f, 40.f, "m/s");
        };
        float v = 0;
        bool continuous = false;
        if (key == "repeat")
        {
            if (!mLast)
                throw std::invalid_argument("No liquid emission to repeat");
            recipe = *mLast;
            v = e.velocity.length() / meter;
        }
        else if (key == "stress")
        {
            recipe.action = Action::Stress;
            recipe.count = in.number<unsigned>(1, Limits::bursts, "bursts");
            e.shape = Shape::Burst;
            e.volume = in.text.empty() ? 250 : volume();
            v = 10;
            if (std::ranges::any_of(mPending, [](const Command& p) { return p.recipe.action == Action::Stress; }))
                throw std::runtime_error("One stress request per frame");
        }
        else if (key == "stream" || key == "rain")
        {
            continuous = true;
            if (key == "stream")
            {
                recipe.action = Action::Stream;
                e.shape = Shape::Stream;
                e.volume = in.number(1.f, Emission::maxVolume(e.shape), "ml/s");
                v = speed(6);
            }
            else
            {
                recipe.action = Action::Rain;
                e.shape = Shape::Rain;
                e.rate = in.number(1.f, 1000.f, "drops/s");
                e.volume = in.text.empty() ? 1 : volume();
                recipe.distance = 2.f;
            }
            if (mSimulation.sources().size()
                    + std::ranges::count_if(mPending, [](const Command& p) { return p.source != 0; })
                >= Limits::sources)
                throw std::runtime_error("Liquid source limit reached");
        }
        else if (key == "spawn" || key == "drop")
        {
            recipe.action = key == "spawn" ? Action::Spawn : Action::Drop;
            e.volume = volume();
            recipe.distance = in.text.empty() ? (key == "spawn" ? 1.5f : 1.f) : in.number(.1f, 30.f, "metres");
        }
        else if (key == "burst" || key == "spray" || key == "throw")
        {
            recipe.action = key == "burst" ? Action::Burst : key == "spray" ? Action::Spray : Action::Throw;
            e.shape = key == "burst" ? Shape::Burst : key == "spray" ? Shape::Cone : Shape::Blob;
            e.volume = volume();
            v = speed(key == "burst" ? 10 : key == "spray" ? 8 : 0);
            if (key == "spray")
                e.angle = in.text.empty() ? mMaterial->spread : in.number(0.f, 180.f, "degrees");
        }
        else
            throw std::invalid_argument("Unknown liquid command. See liq help");
        in.end();
        if (key != "repeat")
        {
            if (e.shape == Shape::Blob)
                recipe.form = mForm;
            e.material = mMaterial;
            e.dryTime = mDryTime;
            e.evaporationRate = mEvaporationRate;
            e.seed = mSeed ? *mSeed : mix(++mSequence);
            e.layer = options.layerOverride.value_or(Layer::None);
        }
        mLastSeed = e.seed;
        e.velocity = aim->direction * (v * meter);
        const Id id = continuous ? mSimulation.reserveId() : 0;
        mPending.push_back({ recipe, *aim, id });
        if (continuous)
            return std::format("Liquid source {} queued, seed {}", id, e.seed);
        if (key != "stress")
            mLast = recipe;
        return std::format("Liquid {} queued, seed {}", key, e.seed);
    }

    std::optional<Vec> Experiment::nozzle(const Scene& scene, const Aim& aim, float size, bool stream)
    {
        // A release directly on the optical axis hides the stretched body
        // behind its tail. Keep the entire angled path to the hand swept.
        Vec right = aim.right;
        if (right.normalize() < .5f)
            right = perpendicular(aim.direction);
        const Vec up = right ^ aim.direction;
        // A continuous jet enters from below the view. Keep the actual
        // source there so that this first length also collides normally.
        const float forward = std::max((stream ? .23f : .45f) * meter, aim.nearClip + size * 2);
        const float down = stream ? std::max(.24f * meter, forward) : .21f * meter;
        const Vec p = aim.eye + aim.direction * forward + right * (.18f * meter) - up * down;
        if (scene.active(p) && mSimulation.cast(scene, aim.eye, p, size, true).surface == Surface::None)
            return p;
        return std::nullopt;
    }

    namespace
    {
        Vec launchVelocity(const Aim& aim, const Vec& position, float speed)
        {
            Vec dir = aim.eye + aim.direction * (3.f * meter) - position;
            dir.normalize();
            return dir * speed;
        }
    }

    std::string Experiment::stress(const Scene& scene, const Command& command, const Hit& target)
    {
        const auto& r = command.recipe;
        const unsigned side = static_cast<unsigned>(std::ceil(std::sqrt(r.count)));
        const Vec x = perpendicular(target.normal);
        const Vec y = target.normal ^ x;
        unsigned accepted = 0, simplified = 0, blocked = 0;
        for (unsigned i = 0; i < r.count; ++i)
        {
            const float center = .5f * (side - 1);
            const Vec p
                = target.point + (x * (float(i % side) - center) + y * (float(i / side) - center)) * (meter * .28f);
            const auto h = mSimulation.cast(scene, command.aim.eye, p - target.normal * (.06f * meter), 0, true);
            if (!settable(h, command.aim.eye) || !scene.active(h.point) || h.normal * target.normal < .75f
                || (h.point - p).length() > .15f * meter)
            {
                ++blocked;
                continue;
            }
            auto e = r.emission;
            e.target = h;
            e.position = h.point;
            e.seed = mix(e.seed + i);
            const auto before = mSimulation.drops().size();
            if (mSimulation.emit(e, &scene))
            {
                ++accepted;
                if (mSimulation.drops().size() - before < 20)
                    ++simplified;
            }
        }
        return std::format(
            "Liquid stress {} requested, {} accepted ({} simplified), {} unsupported or obstructed, {} over limit",
            r.count, accepted, simplified, blocked, r.count - accepted - blocked);
    }

    std::string Experiment::launch(const Scene& scene, const Command& command)
    {
        const auto& r = command.recipe;
        const auto& aim = command.aim;
        if (!scene.active(aim.eye))
            return "Liquid launch point is outside the active world";
        Emission e = r.emission;
        float size = radius(e.volume);
        if (r.form.aspect && mSimulation.options.deformation && e.material->deformation > 0)
        {
            Vec axis(0, 0, 1);
            if (r.form.axis == FormSetting::Forward)
                axis = aim.direction;
            if (r.form.axis == FormSetting::Side)
                axis = aim.right.length2() > .25f ? aim.right : perpendicular(aim.direction);
            e.form = BlobForm{ axis, r.form.aspect };
            // Reserve room for the longest semi-axis at the source without
            // changing the volume radius used for ballistic sweeps.
            const float s = e.form->stretch();
            size *= std::max(s, 1.f / std::sqrt(s));
        }
        if (r.action == Action::Burst || r.action == Action::Stress || r.action == Action::Drop
            || r.action == Action::Rain)
        {
            const auto end = aim.eye + aim.direction * (30 * meter);
            const auto hit = r.action == Action::Burst ? mSimulation.pick(scene, aim.eye, end)
                                                       : mSimulation.cast(scene, aim.eye, end, 0, true);
            if (!settable(hit, aim.eye) || !scene.active(hit.point))
                return "No reachable surface under the crosshair within 30 m";
            if (r.action == Action::Stress)
                return stress(scene, command, hit);
            if (r.action == Action::Burst)
            {
                e.target = hit;
                e.position = hit.point;
            }
            else
            {
                if (!supportingSurface(scene, hit) || hit.normal.z() < .25f)
                    return "Aim at a floor, slope or water surface";
                const Vec from = hit.point + hit.normal * (size + .1f);
                e.position = hit.point + Vec(0, 0, r.distance * meter);
                if (size >= r.distance * meter * hit.normal.z() || !scene.active(e.position)
                    || mSimulation.cast(scene, from, e.position, size, false).surface != Surface::None)
                    return "Insufficient clearance above the target";
            }
        }
        else if (r.action == Action::Spawn)
        {
            e.position = aim.eye + aim.direction * (r.distance * meter);
            if (r.distance * meter <= size + aim.nearClip || !scene.active(e.position)
                || mSimulation.cast(scene, aim.eye, e.position, size, true).surface != Surface::None)
                return "Spawn blocked or too near the camera";
            e.ignorePlayer = true;
        }
        else
        {
            const float clearance = r.action == Action::Stream ? radius(e.volume / 24.f) : size;
            const auto p = nozzle(scene, aim, clearance, r.action == Action::Stream);
            if (!p)
                return "Liquid launch blocked near the camera";
            e.position = *p;
            e.velocity = launchVelocity(aim, *p, e.velocity.length());
            e.ignorePlayer = true;
        }
        if (command.source ? !mSimulation.start(e, command.source) : !mSimulation.emit(e, &scene))
            return "Liquid request exceeds the available budget";
        return {};
    }

    std::string Experiment::update(const Scene& scene, const Aim& aim, float dt, double recentCostMs)
    {
        if (!(dt > 0) || idle())
            return {};
        mSimulation.beginFrame(aim.eye, recentCostMs);
        for (const auto& source : mSimulation.sources())
        {
            if (source.emission.shape != Shape::Stream)
                continue;
            const float size = radius(source.emission.volume / 24.f);
            const auto p = nozzle(scene, aim, size, true);
            const Vec velocity = launchVelocity(aim, p.value_or(aim.eye), source.emission.velocity.length());
            if (p && (*p - source.emission.position).length2() > size * size && mSimulation.options.collision
                && mSimulation.cast(scene, source.emission.position, *p, size, true).surface != Surface::None)
                mSimulation.reposition(source.id, *p, velocity, false);
            mSimulation.reposition(source.id, p.value_or(aim.eye), velocity, p.has_value());
        }
        std::string feedback;
        for (auto& command : mPending)
        {
            // A jet follows the view from its first live frame. Startup scripts
            // can enqueue it before the camera reaches the player's cell.
            if (command.recipe.action == Action::Stream)
                command.aim = aim;
            const auto message = launch(scene, command);
            if (!message.empty())
                feedback += message + "\n";
        }
        mPending.clear();
        mSimulation.advance(scene, dt);
        return feedback;
    }
}
