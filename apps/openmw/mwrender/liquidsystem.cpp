#include "liquidsystem.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>

#include <SDL_keyboard.h>
#include <stdexcept>

#include <components/debug/debuglog.hpp>
#include <components/esm/util.hpp>
#include <components/liquid/splash.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/strings/algorithm.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/inputmanager.hpp"
#include "../mwbase/statemanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/worldmodel.hpp"
#include "actoranimation.hpp"
#include "camera.hpp"
#include "liquidcoating.hpp"
#include "liquidcollector.hpp"
#include "water.hpp"

namespace MWRender
{
    namespace
    {
        using namespace Liquid;
        constexpr float meter = Constants::UnitsPerMeter;

        MWWorld::Ptr resolve(Id receiver)
        {
            const ESM::RefNum id{ std::uint32_t(receiver), std::int32_t(receiver >> 32) };
            return MWBase::Environment::get().getWorldModel()->getPtr(id);
        }

        // All borrowed world data is scoped to one post-physics update.
        class WorldScene final : public Scene
        {
        public:
            WorldScene(MWBase::World& world, const MWWorld::Ptr& player, LiquidTargets& targets, LiquidCosts& costs,
                const Visibility& view)
                : mWorld(world)
                , mCasts(*world.getRayCasting())
                , mPlayer(player)
                , mCell(*player.getCell())
                , mTargets(targets)
                , mCosts(costs)
                , mView(view)
            {
            }

            ~WorldScene() override { mTargets.finishFrame(); }

            bool active(const Vec& point) const override { return cell(point) != nullptr; }

            bool visibleFilm(const Vec& point, float extent) const override { return mView.intersects(point, extent); }

            std::optional<SupportPose> supportPose(const Hit& hit) const override { return liquidSupportPose(hit); }

            std::shared_ptr<FilmBinding> bindFilm(const Hit& hit, float radius) const override
            {
                auto receiver = resolve(hit.receiver);
                if (receiver.isEmpty() || receiver == mPlayer || !receiver.isInCell()
                    || !receiver.getRefData().isEnabled() || receiver.getBase()->isDeleted())
                    return {};
                auto* root = receiver.getRefData().getBaseNode();
                if (!root)
                    return {};
                if (hit.surface == Surface::Door
                    || (hit.surface == Surface::Prop && receiver.getClass().isItem(receiver)))
                    return bindLiquidFilm(*root, nullptr, hit, radius);
                if (hit.surface != Surface::Actor && hit.surface != Surface::Ragdoll)
                    return {};
                const auto* animation = dynamic_cast<const ActorAnimation*>(mWorld.getAnimation(receiver));
                return animation ? bindLiquidFilm(*root, animation, hit, radius) : nullptr;
            }

            Hit cast(const Vec& from, const Vec& to, float size, bool ignorePlayer) const override
            {
                return sweep(from, to, size, ignorePlayer, {});
            }

            SweepHit sweep(
                const Vec& from, const Vec& to, float size, bool ignorePlayer, const Sweep& interval) const override
            {
                using namespace MWPhysics::Layers;
                // Loose inventory meshes can move independently of their
                // discrete physics poses. Use just one contact surface for
                // them, without allowing the test to skip the wall behind.
                std::span<const MWWorld::ConstPtr> items;
                MWWorld::ConstPtr departing;
                if (interval.dt > 0 || interval.pickItems)
                {
                    const auto start = std::chrono::steady_clock::now();
                    items = mTargets.looseItems(
                        mWorld, sweptBox(from, to, size * interval.shape.bound() + motionReach(interval.dt)), mCosts);
                    mCosts.poseMs
                        += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
                }
                else if (!interval.ignored.empty())
                {
                    departing = resolve(interval.ignored.front());
                    if (!departing.isEmpty())
                        items = { &departing, 1 };
                }
                const auto solid = [&](std::span<const MWWorld::ConstPtr> filter) {
                    if (!interval.shape.round())
                        return mCasts.castEllipsoid(from, to, interval.shape.axis, size * interval.shape.radial,
                            size * interval.shape.axial, SCENERY, 0xff, filter);
                    return size > 0 || !filter.empty() ? mCasts.castSphere(from, to, size, SCENERY, 0xff, filter)
                                                       : mCasts.castRay(from, to, SCENERY);
                };
                const auto cast = [&]() {
                    if (interval.dt > 0 && !interval.ignored.empty())
                    {
                        // Already displaced items may no longer fit the mesh
                        // budget or the region. Ignore them in Jolt as well.
                        std::array<MWWorld::ConstPtr, LiquidTargets::maxItems + Limits::displaced> filter;
                        auto end = std::copy(items.begin(), items.end(), filter.begin());
                        for (const auto id : interval.ignored)
                        {
                            if (end == filter.end())
                                break;
                            const auto item = resolve(id);
                            if (!item.isEmpty() && std::ranges::find(items, item) == items.end())
                                *end++ = item;
                        }
                        return solid({ filter.begin(), end });
                    }
                    return solid(items);
                };
                const auto raw = cast();
                SweepHit hit{ liquidSceneryContact(raw, mWorld) };
                if (!interval.shape.round() && raw.mHit)
                    hit.fraction = raw.mFraction;
                const auto* store = cell(from);
                if (store && store->getCell()->hasWater())
                    intersectWater(hit, from, to, size, interval.shape, store->getWaterLevel(), raw.mFraction);
                const auto start = std::chrono::steady_clock::now();
                mTargets.intersect(mCasts, mPlayer, from, to, size, ignorePlayer, interval, hit, mCosts);
                if (size > 0 && hit.surface == Surface::Prop && hit.receiver)
                {
                    const auto motion = mWorld.getPropMotion(resolve(hit.receiver), hit.point, interval.push);
                    hit.impulseMass = motion.impulseMass;
                    if (motion.pointVelocity.length2() > 0)
                        hit.surfaceVelocity = motion.pointVelocity;
                }
                mCosts.poseMs
                    += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
                return hit;
            }

        private:
            const MWWorld::CellStore* cell(const Vec& p) const
            {
                const auto* current = mCell.getCell();
                if (!current->isExterior())
                    return &mCell;
                const auto loc = ESM::positionToExteriorCellLocation(p.x(), p.y(), current->getWorldSpace());
                if (current->getGridX() == loc.mX && current->getGridY() == loc.mY)
                    return &mCell;
                for (const auto* c : mWorld.getActiveCells())
                    if (c->isExterior() && c->getCell()->getExteriorCellLocation() == loc)
                        return c;
                return nullptr;
            }
            MWBase::World& mWorld;
            const MWPhysics::RayCastingInterface& mCasts;
            const MWWorld::Ptr& mPlayer;
            const MWWorld::CellStore& mCell;
            LiquidTargets& mTargets;
            LiquidCosts& mCosts;
            const Visibility& mView;
        };

        void pushItems(MWBase::World& world, const Simulation& sim, LiquidCosts& costs)
        {
            for (const Contact& hit : sim.contacts())
            {
                if (hit.impulse.length2() == 0)
                    continue;
                const auto item = resolve(hit.receiver);
                if (item.isEmpty() || world.getPropMotion(item, hit.point, true).impulseMass != hit.impulseMass)
                    continue;
                try
                {
                    world.applyObjectImpulse(item, hit.impulse, hit.impulseMass, hit.point);
                    ++costs.impulses;
                }
                catch (const std::exception& e)
                {
                    ++costs.impulseErrors;
                    Log(::Debug::Warning) << "Liquid impact could not wake prop " << hit.receiver << ": " << e.what();
                }
            }
        }

        bool available(int scan)
        {
            if (scan <= SDL_SCANCODE_UNKNOWN || scan >= SDL_NUM_SCANCODES)
                return false;
            const auto* name = SDL_GetScancodeName(static_cast<SDL_Scancode>(scan));
            const auto input = MWBase::Environment::get().getInputManager();
            for (int action = 0; action < input->getNumActions(); ++action)
                if (input->getActionKeyBindingName(action) == name)
                    return false;
            return *name != '\0';
        }

        Aim view(const Camera& camera, float nearClip)
        {
            Vec dir = osg::Matrixf::transform3x3(camera.getViewMatrix(), Vec(0, 0, -1));
            dir.normalize();
            const Vec right = osg::Matrixf::transform3x3(camera.getViewMatrix(), Vec(1, 0, 0));
            return { camera.getViewPosition(), dir, nearClip, right };
        }
    }

    LiquidSystem::LiquidSystem(osg::Group& parent, Resource::SceneManager& scene)
        : mRenderer(parent, scene)
    {
        mDiagnostics.activated();
    }

    Liquid::BufferUsage LiquidSystem::storage() const
    {
        Liquid::BufferUsage bytes;
        mExperiment.measure(bytes);
        mTargets.measure(bytes);
        mProjection.measure(bytes);
        mRenderer.measure(bytes);
        return bytes;
    }

    void LiquidSystem::clear()
    {
        mStep.reset();
        mRipples = {};
        mTargets.forget();
        mExperiment.clear();
        mDiagnostics.reset();
        mProjection.clear();
        mRecentCost = 0;
        mRenderer.hide();
    }

    void LiquidSystem::removeCell(const MWWorld::CellStore& store)
    {
        mTargets.forget();
        if (mExperiment.idle() || !store.isExterior())
            return;
        const auto location = store.getCell()->getExteriorCellLocation();
        const auto p = ESM::indexToPosition(location);
        const auto size = ESM::getCellSize(location.mWorldspace);
        mExperiment.unload(p.x(), p.y(), p.x() + size, p.y() + size);
        mProjection.invalidate(mExperiment.simulation());
        if (mExperiment.idle())
            mRenderer.hide();
    }

    std::string LiquidSystem::command(std::string_view args, const Camera& camera, float nearClip)
    {
        if (args.starts_with("bind "))
        {
            const std::string key(args.substr(5));
            if (key == "off")
            {
                mKey = 0;
                return "Liquid repeat key cleared";
            }
            const auto scan = SDL_GetScancodeFromName(key.c_str());
            if (!available(scan))
                throw std::invalid_argument("Unknown or bound key. Choose an unused key such as F8");
            mKey = scan;
            return std::format("Liquid repeat on {}", SDL_GetScancodeName(scan));
        }
        const auto& env = MWBase::Environment::get();
        std::optional<Aim> aim;
        if (env.getStateManager()->getState() == MWBase::StateManager::State_Running
            && env.getWorld()->getPlayerPtr().isInCell())
            aim = view(camera, nearClip);
        const auto& sim = mExperiment.simulation();
        const bool overlay = mExperiment.overlay();
        const auto before = sim.options;
        auto result = mExperiment.execute(args, aim);
        if (overlay && !mExperiment.overlay())
            mDiagnostics.hide();
        if (args == "clear")
        {
            mRipples = {};
            mTargets.forget();
            mDiagnostics.reset();
            mRecentCost = 0;
        }
        if (args == "stats")
        {
            const auto& r = mRenderer.stats();
            const auto& p = mProjection.stats();
            result += std::format("\n{} decals ({} vertices, {} pending, {} skipped), {} batches / {} triangles [{}]",
                mProjection.decals().size(), mProjection.vertices().size(), p.queued, p.skipped, r.batches, r.triangles,
                r.instanced ? "instanced" : "quads");
            result += std::format("\n{} lenses (~{:.0f} px, {} over budget)", r.lenses, r.lensPixels, r.lensLimit);
            result += mDiagnostics.timing();
            const auto bytes = storage();
            result += std::format(
                "\nCPU buffers {:.1f} KiB active / {:.1f} KiB reserved", bytes.active / 1024., bytes.reserved / 1024.);
        }
        if (args == "clear" || (before.decals && !sim.options.decals) || (before.render && !sim.options.render))
        {
            mProjection.clear();
            mRenderer.hide();
        }
        else if (sim.options.render && sim.options.decals && (!before.render || !before.decals))
            mProjection.resume(sim);
        if (args == "show" && mKey)
            result += std::format("\nbind {}", SDL_GetScancodeName(static_cast<SDL_Scancode>(mKey)));
        return result;
    }

    void LiquidSystem::repeat(int scan, const Camera& camera, float nearClip)
    {
        if (!mKey || scan != mKey || !available(scan))
            return;
        try
        {
            command("repeat", camera, nearClip);
        }
        catch (const std::exception& e)
        {
            MWBase::Environment::get().getWindowManager()->printToConsole(
                std::string(e.what()) + "\n", MWBase::WindowManager::sConsoleColor_Error);
        }
    }

    void LiquidSystem::disturbWater(Water& water, const Liquid::Visibility& visibility, LiquidCosts& costs)
    {
        const auto& sim = mExperiment.simulation();
        if (!sim.options.render || !sim.options.surface || sim.contacts().empty() || !water.isVisible())
            return;

        for (const auto& c : sim.contacts())
        {
            // Secondary drops rejoining the pool must not each wake the
            // 1024² water simulation. A detached bulk strand still can.
            if (!c.waterEntry || (c.generation && c.volume < 20) || c.volume < .5f
                || std::abs(c.point.z() - water.getHeight()) > .05f || !visibility.intersects(c.point, meter))
                continue;
            const float approach = -c.velocity.z() / meter;
            if (approach < .35f)
                continue;
            const float incoming = radius(c.volume);
            // A large body's first ring must clear its own footprint.
            const float limit = std::clamp(1.3f * incoming, 18.f, 60.f);
            const float size = std::clamp(incoming * (1.55f + .15f * std::min(10.f, approach)), 3.75f, limit);
            // Coalesce neighbouring contacts in game time. A large impact
            // can still break through the smaller disturbance of a jet.
            Ripple* slot = nullptr;
            bool merged = false;
            for (auto& r : mRipples)
            {
                if (r.until <= sim.time())
                    slot = &r;
                else if (size <= r.radius * 1.4f && (r.point - c.point).length2() < 4 * r.radius * r.radius)
                {
                    merged = true;
                    break;
                }
            }
            if (merged)
                ++costs.rippleMerged;
            else if (!slot || !water.emitRipple(c.point, size))
                ++costs.rippleLimit;
            else
            {
                *slot = { c.point, size, sim.time() + .16 };
                ++costs.ripples;
                costs.maxRippleRadius = std::max(costs.maxRippleRadius, size);
            }
        }
    }

    void LiquidSystem::afterPose(unsigned frame, const Camera& camera, const LiquidViewport& viewport, Water& water)
    {
        if (!mStep)
            return;
        const auto [dt, paused] = *mStep;
        mStep.reset();
        const float nearClip = viewport.nearClip;
        using Clock = std::chrono::steady_clock;
        const auto elapsed
            = [](Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); };
        if (paused || !(dt > 0) || mExperiment.idle())
        {
            mTargets.forget();
            if (mDiagnostics.tracing() || mExperiment.overlay())
                mDiagnostics.frame(frame, paused ? 0 : dt, paused,
                    MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTimeScale(),
                    view(camera, nearClip), mExperiment, mProjection, mRenderer.stats(), {}, storage());
            return;
        }
        const auto start = Clock::now();
        LiquidCosts costs;
        auto& world = *MWBase::Environment::get().getWorld();
        const auto player = world.getPlayerPtr();
        if (!player.isInCell() || !world.getRayCasting())
        {
            clear();
            return;
        }
        const auto aim = view(camera, nearClip);
        auto& sim = mExperiment.simulation();
        const Visibility visibility{ camera.getViewPosition(), aim.direction, aim.right, viewport.projection,
            viewport.height, nearClip, viewport.farClip };
        {
            const WorldScene scene(world, player, mTargets, costs, visibility);
            const auto feedback = mExperiment.update(scene, aim, dt, mRecentCost);
            const double queries = sim.counters().queryMs;
            costs.simulation = elapsed(start) - queries;
            if (!feedback.empty())
                MWBase::Environment::get().getWindowManager()->printToConsole(
                    feedback, MWBase::WindowManager::sConsoleColor_Info);
            if (sim.options.render)
            {
                if (sim.options.decals)
                {
                    const auto before = Clock::now();
                    LiquidCollector collector(scene, sim.counters());
                    mProjection.update(sim, collector);
                    costs.probes = collector.probes;
                    costs.jointRays = collector.jointRays;
                    costs.meshLimits = collector.limits;
                    costs.projection = elapsed(before);
                }
                mRenderer.publish(sim, mProjection, visibility);
                costs.projection += mRenderer.stats().wetMs;
            }
            else
                mRenderer.hide();
        }
        // No world mutation while borrowing scene nodes, traversing cells
        // or holding any Jolt read locks. This runs on the world thread.
        if (sim.options.push && sim.counters().pushes)
            pushItems(world, sim, costs);
        disturbWater(water, visibility, costs);
        if (mExperiment.idle())
            mRipples = {};
        costs.total = elapsed(start);
        mRecentCost = std::lerp(mRecentCost, std::min(5., costs.total), .1);
        mDiagnostics.frame(frame, dt, false, world.getTimeManager()->getSimulationTimeScale(), aim, mExperiment,
            mProjection, mRenderer.stats(), costs, mDiagnostics.tracing() ? storage() : Liquid::BufferUsage{});
    }
}
