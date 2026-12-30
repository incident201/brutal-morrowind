#include "liquidsystem.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>

#include <SDL_keyboard.h>
#include <stdexcept>

#include <components/esm/defs.hpp>
#include <components/esm/util.hpp>
#include <components/liquid/visibility.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/strings/algorithm.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/inputmanager.hpp"
#include "../mwbase/statemanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwworld/cellstore.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "camera.hpp"
#include "liquidcollector.hpp"

namespace MWRender
{
    namespace
    {
        using namespace Liquid;
        constexpr float meter = Constants::UnitsPerMeter;

        Surface classify(int layer)
        {
            using namespace MWPhysics::Layers;
            switch (layer)
            {
                case PROP:
                    return Surface::Prop;
                case DOOR:
                    return Surface::Door;
                case HEIGHTMAP:
                    return Surface::Terrain;
                case WORLD:
                    return Surface::Static;
                default:
                    return Surface::Invalid;
            }
        }

        // All borrowed world data is scoped to one post-physics update.
        class WorldScene final : public Scene
        {
        public:
            WorldScene(MWBase::World& world, const MWWorld::Ptr& player, LiquidActors& actors, LiquidCosts& costs)
                : mWorld(world)
                , mCasts(*world.getRayCasting())
                , mPlayer(player)
                , mCell(*player.getCell())
                , mActors(actors)
                , mCosts(costs)
            {
            }

            ~WorldScene() override { mActors.reset(); }

            bool active(const Vec& point) const override { return cell(point) != nullptr; }

            Hit cast(const Vec& from, const Vec& to, float size, bool ignorePlayer) const override
            {
                using namespace MWPhysics::Layers;
                // SCENERY includes props via WORLD. Standing hulls and individual
                // ragdoll links only nominate candidates for a posed triangle test.
                const auto raw
                    = size > 0 ? mCasts.castSphere(from, to, size, SCENERY) : mCasts.castRay(from, to, SCENERY);
                Hit hit;
                if (raw.mHit)
                {
                    hit = { classify(raw.mCollisionGroup), raw.mHitPos, raw.mHitNormal };
                    if (hit.surface == Surface::Static)
                    {
                        // WORLD also contains items and scenery awaiting
                        // promotion. Their pose can change after the impact.
                        // Only fixed architecture may own world-space film.
                        const auto& object = raw.mHitObject;
                        if (object.isEmpty()
                            || (object.getType() != ESM::REC_STAT && object.getType() != ESM::REC_STAT4)
                            || mWorld.getSceneryMass(object) > 0)
                            hit.surface = Surface::Prop;
                    }
                    if (!raw.mHitObject.isEmpty())
                    {
                        const auto ref = raw.mHitObject.getCellRef().getRefNum();
                        hit.receiver = (Id(static_cast<std::uint32_t>(ref.mContentFile)) << 32) | ref.mIndex;
                    }
                }
                const auto* store = cell(from);
                if (store && store->getCell()->hasWater())
                {
                    const float z = store->getWaterLevel();
                    if (from.z() < z)
                        return { Surface::Water, from, { 0, 0, 1 } };
                    if (to.z() <= z && (!raw.mHit || raw.mHitPos.z() < z))
                    {
                        const float t = from.z() > z ? (from.z() - z) / (from.z() - to.z()) : 0.f;
                        hit = { Surface::Water, from + (to - from) * t, { 0, 0, 1 } };
                    }
                }
                const auto start = std::chrono::steady_clock::now();
                mActors.intersect(mCasts, mPlayer, from, to, size, ignorePlayer, hit, mCosts);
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
            LiquidActors& mActors;
            LiquidCosts& mCosts;
        };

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
        mActors.measure(bytes);
        mProjection.measure(bytes);
        mRenderer.measure(bytes);
        return bytes;
    }

    void LiquidSystem::clear()
    {
        mExperiment.clear();
        mDiagnostics.reset();
        mProjection.clear();
        mRecentCost = 0;
        mRenderer.hide();
    }

    void LiquidSystem::removeCell(const MWWorld::CellStore& store)
    {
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

    void LiquidSystem::update(
        float dt, bool paused, unsigned frame, const Camera& camera, const LiquidViewport& viewport)
    {
        const float nearClip = viewport.nearClip;
        using Clock = std::chrono::steady_clock;
        const auto elapsed
            = [](Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); };
        if (paused || !(dt > 0) || mExperiment.idle())
        {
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
        const WorldScene scene(world, player, mActors, costs);
        const auto aim = view(camera, nearClip);
        const auto feedback = mExperiment.update(scene, aim, dt, mRecentCost);
        auto& sim = mExperiment.simulation();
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
                LiquidCollector collector(scene);
                mProjection.update(sim, collector);
                costs.probes = collector.probes;
                costs.meshLimits = collector.limits;
                costs.projection = elapsed(before);
            }
            mRenderer.publish(sim, mProjection,
                { aim.eye, aim.direction, aim.right, viewport.projection, viewport.height, nearClip,
                    viewport.farClip });
            costs.projection += mRenderer.stats().wetMs;
        }
        else
            mRenderer.hide();
        costs.total = elapsed(start);
        mRecentCost = std::lerp(mRecentCost, std::min(5., costs.total), .1);
        mDiagnostics.frame(frame, dt, false, world.getTimeManager()->getSimulationTimeScale(), aim, mExperiment,
            mProjection, mRenderer.stats(), costs, mDiagnostics.tracing() ? storage() : Liquid::BufferUsage{});
    }
}
