#include "liquidsystem.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>

#include <SDL_keyboard.h>
#include <stdexcept>

#include <components/esm/util.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/strings/algorithm.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/inputmanager.hpp"
#include "../mwbase/statemanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwworld/cellstore.hpp"
#include "camera.hpp"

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
                case ACTOR:
                    return Surface::Actor;
                case RAGDOLL:
                    return Surface::Ragdoll;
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
            WorldScene(MWBase::World& world, const std::vector<MWWorld::ConstPtr>& ignore)
                : mWorld(world)
                , mCasts(*world.getRayCasting())
                , mIgnore(ignore)
                , mCell(*ignore.front().getCell())
            {
            }

            bool active(const Vec& point) const override { return cell(point) != nullptr; }

            Hit cast(const Vec& from, const Vec& to, float size, bool ignorePlayer) const override
            {
                using namespace MWPhysics::Layers;
                constexpr int mask = SCENERY | ACTOR | DYNAMIC_WORLD;
                const auto& ignored = ignorePlayer ? mIgnore : mNone;
                const auto hit = size > 0 ? mCasts.castSphere(from, to, size, mask, 0xff, ignored)
                                          : mCasts.castRay(from, to, ignored, {}, mask);
                const auto* store = cell(from);
                if (store && store->getCell()->hasWater())
                {
                    const float z = store->getWaterLevel();
                    if (from.z() < z || (to.z() <= z && (!hit.mHit || hit.mHitPos.z() < z)))
                    {
                        const float t = from.z() > z ? (from.z() - z) / (from.z() - to.z()) : 0.f;
                        return { Surface::Water, from + (to - from) * t, { 0, 0, 1 } };
                    }
                }
                if (!hit.mHit)
                    return {};
                Id receiver = 0;
                if (!hit.mHitObject.isEmpty())
                {
                    const auto ref = hit.mHitObject.getCellRef().getRefNum();
                    receiver = (Id(static_cast<std::uint32_t>(ref.mContentFile)) << 32) | ref.mIndex;
                }
                return { classify(hit.mCollisionGroup), hit.mHitPos, hit.mHitNormal, receiver };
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
            const std::vector<MWWorld::ConstPtr>& mIgnore;
            const std::vector<MWWorld::ConstPtr> mNone;
            const MWWorld::CellStore& mCell;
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

    LiquidSystem::LiquidSystem(osg::Group& parent, Shader::ShaderManager& shaders)
        : mRenderer(parent, shaders)
    {
        mIgnore.reserve(1);
    }

    void LiquidSystem::clear()
    {
        mExperiment.clear();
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
        auto result = mExperiment.execute(args, aim);
        if (args == "clear" || !mExperiment.simulation().options.render)
            mRenderer.hide();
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

    void LiquidSystem::update(float dt, const Camera& camera, float nearClip)
    {
        if (!(dt > 0) || mExperiment.idle())
            return;
        const auto start = std::chrono::steady_clock::now();
        auto& world = *MWBase::Environment::get().getWorld();
        const auto player = world.getPlayerPtr();
        if (!player.isInCell() || !world.getRayCasting())
        {
            clear();
            return;
        }
        mIgnore.assign(1, player);
        const WorldScene scene(world, mIgnore);
        const auto feedback = mExperiment.update(scene, view(camera, nearClip), dt, mRecentCost);
        mIgnore.clear();
        if (!feedback.empty())
            MWBase::Environment::get().getWindowManager()->printToConsole(
                feedback, MWBase::WindowManager::sConsoleColor_Info);
        const auto& sim = mExperiment.simulation();
        if (sim.options.render)
            mRenderer.publish(sim, view(camera, nearClip));
        else
            mRenderer.hide();
        const double cost = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        mRecentCost = std::lerp(mRecentCost, std::min(5., cost), .1);
    }
}
