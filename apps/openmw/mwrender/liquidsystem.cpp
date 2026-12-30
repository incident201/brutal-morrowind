#include "liquidsystem.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

#include <components/esm/util.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/strings/algorithm.hpp>

#include "../mwbase/environment.hpp"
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
    }

    LiquidSystem::LiquidSystem(osg::Group& parent, Shader::ShaderManager& shaders)
        : mRenderer(parent, shaders)
    {
        mPending.reserve(Limits::commands);
    }

    void LiquidSystem::clear()
    {
        mPending.clear();
        mSimulation.clear();
        mRenderer.hide();
    }

    std::string LiquidSystem::command(std::string_view args, const Camera& camera)
    {
        if (args == "clear")
        {
            clear();
            return "Liquid cleared";
        }
        if (args == "stats")
        {
            const auto& s = mSimulation.counters();
            std::ostringstream result;
            result << "Liquid " << mSimulation.drops().size() << " drops, " << s.emitted << " ml emitted, "
                   << s.dispersed << " ml dispersed, " << s.spheres << " sweeps, " << s.queryMs << " ms";
            result << "\nContacts (static / terrain / door / prop / actor / ragdoll / water / invalid)";
            for (std::size_t i = 1; i < s.hits.size(); ++i)
                result << " " << s.hits[i];
            return result.str();
        }
        const auto& env = MWBase::Environment::get();
        if (env.getStateManager()->getState() != MWBase::StateManager::State_Running
            || !env.getWorld()->getPlayerPtr().isInCell())
            throw std::runtime_error("Liquid requires a running game");
        if (mPending.size() >= Limits::commands)
            throw std::runtime_error("Liquid command queue full");

        Emission request;
        float speed = 0;
        if (args == "repeat")
        {
            if (!mLast)
                throw std::runtime_error("No liquid emission to repeat");
            request = *mLast;
            speed = request.velocity.length() / meter;
        }
        else
        {
            std::istringstream input{ std::string(args) };
            input.imbue(std::locale::classic());
            std::string kind, extra;
            if (!(input >> kind >> request.volume >> speed) || kind != "throw" || input >> extra
                || !(request.volume >= .1f && request.volume <= 10000 && speed > 0 && speed <= 40))
                throw std::runtime_error("liq throw <0.1..10000 ml> <0..40 m/s>");
            request.material = mMaterial;
        }
        Vec dir = osg::Matrixf::transform3x3(camera.getViewMatrix(), Vec(0, 0, -1));
        if (!(dir.normalize() > .5f))
            throw std::runtime_error("No camera direction");
        request.position = camera.getViewPosition();
        request.velocity = dir * (speed * meter);
        request.ignorePlayer = true;
        mLast = request;
        mPending.push_back(request);
        return "Liquid throw queued";
    }

    void LiquidSystem::update(float dt, float nearClip, const SceneUtil::Light& sun)
    {
        if (!(dt > 0) || (mPending.empty() && mSimulation.empty()))
            return;
        auto& world = *MWBase::Environment::get().getWorld();
        const auto player = world.getPlayerPtr();
        if (!player.isInCell() || !world.getRayCasting())
        {
            clear();
            return;
        }
        mIgnore.assign(1, player);
        const WorldScene scene(world, mIgnore);
        mSimulation.beginFrame();
        for (auto& request : mPending)
        {
            const float size = radius(request.volume);
            Vec dir = request.velocity;
            dir.normalize();
            const Vec target = request.position + dir * std::max(.45f * meter, nearClip + size * 2);
            if (!scene.active(request.position)
                || mSimulation.cast(scene, request.position, target, size, true).surface != Surface::None)
            {
                MWBase::Environment::get().getWindowManager()->printToConsole(
                    "Liquid launch blocked near the camera\n", MWBase::WindowManager::sConsoleColor_Error);
                continue;
            }
            request.position = target;
            mSimulation.emit(request);
        }
        mPending.clear();
        mSimulation.advance(scene, dt);
        mIgnore.clear();
        mRenderer.publish(mSimulation, sun);
    }
}
