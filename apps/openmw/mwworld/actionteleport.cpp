#include "actionteleport.hpp"

#include <algorithm>
#include <vector>

#include <components/esm3/loadcell.hpp>
#include <components/esm3/loadmgef.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/creaturestats.hpp"

#include "../mwphysics/raycasting.hpp"

#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/worldmodel.hpp"

#include "player.hpp"

namespace MWWorld
{
    namespace
    {
        void placeFollower(MWBase::World& world, const Ptr& leader, const Ptr& follower)
        {
            const auto half = world.getHalfExtents(follower);
            if (half.z() <= 0.f)
                return;

            const auto& arrival = leader.getRefData().getPosition();
            const auto origin = arrival.asVec3();
            const osg::Quat facing(arrival.rot[2], -osg::Z_AXIS);
            const auto leaderHalf = world.getHalfExtents(leader);
            const float spacing = std::max(leaderHalf.x(), leaderHalf.y()) + std::max(half.x(), half.y()) + 8.f;
            // Keep the way forward open where possible. If even the second
            // row is obstructed, keep the original marker as the fallback.
            static const osg::Vec3f offsets[] = { { 0, -1, 0 }, { -1, 0, 0 }, { 1, 0, 0 }, { -1, -1, 0 },
                { 1, -1, 0 }, { 0, -2, 0 }, { -2, 0, 0 }, { 2, 0, 0 }, { -1, 1, 0 }, { 1, 1, 0 }, { 0, 1, 0 } };
            for (const auto& offset : offsets)
            {
                const auto candidate = origin + facing * (offset * spacing);
                const auto landing = world.getRayCasting()->findActorLanding(follower, origin, candidate);
                if (landing && !world.isUnderwater(leader.getCell(), *landing))
                {
                    world.moveObject(follower, *landing);
                    return;
                }
            }
        }
    }

    ActionTeleport::ActionTeleport(ESM::RefId cellId, const ESM::Position& position, bool teleportFollowers)
        : Action(true)
        , mCellId(cellId)
        , mPosition(position)
        , mTeleportFollowers(teleportFollowers)
    {
    }

    void ActionTeleport::executeImp(const Ptr& actor)
    {
        std::vector<Ptr> arrived;
        if (mTeleportFollowers)
        {
            // Find any NPCs that are following the actor and teleport them with him
            std::set<MWWorld::Ptr> followers;

            bool toExterior = MWBase::Environment::get().getWorldModel()->getCell(mCellId).isExterior();
            getFollowers(actor, followers, toExterior, true);

            for (const auto& follower : followers)
                if (auto moved = teleport(follower); !moved.isEmpty())
                    arrived.push_back(moved);
        }

        // Only the player transition loads the destination and snaps the
        // travel marker (often high above a dock) onto the actual floor.
        const Ptr leader = teleport(actor);
        auto& world = *MWBase::Environment::get().getWorld();
        if (leader == world.getPlayerPtr())
            for (const auto& follower : arrived)
                placeFollower(world, leader, follower);
    }

    Ptr ActionTeleport::teleport(const Ptr& actor)
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        MWWorld::WorldModel* worldModel = MWBase::Environment::get().getWorldModel();
        auto& stats = actor.getClass().getCreatureStats(actor);
        stats.land(actor == world->getPlayerPtr());
        stats.setTeleported(true);

        Ptr teleported;
        if (actor == world->getPlayerPtr())
        {
            world->getPlayer().setTeleported(true);
            world->changeToCell(mCellId, mPosition, true);
            teleported = world->getPlayerPtr();
        }
        else
        {
            if (actor.getClass().getCreatureStats(actor).getAiSequence().isInCombat(world->getPlayerPtr()))
            {
                actor.getClass().getCreatureStats(actor).getAiSequence().stopCombat();
                return {};
            }
            else
                teleported = world->moveObject(actor, &worldModel->getCell(mCellId), mPosition.asVec3(), true, true);
        }

        if (!world->isWaterWalkingCastableOnTarget(teleported) && MWMechanics::hasWaterWalking(teleported))
            teleported.getClass()
                .getCreatureStats(teleported)
                .getActiveSpells()
                .purgeEffect(teleported, ESM::MagicEffect::WaterWalking);

        MWBase::Environment::get().getLuaManager()->objectTeleported(teleported);
        return teleported;
    }

    void ActionTeleport::getFollowers(
        const MWWorld::Ptr& actor, std::set<MWWorld::Ptr>& out, bool toExterior, bool includeHostiles)
    {
        std::set<MWWorld::Ptr> followers;
        MWBase::Environment::get().getMechanicsManager()->getActorsFollowing(actor, followers);

        for (std::set<MWWorld::Ptr>::iterator it = followers.begin(); it != followers.end(); ++it)
        {
            MWWorld::Ptr follower = *it;

            const ESM::RefId& script = follower.getClass().getScript(follower);

            if (!includeHostiles && follower.getClass().getCreatureStats(follower).getAiSequence().isInCombat(actor))
                continue;

            if (!toExterior && !script.empty()
                && follower.getRefData().getLocals().getIntVar(script, "stayoutside") == 1
                && follower.getCell()->getCell()->isExterior())
                continue;

            if ((follower.getRefData().getPosition().asVec3() - actor.getRefData().getPosition().asVec3()).length2()
                > 800 * 800)
                continue;

            out.emplace(follower);
        }
    }
}
