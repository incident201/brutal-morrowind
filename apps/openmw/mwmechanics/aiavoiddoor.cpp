#include "aiavoiddoor.hpp"

#include <components/misc/rng.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwworld/class.hpp"
#include "../mwworld/worldmodel.hpp"

#include "actorutil.hpp"
#include "creaturestats.hpp"
#include "movement.hpp"
#include "steering.hpp"

static const int MAX_DIRECTIONS = 4;

MWMechanics::AiAvoidDoor::AiAvoidDoor(const MWWorld::ConstPtr& doorPtr)
    : mDuration(1)
    , mDoorRefNum(doorPtr.isEmpty() ? ESM::RefNum{} : doorPtr.getCellRef().getRefNum())
    , mDirection(0)
{
}

bool MWMechanics::AiAvoidDoor::execute(
    const MWWorld::Ptr& actor, CharacterController& characterController, AiState& state, float duration)
{

    ESM::Position pos = actor.getRefData().getPosition();
    if (mDuration == 1) // If it just started, get the actor position as the stuck detection thing
        mLastPos = pos.asVec3();

    mDuration -= duration; // Update timer

    if (mDuration < 0)
    {
        if (isStuck(pos.asVec3()))
        {
            adjustDirection();
            mDuration = 1; // reset timer
        }
        else
            return true; // We have tried backing up for more than one second, we've probably cleared it
    }

    const MWWorld::Ptr doorPtr
        = mDoorRefNum.isSet() ? MWBase::Environment::get().getWorldModel()->getPtr(mDoorRefNum) : MWWorld::Ptr();
    if (doorPtr.isEmpty() || !doorPtr.isInCell())
        return true;

    if (doorPtr.getClass().getDoorState(doorPtr) == MWWorld::DoorState::Idle)
        return true; // Door is no longer opening

    ESM::Position tPos = doorPtr.getRefData().getPosition(); // Position of the door
    float x = pos.pos[1] - tPos.pos[1];
    float y = pos.pos[0] - tPos.pos[0];

    actor.getClass().getCreatureStats(actor).setMovementFlag(CreatureStats::Flag_Run, true);

    // Turn away from the door and move when turn completed
    if (zTurn(actor, std::atan2(y, x) + getAdjustedAngle(), osg::DegreesToRadians(5.f)))
        actor.getClass().getMovementSettings(actor).mPosition[1] = 1;
    else
        actor.getClass().getMovementSettings(actor).mPosition[1] = 0;
    actor.getClass().getMovementSettings(actor).mPosition[0] = 0;

    // Propagate to nearby actors that are free to yield.
    std::vector<MWWorld::Ptr> actors;
    MWBase::Environment::get().getMechanicsManager()->getActorsInRange(pos.asVec3(), 100, actors);
    for (auto& neighbor : actors)
    {
        if (neighbor == actor || neighbor == getPlayer())
            continue;

        auto& stats = neighbor.getClass().getCreatureStats(neighbor);
        auto& seq = stats.getAiSequence();
        if (!seq.isInCombat() && seq.getTypeId() != AiPackageTypeId::AvoidDoor && !stats.isDead()
            && !stats.getKnockedDown() && !stats.isParalyzed())
            seq.stack(MWMechanics::AiAvoidDoor(doorPtr), neighbor);
    }

    return false;
}

bool MWMechanics::AiAvoidDoor::isStuck(const osg::Vec3f& actorPos) const
{
    return (actorPos - mLastPos).length2() < 10 * 10;
}

void MWMechanics::AiAvoidDoor::adjustDirection()
{
    auto& prng = MWBase::Environment::get().getWorld()->getPrng();
    mDirection = Misc::Rng::rollDice(MAX_DIRECTIONS, prng);
}

float MWMechanics::AiAvoidDoor::getAdjustedAngle() const
{
    return 2 * osg::PIf / MAX_DIRECTIONS * mDirection;
}
