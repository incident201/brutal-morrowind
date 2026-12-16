#ifndef OPENMW_MWWORLD_SCENERYPLACEMENT_H
#define OPENMW_MWWORLD_SCENERYPLACEMENT_H

namespace MWPhysics
{
    class PhysicsSystem;
}
namespace MWRender
{
    class RenderingManager;
}

namespace MWWorld
{
    class Ptr;
    bool hasSceneryTether(const Ptr& object, const MWRender::RenderingManager& rendering);
    bool safeSceneryPlacement(
        const Ptr& object, MWPhysics::PhysicsSystem& physics, MWRender::RenderingManager& rendering);
}

#endif
