#ifndef OPENMW_COMPONENTS_PHYSICSHELPERS_RIGIDSURFACE_H
#define OPENMW_COMPONENTS_PHYSICSHELPERS_RIGIDSURFACE_H

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>

namespace PhysicsSystemHelpers
{
    // Cook the visible, static surface separately from locomotion and navigation.
    void addBackFacesToOpenComponents(JPH::MeshShapeSettings& mesh);

    // Only the detailed surface uses these material indices. The distinction
    // matters when fitting an authored pose that already straddles a wall.
    enum class SurfaceSide : unsigned
    {
        Single,
        Front,
        Back
    };

    SurfaceSide getSurfaceSide(const JPH::MeshShape& mesh, const JPH::SubShapeID& id);
}

#endif
