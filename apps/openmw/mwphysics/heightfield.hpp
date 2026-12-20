#ifndef OPENMW_MWPHYSICS_HEIGHTFIELD_H
#define OPENMW_MWPHYSICS_HEIGHTFIELD_H

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>

namespace JPH
{
    class Body;
}

namespace MWPhysics
{
    class PhysicsTaskScheduler;

    class HeightField
    {
    public:
        // Build the immutable mesh off-thread without accessing the live physics world.
        static JPH::ShapeRefC makeShape(const float* heights, int size, int verts, float minH, float maxH);

        HeightField(const JPH::Shape& shape, int x, int y, int size, PhysicsTaskScheduler* scheduler);
        ~HeightField();
        HeightField(const HeightField&) = delete;
        HeightField& operator=(const HeightField&) = delete;

    private:
        JPH::Body* mPhysicsBody;
        PhysicsTaskScheduler* mTaskScheduler;
    };
}

#endif
