#ifndef OPENMW_MWPHYSICS_HEIGHTFIELD_H
#define OPENMW_MWPHYSICS_HEIGHTFIELD_H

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
        HeightField(const float* heights, int x, int y, int size, int verts, float minH, float maxH,
            PhysicsTaskScheduler* scheduler);
        ~HeightField();
        HeightField(const HeightField&) = delete;
        HeightField& operator=(const HeightField&) = delete;

    private:
        JPH::Body* mPhysicsBody;
        PhysicsTaskScheduler* mTaskScheduler;
    };
}

#endif
