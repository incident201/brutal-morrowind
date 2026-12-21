#ifndef OPENMW_MWPHYSICS_STEPPER_H
#define OPENMW_MWPHYSICS_STEPPER_H

#include <limits>
#include "trace.h"

namespace osg
{
    class Vec3f;
}

namespace MWPhysics
{
    class Stepper
    {
    private:
        const JPH::PhysicsSystem* mColWorld;
        JPH::BodyID mColObj;
        float mWaterLevel;

        ActorTracer mTracer, mUpStepper, mDownStepper;

    public:
        Stepper(const JPH::PhysicsSystem* colWorld, JPH::BodyID colObj,
            float waterLevel = -std::numeric_limits<float>::max());

        ActorTracer findSupport(const osg::Vec3f& position, float distance, int collisionMask) const;
        float followSlide(const osg::Vec3f& start, const osg::Vec3f& direction, float distance, int collisionMask,
            ActorTracer& support) const;
        bool withinStepOfGround(const osg::Vec3f& top, int collisionMask) const;
        bool step(osg::Vec3f& position, osg::Vec3f& velocity, float& remainingTime, const bool& onGround,
            bool firstIteration, const int collisionMask);
    };
}

#endif
