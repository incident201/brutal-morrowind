#ifndef OPENMW_MWRENDER_SACKSKIN_H
#define OPENMW_MWRENDER_SACKSKIN_H

#include <osg/Quat>

namespace osg
{
    class Group;
}

namespace MWPhysics
{
    struct SackSections;
}

namespace MWRender
{
    void bendSack(osg::Group& instance, const MWPhysics::SackSections& sections, const osg::Quat& tilt);
    float sackDeflection(const osg::Group& instance);
}

#endif
