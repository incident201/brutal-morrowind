#ifndef OPENMW_MWRENDER_SCENERYREPAIR_H
#define OPENMW_MWRENDER_SCENERYREPAIR_H

#include <string_view>

namespace osg
{
    class Group;
}

namespace MWRender
{
    void repairSceneryBase(osg::Group& instance, std::string_view model);
}

#endif
