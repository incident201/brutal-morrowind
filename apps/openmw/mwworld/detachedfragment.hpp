#ifndef OPENMW_MWWORLD_DETACHEDFRAGMENT_H
#define OPENMW_MWWORLD_DETACHEDFRAGMENT_H

#include <vector>

namespace MWWorld
{
    // Shared by distance and visibility queries. Keep this a project-owned type:
    // osgAnimation exports vector<pair<unsigned, float>> on Windows, so using that
    // specialization here causes duplicate STL symbols when linking the engine.
    struct DetachedFragmentValue
    {
        unsigned fragment;
        float value;
    };

    using DetachedFragmentValues = std::vector<DetachedFragmentValue>;
}

#endif
