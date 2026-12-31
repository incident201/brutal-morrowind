#ifndef OPENMW_MWRENDER_LIQUIDCOATING_H
#define OPENMW_MWRENDER_LIQUIDCOATING_H

#include <components/liquid/simulation.hpp>

namespace osg
{
    class Node;
}

namespace MWRender
{
    // One bounded, temporary footprint. The actor keeps its original
    // animation, materials, batching eligibility and permanent decals.
    std::shared_ptr<Liquid::FilmBinding> bindLiquidFilm(osg::Node& root, const Liquid::Hit& hit, float radius);
}

#endif
