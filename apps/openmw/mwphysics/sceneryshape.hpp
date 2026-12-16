#ifndef OPENMW_MWPHYSICS_SCENERYSHAPE_H
#define OPENMW_MWPHYSICS_SCENERYSHAPE_H

#include "scenery.hpp"

namespace MWPhysics
{
    std::shared_ptr<const SceneryShape> buildSceneryShape(
        Furnishing type, std::string_view model, std::span<const SurfaceTriangle> triangles);
}

#endif
