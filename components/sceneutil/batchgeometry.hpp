#ifndef OPENMW_SCENEUTIL_BATCHGEOMETRY_H
#define OPENMW_SCENEUTIL_BATCHGEOMETRY_H

#include <cstdint>
#include <optional>
#include <vector>

#include <osg/Geometry>

namespace SceneUtil
{
    /// Returns true if the caller needs to invalidate its OSG bound.
    bool updateBatchBounds(osg::BoundingBoxf& padded, const osg::BoundingBoxf& bounds);

    // All arrays are borrowed from the source geometry for the duration of preparation.
    struct BatchGeometry
    {
        const osg::Vec3Array* positions;
        const osg::Vec3Array* normals;
        const osg::Array* colors;
        const osg::Vec4Array* tangents;
        std::uint8_t uvMask;

        static std::optional<BatchGeometry> inspect(const osg::Geometry& geometry);
        bool extractTriangles(const osg::Geometry& geometry, bool flip, std::vector<std::uint32_t>& out) const;
    };
}

#endif
