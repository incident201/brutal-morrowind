#ifndef OPENMW_MWRENDER_DECAPITATIONCAP_H
#define OPENMW_MWRENDER_DECAPITATIONCAP_H

#include <osg/Geometry>
#include <osg/TriangleIndexFunctor>
#include <osgUtil/Tessellator>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace MWRender
{
    struct CutCapMesh
    {
        std::vector<std::array<osg::Vec3f, 3>> triangles;
        float extent = 0.f;
        std::size_t contours = 0;
        int failure = 0;
    };

    // Skin and equipment can produce intersecting contours in a posed neck.
    // Tessellate their union: a point or centroid inside another contour does
    // not imply full containment, and drawing separate caps creates overlap.
    inline CutCapMesh buildCutCapMesh(const std::vector<osg::Vec3f>& points,
        const std::vector<std::vector<int>>& loops, const osg::Vec3f& center,
        const osg::Vec3f& normal, float maxExtent)
    {
        CutCapMesh result;
        osg::Vec3f u = normal ^ osg::Vec3f(0, 0, 1);
        if (u.length2() < .01f)
            u = normal ^ osg::Vec3f(0, 1, 0);
        u.normalize();
        const osg::Vec3f v = normal ^ u;
        osg::ref_ptr<osg::Geometry> polygon = new osg::Geometry;
        osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
        for (const auto& loop : loops)
        {
            if (loop.size() < 3)
            { result.failure = 8; return result; }
            double area = 0.;
            for (std::size_t i = 0; i < loop.size(); ++i)
            {
                const int a = loop[i], b = loop[(i + 1) % loop.size()];
                if (a < 0 || b < 0 || std::size_t(a) >= points.size() || std::size_t(b) >= points.size())
                { result.failure = 8; return result; }
                const auto da = points[a] - center, db = points[b] - center;
                const osg::Vec2f pa(da * u, da * v), pb(db * u, db * v);
                if (!std::isfinite(pa.x()) || !std::isfinite(pa.y()))
                { result.failure = 8; return result; }
                area += double(pa.x()) * pb.y() - double(pb.x()) * pa.y();
                result.extent = std::max(result.extent, pa.length());
            }
            if (std::abs(area) < .01 || result.extent > maxExtent)
            { result.failure = 8; return result; }
            const auto first = vertices->size();
            // All contours must have the same winding for the nonzero rule
            // to fill nested and overlapping surfaces instead of cutting holes.
            if (area < 0.)
                for (auto it = loop.rbegin(); it != loop.rend(); ++it) vertices->push_back(points[*it]);
            else
                for (int index : loop) vertices->push_back(points[index]);
            polygon->addPrimitiveSet(new osg::DrawArrays(GL_POLYGON, first, loop.size()));
            ++result.contours;
        }
        polygon->setVertexArray(vertices);
        osgUtil::Tessellator tessellator;
        tessellator.setTessellationType(osgUtil::Tessellator::TESS_TYPE_GEOMETRY);
        tessellator.setWindingType(osgUtil::Tessellator::TESS_WINDING_NONZERO);
        tessellator.setTessellationNormal(normal);
        tessellator.retessellatePolygons(*polygon);
        struct Triangles
        {
            std::vector<std::array<unsigned, 3>> values;
            void operator()(unsigned a, unsigned b, unsigned c) { values.push_back({ a, b, c }); }
        };
        osg::TriangleIndexFunctor<Triangles> triangles;
        polygon->accept(triangles);
        const auto* coordinates = static_cast<const osg::Vec3Array*>(polygon->getVertexArray());
        for (const auto& indices : triangles.values)
        {
            std::array<osg::Vec3f, 3> triangle{
                (*coordinates)[indices[0]], (*coordinates)[indices[1]], (*coordinates)[indices[2]] };
            const auto cross = (triangle[1] - triangle[0]) ^ (triangle[2] - triangle[0]);
            if (cross.length2() < 1e-12f)
                continue;
            if (cross * normal < 0.f)
                std::swap(triangle[1], triangle[2]);
            result.triangles.push_back(triangle);
        }
        if (result.triangles.empty())
            result.failure = 9;
        return result;
    }
}

#endif
