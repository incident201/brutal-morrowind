#include "batchgeometry.hpp"

#include <limits>

#include "batchsettings.hpp"

namespace SceneUtil
{
    bool updateBatchBounds(osg::BoundingBoxf& padded, const osg::BoundingBoxf& bounds)
    {
        if (!bounds.valid())
        {
            if (!padded.valid())
                return false;
            padded.init();
            return true;
        }

        // Keep small movements from dirtying the bounds of all parent groups.
        constexpr float pad = 32.f;
        if (padded.valid() && padded.contains(bounds._min) && padded.contains(bounds._max))
        {
            const float span = (padded._max - padded._min).length();
            if (span <= 256.f || (bounds._max - bounds._min).length() + 2.f * pad >= 0.5f * span)
                return false;
        }
        padded.set(bounds.xMin() - pad, bounds.yMin() - pad, bounds.zMin() - pad, bounds.xMax() + pad,
            bounds.yMax() + pad, bounds.zMax() + pad);
        return true;
    }

    std::optional<BatchGeometry> BatchGeometry::inspect(const osg::Geometry& geometry)
    {
        const auto reject = [](BatchFallback reason) {
            reportBatchFallback(reason);
            return std::nullopt;
        };
        BatchGeometry result{};
        result.positions = dynamic_cast<const osg::Vec3Array*>(geometry.getVertexArray());
        if (!result.positions || result.positions->empty()
            || result.positions->size() > std::numeric_limits<std::uint32_t>::max())
            return reject(BatchFallback::Position);
        const std::size_t count = result.positions->size();
        const auto supportedBinding = [count](const osg::Array& a) {
            return (a.getBinding() == osg::Array::BIND_PER_VERTEX && a.getNumElements() == count)
                || (a.getBinding() == osg::Array::BIND_OVERALL && a.getNumElements() != 0);
        };
        result.normals = dynamic_cast<const osg::Vec3Array*>(geometry.getNormalArray());
        if (geometry.getNormalArray() && (!result.normals || !supportedBinding(*result.normals)))
            return reject(BatchFallback::Normal);
        result.colors = geometry.getColorArray();
        if (result.colors
            && ((!dynamic_cast<const osg::Vec4Array*>(result.colors)
                    && !dynamic_cast<const osg::Vec3Array*>(result.colors))
                || !supportedBinding(*result.colors)))
            return reject(BatchFallback::Color);
        if (geometry.getSecondaryColorArray() || geometry.getFogCoordArray())
            return reject(BatchFallback::ExtraAttribute);
        for (const auto& a : geometry.getVertexAttribArrayList())
            if (a)
                return reject(BatchFallback::ExtraAttribute);
        for (unsigned int u = 0; u < geometry.getNumTexCoordArrays(); ++u)
        {
            const auto* a = geometry.getTexCoordArray(u);
            if (!a)
                continue;
            if (a->getNumElements() != count || a->getBinding() != osg::Array::BIND_PER_VERTEX)
                return reject(BatchFallback::TexCoord);
            if (u == 7)
            {
                result.tangents = dynamic_cast<const osg::Vec4Array*>(a);
                if (!result.tangents)
                    return reject(BatchFallback::TexCoord);
            }
            else if (u < 4 && dynamic_cast<const osg::Vec2Array*>(a))
                result.uvMask |= static_cast<std::uint8_t>(1u << u);
            else
                return reject(BatchFallback::TexCoord);
        }
        return result;
    }

    bool BatchGeometry::extractTriangles(
        const osg::Geometry& geometry, bool flip, std::vector<std::uint32_t>& out) const
    {
        // Commit only a complete piece. In particular, never join separate strips
        // inside a DrawArrayLengths or silently drop a malformed triangle.
        std::vector<std::uint32_t> indices;
        const auto emit = [&](unsigned int a, unsigned int b, unsigned int c) {
            if (a >= positions->size() || b >= positions->size() || c >= positions->size())
                return false;
            indices.push_back(a);
            indices.push_back(flip ? c : b);
            indices.push_back(flip ? b : c);
            return true;
        };
        const auto reject = [](BatchFallback reason) {
            reportBatchFallback(reason);
            return false;
        };
        for (const auto& ps : geometry.getPrimitiveSetList())
        {
            if (!ps || ps->getNumInstances() > 1 || dynamic_cast<const osg::DrawArrayLengths*>(ps.get()))
                return reject(BatchFallback::Primitive);
            const auto mode = ps->getMode();
            const auto n = ps->getNumIndices();
            if (n == 0)
                continue;
            if (n < 3 || (mode == GL_TRIANGLES && n % 3 != 0))
                return reject(BatchFallback::Primitive);
            if (mode != GL_TRIANGLES && mode != GL_TRIANGLE_STRIP && mode != GL_TRIANGLE_FAN)
                return reject(BatchFallback::Primitive);
            for (unsigned int i = 0; i <= n - 3; i += (mode == GL_TRIANGLES ? 3 : 1))
            {
                const bool odd = mode == GL_TRIANGLE_STRIP && (i & 1);
                const auto a = mode == GL_TRIANGLE_FAN ? 0u : (odd ? i + 1 : i);
                if (!emit(ps->index(a), ps->index(odd ? i : i + 1), ps->index(i + 2)))
                    return reject(BatchFallback::Index);
            }
        }
        if (indices.empty())
            return reject(BatchFallback::Empty);
        out = std::move(indices);
        return true;
    }
}
