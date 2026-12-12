#include "recastmeshbuilder.hpp"

#include <components/misc/convert.hpp>
#include <components/physicshelpers/aabb.hpp>
#include <components/physicshelpers/heightfield.hpp>
#include <components/terrain/landgrid.hpp>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/TransformedShape.h>

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <vector>

namespace DetourNavigator
{
    namespace
    {
        class TriangleCollector final : public JPH::TransformedShapeCollector
        {
        public:
            TriangleCollector(const JPH::AABox& bounds, AreaType areaType, std::vector<RecastMeshTriangle>& triangles)
                : mBounds(bounds)
                , mAreaType(areaType)
                , mTriangles(triangles)
            {
            }

            void AddHit(const JPH::TransformedShape& leaf) override
            {
                // Jolt resolves child transforms and centre-of-mass offsets.
                // Keep vertices relative to the leaf until the final world-space conversion.
                JPH::Shape::GetTrianglesContext context;
                leaf.GetTrianglesStart(context, mBounds, leaf.mShapePositionCOM);
                constexpr int batchSize = 256;
                JPH::Float3 vertices[3 * batchSize];
                const bool reverse = leaf.mShape->GetType() != JPH::EShapeType::HeightField;
                while (const int count = leaf.GetTrianglesNext(context, batchSize, vertices))
                {
                    for (int i = 0; i < count; ++i)
                    {
                        RecastMeshTriangle triangle;
                        triangle.mAreaType = mAreaType;
                        JPH::AABox bounds;
                        for (int j = 0; j < 3; ++j)
                        {
                            const JPH::Vec3 point(leaf.mShapePositionCOM + JPH::Vec3(vertices[3 * i + j]));
                            bounds.Encapsulate(point);
                            triangle.mVertices[reverse ? 2 - j : j] = Misc::Convert::toOsg(point);
                        }
                        // GetTrianglesNext culls batches rather than individual triangles.
                        if (bounds.Overlaps(mBounds))
                            mTriangles.push_back(triangle);
                    }
                }
            }

        private:
            JPH::AABox mBounds;
            AreaType mAreaType;
            std::vector<RecastMeshTriangle>& mTriangles;
        };

        float getHeightfieldScale(int cellSize, std::size_t dataSize)
        {
            return static_cast<float>(cellSize) / static_cast<float>(dataSize - 1);
        }

        bool isNan(const RecastMeshTriangle& triangle)
        {
            for (std::size_t i = 0; i < 3; ++i)
                if (std::isnan(triangle.mVertices[i].x()) || std::isnan(triangle.mVertices[i].y())
                    || std::isnan(triangle.mVertices[i].z()))
                    return true;
            return false;
        }

    }

    Mesh makeMesh(std::vector<RecastMeshTriangle>&& triangles, const osg::Vec3f& shift)
    {
        std::vector<osg::Vec3f> uniqueVertices;
        uniqueVertices.reserve(3 * triangles.size());

        for (const RecastMeshTriangle& triangle : triangles)
            for (const osg::Vec3f& vertex : triangle.mVertices)
                uniqueVertices.push_back(vertex);

        std::sort(uniqueVertices.begin(), uniqueVertices.end());
        uniqueVertices.erase(std::unique(uniqueVertices.begin(), uniqueVertices.end()), uniqueVertices.end());

        std::vector<int> indices;
        indices.reserve(3 * triangles.size());
        std::vector<AreaType> areaTypes;
        areaTypes.reserve(triangles.size());

        for (const RecastMeshTriangle& triangle : triangles)
        {
            areaTypes.push_back(triangle.mAreaType);

            for (const osg::Vec3f& vertex : triangle.mVertices)
            {
                const auto it = std::lower_bound(uniqueVertices.begin(), uniqueVertices.end(), vertex);
                assert(it != uniqueVertices.end());
                assert(*it == vertex);
                indices.push_back(static_cast<int>(it - uniqueVertices.begin()));
            }
        }

        triangles.clear();

        std::vector<float> vertices;
        vertices.reserve(3 * uniqueVertices.size());

        for (const osg::Vec3f& vertex : uniqueVertices)
        {
            vertices.push_back(vertex.x() + shift.x());
            vertices.push_back(vertex.y() + shift.y());
            vertices.push_back(vertex.z() + shift.z());
        }

        return Mesh(std::move(indices), std::move(vertices), std::move(areaTypes));
    }

    Mesh makeMesh(const Heightfield& heightfield)
    {
        const std::size_t height = heightfield.mLength;
        if (height < 2 || heightfield.mOriginalSize < 2 || heightfield.mHeights.size() < 2 * height)
            return Mesh({}, {}, {});
        const std::size_t width = heightfield.mHeights.size() / height;
        const float scale = getHeightfieldScale(heightfield.mCellSize, heightfield.mOriginalSize);
        const float cellSize = static_cast<float>(heightfield.mCellSize);
        const float originX = heightfield.mCellPosition.x() * cellSize + heightfield.mMinX * scale;
        const float originY = heightfield.mCellPosition.y() * cellSize + heightfield.mMinY * scale;

        // A regular grid already has unique vertices and known indices. Build it
        // directly, without sorting and deduplicating the expanded triangles.
        std::vector<float> vertices;
        vertices.reserve(3 * width * height);
        for (std::size_t y = 0; y < height; ++y)
            for (std::size_t x = 0; x < width; ++x)
            {
                vertices.push_back(originX + static_cast<float>(x) * scale);
                vertices.push_back(originY + static_cast<float>(y) * scale);
                vertices.push_back(heightfield.mHeights[x + y * width]);
            }

        std::vector<int> indices;
        const auto count = 2 * (width - 1) * (height - 1);
        indices.reserve(3 * count);
        Terrain::forEachLandTriangle(width, height, heightfield.mMinX, heightfield.mMinY,
            [&](std::size_t a, std::size_t b, std::size_t c) {
                // Recast exchanges Y and Z, reversing the winding.
                indices.push_back(static_cast<int>(a));
                indices.push_back(static_cast<int>(c));
                indices.push_back(static_cast<int>(b));
            });
        return Mesh(std::move(indices), std::move(vertices), std::vector<AreaType>(count, AreaType_ground));
    }

    RecastMeshBuilder::RecastMeshBuilder(const TileBounds& bounds) noexcept
        : mBounds(bounds)
    {
    }

    void RecastMeshBuilder::addObject(const JPH::Shape& shape, const osg::Matrixd& transform, const AreaType areaType,
        std::shared_ptr<const Resource::PhysicsShape> source, const ObjectTransform& objectTransform)
    {
        const auto object = PhysicsSystemHelpers::getTransformedShape(shape, transform);
        const JPH::AABox tile(
            JPH::Vec3(mBounds.mMin.x(), mBounds.mMin.y(), std::numeric_limits<float>::lowest()),
            JPH::Vec3(mBounds.mMax.x(), mBounds.mMax.y(), std::numeric_limits<float>::max()));
        const auto bounds = object.GetWorldSpaceBounds().Intersect(tile);
        if (bounds.IsValid())
        {
            TriangleCollector collector(bounds, areaType, mTriangles);
            object.CollectTransformedShapes(bounds, collector);
        }
        mSources.push_back(MeshSource{ std::move(source), objectTransform, areaType });
    }

    void RecastMeshBuilder::addWater(const osg::Vec2i& cellPosition, const Water& water)
    {
        mWater.push_back(CellWater{ cellPosition, water });
    }

    void RecastMeshBuilder::addHeightfield(const osg::Vec2i& cellPosition, int cellSize, float height)
    {
        if (const auto intersection = getIntersection(mBounds, maxCellTileBounds(cellPosition, cellSize)))
            mFlatHeightfields.emplace_back(FlatHeightfield{ cellPosition, cellSize, height });
    }

    void RecastMeshBuilder::addHeightfield(const osg::Vec2i& cellPosition, int cellSize, const float* heights,
        std::size_t size, float minHeight, float maxHeight)
    {
        const auto intersection = getIntersection(mBounds, maxCellTileBounds(cellPosition, cellSize));
        if (!intersection.has_value())
            return;

        const osg::Vec3f shift = PhysicsSystemHelpers::getHeightfieldShift(
            cellPosition.x(), cellPosition.y(), cellSize, minHeight, maxHeight);
        const float stepSize = getHeightfieldScale(cellSize, size);
        const float halfCellSize = static_cast<float>(cellSize) * 0.5f;
        const auto local = [&](float v, float axisShift) { return (v - axisShift + halfCellSize) / stepSize; };
        const auto index = [&](float v, int add) -> std::size_t {
            const int value = static_cast<int>(v) + add;
            if (value <= 0)
                return 0;
            return std::min(static_cast<std::size_t>(value), size);
        };
        const std::size_t minX = index(std::round(local(intersection->mMin.x(), shift.x())), -1);
        const std::size_t minY = index(std::round(local(intersection->mMin.y(), shift.y())), -1);
        const std::size_t maxX = index(std::round(local(intersection->mMax.x(), shift.x())), 1);
        const std::size_t maxY = index(std::round(local(intersection->mMax.y(), shift.y())), 1);
        const std::size_t endX = std::min(maxX + 1, size);
        const std::size_t endY = std::min(maxY + 1, size);
        const std::size_t sliceSize = (endX - minX) * (endY - minY);
        if (sliceSize == 0)
            return;
        std::vector<float> tileHeights;
        tileHeights.reserve(sliceSize);
        for (std::size_t y = minY; y < endY; ++y)
            for (std::size_t x = minX; x < endX; ++x)
                tileHeights.push_back(heights[x + y * size]);
        Heightfield heightfield;
        heightfield.mCellPosition = cellPosition;
        heightfield.mCellSize = cellSize;
        heightfield.mLength = static_cast<std::uint8_t>(endY - minY);
        heightfield.mMinHeight = minHeight;
        heightfield.mMaxHeight = maxHeight;
        heightfield.mHeights = std::move(tileHeights);
        heightfield.mOriginalSize = size;
        heightfield.mMinX = static_cast<std::uint8_t>(minX);
        heightfield.mMinY = static_cast<std::uint8_t>(minY);
        mHeightfields.push_back(std::move(heightfield));
    }

    std::shared_ptr<RecastMesh> RecastMeshBuilder::create(const Version& version) &&
    {
        mTriangles.erase(std::remove_if(mTriangles.begin(), mTriangles.end(), isNan), mTriangles.end());
        std::sort(mTriangles.begin(), mTriangles.end());
        std::sort(mWater.begin(), mWater.end());
        std::sort(mHeightfields.begin(), mHeightfields.end());
        std::sort(mFlatHeightfields.begin(), mFlatHeightfields.end());
        Mesh mesh = makeMesh(std::move(mTriangles));
        return std::make_shared<RecastMesh>(version, std::move(mesh), std::move(mWater), std::move(mHeightfields),
            std::move(mFlatHeightfields), std::move(mSources));
    }
}
