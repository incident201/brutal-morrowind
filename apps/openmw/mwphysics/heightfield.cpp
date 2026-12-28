#include "heightfield.hpp"

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>

#include <components/terrain/landgrid.hpp>

#include "mtphysics.hpp"

#include <stdexcept>

namespace MWPhysics
{
    JPH::ShapeRefC HeightField::makeShape(const float* heights, int size, int verts, float minH, float maxH)
    {
        if (verts < 2 || size <= 0 || !heights)
            throw std::invalid_argument("Invalid terrain grid");
        // HeightFieldShape always splits quads along the same diagonal. LAND
        // alternates them. Use a static Jolt mesh so slopes, contacts, rays
        // and navigation follow the triangles the player actually sees.
        const std::size_t width = minH == maxH ? 2 : static_cast<std::size_t>(verts);
        const float spacing = static_cast<float>(size) / static_cast<float>(width - 1);
        JPH::MeshShapeSettings settings;
        settings.mTriangleVertices.reserve(width * width);
        for (std::size_t row = 0; row < width; ++row)
            for (std::size_t col = 0; col < width; ++col)
                settings.mTriangleVertices.emplace_back(static_cast<float>(col) * spacing,
                    static_cast<float>(row) * spacing, heights[col + row * width]);
        settings.mIndexedTriangles.reserve(2 * (width - 1) * (width - 1));
        Terrain::forEachLandTriangle(width, width, 0, 0, [&](std::size_t a, std::size_t b, std::size_t c) {
            settings.mIndexedTriangles.emplace_back(
                static_cast<JPH::uint32>(a), static_cast<JPH::uint32>(b), static_cast<JPH::uint32>(c));
        });
        const auto shape = settings.Create();
        if (shape.HasError())
            throw std::runtime_error("Invalid terrain collision: " + std::string(shape.GetError().c_str()));
        return shape.Get();
    }

    HeightField::HeightField(const JPH::Shape& shape, int x, int y, int size, PhysicsTaskScheduler* scheduler,
        std::shared_ptr<const ESMTerrain::LandObject> holdObject)
        : mTaskScheduler(scheduler)
        , mHoldObject(std::move(holdObject))
    {
        JPH::BodyCreationSettings body(&shape, JPH::RVec3(x * size, y * size, 0), JPH::Quat::sIdentity(),
            JPH::EMotionType::Static, ObjectLayers::HEIGHTMAP);
        mPhysicsBody = mTaskScheduler->createPhysicsBody(body);
        mTaskScheduler->addCollisionObject(mPhysicsBody);
    }

    HeightField::~HeightField()
    {
        mTaskScheduler->destroyCollisionObject(mPhysicsBody);
    }
}
