#include "rigidsurface.hpp"

#include <algorithm>
#include <cstdint>
#include <numeric>
#include <unordered_map>
#include <vector>

#include <Jolt/Physics/Collision/PhysicsMaterial.h>

namespace PhysicsSystemHelpers
{
    namespace
    {
        struct Components
        {
            explicit Components(std::size_t count)
                : mParent(count)
            {
                std::iota(mParent.begin(), mParent.end(), std::size_t(0));
            }

            std::size_t root(std::size_t i)
            {
                while (mParent[i] != i)
                {
                    mParent[i] = mParent[mParent[i]];
                    i = mParent[i];
                }
                return i;
            }

            void join(std::size_t a, std::size_t b) { mParent[root(a)] = root(b); }

            std::vector<std::size_t> mParent;
        };

        // Corner indices in the first triangle, ordered by vertex index.
        struct Edge
        {
            std::size_t a, b;
            bool shared = false;
        };

        struct VertexPair
        {
            JPH::uint32 front = 0;
            JPH::uint32 back = 0;
        };
    }

    void addBackFacesToOpenComponents(JPH::MeshShapeSettings& mesh)
    {
        // Jolt 5.7 uses one-sided triangles for simulation, including its
        // linear casts. A NIF can model a wall or stair riser with an open
        // sheet. Only connected components with a boundary need a back.
        auto& vertices = mesh.mTriangleVertices;
        auto& triangles = mesh.mIndexedTriangles;
        const std::size_t count = triangles.size();
        Components surfaces(count);
        Components corners(3 * count);
        std::vector<bool> open(count);
        {
            std::vector<JPH::Vec3> normals;
            normals.reserve(count);
            std::unordered_map<std::uint64_t, Edge> edges;
            edges.reserve(count * 2);
            for (std::size_t i = 0; i < count; ++i)
            {
                const auto* indices = triangles[i].mIdx;
                const JPH::Vec3 v0(vertices[indices[0]]), v1(vertices[indices[1]]), v2(vertices[indices[2]]);
                normals.push_back((v1 - v0).Cross(v2 - v0).NormalizedOr(JPH::Vec3::sZero()));
                for (std::size_t j = 0; j < 3; ++j)
                {
                    auto a = j;
                    auto b = (j + 1) % 3;
                    if (indices[a] > indices[b])
                        std::swap(a, b);
                    const auto key = (std::uint64_t(indices[a]) << 32) | indices[b];
                    auto [it, first] = edges.try_emplace(key, Edge{ 3 * i + a, 3 * i + b });
                    if (first)
                        continue;
                    auto& edge = it->second;
                    edge.shared = true;
                    const auto other = edge.a / 3;
                    surfaces.join(i, other);

                    // A convex edge is concave on the reverse side. Jolt
                    // replaces a concave edge normal by the face normal,
                    // which can push a leg sideways by its full width as it
                    // rolls over a stair. Keep sharp edges active on both
                    // sides, while welding the interior of a smooth patch.
                    if (normals[i].Dot(normals[other]) >= mesh.mActiveEdgeCosThresholdAngle)
                    {
                        corners.join(3 * i + a, edge.a);
                        corners.join(3 * i + b, edge.b);
                    }
                }
            }
            for (const auto& [key, edge] : edges)
                if (!edge.shared)
                    open[surfaces.root(edge.a / 3)] = true;
        }

        if (std::none_of(open.begin(), open.end(), [](bool value) { return value; }))
            return;
        // Jolt already encodes a material index per triangle. All faces
        // still use the same physical material.
        mesh.mMaterials.resize(3, JPH::PhysicsMaterial::sDefault);
        std::vector<bool> used(vertices.size());
        std::vector<VertexPair> pairs(3 * count);
        for (std::size_t i = 0; i < count; ++i)
        {
            if (!open[surfaces.root(i)])
                continue;
            auto& triangle = triangles[i];
            JPH::uint32 reverse[3];
            for (unsigned j = 0; j < 3; ++j)
            {
                auto& pair = pairs[corners.root(3 * i + j)];
                if (pair.back == 0)
                {
                    const auto index = triangle.mIdx[j];
                    const auto vertex = vertices[index];
                    pair.front = index;
                    if (used[index])
                    {
                        pair.front = static_cast<JPH::uint32>(vertices.size());
                        vertices.push_back(vertex);
                    }
                    used[index] = true;
                    pair.back = static_cast<JPH::uint32>(vertices.size());
                    vertices.push_back(vertex);
                }
                triangle.mIdx[j] = pair.front;
                reverse[j] = pair.back;
            }
            triangle.mMaterialIndex = static_cast<unsigned>(SurfaceSide::Front);
            triangles.emplace_back(reverse[0], reverse[2], reverse[1], static_cast<unsigned>(SurfaceSide::Back));
        }
    }

    SurfaceSide getSurfaceSide(const JPH::MeshShape& mesh, const JPH::SubShapeID& id)
    {
        if (mesh.GetMaterialList().empty())
            return SurfaceSide::Single;
        return static_cast<SurfaceSide>(mesh.GetMaterialIndex(id));
    }
}
