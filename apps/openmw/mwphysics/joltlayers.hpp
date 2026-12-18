#ifndef OPENMW_MWPHYSICS_JOLTLAYERS_H
#define OPENMW_MWPHYSICS_JOLTLAYERS_H

#include <array>
#include <cstdint>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayerInterfaceTable.h>
#include <Jolt/Physics/Collision/BroadPhase/ObjectVsBroadPhaseLayerFilterTable.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/ObjectLayerPairFilterTable.h>

namespace MWPhysics
{
    namespace BroadPhaseLayers
    {
        inline constexpr JPH::BroadPhaseLayer WORLD{ 0 };
        inline constexpr JPH::BroadPhaseLayer MOVING{ 1 };
        inline constexpr JPH::BroadPhaseLayer QUERY_ONLY{ 2 };
        inline constexpr unsigned Count = 3;
    }

    // Compact sequential Jolt object layers for rigid bodies.
    // Query masks (including nearby.COLLISION_TYPE) live in Layers below.
    namespace ObjectLayers
    {
        inline constexpr JPH::ObjectLayer INACTIVE = 0;
        inline constexpr JPH::ObjectLayer WORLD = 1;
        inline constexpr JPH::ObjectLayer DOOR = 2;
        inline constexpr JPH::ObjectLayer ACTOR = 3;
        inline constexpr JPH::ObjectLayer HEIGHTMAP = 4;
        inline constexpr JPH::ObjectLayer PROJECTILE = 5;
        inline constexpr JPH::ObjectLayer WATER = 6;
        inline constexpr JPH::ObjectLayer CAMERA_ONLY = 7;
        inline constexpr JPH::ObjectLayer VISUAL_ONLY = 8;
        inline constexpr JPH::ObjectLayer RAGDOLL = 9;
        inline constexpr JPH::ObjectLayer PROP = 10;
        // Keep a movable piece of the level solid for character sweeps.
        inline constexpr JPH::ObjectLayer FURNITURE = 11;
        inline constexpr JPH::ObjectLayer HELD_RAGDOLL = 12;
        inline constexpr JPH::ObjectLayer HELD_PROP = 13;
        inline constexpr JPH::ObjectLayer HELD_FURNITURE = 14;
        // Force-limited feet participate only in the solver. They are never
        // obstacles for actor motion, projectiles, ray casts or interaction.
        inline constexpr JPH::ObjectLayer FOOT = 15;
        inline constexpr JPH::ObjectLayer SLIDING_FOOT = 16;
        inline constexpr JPH::ObjectLayer MOVEMENT_HULL = 17;
        inline constexpr JPH::ObjectLayer RIGID_SURFACE = 18;
        // Animation-only rigid meshes, independent of both the corpse
        // and inventory. They settle on scenery and never block queries.
        inline constexpr JPH::ObjectLayer LOOSE_MESH = 19;
        inline constexpr unsigned Count = 20;

        constexpr bool isHeld(JPH::ObjectLayer layer)
        {
            return layer == HELD_RAGDOLL || layer == HELD_PROP || layer == HELD_FURNITURE;
        }

        constexpr JPH::ObjectLayer withHeld(JPH::ObjectLayer layer)
        {
            switch (layer)
            {
                case RAGDOLL:
                    return HELD_RAGDOLL;
                case PROP:
                    return HELD_PROP;
                case FURNITURE:
                    return HELD_FURNITURE;
                default:
                    return layer;
            }
        }

        constexpr JPH::ObjectLayer withoutHeld(JPH::ObjectLayer layer)
        {
            switch (layer)
            {
                case HELD_RAGDOLL:
                    return RAGDOLL;
                case HELD_PROP:
                    return PROP;
                case HELD_FURNITURE:
                    return FURNITURE;
                default:
                    return layer;
            }
        }

        constexpr bool isFoot(JPH::ObjectLayer layer)
        {
            return layer == FOOT || layer == SLIDING_FOOT;
        }

        constexpr bool isDynamicWorld(JPH::ObjectLayer layer)
        {
            return layer == RAGDOLL || layer == PROP || layer == FURNITURE || layer == HELD_RAGDOLL
                || layer == HELD_PROP || layer == HELD_FURNITURE || layer == LOOSE_MESH;
        }

        constexpr JPH::BroadPhaseLayer broadPhaseLayer(JPH::ObjectLayer layer)
        {
            switch (layer)
            {
                case WORLD:
                case DOOR:
                case HEIGHTMAP:
                case CAMERA_ONLY:
                case MOVEMENT_HULL:
                case RIGID_SURFACE:
                    return BroadPhaseLayers::WORLD;
                case ACTOR:
                case RAGDOLL:
                case PROP:
                case FURNITURE:
                case HELD_RAGDOLL:
                case HELD_PROP:
                case HELD_FURNITURE:
                case FOOT:
                case SLIDING_FOOT:
                case LOOSE_MESH:
                    return BroadPhaseLayers::MOVING;
                default:
                    return BroadPhaseLayers::QUERY_ONLY;
            }
        }
    }

    // Public collision type bitmasks (preserved for OpenMW queries and Lua nearby.COLLISION_TYPE).
    namespace Layers
    {
        // Any static mesh (floors, walls, rocks etc)
        static constexpr std::uint16_t WORLD = 1 << 0;

        // Static geometry doors that animate
        static constexpr std::uint16_t DOOR = 1 << 1;

        // Any moving actors (player, NPCs, creatures)
        static constexpr std::uint16_t ACTOR = 1 << 2;

        // Static terrain collider
        static constexpr std::uint16_t HEIGHTMAP = 1 << 3;

        // A dynamic, moving projectile (magic bolt, arrows, bolts, throwing stars etc)
        static constexpr std::uint16_t PROJECTILE = 1 << 4;

        // Water body, detection primarily used for water walking
        static constexpr std::uint16_t WATER = 1 << 5;

        // Only camera collision checks pass for these objects
        static constexpr std::uint16_t CAMERA_ONLY = 1 << 6;

        // Only visual collision checks pass for these objects
        static constexpr std::uint16_t VISUAL_ONLY = 1 << 7;

        // Dynamic objects in the world, i.e sweet roll
        static constexpr std::uint16_t DYNAMIC_WORLD = 1 << 8;

        // Props also obstruct world rays. Movement can step on individual links,
        // but the ground probe for placing actors ignores them.
        inline constexpr std::uint16_t PROP = WORLD | DYNAMIC_WORLD;
        inline constexpr std::uint16_t RAGDOLL = DYNAMIC_WORLD;
        inline constexpr std::uint16_t SCENERY = WORLD | DOOR | HEIGHTMAP;

        constexpr std::uint16_t group(JPH::ObjectLayer layer)
        {
            constexpr std::array<std::uint16_t, ObjectLayers::Count> table = {
                0,           // INACTIVE
                WORLD,       // WORLD
                DOOR,        // DOOR
                ACTOR,       // ACTOR
                HEIGHTMAP,   // HEIGHTMAP
                PROJECTILE,  // PROJECTILE
                WATER,       // WATER
                CAMERA_ONLY, // CAMERA_ONLY
                VISUAL_ONLY, // VISUAL_ONLY
                RAGDOLL,     // RAGDOLL
                PROP,        // PROP
                PROP,        // FURNITURE
                RAGDOLL,     // HELD_RAGDOLL
                PROP,        // HELD_PROP
                PROP,        // HELD_FURNITURE
                0,           // FOOT
                0,           // SLIDING_FOOT
                WORLD,       // MOVEMENT_HULL
                WORLD,       // RIGID_SURFACE
                0,           // LOOSE_MESH
            };
            return layer < ObjectLayers::Count ? table[layer] : 0;
        }
    }

    namespace ObjectLayers
    {
        constexpr JPH::ObjectLayer fromCollisionType(int collisionType)
        {
            switch (collisionType)
            {
                case Layers::WORLD:
                    return WORLD;
                case Layers::DOOR:
                    return DOOR;
                case Layers::ACTOR:
                    return ACTOR;
                case Layers::HEIGHTMAP:
                    return HEIGHTMAP;
                case Layers::PROJECTILE:
                    return PROJECTILE;
                case Layers::WATER:
                    return WATER;
                case Layers::CAMERA_ONLY:
                    return CAMERA_ONLY;
                case Layers::VISUAL_ONLY:
                    return VISUAL_ONLY;
                case Layers::DYNAMIC_WORLD:
                    return RAGDOLL;
                case Layers::PROP:
                    return PROP;
                default:
                    return INACTIVE;
            }
        }
    }

    enum CollisionMask
    {
        CollisionMask_Default = Layers::WORLD | Layers::HEIGHTMAP | Layers::ACTOR | Layers::DOOR,
        CollisionMask_AnyPhysical
        = Layers::WORLD | Layers::HEIGHTMAP | Layers::ACTOR | Layers::DOOR | Layers::PROJECTILE | Layers::WATER,
    };

    class JoltBPLayerInterface final : public JPH::BroadPhaseLayerInterfaceTable
    {
    public:
        JoltBPLayerInterface()
            : JPH::BroadPhaseLayerInterfaceTable(ObjectLayers::Count, BroadPhaseLayers::Count)
        {
            for (JPH::ObjectLayer layer = 0; layer < ObjectLayers::Count; ++layer)
                MapObjectToBroadPhaseLayer(layer, ObjectLayers::broadPhaseLayer(layer));
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
            SetBroadPhaseLayerName(BroadPhaseLayers::WORLD, "World");
            SetBroadPhaseLayerName(BroadPhaseLayers::MOVING, "Moving");
            SetBroadPhaseLayerName(BroadPhaseLayers::QUERY_ONLY, "Query");
#endif
        }
    };

    // Solver filters. Character and projectile casts use their own game masks.
    class JoltObjectLayerPairFilter final : public JPH::ObjectLayerPairFilterTable
    {
    public:
        JoltObjectLayerPairFilter()
            : JPH::ObjectLayerPairFilterTable(ObjectLayers::Count)
        {
            constexpr std::array solidScenery = {
                ObjectLayers::WORLD,
                ObjectLayers::RIGID_SURFACE,
                ObjectLayers::HEIGHTMAP,
                ObjectLayers::DOOR,
            };
            constexpr std::array dynamicBodies = {
                ObjectLayers::RAGDOLL,
                ObjectLayers::PROP,
                ObjectLayers::FURNITURE,
            };
            for (JPH::ObjectLayer s : solidScenery)
                EnableCollision(ObjectLayers::LOOSE_MESH, s);
            for (JPH::ObjectLayer foot : { ObjectLayers::FOOT, ObjectLayers::SLIDING_FOOT })
            {
                EnableCollision(foot, ObjectLayers::RAGDOLL);
                for (JPH::ObjectLayer s : solidScenery)
                    EnableCollision(foot, s);
            }
            for (JPH::ObjectLayer dyn : dynamicBodies)
            {
                for (JPH::ObjectLayer s : solidScenery)
                    EnableCollision(dyn, s);
                EnableCollision(dyn, ObjectLayers::CAMERA_ONLY);
                // Loose props, including dropped equipment, collide with living
                // actors. ActorConvexCallback keeps them out of the walkable hull.
                EnableCollision(dyn, ObjectLayers::ACTOR);
                for (JPH::ObjectLayer other : dynamicBodies)
                    EnableCollision(dyn, other);
            }
        }
    };

    class JoltObjectVsBroadPhaseLayerFilter final : public JPH::ObjectVsBroadPhaseLayerFilterTable
    {
    public:
        JoltObjectVsBroadPhaseLayerFilter(
            const JPH::BroadPhaseLayerInterface& bpInterface, const JPH::ObjectLayerPairFilter& pairFilter)
            : JPH::ObjectVsBroadPhaseLayerFilterTable(
                bpInterface, BroadPhaseLayers::Count, pairFilter, ObjectLayers::Count)
        {
        }
    };
}

#endif
