#ifndef OPENMW_MWPHYSICS_JOLTLAYERS_H
#define OPENMW_MWPHYSICS_JOLTLAYERS_H

#include <utility>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>

namespace MWPhysics
{
    // Layer that objects can be in, determines which other objects it can collide with
    // JPH::ObjectLayer is either uint16 or uint32 depending on JPH_OBJECT_LAYER_BITS
    namespace Layers
    {
        // Any static mesh (floors, walls, rocks etc)
        static constexpr JPH::ObjectLayer WORLD = 1 << 0;

        // Static geometry doors that animate
        static constexpr JPH::ObjectLayer DOOR = 1 << 1;

        // Any moving actors (player, NPCs, creatures)
        static constexpr JPH::ObjectLayer ACTOR = 1 << 2;

        // Static terrain collider
        static constexpr JPH::ObjectLayer HEIGHTMAP = 1 << 3;

        // A dynamic, moving projectile (magic bolt, arrows, bolts, throwing stars etc)
        static constexpr JPH::ObjectLayer PROJECTILE = 1 << 4;

        // Water body, detection primarily used for water walking
        static constexpr JPH::ObjectLayer WATER = 1 << 5;

        // Only camera collision checks pass for these objects
        static constexpr JPH::ObjectLayer CAMERA_ONLY = 1 << 6;

        // Only visual collision checks pass for these objects
        static constexpr JPH::ObjectLayer VISUAL_ONLY = 1 << 7;

        // Dynamic objects in the world, i.e sweet roll
        static constexpr JPH::ObjectLayer DYNAMIC_WORLD = 1 << 8;

        // Preserve the public query bits (including nearby.COLLISION_TYPE).
        // Props also obstruct world rays. Movement can step on individual links,
        // but the ground probe for placing actors ignores them.
        constexpr JPH::ObjectLayer PROP = WORLD | DYNAMIC_WORLD;
        constexpr JPH::ObjectLayer RAGDOLL = DYNAMIC_WORLD;
        constexpr JPH::ObjectLayer HELD = 1 << 9;
        // Force-limited feet participate only in the solver. They are never
        // obstacles for actor motion, projectiles, ray casts or interaction.
        constexpr JPH::ObjectLayer FOOT = 1 << 11;
        constexpr JPH::ObjectLayer SLIDING_FOOT = FOOT | (1 << 12);
        constexpr JPH::ObjectLayer MOVEMENT_HULL = 1 << 13;
        constexpr JPH::ObjectLayer RIGID_SURFACE = WORLD | (1 << 14);
        // Keep a movable piece of the level solid for character sweeps.
        // This is a dynamic prop, with the movement bit distinguishing it
        // from loose inventory clutter.
        constexpr JPH::ObjectLayer FURNITURE = PROP | MOVEMENT_HULL;
        // Animation-only rigid meshes, independent of both the corpse
        // and inventory. They settle on scenery and never block queries.
        constexpr JPH::ObjectLayer LOOSE_MESH = DYNAMIC_WORLD | (1 << 15);
        constexpr JPH::ObjectLayer INACTIVE = 0;
        constexpr JPH::ObjectLayer SCENERY = WORLD | DOOR | HEIGHTMAP;

        constexpr JPH::ObjectLayer group(JPH::ObjectLayer layer)
        {
            if (layer == MOVEMENT_HULL || layer == RIGID_SURFACE)
                return WORLD;
            return (layer & FOOT) || layer == LOOSE_MESH ? 0 : layer & ~(HELD | MOVEMENT_HULL);
        }
    }

    enum CollisionMask
    {
        CollisionMask_Default = Layers::WORLD | Layers::HEIGHTMAP | Layers::ACTOR | Layers::DOOR,
        CollisionMask_AnyPhysical
        = Layers::WORLD | Layers::HEIGHTMAP | Layers::ACTOR | Layers::DOOR | Layers::PROJECTILE | Layers::WATER,
    };

    namespace BroadPhaseLayers
    {
        constexpr JPH::BroadPhaseLayer WORLD{ 0 };
        constexpr JPH::BroadPhaseLayer MOVING{ 1 };
        constexpr JPH::BroadPhaseLayer QUERY_ONLY{ 2 };
    }

    class JoltBPLayerInterface final : public JPH::BroadPhaseLayerInterface
    {
    public:
        unsigned GetNumBroadPhaseLayers() const override { return 3; }

        JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override
        {
            if (layer & (Layers::DYNAMIC_WORLD | Layers::ACTOR | Layers::DOOR | Layers::FOOT))
                return BroadPhaseLayers::MOVING;
            if (layer & (Layers::WORLD | Layers::HEIGHTMAP | Layers::CAMERA_ONLY | Layers::MOVEMENT_HULL))
                return BroadPhaseLayers::WORLD;
            return BroadPhaseLayers::QUERY_ONLY;
        }

#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
        const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override
        {
            if (layer == BroadPhaseLayers::WORLD)
                return "World";
            return layer == BroadPhaseLayers::MOVING ? "Moving" : "Query";
        }
#endif
    };

    // Solver filters. Character and projectile casts use their own game masks.
    class JoltObjectVsBroadPhaseLayerFilter final : public JPH::ObjectVsBroadPhaseLayerFilter
    {
    public:
        bool ShouldCollide(JPH::ObjectLayer layer, JPH::BroadPhaseLayer tree) const override
        {
            if (layer & (Layers::DYNAMIC_WORLD | Layers::FOOT))
                return tree != BroadPhaseLayers::QUERY_ONLY;
            return (layer & (Layers::SCENERY | Layers::CAMERA_ONLY | Layers::ACTOR)) && tree == BroadPhaseLayers::MOVING;
        }
    };

    class JoltObjectLayerPairFilter final : public JPH::ObjectLayerPairFilter
    {
    public:
        bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override
        {
            if ((a | b) & Layers::HELD)
                return false;
            if (a == Layers::LOOSE_MESH || b == Layers::LOOSE_MESH)
            {
                const auto other = a == Layers::LOOSE_MESH ? b : a;
                return other == Layers::WORLD || other == Layers::RIGID_SURFACE || other == Layers::HEIGHTMAP
                    || other == Layers::DOOR;
            }
            if ((a | b) & Layers::FOOT)
            {
                const auto other = a & Layers::FOOT ? b : a;
                return other == Layers::RAGDOLL || other == Layers::WORLD || other == Layers::RIGID_SURFACE
                    || other == Layers::HEIGHTMAP
                    || other == Layers::DOOR;
            }
            if (!(a & Layers::DYNAMIC_WORLD))
                std::swap(a, b);
            if (!(a & Layers::DYNAMIC_WORLD))
                return false;
            // Loose props, including dropped equipment, collide with living
            // actors. ActorConvexCallback keeps them out of the walkable hull.
            return (b & (Layers::SCENERY | Layers::CAMERA_ONLY | Layers::DYNAMIC_WORLD | Layers::ACTOR)) != 0;
        }
    };
}

#endif
