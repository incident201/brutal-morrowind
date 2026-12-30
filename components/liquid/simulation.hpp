#ifndef OPENMW_COMPONENTS_LIQUID_SIMULATION_H
#define OPENMW_COMPONENTS_LIQUID_SIMULATION_H

#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include <osg/Vec3d>
#include <osg/Vec3f>

namespace Liquid
{
    // One world, one set of limits. Query budgets include emitter placement.
    struct Limits
    {
        static constexpr unsigned commands = 32;
        static constexpr unsigned drops = 768;
        static constexpr unsigned spheres = 64;
        static constexpr unsigned rays = 768;
        static constexpr unsigned segments = 4;
    };

    using Id = std::uint64_t;
    using Vec = osg::Vec3f;

    // World positions, velocities and accelerations use engine units. Volumes are in ml.
    float radius(float volume);

    struct Material
    {
        float gravity = 1.f;
        float drag = .12f;
        Vec color{ .25f, .66f, .8f };
        float opacity = .68f;
        float lifetime = 4.f;
    };

    struct Emission
    {
        Vec position, velocity;
        float volume = 250.f;
        std::shared_ptr<const Material> material;
        std::uint32_t seed = 0;
        bool ignorePlayer = false;
    };

    enum class Surface : std::uint8_t
    {
        None,
        Static,
        Terrain,
        Door,
        Prop,
        Actor,
        Ragdoll,
        Water,
        Invalid,
        Count
    };

    struct Hit
    {
        Surface surface = Surface::None;
        Vec point, normal;
        Id receiver = 0;
    };

    // Called only during the simulation update, on the world thread.
    struct Scene
    {
        virtual ~Scene() = default;
        virtual Hit cast(const Vec& from, const Vec& to, float radius, bool ignorePlayer) const = 0;
        virtual bool active(const Vec& point) const = 0;
    };

    struct Contact : Hit
    {
        Id emission;
        Vec velocity;
        float volume;
        double time;
    };

    struct Drop
    {
        Id emission;
        osg::Vec3d position, velocity;
        float volume, size;
        std::shared_ptr<const Material> material;
        std::uint32_t seed;
        bool ignorePlayer;
        float age = 0.f;
    };

    struct Counters
    {
        double emitted = 0, dispersed = 0, rejected = 0;
        std::array<unsigned, static_cast<unsigned>(Surface::Count)> hits{};
        unsigned sphereLimit = 0, rayLimit = 0, dropLimit = 0;
        unsigned spheres = 0, rays = 0, peakDrops = 0;
        double queryMs = 0;
    };

    class Simulation
    {
    public:
        Simulation();
        void clear();
        bool empty() const { return mDrops.empty(); }
        double time() const { return mTime; }
        std::span<const Drop> drops() const { return mDrops; }
        std::span<const Contact> contacts() const { return mContacts; }
        const Counters& counters() const { return mCounters; }

        // beginFrame -> optional queries/emissions -> advance, once per positive game dt.
        void beginFrame();
        Hit cast(const Scene& scene, const Vec& from, const Vec& to, float size, bool ignorePlayer);
        Id emit(const Emission& request);
        void advance(const Scene& scene, float dt);

    private:
        bool move(const Scene& scene, Drop& drop, float dt);

        Counters mCounters;
        std::vector<Drop> mDrops;
        std::vector<Contact> mContacts;
        Id mNextId = 1;
        double mTime = 0;
    };
}

#endif
