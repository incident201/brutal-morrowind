#ifndef OPENMW_COMPONENTS_LIQUID_SIMULATION_H
#define OPENMW_COMPONENTS_LIQUID_SIMULATION_H

#include "material.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include <osg/Quat>
#include <osg/Vec3d>

namespace Liquid
{
    // One world, one set of limits. Query budgets include emitter placement.
    struct Limits
    {
        static constexpr unsigned commands = 32, sources = 8, portionsPerSource = 24;
        static constexpr unsigned drops = 768, primaryReserve = 32, fine = 3072, mist = 384;
        static constexpr unsigned links = 256, crowns = 32, children = 40, generations = 2;
        static constexpr unsigned lobes = 8, strands = 6;
        static constexpr unsigned spheres = 64, rays = 768, segments = 4;
        static constexpr unsigned bursts = 100;
        static constexpr unsigned patches = 128, marks = 1024, samples = 40, supportRays = 96;
        static constexpr unsigned turns = 4, beads = 32, paths = 4;
        static constexpr unsigned films = 8, filmBindings = 2, filmFaces = 1024, outlets = 3;
        static constexpr unsigned displaced = 4;
        static constexpr unsigned deposits = drops + bursts;
        // Each transfer can refresh the pool and its connected folds.
        static constexpr unsigned changes
            = (paths + 1) * (deposits + beads + patches) + patches * paths * (segments + 1);
        static constexpr double maxSurfaceDelay = .14;
        static constexpr unsigned projections = 128, projectPerFrame = 12, areasPerFrame = 4, cachedAreas = 16;
        static constexpr unsigned areaNodes = 96, areaIndices = 6144, areaTriangles = 128, projectTriangles = 32;
        // A wide LAND projection borrows several ordinary slots. The
        // number of triangles and height queries per frame stays bounded.
        static constexpr unsigned wideProjection = 3, wideArea = 2;
        static constexpr unsigned maxProjectTriangles = projectTriangles * wideProjection;
        static constexpr unsigned projectionScratchBytes = 24 * 1024;
        static constexpr unsigned decals = 2048, decalVertices = 24576, verticesPerStamp = 288;
        static constexpr unsigned traces = 1536, debugLines = 4096;
        static constexpr unsigned lenses = 48, lensPixels = 128 * 1024;
        static constexpr unsigned ripples = 8;
    };

    using Id = std::uint64_t;
    using Vec = osg::Vec3f;

    // Payload bytes of reusable CPU arrays. Scratch space and detached
    // render snapshots count towards capacity, not the live simulation.
    struct BufferUsage
    {
        std::size_t active = 0, reserved = 0;
        template <class... Arrays>
        void add(bool live, const Arrays&... arrays)
        {
            reserved += ((arrays.capacity() * sizeof(arrays[0])) + ...);
            if (live)
                active += ((arrays.size() * sizeof(arrays[0])) + ...);
        }
    };

    // World positions, velocities and accelerations use engine units. Volumes are in ml.
    float radius(float volume);
    Vec perpendicular(const Vec& unit);
    // Transport a tangent vector across a verified crease. The component
    // parallel to the hinge is unchanged. The two normals must not be opposite.
    Vec transport(const Vec& v, const Vec& a, const Vec& b);
    std::uint32_t mix(std::uint32_t seed);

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
        Budget,
        Count
    };

    struct Hit
    {
        Surface surface = Surface::None;
        Vec point, normal;
        Id receiver = 0;
        // Distinct moving pieces can share the same logical receiver.
        unsigned region = 0;
    };

    // A wet patch on deforming geometry. UV and depth are fixed at impact.
    // Positions, normals and drainage points follow the receiver's pose.
    struct FilmVertex
    {
        osg::Vec3d position;
        Vec normal, uvw;
    };

    // On a topology change a wet receiver may separate into pieces.
    // Report the strongest other footprint in the same sampling frame.
    struct FilmPiece
    {
        unsigned region = 0;
        Vec point;
        float share = 0;
        // A second point on this same piece, sampled from its current
        // geometry in case the transported anchor is no longer on it.
        std::optional<Vec> meshPoint{};
        // Surface orientation transported with the primary anchor. A new
        // fragment can rotate away from the original impact direction.
        std::optional<Vec> normal{};
    };

    struct FilmPose
    {
        Vec centre;
        std::array<Hit, Limits::outlets> tips{};
        unsigned revision = 0, region = 0;
        FilmPiece piece{};
        // A small rigid mesh can fill only part of the projected disk.
        float coveredFraction = 1.f;
    };

    struct FilmBinding
    {
        virtual ~FilmBinding() = default;
        // Drainage anchors are mandatory even when the mesh is invisible.
        virtual std::optional<FilmPose> sample(bool mesh = true) = 0;
        virtual std::span<const FilmVertex> vertices() const = 0;
        virtual std::span<const std::uint16_t> indices() const = 0;
        virtual void measure(BufferUsage&) const {}
    };

    // Axial and transverse scale relative to the equal-volume sphere.
    // Converting both the triangle and the motion uses the same unit-sphere
    // sweep for faces, edges and corners. Normals use its inverse transpose.
    struct Spheroid
    {
        Vec axis{};
        float axial = 1, radial = 1;
        bool round() const { return axial == 1; }
        float bound() const { return std::max(axial, radial); }
        Vec toSphere(const Vec& v) const { return v / radial + axis * ((1.f / axial - 1.f / radial) * (v * axis)); }
        Vec fromSphere(const Vec& v) const { return v * radial + axis * ((axial - radial) * (v * axis)); }
        Vec normal(const Vec& n) const
        {
            Vec result = toSphere(n);
            result.normalize();
            return result;
        }
    };

    // A chord spans [first,last] of a single frame of duration dt.
    // Only the bulk in flight needs temporal geometry and impulse coupling.
    struct Sweep
    {
        float dt = 0, first = 0, last = 1;
        std::span<const Id> ignored{};
        bool push = false;
        Spheroid shape{};
        bool pickItems = false;
    };

    struct SweepHit : Hit
    {
        Vec surfaceVelocity{};
        float impulseMass = 0;
        float fraction = -1; // negative for a snapshot cast without time of impact
    };

    struct QueryBudget
    {
        unsigned spheres = 0, rays = 0, sphereLimit = 0, rayLimit = 0;
        bool claim(float size);
    };

    // No object handles survive a scene query.
    struct SupportPose
    {
        Vec position, scale{ 1, 1, 1 };
        osg::Quat rotation;
        bool operator==(const SupportPose&) const = default;
    };

    // A rigid displacement for film clipped to one receiver. Positions on
    // opposite sides of a world-space jump must never be connected.
    struct SupportMotion
    {
        Id receiver;
        Vec from, to;
        osg::Quat rotation;
        static std::optional<SupportMotion> between(
            Id receiver, const SupportPose& old, const std::optional<SupportPose>& next, float dt);
        osg::Vec3d point(const osg::Vec3d& p) const { return osg::Vec3d(to) + rotation * (p - osg::Vec3d(from)); }
        void carry(Hit& hit) const
        {
            hit.point = point(hit.point);
            hit.normal = rotation * hit.normal;
        }
    };

    // Called only during the simulation update, on the world thread.
    // Each ray or sphere cast is charged by the simulation before dispatch.
    struct Scene
    {
        virtual ~Scene() = default;
        virtual Hit cast(const Vec& from, const Vec& to, float radius, bool ignorePlayer) const = 0;
        virtual SweepHit sweep(const Vec& from, const Vec& to, float radius, bool ignorePlayer, const Sweep&) const
        {
            return { cast(from, to, radius, ignorePlayer) };
        }
        virtual bool active(const Vec& point) const = 0;
        virtual std::optional<SupportPose> supportPose(const Hit&) const { return {}; }
        virtual std::shared_ptr<FilmBinding> bindFilm(const Hit&, float /*radius*/) const { return {}; }
        virtual bool visibleFilm(const Vec&, float /*extent*/) const { return true; }
    };

    enum class Layer : std::uint8_t
    {
        None,
        Glow
    };
    enum class Quality : std::uint8_t
    {
        Auto,
        Low,
        Medium,
        High
    };
    enum class Shape : std::uint8_t
    {
        Blob,
        Cone,
        Burst,
        Stream,
        Rain
    };
    enum class Debug : std::uint8_t
    {
        Off,
        Contacts,
        Flow
    };

    struct Options
    {
        Quality quality = Quality::Auto;
        std::optional<Layer> layerOverride;
        Debug debug = Debug::Off;
        bool collision = true, deformation = true, secondary = true, surface = true, decals = true, render = true;
        bool refraction = true, reflection = true;
        bool push = false;
    };

    // Axial length divided by transverse diameter, before local ripples.
    // A prescribed release axis need not match the initial velocity.
    struct BlobForm
    {
        static constexpr float minAspect = .4f, maxAspect = 4.f;
        Vec axis{ 0, 0, 1 };
        float aspect = 1.f;
        float stretch() const;
    };

    struct Emission
    {
        static constexpr float maxVolume(Shape kind) { return kind == Shape::Blob ? 1'000'000.f : 10'000.f; }
        Vec position, velocity;
        float volume = 250.f; // ml/s for stream, ml per drop for rain
        std::shared_ptr<const Material> material;
        std::uint32_t seed = 0;
        bool ignorePlayer = false;
        Shape shape = Shape::Blob;
        Layer layer = Layer::None;
        float angle = 35.f;
        float rate = 1.f; // rain drops/s
        Hit target{}; // Burst with no target is an airborne release
        std::optional<BlobForm> form{}; // Blob only. Otherwise inferred from launch speed.
        float dryTime = 0.f; // 0 uses material->dryTime; > 0 sets drying duration in seconds
        float evaporationRate = 1.f; // > 0 speed multiplier (2 dries twice as fast, 0.5 twice as slow)
        float resolvedDryTime() const;
    };

    struct Source
    {
        Id id;
        Emission emission;
        Vec previousPosition, previousVelocity;
        double carry = 0;
        std::uint32_t serial = 0;
        Id lastDrop = 0;
        bool enabled = true;
        bool connected = false;
    };

    struct Contact : Hit
    {
        Id emission;
        Vec velocity;
        float volume;
        double time;
        unsigned generation;
        // Only volume struck this face. The remainder is already included
        // in flying(), with the same emission and any impulse deducted.
        float passing = 0;
        Vec surfaceVelocity{};
        float impulseMass = 0;
        Vec impulse{}; // kg * world units / s, for the world thread after all queries
        bool transient = false; // this contact cannot retain a fixed film
        bool waterEntry = false; // crossed the free surface from above, not already submerged
    };

    struct Trace
    {
        Vec from, to, normal;
        double time;
        bool primary;
    };

    enum class Kind : std::uint8_t
    {
        Blob,
        Stream,
        Rain,
        Free,
        Drip
    };

    struct Drop
    {
        Id id, emission;
        osg::Vec3d position, velocity;
        float volume, size;
        std::shared_ptr<const Material> material;
        std::uint32_t seed;
        Kind kind;
        Layer layer;
        bool ignorePlayer;
        unsigned generation = 0;
        float age = 0, birthOffset = 0, stretch = 1, stretchRate = 0;
        unsigned splits = 0;
        Vec axis{ 0, 0, 1 };
        float alignIn = 0;
        unsigned cuts = 0;
        float pull = 0, pullTime = 0;
        // Do not repeatedly push the same receiver as its new pose catches
        // up with the contact. Other receivers remain solid in this chord.
        std::array<Id, Limits::displaced> displaced{};
        unsigned displacedCount = 0;
        float clearUntil = 0; // secondary only, age in seconds
        float deferred = 0; // unchecked flight time, primary only
        float dryTime = 0; // effective drying duration inherited from emission
        bool terminalSpray = false; // the associated strands carry the next impact

        float effectiveDryTime() const { return dryTime > 0 ? dryTime : material->dryTime; }
        bool largeDrip() const { return kind == Kind::Drip && volume >= 20; }
        Spheroid spheroid() const;
    };

    struct Link
    {
        Id first, second;
        float length, life;
        double birth;
        bool stream;
    };

    // The thin sheet and sub-pixel spray are visual samples of accounted volume.
    // Small droplets use a short ballistic arc clipped to the local contact plane.
    struct Spray
    {
        Vec origin, velocity;
        float size, life;
        double birth;
        std::shared_ptr<const Material> material;
        Layer layer;
        Vec position(double now) const;
    };

    // Transient geometry for volume already accounted for by the splash
    // and deposit. This never enters the flying list or contact queries.
    struct ImpactCap
    {
        Drop drop;
        float coverage;
        // Receiver normal times the initial half-height in mesh radii.
        // The shader presses the lower vertices first, leaving the crown
        // and the uncompressed top free to follow separate trajectories.
        Vec support{};
        float compression = 0;
    };

    struct Crown
    {
        Vec point, normal, drift;
        float size, speed, life;
        std::uint32_t seed;
        double birth;
        std::shared_ptr<const Material> material;
        Layer layer;
        Id support = 0;
        std::optional<SupportPose> pose{};
        Vec axis{};
        float stretch = 1, incomingAge = 0, collapse = 0;
        struct Landing
        {
            Vec offset; // swept centre relative to contact, including oblique support
            float initialRate;
        };
        std::optional<Landing> landing{};

        // The departing lobe shares the incoming silhouette briefly while
        // its swept sphere is already clear of the obstacle.
        struct Separation
        {
            Id drop;
            Vec offset, lip;
            float radius;
        };
        std::optional<Separation> separation{};
        // A short-lived volume on a mobile receiver has no anchored sheet.
        std::optional<Vec> carrierVelocity{};
        bool water = false, overflow = false;
        float rimSpray = 0;
        // The rim follows live ballistic portions until it tears. Retain
        // their landing points through the short collapse, never their mass.
        struct Lobe
        {
            Id drop;
            Vec landing;
            float impactAge = -1;
        };
        // A rigid landing fans out in sectors. On a moving target, each
        // strand can carry both a leading portion and a trailing one.
        static constexpr unsigned maxParts = std::max(Limits::lobes, 2 * Limits::strands);
        std::array<Lobe, maxParts> lobes{};
        unsigned lobeCount = 0;
        std::optional<ImpactCap> cap(double now) const;
        std::optional<Drop> departing(const Drop& child, double now) const;
    };

    // Positions, widths and local clocks are available to secondary effects
    // independently of decal projection and the visibility of the carrier.
    struct WetSpot : Hit
    {
        Id id, emission;
        std::shared_ptr<const Material> material;
        Layer layer;
        std::uint32_t seed;
        double birth, wetted, volume;
        float size;
        // Extra reach along the long axis in world units. The short
        // radius contracts so that the nominal wet area stays pi*r^2.
        Vec extension{};
        float dryTime = 0; // effective drying duration inherited from depositing drop
        float effectiveDryTime() const { return dryTime > 0 ? dryTime : material->dryTime; }
        double expires(std::optional<Layer> layerOverride) const;
        float majorRadius() const;
        float radiusAlong(const Vec& unitDirection) const;
        float wetness(double now) const;
    };

    struct Coating : WetSpot
    {
        std::shared_ptr<FilmBinding> binding;
        FilmPose pose;
        std::array<Vec, Limits::outlets> velocities{};
        double start = 0;
        float interval = 0, portion = 0, draining = 0;
        float residueCoverage = 0;
        unsigned serial = 0;
        Id lastDrop = 0;
        unsigned lastTip = 0;
        float capacity() const;
        float coverage() const;
        float moisture(double time) const;
    };

    struct FlowSample
    {
        Vec point, normal, velocity;
        // A later refill may change the root's duration. An existing
        // section keeps the lifetime it received when it was wetted.
        float dryTime = 0;
        double wetted;
        float size;
        Surface surface = Surface::None;
        Id receiver = 0;
    };

    enum class FlowStop : std::uint8_t
    {
        Moving,
        Rest,
        Spent,
        Edge,
        Obstacle,
        Limit
    };

    struct Wetting;

    // The pending amount is part of the parent film until a real drop
    // obtains a flight slot. No second source or physics body is needed.
    struct Outlet
    {
        Hit lip;
        Vec outward;
        double start = 0;
        float pending = 0, portion = 0, interval = 0;
        unsigned serial = 0;
    };

    struct Release
    {
        Hit lip;
        Id patch, drop;
        bool coating = false;
    };

    // Plane of the incoming face at the most recent turn. The next
    // support probes must fit inside the opening between both faces.
    struct Crease
    {
        Vec point, normal;
    };

    // A front owns only a share of the mobile water. The root is the
    // single volume owner even when several sides of a shelf are wet.
    struct FlowPath
    {
        Hit head;
        Hit fold;
        Crease crease;
        Outlet outlet;
        double arrival = 0;
        double trailDryAt = 0;
        float share = 1;
        Vec heading;
        unsigned branch = 0;
        Vec velocity, displacement;
        float mobile = 0, distance = 0, reach = 0;
        // A growing pool can reach the crease after a short lateral
        // trail. Subsequent samples start at the fold, not that trail.
        unsigned count = 0, turns = 0, foldStart = 0;
        FlowStop stop = FlowStop::Rest;
        std::array<FlowSample, Limits::samples> trail;
        const Vec& end() const { return head.point; }
        const Vec& endNormal() const { return head.normal; }
    };

    struct SurfacePatch : WetSpot, FlowPath
    {
        SupportPose pose;
        Vec localOrigin;
        bool canTip = false;
        float searched = 0;
        double searchedVolume = 0;
        unsigned branches = 0;
        std::array<std::optional<FlowPath>, Limits::paths - 1> sides;
        const FlowPath& path(unsigned index) const
        {
            return index ? *sides[index - 1] : static_cast<const FlowPath&>(*this);
        }
        FlowPath& path(unsigned index) { return index ? *sides[index - 1] : static_cast<FlowPath&>(*this); }
        Wetting foldedSpot(bool refresh = false, unsigned index = 0) const;
        double lastWet() const;
        double lastExpiry(std::optional<Layer> layerOverride) const;
        bool draining() const;

    private:
        // Multiple parcels landing together publish one immutable snapshot.
        friend class Simulation;
        std::shared_ptr<Material> mixture;
    };

    // Delta for consumers that should not rediscover the entire trail each
    // frame. Valid until beginFrame. An index of zero wets the initial spot.
    struct Wetting
    {
        WetSpot spot;
        Vec from;
        double start;
        unsigned index;
        bool small;
        bool refresh = false;
        Vec foldNormal{};
        unsigned branch = 0;
        float priorRadius = 0;
        float centreShift = 0;
        bool folded() const { return foldNormal.length2() > .5f; }
    };

    // Independent inventory of live owners. A hanging tip still belongs
    // to its pool. A pending deposit belongs to neither a drop nor a pool.
    struct Inventory
    {
        double airborne = 0, pools = 0, marks = 0, pending = 0, attached = 0, skins = 0;
        double surface() const { return pools + marks + pending + skins; }
        double total() const { return airborne + surface(); }
    };

    enum class Loss
    {
        Mist,
        Budget,
        Removed,
        Residue,
        Immersed,
        Count
    };

    struct Counters : QueryBudget
    {
        double emitted = 0, dispersed = 0, rejected = 0, deposited = 0, dried = 0, transferred = 0;
        std::array<double, static_cast<unsigned>(Loss::Count)> losses{};
        void disperse(double volume, Loss reason)
        {
            dispersed += volume;
            losses[static_cast<unsigned>(reason)] += volume;
        }
        double lost(Loss reason) const { return losses[static_cast<unsigned>(reason)]; }
        void dry(WetSpot& spot)
        {
            deposited -= spot.volume;
            dried += spot.volume;
            spot.volume = 0;
        }
        std::array<unsigned, static_cast<unsigned>(Surface::Count)> hits{};
        unsigned dropLimit = 0, fineLimit = 0, mistLimit = 0;
        unsigned sourceLimit = 0, portionLimit = 0, linkLimit = 0, crownLimit = 0;
        unsigned splits = 0, broken = 0, invalid = 0, coalesced = 0;
        unsigned peakDrops = 0, peakFine = 0, peakMist = 0, peakLinks = 0, peakCrowns = 0;
        unsigned peakPatches = 0, peakMarks = 0, patchLimit = 0, markLimit = 0, depositLimit = 0;
        unsigned merged = 0, evicted = 0, skippedMarks = 0, support = 0, supportLimit = 0, flowLimit = 0;
        unsigned flowSamples = 0, edges = 0, wraps = 0, dislodged = 0;
        unsigned drips = 0, beadLimit = 0;
        unsigned bindings = 0, filmLimit = 0, filmDrips = 0, rebindings = 0;
        double filmDripped = 0;
        double dripped = 0, tipped = 0;
        unsigned cuts = 0;
        double passed = 0;
        unsigned pushes = 0;
        double carried = 0;
        unsigned traceLimit = 0;
        double queryMs = 0;
    };

    class Simulation
    {
    public:
        Simulation();
        void clear();
        bool empty() const;
        double time() const { return mTime; }
        std::span<const Source> sources() const { return mSources; }
        std::span<const Drop> drops() const { return mDrops; }
        // Render-only samples of still attached liquid, in the same mesh budget.
        std::span<const Drop> beads() const { return mBeads; }
        std::span<const Release> releases() const { return mReleases; }
        std::span<const Link> links() const { return mLinks; }
        std::span<const Crown> crowns() const { return mCrowns; }
        std::span<const Spray> fine() const { return mFine; }
        std::span<const Spray> mist() const { return mMist; }
        std::span<const Contact> contacts() const { return mContacts; }
        std::span<const SurfacePatch> patches() const { return mPatches; }
        std::span<const Coating> coatings() const { return mCoatings; }
        std::span<const WetSpot> marks() const { return mMarks; }
        std::span<const Wetting> wettings() const { return mWettings; }
        std::span<const SupportMotion> supportMotions() const { return mSupportMotions; }
        std::span<const Trace> traces() const { return mTraces; }
        bool retained(Id id, bool small) const;
        Id retired() const { return mRetired; }
        const Drop* find(Id id) const;
        const Counters& counters() const { return mCounters; }
        double flying() const;
        Inventory inventory() const;
        void measure(BufferUsage& bytes) const;
        Options options;

        // beginFrame -> optional queries/emissions -> advance, once per positive game dt.
        void beginFrame(const Vec& eye = {}, double recentCostMs = 0);
        Hit cast(const Scene& scene, const Vec& from, const Vec& to, float size, bool ignorePlayer);
        Hit pick(const Scene& scene, const Vec& from, const Vec& to);
        // A targeted Burst resolves immediately. Pass the current scene to
        // bind its film to a moving receiver. No scene pointers are stored.
        Id emit(const Emission& request, const Scene* scene = nullptr);
        Id reserveId() { return mNextId++; }
        Id start(const Emission& request, Id reserved = 0);
        bool reposition(Id source, const Vec& position, const Vec& velocity, bool enabled = true);
        void stop(Id source = 0);
        void advance(const Scene& scene, float dt);
        // Forget only the unloaded rectangle in the current world, without
        // touching neighbouring exterior cells.
        void unload(float minX, float minY, float maxX, float maxY);

    private:
        float detail(const Vec& position, float size) const;
        void updateSources(const Scene& scene, float dt);
        Drop* add(const Emission& e, Id emission, Kind kind, unsigned generation, bool replacesParent = false);
        void link(Id first, const Drop& second, bool stream);
        void advanceLinks(const Scene& scene);
        void split(Drop& d);
        struct Overhang
        {
            Vec exit, lip;
        };
        std::optional<Overhang> divide(const Scene& scene, const Drop& d, const Vec& centre, Contact& contact);
        SweepHit query(
            const Scene& scene, const Vec& from, const Vec& to, float radius, bool ignorePlayer, const Sweep& sweep);
        bool partition(const Scene& scene, Drop& drop, Contact& contact, const Vec& centre, float elapsed);
        void impact(
            const Contact& contact, const Drop& parent, const Overhang* edge = nullptr, const Scene* scene = nullptr);
        void shed(const Contact& contact, const Drop& parent, float detail, float& remaining, bool coated = false);
        bool launchLobe(const Contact& contact, const Drop& parent, unsigned index, float volume, const Vec& velocity,
            Crown* sheet);
        unsigned spillOver(
            const Scene& scene, const Contact& contact, const Drop& parent, float& remaining, Crown* sheet);
        unsigned spreadBulk(const Contact& contact, const Drop& parent, float approach, const Vec& tangent,
            float& remaining, Crown* sheet);
        bool coat(const Scene& scene, const Contact& contact, const Drop& parent, float& remaining);
        void followCoatings(const Scene& scene, float dt);
        void dryCoating(Coating& film, double now);
        void drip(Coating& film);
        void spray(const Contact& c, const Drop& parent, float energy, float density, float rim, float jet);
        void launchCone(const Emission& e, Id id);
        bool move(const Scene& scene, Drop& drop, float dt, unsigned waiting);

        struct Deposit
        {
            Contact contact;
            std::shared_ptr<const Material> material;
            Layer layer;
            std::uint32_t seed;
            bool small;
            float dryTime = 0;
        };
        void deposit(const Scene& scene, const Deposit& d);
        bool coalesce(const Scene& scene, SurfacePatch& p, const Deposit& d, float size);
        void mixIn(SurfacePatch& p, const Deposit& d);
        Hit supportRay(const Scene& scene, const Vec& from, const Vec& to);
        FlowStop supported(const Scene& scene, const Hit& surface, const Vec& target, Hit& result, float tip = 0,
            const Crease* crease = nullptr, bool knownEnd = false);
        struct Bend
        {
            Hit face;
            bool outside;
        };
        std::optional<Bend> bend(
            const Scene& scene, const Hit& source, const Vec& direction, float reach, FlowStop reason, Hit candidate);
        // False only when the probe budget prevents a decision.
        bool spread(const Scene& scene, SurfacePatch& p);
        std::optional<Hit> traceLip(const Scene& scene, const Hit& face, const Vec& direction, float reach);
        bool openEdge(
            const Scene& scene, const SurfacePatch& pool, FlowPath& p, const Vec& direction, float reach, float width);
        void feed(const SurfacePatch& pool, FlowPath& path, float available);
        void refresh(const SurfacePatch& pool);
        void withdraw(SurfacePatch& p, double amount);
        void tip(SurfacePatch& p, const Vec& velocity);
        void drain(const Scene& scene, SurfacePatch& pool, FlowPath& path);
        void advanceFilm(const SurfacePatch& pool, FlowPath& p, const Hit& next, float length, float width);
        void turn(const SurfacePatch& pool, FlowPath& p, const Bend& bend, float width);
        void flow(const Scene& scene, const SurfacePatch& pool, FlowPath& path, float dt);
        void expireSurfaces(double now);
        void updateSurfaces(const Scene& scene, float dt);

        Counters mCounters;
        std::vector<Source> mSources;
        std::vector<Drop> mDrops;
        std::vector<Drop> mBeads;
        std::vector<Release> mReleases;
        std::vector<Link> mLinks;
        std::vector<Crown> mCrowns;
        std::vector<Spray> mFine, mMist;
        std::vector<Contact> mContacts;
        std::vector<Deposit> mDeposits;
        std::vector<SurfacePatch> mPatches;
        std::vector<Coating> mCoatings;
        std::vector<WetSpot> mMarks;
        std::vector<Wetting> mWettings;
        std::vector<SupportMotion> mSupportMotions;
        std::vector<Trace> mTraces;
        Id mRetired = 0;
        Id mResume = 0;
        unsigned mSweepEnd = Limits::spheres;
        double mNextDry = 0;
        std::optional<Layer> mExpiryLayer;
        Id mNextId = 1;
        double mTime = 0;
        Vec mEye;
        float mDetail = 1;
    };
}

#endif
