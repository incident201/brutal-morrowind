#ifndef OPENMW_MWRENDER_BRUTALBLOOD_H
#define OPENMW_MWRENDER_BRUTALBLOOD_H

#include "npcblood.hpp"

#include <components/esm3/refnum.hpp>
#include <components/sceneutil/surfacedecals.hpp>

#include <osg/Group>
#include <osg/MatrixTransform>
#include <osg/StateSet>
#include <osg/Vec3f>
#include <osg/Vec4f>

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace Resource
{
    class ResourceSystem;
}

namespace MWWorld
{
    class Ptr;
}

namespace MWRender
{
    class ClippedRenderPrewarm;
    class EffectManager;

    // Blood that outlives the hit: smears on melee weapons and splatters on
    // floors and walls, including pools under bodies and transfers from wet soles.
    // Weapon smears belong to the item instance, so they survive sheathing and a change of view.
    // Blood dries over game time, and rain or immersion can wash it off.
    class BrutalBlood
    {
    public:
        // Texture styles shared by weapon smears and world splatters.
        enum Style : unsigned
        {
            Style_Slash = 0,
            Style_Small = 1,
            Style_World = 2, // Style_World + 0..5: the six floor/wall splatters
            Style_Count = Style_World + 6
        };

        using WeaponAnchors = std::vector<SceneUtil::SurfaceDecals::Anchor>;

        struct WeaponMark
        {
            unsigned style = Style_Slash;
            std::string model;
            unsigned ordinal = 0;
            std::uint64_t fingerprint = 0;
            std::shared_ptr<const WeaponAnchors> anchors;
            double hour = 0; // game hours when the blood was left
            double wash = 0; // equivalent hours of wear from rain and immersion
        };

        struct ItemBlood
        {
            std::vector<WeaponMark> marks;
            unsigned revision = 0;
            float dripUntil = 0; // real seconds, not saved
        };

        enum class Mark : std::uint32_t
        {
            Imported,
            Spray,
            Pool,
            Footprint
        };

        enum class Impact
        {
            Chop,
            Slash,
            Puncture
        };

        struct Surface
        {
            osg::Vec3f position;
            osg::Vec3f normal;
            bool porous = false;
        };

        // Stored in the former exterior flag. Older saves have 0 or 1.
        enum class RainExposure : std::uint32_t
        {
            Interior = 0,
            Unchecked = 1,
            Sheltered = 2,
            Exposed = 3
        };

        // Meshes and procedural masks are reconstructed from these parameters.
        struct Splat
        {
            std::string worldspace;
            RainExposure exposure = RainExposure::Interior;
            bool porous = false;
            osg::Vec3f position, normal, tangent;
            float width = 32.f, height = 32.f;
            float opacity = 1.f;
            unsigned style = Style_World;
            Mark mark = Mark::Imported;
            double hour = 0;
            double wash = 0;
            // Rain accumulated before the local scenery was available for a sky check.
            double pendingRain = 0;
            float started = 0.f;
            std::uint32_t seed = 0;
            std::uint32_t id = 0;
        };

        // Provided by the renderer, which projects and adds splatter meshes. It returns the
        // world-space triangles of static surfaces around a point, or nothing
        // while that place is not loaded.
        struct SceneAccess
        {
            std::function<std::optional<Surface>(const osg::Vec3f&, const osg::Vec3f&)> castStatic;
            std::function<void(const osg::Vec3f& center, float radius, std::vector<osg::Vec3d>& positions,
                std::vector<std::array<unsigned, 3>>& triangles)>
                collectStatic;
            std::function<bool(const osg::Vec3f&)> rainReaches;
        };

        static constexpr std::size_t MaxWeaponMarks = 24;
        static constexpr std::size_t MaxWeaponMarkVertices = 3072;
        static constexpr std::size_t MaxSplats = 320;
        static constexpr double WeaponLifetimeHours = 24.;

        BrutalBlood(Resource::ResourceSystem* resourceSystem, osg::Group* parent, EffectManager* effects,
            SceneAccess access);
        ~BrutalBlood();

        static BrutalBlood* get();

        // Immutable render states, shared by every mark of the same look.
        osg::StateSet* weaponState(unsigned style);
        osg::StateSet* wipeSmearState();
        osg::StateSet* cutRimState();
        const std::array<osg::ref_ptr<osg::StateSet>, 4>& woundStates();
        bool hasStyle(unsigned style);

        double now() const;
        // Game hours that passed in the last update; waiting and resting count.
        double elapsedHours() const { return mElapsedHours; }
        void noteWeaponAdd() { ++mWeaponAdds; }
        // Unique across loads, so a rendered weapon always notices a change.
        unsigned nextRevision() { return ++mRevision; }
        float realTime() const { return mRealTime; }

        // Weapons. Keys are item instance reference numbers.
        ItemBlood* item(ESM::RefNum key);
        ItemBlood& createItem(ESM::RefNum key);
        void clearItem(ESM::RefNum key);
        bool isBloody(ESM::RefNum key) const;
        void addWear(ItemBlood& blood, double hours);
        bool rainReachesActor(const MWWorld::Ptr& actor);
        static float markFade(double age, double wash);
        static float markDry(double age);

        void hit(const MWWorld::Ptr& victim, const MWWorld::Ptr& attacker, osg::Vec3f position, osg::Vec3f direction,
            Impact impact, bool power, bool lethal, float damage);
        void queueCutPool(const MWWorld::Ptr& actor, BloodPoolOutlet outlet);
        void drip(const MWWorld::Ptr& actor, const osg::Vec3f& tip);
        void queueStep(const MWWorld::Ptr& actor, bool left);

        void update(float dt, const osg::Vec3f& player, const std::string& worldspace, bool exterior, bool raining);
        void updatePrewarm(const osg::Vec3f& eye, const osg::Vec3f& forward, float nearClip);
        void clear();
        void unloadSplats();
        void invalidateStateCaches();
        std::uint64_t stateCacheGeneration() const { return mStateCacheGeneration; }

        static constexpr std::size_t MaxSaveBytes = 2000000;
        std::string save() const;
        bool load(std::string_view data, const std::map<int, int>* contentFiles = nullptr);
        std::map<std::string, double> stats() const;

        EffectManager* effects() const { return mEffects; }
        std::uint32_t random();
        float random01() { return float(random() & 0xffffff) / float(0x1000000); }

    private:
        struct PoolSource
        {
            std::string bone;
            osg::Vec3f offset, stablePosition;
            float width = 96.f;
            float expires = 0.f;
            float stableSince = -1.f;
        };
        struct Sole
        {
            float blood = 0.f, driesAt = 0.f, lastContact = -100.f;
            double stainedHour = 0.;
            osg::Vec3f lastPosition;
        };
        struct Step
        {
            ESM::RefNum actor;
            bool left;
        };

        void addSplat(Splat splat);
        void spray(const Splat& base, const osg::Vec3f& origin, osg::Vec3f direction, float range, float size);
        void startPool(const MWWorld::Ptr& actor, const osg::Vec3f& wound, float width);
        void updatePools(const osg::Vec3f& player, const std::string& worldspace);
        void updateShoes(double hour);
        void plantFoot(const MWWorld::Ptr& actor, bool left, double hour);
        float poolContact(const Surface& surface, const osg::Vec3f& forward, float size,
            const std::string& worldspace, double hour) const;
        float poolScale(const Splat& splat, double hour) const;
        void buildSplat(const Splat& splat);
        void removeBuilt(std::uint32_t id);
        void markBucketDirty(const osg::Node* node);
        void rebuildSplatBatches();
        void updatePoolGrowth(const Splat& splat, double hour);
        enum class DecalSurface
        {
            World,
            Weapon,
            Wound,
            CutRim
        };
        osg::StateSet* state(unsigned style, DecalSurface surface);
        osg::ref_ptr<osg::StateSet> createState(osg::Image* image, DecalSurface surface);

        Resource::ResourceSystem* mResourceSystem;
        osg::ref_ptr<osg::Group> mParent;
        class SplatClock;
        osg::ref_ptr<osg::Group> mSplatRoot;
        osg::ref_ptr<SplatClock> mSplatClock;
        EffectManager* mEffects;
        SceneAccess mAccess;
        std::map<std::pair<DecalSurface, unsigned>, osg::ref_ptr<osg::StateSet>> mStates;
        osg::ref_ptr<osg::StateSet> mWipeSmearState;
        osg::ref_ptr<osg::Image> mWipeSmearImage;
        osg::ref_ptr<osg::StateSet> mCutRimState;
        std::optional<std::array<osg::ref_ptr<osg::StateSet>, 4>> mWoundStates;
        std::array<int, Style_Count> mStyleAvailable{};
        std::map<ESM::RefNum, ItemBlood> mItems;
        std::deque<Splat> mSplats;
        std::map<std::pair<ESM::RefNum, BloodPoolOutlet>, PoolSource> mPoolSources;
        std::map<ESM::RefNum, std::array<Sole, 2>> mShoes;
        std::vector<Step> mSteps;
        struct Built
        {
            osg::ref_ptr<osg::Node> node;
            osg::ref_ptr<osg::StateSet> look;
            // Only a growing pool owns a uniform and a separate scene node.
            osg::ref_ptr<osg::Uniform> growth;
            osg::Vec4f parameters;
        };
        osg::ref_ptr<osg::StateSet> mProceduralState;
        std::map<std::uint64_t, osg::ref_ptr<osg::StateSet>> mProceduralLooks;
        osg::ref_ptr<osg::Group> mSplatBatches;
        osg::ref_ptr<osg::PositionAttitudeTransform> mPrewarmTransform;
        std::unique_ptr<ClippedRenderPrewarm> mPrewarmDraw;
        bool mPrewarmAttempted = false;
        bool mPrewarmCompleted = false;
        bool mSplatBatchesDirty = false;
        bool mHasUncheckedSplats = false;
        using BucketKey = std::tuple<int, int, int>;
        struct SplatBucketCache
        {
            std::map<BucketKey, std::vector<osg::ref_ptr<osg::MatrixTransform>>> buckets;
            std::set<BucketKey> dirty;
            bool rebuildAll = true;
        };
        SplatBucketCache mBucketCache;
        std::array<std::vector<osg::ref_ptr<osg::Object>>, 3> mDeferredDrops;
        std::size_t mDeferredDropSlot = 0;
        std::map<std::uint32_t, Built> mBuilt;
        std::map<std::uint32_t, float> mRetryAt;
        std::uint32_t mNextId = 1;
        unsigned mRevision = 0;
        std::uint32_t mRandom = 0x51ab0d17;
        float mRealTime = 0, mNextScan = 0, mNextContactScan = 0, mNextItemPrune = 0;
        double mLastHour = -1, mElapsedHours = 0, mSlowestBuildMs = 0;
        std::uint64_t mThrown = 0, mLanded = 0, mBuiltCount = 0, mWeaponAdds = 0;
        std::uint64_t mRainSplatChecks = 0, mRainActorChecks = 0;
        unsigned mRainPeakSplatChecks = 0;
        std::uint64_t mSplatBatchBuilds = 0;
        std::uint64_t mStateCacheGeneration = 1;
    };
}

#endif
