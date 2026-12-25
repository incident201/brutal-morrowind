#ifndef OPENMW_MWRENDER_EFFECTMANAGER_H
#define OPENMW_MWRENDER_EFFECTMANAGER_H
#include <map>

#include <memory>
#include <vector>

#include <osg/ref_ptr>
#include <osg/Vec3f>
#include <osg/Array>

#include <components/vfs/pathutil.hpp>

namespace osg
{
    class Group;
    class Vec3f;
    class PositionAttitudeTransform;
    class Billboard;
    class StateSet;
}

namespace Resource
{
    class ResourceSystem;
}

namespace MWRender
{
    class EffectAnimationTime;
    class ClippedRenderPrewarm;

    // Note: effects attached to another object should be managed by MWRender::Animation::addEffect.
    // This class manages "free" effects, i.e. attached to a dedicated scene node in the world.
    class EffectManager
    {
    public:
        EffectManager(osg::ref_ptr<osg::Group> parent, Resource::ResourceSystem* resourceSystem);
        EffectManager(const EffectManager&) = delete;
        ~EffectManager();

        /// Add an effect. When it's finished playing, it will be removed automatically.
        void addEffect(VFS::Path::NormalizedView model, std::string_view textureOverride,
            const osg::Vec3f& worldPosition, float scale, bool isMagicVFX = true, bool useAmbientLight = true,
            std::string_view effectId = {}, bool loop = false);

        void removeEffect(std::string_view effectId);
        bool spawnBrutalImpact(std::string_view kind, const osg::Vec3f& position,
            const osg::Vec3f& direction, float intensity, bool power,
            int bloodType = 0, std::string_view woundKind = {});
        bool spawnBrutalDecapitation(const osg::Vec3f& lowerCenter, const osg::Vec3f& lowerNormal,
            const osg::Vec3f& upperCenter, const osg::Vec3f& upperNormal, const osg::Vec3f& inheritedVelocity,
            float intensityScale = 1.f);
        void queueCutBlood(std::string_view kind,const osg::Vec3f& position,const osg::Vec3f& direction,float intensity);
        std::map<std::string, double> getBrutalImpactStats() const;


        void update(float dt);
        void updateBrutalPrewarm(const osg::Vec3f& eye, const osg::Vec3f& forward, float nearClip);

        /// Remove all effects
        void clear();

    private:
        void prewarmBrutalImpacts();
        void updateBrutalParticleBatches(float dt);
        osg::Vec3f sampleCustomBloodColor(int bloodType);
        static constexpr int kBrutalTemplateCount = 22;
        // Immutable render templates only. Each spawned particle owns its colors.
        osg::ref_ptr<osg::Billboard> mBrutalImpactTemplates[kBrutalTemplateCount];
        bool mBrutalTemplateLit[kBrutalTemplateCount] = {};
        std::vector<osg::ref_ptr<osg::StateSet>> mCutSprayFrames;
        std::map<int, osg::Vec3f> mCustomBloodColors;
        bool mBrutalPrewarmAttempted = false;
        double mBrutalPrewarmMilliseconds = 0;
        bool mDmBloodAvailable = false;
        bool mDmSparksAvailable = false;
        bool mBrutalCompileQueued[kBrutalTemplateCount] = {};
        bool mBrutalWarmDrawAttempted = false;
        std::unique_ptr<ClippedRenderPrewarm> mBrutalWarmDraw;
        osg::ref_ptr<osg::PositionAttitudeTransform> mBrutalWarmTransform;
        struct BrutalParticle
        {
            osg::Vec3f position, velocity, direction;
            osg::Vec3f color{ 1.35f, 1.35f, 1.35f };
            float age = 0.f, life = 0.5f, size = 1.f, endSize = 0.f;
            float gravity = 180.f, drag = 0.f;
            float roll = 0.f, rollRate = 0.f;
            float aspect = 1.f;
            bool spark = false;
            bool alignVelocity = false;
            bool alignDirection = false;
            float opacity = 1.f;
            int variant = 0;
        };
        std::vector<BrutalParticle> mBrutalParticles;
        struct ParticleBatch
        {
            osg::ref_ptr<osg::Group> node;
            float idle = 0.f;
            bool attached = false;
        };
        std::map<std::pair<int, int>, ParticleBatch> mBrutalParticleBatches;
        std::uint64_t mBrutalBatchBuilds = 0;
        struct CutBloodRequest
        {
            std::string kind;
            osg::Vec3f position,direction;
            float intensity;
        };
        std::vector<CutBloodRequest> mPendingCutBlood;
        uint64_t mBrutalBloodCount = 0, mBrutalSparkCount = 0;
        uint64_t mBrutalDecapitationBursts = 0, mBrutalDecapitationParticles = 0;
        osg::Vec3f mBrutalDecapitationLower, mBrutalDecapitationUpper;
        osg::Vec3f mBrutalDecapitationLowerNormal, mBrutalDecapitationUpperNormal;
        osg::Vec3f mBrutalDecapitationVelocity;
        uint32_t mBrutalRandom = 0x17a98c31;
        struct Effect
        {
            std::string mEffectId;
            float mMaxControllerLength;
            bool mLoop;
            std::shared_ptr<EffectAnimationTime> mAnimTime;
            osg::ref_ptr<osg::PositionAttitudeTransform> mTransform;
        };

        std::vector<Effect> mEffects;

        osg::ref_ptr<osg::Group> mParentNode;
        Resource::ResourceSystem* mResourceSystem;
    };

}

#endif
