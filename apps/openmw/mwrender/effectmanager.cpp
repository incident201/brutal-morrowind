#include <components/misc/brutalconstants.hpp>
#include "effectmanager.hpp"
#include "brutalparticlebatch.hpp"
#include "renderprewarm.hpp"

#include <osg/PositionAttitudeTransform>
#include <osg/Billboard>
#include <osg/Geometry>
#include <osg/BlendFunc>
#include <osg/Depth>
#include <components/sceneutil/depth.hpp>
#include <components/sceneutil/material.hpp>
#include <components/resource/imagemanager.hpp>
#include <components/sceneutil/texturetype.hpp>
#include <components/settings/values.hpp>
#include <components/vfs/manager.hpp>
#include <components/debug/debuglog.hpp>
#include <cmath>
#include <chrono>
#include <osgUtil/IncrementalCompileOperation>


#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>

#include <components/sceneutil/controller.hpp>

#include "animation.hpp"
#include "util.hpp"
#include "vismask.hpp"

#include <algorithm>
#include <tuple>

namespace MWRender
{

    EffectManager::EffectManager(osg::ref_ptr<osg::Group> parent, Resource::ResourceSystem* resourceSystem)
        : mParentNode(std::move(parent))
        , mResourceSystem(resourceSystem)
    {
    }

    EffectManager::~EffectManager()
    {
        clear();
    }

    void EffectManager::prewarmBrutalImpacts()
    {
        if (mBrutalPrewarmAttempted || !Settings::game().mBrutalImpactEffects)
            return;
        mBrutalPrewarmAttempted = true;
        const auto started = std::chrono::steady_clock::now();
        constexpr const char* paths[]{"textures/brutal_dm/blood.png", "textures/brutal_dm/spark.png",
            "textures/brutal_dm/blood_drop.png", "textures/brutal_dm/blood_core.png",
            "textures/brutal_dm/blood_spray_00.png", "textures/brutal_dm/blood_spatter.png"};
        for (int index = 0; index < 6; ++index)
        {
            const bool spark = index == 1;
            const VFS::Path::NormalizedView path(paths[index]);
            if (!mResourceSystem->getVFS()->exists(path))
                continue;
            try
            {
                osg::ref_ptr<osg::Image> loadedImage = mResourceSystem->getImageManager()->getImage(path);
                if (spark && loadedImage && loadedImage->getPixelFormat() == GL_RGBA
                    && loadedImage->getDataType() == GL_UNSIGNED_BYTE)
                {
                    // Dark Messiah's effects/spark.vtf has an opaque alpha channel (255) over a black
                    // background. Derive smooth luminance alpha so pure-black corners stay fully
                    // transparent without dimming the additive incandescent core.
                    osg::ref_ptr<osg::Image> alphaImage = new osg::Image(*loadedImage, osg::CopyOp::DEEP_COPY_ALL);
                    for (unsigned level = 0; level < alphaImage->getNumMipmapLevels(); ++level)
                    {
                        const int width = std::max(1, alphaImage->s() >> level);
                        const int height = std::max(1, alphaImage->t() >> level);
                        auto* data = alphaImage->getMipmapData(level);
                        const auto rowBytes = osg::Image::computeRowWidthInBytes(width, GL_RGBA,
                            GL_UNSIGNED_BYTE, alphaImage->getPacking());
                        for (int y = 0; y < height; ++y)
                            for (int x = 0; x < width; ++x)
                            {
                                unsigned char* px = data + y * rowBytes + x * 4;
                                const unsigned int peak = std::max({ px[0], px[1], px[2] });
                                px[3] = static_cast<unsigned char>(std::min(255u, peak * 4u));
                            }
                    }
                    loadedImage = std::move(alphaImage);
                }
                osg::ref_ptr<osg::Texture2D> texture = new osg::Texture2D(loadedImage);
                texture->setWrap(osg::Texture::WRAP_S, osg::Texture::CLAMP_TO_EDGE);
                texture->setWrap(osg::Texture::WRAP_T, osg::Texture::CLAMP_TO_EDGE);
                mResourceSystem->getSceneManager()->applyFilterSettings(texture);
                osg::ref_ptr<osg::Billboard> billboard = new osg::Billboard;
                billboard->setMode(osg::Billboard::POINT_ROT_EYE);
                billboard->setNormal(osg::Vec3f(0,-1,0));
                const float height = spark ? 0.45f : index == 2 ? .5f : 1.f;
                osg::ref_ptr<osg::Geometry> geometry = osg::createTexturedQuadGeometry(
                    osg::Vec3f(-0.5f,0,-height*.5f), osg::Vec3f(1,0,0), osg::Vec3f(0,0,height));
                if (spark)
                {
                    // spark.png is vertical (32x64); rotate UVs 90 deg so the long streak aligns
                    // with BrutalParticleBatch's velocity axis (+X).
                    auto* uvs = static_cast<osg::Vec2Array*>(geometry->getTexCoordArray(0));
                    if (uvs && uvs->size() == 4)
                    {
                        (*uvs)[0].set(1.f, 0.f);
                        (*uvs)[1].set(0.f, 0.f);
                        (*uvs)[2].set(0.f, 1.f);
                        (*uvs)[3].set(1.f, 1.f);
                    }
                }
                geometry->setNodeMask(Mask_ParticleSystem);
                geometry->setUseDisplayList(false);
                geometry->setUseVertexBufferObjects(true);
                osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
                colors->push_back(osg::Vec4(0,0,0,1));
                geometry->setColorArray(colors, osg::Array::BIND_OVERALL);
                billboard->addDrawable(geometry);
                auto* state = billboard->getOrCreateStateSet();
                state->setMode(GL_LIGHTING, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
                osg::ref_ptr<SceneUtil::Material> material = new SceneUtil::Material({
                    .mDiffuse = { 0.f, 0.f, 0.f, 1.f },
                    .mAmbient = { 0.f, 0.f, 0.f, 1.f },
                    .mEmission = { 1.f, 1.f, 1.f, 1.f },
                    .mVertexColorMode = SceneUtil::VertexColorModes::Diffuse,
                });
                material->setStateSet(state, osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
                state->setMode(GL_CULL_FACE, osg::StateAttribute::OFF);
                state->setTextureAttributeAndModes(0, texture, osg::StateAttribute::ON);
                state->setTextureAttribute(0, new SceneUtil::TextureType("diffuseMap"));
                state->setAttributeAndModes(spark
                        ? new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE, GL_ZERO, GL_ONE)
                        : new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));
                state->setAttributeAndModes(new SceneUtil::AutoDepth(osg::Depth::LEQUAL,0,1,false));
                state->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);
                mResourceSystem->getSceneManager()->setUpNormalsRTForStateSet(state, false);
                mResourceSystem->getSceneManager()->recreateShaders(billboard);
                if (auto* compile = mResourceSystem->getSceneManager()->getIncrementalCompileOperation())
                {
                    compile->add(billboard);
                    mBrutalCompileQueued[index] = true;
                }
                // This node never enters the scene and consumes no particle RNG.
                mBrutalImpactTemplates[index] = std::move(billboard);
                if(index==4)
                {
                    // Dark Messiah's 47-frame VTF animation, decoded by the importer.
                    // Immutable states are selected by age; no texture IO on a cut.
                    std::vector<osg::ref_ptr<osg::StateSet>> frames;
                    for(unsigned frame=0;frame<47;++frame)
                    {
                        const std::string number=(frame<10?"0":"")+std::to_string(frame);
                        const VFS::Path::Normalized framePath("textures/brutal_dm/blood_spray_"+number+".png");
                        if(!mResourceSystem->getVFS()->exists(framePath)){frames.clear();break;}
                        osg::ref_ptr<osg::Texture2D> image=new osg::Texture2D(mResourceSystem->getImageManager()->getImage(framePath));
                        image->setWrap(osg::Texture::WRAP_S,osg::Texture::CLAMP_TO_EDGE);
                        image->setWrap(osg::Texture::WRAP_T,osg::Texture::CLAMP_TO_EDGE);
                        mResourceSystem->getSceneManager()->applyFilterSettings(image);
                        osg::ref_ptr<osg::StateSet> frameState=new osg::StateSet(*mBrutalImpactTemplates[index]->getStateSet(),osg::CopyOp::SHALLOW_COPY);
                        frameState->setTextureAttributeAndModes(0,image,osg::StateAttribute::ON);
                        frames.push_back(frameState);
                    }
                    mCutSprayFrames=std::move(frames);
                }
            }
            catch (const std::exception& error)
            {
                Log(Debug::Warning) << "Could not prepare combat impact resources: " << error.what();
            }
        }
        mBrutalPrewarmMilliseconds = std::chrono::duration<double,std::milli>(
            std::chrono::steady_clock::now() - started).count();
    }

    void EffectManager::updateBrutalPrewarm(const osg::Vec3f& eye, const osg::Vec3f& forward, float nearClip)
    {
        prewarmBrutalImpacts();
        if (!mBrutalPrewarmAttempted)
            return;
        if (!mBrutalWarmDrawAttempted)
        {
            mBrutalWarmDrawAttempted = true;
            mBrutalWarmTransform = new osg::PositionAttitudeTransform;
            for (const auto& prepared : mBrutalImpactTemplates)
            {
                if (!prepared)
                    continue;
                osg::ref_ptr<osg::Billboard> billboard = new osg::Billboard;
                billboard->setMode(osg::Billboard::POINT_ROT_EYE);
                billboard->setNormal(osg::Vec3f(0, -1, 0));
                billboard->setStateSet(prepared->getStateSet());
                billboard->addDrawable(new osg::Geometry(
                    *static_cast<osg::Geometry*>(prepared->getDrawable(0)), osg::CopyOp::SHALLOW_COPY));
                mBrutalWarmTransform->addChild(billboard);
            }
            mBrutalWarmDraw = ClippedRenderPrewarm::attach(mBrutalWarmTransform, mParentNode);
        }
        if (mBrutalWarmDraw && mBrutalWarmTransform)
        {
            // Cull against a small bound in front of the real view; the draw
            // callback clips the actual vertices behind the eye without pixels.
            mBrutalWarmTransform->setPosition(eye + forward * std::max(nearClip * 2.f, 4.f));
            if (mBrutalWarmDraw->update())
                mBrutalWarmTransform = nullptr;
        }
    }

    void EffectManager::addEffect(VFS::Path::NormalizedView model, std::string_view textureOverride,
        const osg::Vec3f& worldPosition, float scale, bool isMagicVFX, bool useAmbientLight, std::string_view effectId,
        bool loop)
    {
        osg::ref_ptr<osg::Node> node = mResourceSystem->getSceneManager()->getInstance(model);

        node->setNodeMask(Mask_Effect);

        Effect effect;
        effect.mAnimTime = std::make_shared<EffectAnimationTime>();
        effect.mLoop = loop;
        effect.mEffectId = effectId;

        SceneUtil::FindMaxControllerLengthVisitor findMaxLengthVisitor;
        node->accept(findMaxLengthVisitor);
        effect.mMaxControllerLength = findMaxLengthVisitor.getMaxLength();

        osg::ref_ptr<osg::PositionAttitudeTransform> trans = new osg::PositionAttitudeTransform;
        trans->setPosition(worldPosition);
        trans->setScale(osg::Vec3f(scale, scale, scale));
        trans->addChild(node);

        effect.mTransform = trans;

        SceneUtil::AssignControllerSourcesVisitor assignVisitor(effect.mAnimTime);
        node->accept(assignVisitor);

        if (isMagicVFX)
            overrideFirstRootTexture(VFS::Path::toNormalized(textureOverride), mResourceSystem, *node);
        else
            overrideTexture(VFS::Path::toNormalized(textureOverride), mResourceSystem, *node);

        mParentNode->addChild(trans);

        if (useAmbientLight)
        {
            // Morrowind has a white ambient light attached to the root VFX node of the scenegraph
            SceneUtil::configureSunAmbientOverride(osg::Vec4f(1, 1, 1, 1), node->getOrCreateStateSet());
        }

        mResourceSystem->getSceneManager()->setUpNormalsRTForStateSet(node->getOrCreateStateSet(), false);

        mEffects.push_back(std::move(effect));
    }

    std::map<std::string, double> EffectManager::getBrutalImpactStats() const
    {
        const auto* vfs = mResourceSystem->getVFS();
        return { {"enabled", Settings::game().mBrutalImpactEffects ? 1.0 : 0.0},
            {"bloodAvailable", vfs->exists(VFS::Path::NormalizedView("textures/brutal_dm/blood.png")) ? 1.0 : 0.0},
            {"sparksAvailable", vfs->exists(VFS::Path::NormalizedView("textures/brutal_dm/spark.png")) ? 1.0 : 0.0},
            {"spawnedBlood", double(mBrutalBloodCount)}, {"spawnedSparks", double(mBrutalSparkCount)},
            {"cutSprayFrames",double(mCutSprayFrames.size())},
            {"decapBursts", double(mBrutalDecapitationBursts)},
            {"decapParticles", double(mBrutalDecapitationParticles)},
            {"decapLowerX", mBrutalDecapitationLower.x()},
            {"decapLowerY", mBrutalDecapitationLower.y()},
            {"decapLowerZ", mBrutalDecapitationLower.z()},
            {"decapUpperX", mBrutalDecapitationUpper.x()},
            {"decapUpperY", mBrutalDecapitationUpper.y()},
            {"decapUpperZ", mBrutalDecapitationUpper.z()},
            {"decapLowerNormalX", mBrutalDecapitationLowerNormal.x()},
            {"decapLowerNormalY", mBrutalDecapitationLowerNormal.y()},
            {"decapLowerNormalZ", mBrutalDecapitationLowerNormal.z()},
            {"decapUpperNormalX", mBrutalDecapitationUpperNormal.x()},
            {"decapUpperNormalY", mBrutalDecapitationUpperNormal.y()},
            {"decapUpperNormalZ", mBrutalDecapitationUpperNormal.z()},
            {"decapVelocityX", mBrutalDecapitationVelocity.x()},
            {"decapVelocityY", mBrutalDecapitationVelocity.y()},
            {"decapVelocityZ", mBrutalDecapitationVelocity.z()},
            {"batches", double(std::count_if(mBrutalParticleBatches.begin(), mBrutalParticleBatches.end(),
                [](const auto& entry) { return entry.second.attached; }))},
            {"cachedBatches", double(mBrutalParticleBatches.size())}, {"batchBuilds", double(mBrutalBatchBuilds)},
            {"alive", double(mBrutalParticles.size())}, {"limit", 1536.0},
            {"bloodPrepared", mBrutalImpactTemplates[0] ? 1.0 : 0.0},
            {"sparksPrepared", mBrutalImpactTemplates[1] ? 1.0 : 0.0},
            {"preparationMilliseconds", mBrutalPrewarmMilliseconds},
            {"bloodCompileQueued", mBrutalCompileQueued[0] ? 1.0 : 0.0},
            {"sparksCompileQueued", mBrutalCompileQueued[1] ? 1.0 : 0.0},
            {"warmDrawables", mBrutalWarmDraw ? double(mBrutalWarmDraw->drawableCount()) : 0.0},
            {"warmDrawn", mBrutalWarmDraw && mBrutalWarmDraw->drawn() ? 1.0 : 0.0},
            {"warmTimedOut", mBrutalWarmDraw && mBrutalWarmDraw->timedOut() ? 1.0 : 0.0} };
    }

    bool EffectManager::spawnBrutalImpact(std::string_view kind, const osg::Vec3f& position,
        const osg::Vec3f& direction, float intensity, bool power)
    {
        constexpr std::size_t maxParticles = 1536;
        const bool wallSpark = kind == "wall_sparks";
        const bool spark = kind == "sparks" || wallSpark;
        const bool fountain = kind == "cutfountain";
        const int variant = spark ? 1
            : kind == "blood" ? 0
            : (kind == "cutdrop" || fountain) ? 2
            : kind == "cutcore" ? 3
            : kind == "cutspray" ? 4
            : kind == "cutspatter" ? 5
            : -1;
        const bool flow = variant >= 2;
        if (!Settings::game().mBrutalEnabled
            || (spark ? !Settings::game().mBrutalSparkEffects : !Settings::game().mBrutalBloodEffects)
            || variant < 0 || (flow && intensity <= .0001f) || !Settings::game().mBrutalImpactEffects
            || mBrutalParticles.size() >= maxParticles)
            return false;
        prewarmBrutalImpacts();
        const auto& prepared = mBrutalImpactTemplates[variant];
        if (!prepared) return false;
        const auto random = [this]() {
            mBrutalRandom ^= mBrutalRandom << 13;
            mBrutalRandom ^= mBrutalRandom >> 17;
            mBrutalRandom ^= mBrutalRandom << 5;
            return float(mBrutalRandom & 0x00ffffff) / float(0x01000000);
        };
        osg::Vec3f normal = direction;
        if (normal.normalize() < 0.001f) normal.set(0, 0, 1);
        osg::Vec3f tangent = normal ^ osg::Vec3f(0, 0, 1);
        if (tangent.normalize() < 0.001f) tangent.set(1, 0, 0);
        const osg::Vec3f bitangent = tangent ^ normal;
        const float flowIntensity = std::clamp(intensity, 0.f, 1.35f);
        // High-intensity melee sparks must remain visible as the attacking blade
        // passes over the contact. Leave wall impacts and ordinary sparks alone.
        const float sparkBoost = spark && !wallSpark ? std::clamp(intensity - 1.f, 0.f, 1.f) : 0.f;
        const int count = fountain
            ? std::clamp(int(std::lround(10.f * flowIntensity)), 1, 14)
            : flow ? 1
            : std::clamp(int((spark ? 12.f : 7.f) * std::clamp(intensity, 0.1f, 3.f) * (power ? 1.5f : 1.f)), 1, 48);
        for (int i = 0; i < count && mBrutalParticles.size() < maxParticles; ++i)
        {
            BrutalParticle particle;
            particle.spark = spark;
            particle.position = position;
            particle.variant = variant;
            const osg::Vec3f spread(random() * 2.f - 1.f, random() * 2.f - 1.f, random() * 2.f - 0.4f);
            if (fountain)
            {
                // Dark Messiah CutBlood_Start arterial spray: dense core stream plus wider
                // arcing droplets stretched along velocity and gravitating downward.
                const float strength = std::clamp(flowIntensity, 0.15f, 1.25f);
                const float speedScale = 0.35f + 0.65f * strength;
                const bool wide = i >= (count * 3) / 5;
                const float cone = wide ? 0.56f : 0.22f;
                osg::Vec3f jetDir = normal + tangent * ((random() * 2.f - 1.f) * cone)
                    + bitangent * ((random() * 2.f - 1.f) * cone);
                if (normal.z() < 0.4f)
                    jetDir.z() = std::max(jetDir.z(), 0.14f) + (0.24f + 0.24f * random()) * strength;
                if (jetDir.normalize() < 1e-4f)
                    jetDir = normal;
                const float speed = (wide ? 115.f + 185.f * random() : 165.f + 165.f * random()) * speedScale;
                particle.position = position + tangent * ((random() * 2.f - 1.f) * 2.5f)
                    + bitangent * ((random() * 2.f - 1.f) * 2.5f);
                particle.velocity = jetDir * speed;
                particle.gravity = 760.f;
                particle.drag = 0.75f;
                particle.size = (6.f + 5.5f * random()) * (0.55f + 0.45f * strength);
                particle.endSize = particle.size * 1.25f;
                particle.aspect = 1.15f + 0.45f * random();
                particle.life = 0.45f + 0.45f * random();
                particle.opacity = std::clamp(0.45f + 0.55f * strength, 0.f, 0.95f);
                particle.alignVelocity = true;
            }
            else if (flow)
            {
                const float strength = std::clamp(flowIntensity, 0.05f, 1.25f);
                particle.opacity = std::clamp(strength, 0.f, 1.f);
                if (variant == 2)
                {
                    // Single gravity-driven blade drip.
                    particle.size = (4.f + random() * 3.f) * .6f;
                    particle.life = .5f + random() * .5f;
                    particle.velocity = normal * (12.f + random() * 24.f) + spread * 8.f;
                    particle.gravity = 360.f;
                    particle.aspect = 1.15f;
                    particle.alignVelocity = true;
                }
                else if (variant == 3)
                {
                    // Dark Messiah late-phase pulsing arterial blood_core droplets.
                    particle.size = (5.5f + random() * 6.f) * (0.5f + 0.5f * strength);
                    particle.endSize = particle.size * 1.2f;
                    particle.life = 0.55f + random() * 0.45f;
                    osg::Vec3f dir = normal + spread * 0.35f;
                    if (normal.z() < 0.35f)
                        dir.z() = std::max(dir.z(), 0.14f) + 0.22f * strength;
                    if (dir.normalize() < 1e-4f)
                        dir = normal;
                    particle.velocity = dir * ((55.f + 75.f * random()) * (0.45f + 0.55f * strength));
                    particle.gravity = 640.f;
                    particle.drag = 2.0f;
                    particle.roll = random() * 6.2831853f;
                    particle.rollRate = (random() * 2.f - 1.f) * 4.f;
                    particle.opacity = std::clamp(0.4f + 0.6f * strength, 0.f, 0.95f);
                }
                else if (variant == 4)
                {
                    // Dark Messiah 47-frame directional blood_spray jet anchored at the stump.
                    osg::Vec3f jetDir = normal + tangent * ((random() * 2.f - 1.f) * 0.18f)
                        + bitangent * ((random() * 2.f - 1.f) * 0.18f);
                    if (normal.z() < 0.35f)
                        jetDir.z() = std::max(jetDir.z(), 0.12f) + 0.18f * strength;
                    if (jetDir.normalize() < 1e-4f)
                        jetDir = normal;
                    particle.size = (18.f + random() * 14.f) * (0.45f + 0.55f * strength);
                    particle.endSize = particle.size * 1.35f;
                    particle.life = 0.65f + random() * 0.25f;
                    particle.position = position + jetDir * (particle.size * 0.3f);
                    particle.direction = jetDir;
                    particle.velocity = jetDir * ((25.f + random() * 35.f) * (0.4f + 0.6f * strength));
                    particle.gravity = 220.f;
                    particle.drag = 1.2f;
                    particle.opacity = std::clamp(0.45f + 0.55f * strength, 0.f, 0.95f);
                    particle.alignDirection = true;
                }
                else
                {
                    // Compact rotating arterial splash right at the severed stump mouth.
                    particle.size = (7.f + random() * 7.f) * (0.45f + 0.55f * strength);
                    particle.endSize = particle.size * 1.3f;
                    particle.life = 0.28f + random() * 0.24f;
                    particle.velocity = normal * ((25.f + random() * 55.f) * (0.4f + 0.6f * strength)) + spread * 25.f;
                    particle.gravity = 420.f;
                    particle.drag = 1.4f;
                    particle.roll = random() * 6.2831853f;
                    particle.rollRate = (random() < 0.5f ? -1.f : 1.f) * (3.f + 4.f * random());
                    particle.opacity = std::clamp(0.35f + 0.6f * strength, 0.f, 0.95f);
                }
            }
            else if (spark)
            {
                particle.life = 0.20f + 0.28f * random();
                particle.size = (1.1f + random() * 1.1f) * (power ? 1.15f : 1.f) * (1.f + 0.32f * sparkBoost);
                particle.opacity = 1.f + 0.9f * sparkBoost;
                particle.aspect = 1.6f + random() * 1.2f;
                particle.alignVelocity = true;
                particle.gravity = 420.f;
                particle.drag = 2.2f;
                particle.position = position + tangent * ((random() * 2.f - 1.f) * 1.8f)
                    + bitangent * ((random() * 2.f - 1.f) * 1.8f);
                // Scatter naturally across a 3D cone with varied speeds so fast streaks lead and embers trail.
                const float speedMul = 0.55f + 0.95f * random();
                particle.velocity = (normal * (wallSpark ? 14.f + 22.f * random() : 35.f + 65.f * random())
                    + tangent * ((random() * 2.f - 1.f) * 185.f)
                    + bitangent * (wallSpark ? 90.f + 150.f * random() : -45.f + 165.f * random())) * speedMul;
            }
            else
            {
                // Blood drops must read at first-person melee distance: larger and longer-lived.
                particle.life = 0.5f + 0.6f * random();
                particle.size = (8.f + random() * 10.f) * (power ? 1.25f : 1.f);
                particle.gravity = 180.f;
                particle.velocity = normal * (30.f + 75.f * random()) + spread * 45.f;
            }
            mBrutalParticles.push_back(std::move(particle));
            if (spark) ++mBrutalSparkCount; else ++mBrutalBloodCount;
        }
        return true;
    }

    bool EffectManager::spawnBrutalDecapitation(const osg::Vec3f& lowerCenter, const osg::Vec3f& lowerNormal,
        const osg::Vec3f& upperCenter, const osg::Vec3f& upperNormal, const osg::Vec3f& inheritedVelocity,
        float intensityScale)
    {
        constexpr std::size_t maxParticles = 1536;
        if (!Settings::game().mBrutalEnabled || !Settings::game().mBrutalBloodEffects
            || !Settings::game().mBrutalImpactEffects)
            return false;
        prewarmBrutalImpacts();
        if (!mBrutalImpactTemplates[2])
            return false;
        const float scale = std::clamp(intensityScale, 0.1f, 1.f);
        const float speedScale = 0.35f + 0.65f * scale;
        const float sizeScale = 0.55f + 0.45f * scale;
        const float opacityScale = 0.55f + 0.45f * scale;
        const int plumeCount = std::max(1, int(std::lround(28.f * scale)));
        const int arcStart = std::max(1, int(std::lround(16.f * scale)));
        const int tightEnd = std::max(1, int(std::lround(10.f * scale)));
        const int trailCount = std::max(1, int(std::lround(14.f * scale)));
        const int jetCount = scale < 0.6f ? 1 : 2;
        const int spatterCount = std::max(1, int(std::lround(3.f * scale)));
        if (mBrutalParticles.size() + 48 > maxParticles)
            return false;
        const auto random = [this]() {
            mBrutalRandom ^= mBrutalRandom << 13;
            mBrutalRandom ^= mBrutalRandom >> 17;
            mBrutalRandom ^= mBrutalRandom << 5;
            return float(mBrutalRandom & 0x00ffffff) / float(0x01000000);
        };
        const auto makeBasis = [](osg::Vec3f n) {
            if (n.normalize() < 0.001f) n.set(0.f, 0.f, 1.f);
            osg::Vec3f t = n ^ osg::Vec3f(0.f, 0.f, 1.f);
            if (t.normalize() < 0.001f) t.set(1.f, 0.f, 0.f);
            return std::tuple{ n, t, t ^ n };
        };
        const auto [lowN, lowT, lowB] = makeBasis(lowerNormal);
        const auto [upN, upT, upB] = makeBasis(upperNormal);
        osg::Vec3f swingDir = inheritedVelocity;
        if (swingDir.normalize() < 0.001f)
            swingDir = lowN;
        const auto [swN, swT, swB] = makeBasis(swingDir);
        const std::size_t first = mBrutalParticles.size();

        // Initial stump fountain plume + sweeping airborne blood spray arc (Dark Messiah
        // server decapitation burst + initial CutBlood_Start), replacing the old blood.png cloud.
        for (int i = 0; i < plumeCount && mBrutalParticles.size() < maxParticles; ++i)
        {
            BrutalParticle p;
            p.variant = 2;
            p.alignVelocity = true;
            p.gravity = 760.f;
            p.opacity = 0.95f * opacityScale;
            const bool arcFan = i >= arcStart;
            if (arcFan)
            {
                osg::Vec3f dir = swN * (0.65f + 0.35f * random())
                    + swT * ((random() * 2.f - 1.f) * 0.65f)
                    + swB * ((random() * 2.f - 1.f) * 0.45f)
                    + osg::Vec3f(0.f, 0.f, 0.30f + 0.45f * random());
                if (dir.normalize() < 1e-4f) dir = lowN;
                p.position = lowerCenter + swT * ((random() * 2.f - 1.f) * 5.f)
                    + osg::Vec3f(0.f, 0.f, (random() * 2.f - 1.f) * 3.f);
                p.velocity = dir * ((190.f + 240.f * random()) * speedScale);
                p.drag = 0.65f;
                p.size = (7.5f + 6.f * random()) * sizeScale;
                p.endSize = p.size * 1.25f;
                p.aspect = 1.25f + 0.45f * random();
                p.life = (0.60f + 0.55f * random()) * (0.65f + 0.35f * scale);
            }
            else
            {
                const float cone = i < tightEnd ? 0.24f : 0.58f;
                osg::Vec3f dir = lowN + lowT * ((random() * 2.f - 1.f) * cone)
                    + lowB * ((random() * 2.f - 1.f) * cone);
                if (lowN.z() < 0.5f)
                    dir.z() += 0.25f + 0.30f * random();
                if (dir.normalize() < 1e-4f) dir = lowN;
                p.position = lowerCenter + lowT * ((random() * 2.f - 1.f) * 3.f)
                    + lowB * ((random() * 2.f - 1.f) * 3.f);
                p.velocity = dir * ((175.f + 215.f * random()) * speedScale);
                p.drag = 0.70f;
                p.size = (7.f + 5.5f * random()) * sizeScale;
                p.endSize = p.size * 1.25f;
                p.aspect = 1.2f + 0.45f * random();
                p.life = (0.55f + 0.50f * random()) * (0.65f + 0.35f * scale);
            }
            mBrutalParticles.push_back(std::move(p));
            ++mBrutalBloodCount;
        }
        // Detached head / upper torso / limb fragment leaves a brief falling blood trail in flight.
        for (int i = 0; i < trailCount && mBrutalParticles.size() < maxParticles; ++i)
        {
            BrutalParticle p;
            p.variant = 2;
            p.alignVelocity = true;
            p.gravity = 760.f;
            p.drag = 0.70f;
            p.opacity = 0.90f * opacityScale;
            osg::Vec3f dir = upN + upT * ((random() * 2.f - 1.f) * 0.55f)
                + upB * ((random() * 2.f - 1.f) * 0.55f);
            if (dir.normalize() < 1e-4f) dir = upN;
            p.position = upperCenter + upT * ((random() * 2.f - 1.f) * 3.f)
                + upB * ((random() * 2.f - 1.f) * 3.f);
            p.velocity = inheritedVelocity * (0.45f + 0.35f * random()) + dir * ((95.f + 135.f * random()) * speedScale);
            p.velocity.z() += Misc::BrutalHeadSeparationSpeed * 0.6f * speedScale;
            p.size = (6.f + 5.f * random()) * sizeScale;
            p.endSize = p.size * 1.2f;
            p.aspect = 1.15f + 0.4f * random();
            p.life = (0.50f + 0.45f * random()) * (0.65f + 0.35f * scale);
            mBrutalParticles.push_back(std::move(p));
            ++mBrutalBloodCount;
        }
        if (mBrutalImpactTemplates[4])
        {
            for (int j = 0; j < jetCount && mBrutalParticles.size() < maxParticles; ++j)
            {
                osg::Vec3f jetDir = j == 0 ? lowN : (lowN * 0.7f + swN * 0.5f + osg::Vec3f(0.f, 0.f, 0.35f));
                if (jetDir.normalize() < 1e-4f) jetDir = lowN;
                BrutalParticle p;
                p.variant = 4;
                p.alignDirection = true;
                p.direction = jetDir;
                p.size = (24.f + 10.f * random()) * sizeScale;
                p.endSize = p.size * 1.35f;
                p.position = lowerCenter + jetDir * (p.size * 0.3f);
                p.velocity = jetDir * ((40.f + 45.f * random()) * speedScale);
                p.gravity = 220.f;
                p.drag = 1.1f;
                p.life = (0.70f + 0.25f * random()) * (0.65f + 0.35f * scale);
                p.opacity = 0.92f * opacityScale;
                mBrutalParticles.push_back(std::move(p));
                ++mBrutalBloodCount;
            }
            if (scale >= 0.6f && mBrutalParticles.size() < maxParticles)
            {
                BrutalParticle p;
                p.variant = 4;
                p.alignDirection = true;
                p.direction = upN;
                p.size = (18.f + 8.f * random()) * sizeScale;
                p.endSize = p.size * 1.3f;
                p.position = upperCenter + upN * (p.size * 0.25f);
                p.velocity = inheritedVelocity * 0.4f + upN * ((30.f + 30.f * random()) * speedScale);
                p.velocity.z() += Misc::BrutalHeadSeparationSpeed * 0.5f * speedScale;
                p.gravity = 240.f;
                p.drag = 1.2f;
                p.life = (0.55f + 0.2f * random()) * (0.65f + 0.35f * scale);
                p.opacity = 0.85f * opacityScale;
                mBrutalParticles.push_back(std::move(p));
                ++mBrutalBloodCount;
            }
        }
        if (mBrutalImpactTemplates[5])
        {
            for (int j = 0; j < spatterCount && mBrutalParticles.size() < maxParticles; ++j)
            {
                const bool onUpper = j == 2;
                const osg::Vec3f& center = onUpper ? upperCenter : lowerCenter;
                const osg::Vec3f& n = onUpper ? upN : lowN;
                BrutalParticle p;
                p.variant = 5;
                p.position = center;
                p.velocity = n * ((35.f + 55.f * random()) * speedScale)
                    + osg::Vec3f(random() * 2.f - 1.f, random() * 2.f - 1.f, random() * 2.f - 0.3f) * (30.f * speedScale);
                if (onUpper)
                    p.velocity += inheritedVelocity * 0.4f;
                p.gravity = 420.f;
                p.drag = 1.4f;
                p.size = (10.f + 7.f * random()) * sizeScale;
                p.endSize = p.size * 1.3f;
                p.roll = random() * 6.2831853f;
                p.rollRate = (random() < 0.5f ? -1.f : 1.f) * (3.f + 4.f * random());
                p.life = (0.30f + 0.22f * random()) * (0.65f + 0.35f * scale);
                p.opacity = 0.90f * opacityScale;
                mBrutalParticles.push_back(std::move(p));
                ++mBrutalBloodCount;
            }
        }
        ++mBrutalDecapitationBursts;
        mBrutalDecapitationParticles += mBrutalParticles.size() - first;
        mBrutalDecapitationLower = lowerCenter;
        mBrutalDecapitationUpper = upperCenter;
        mBrutalDecapitationLowerNormal = lowerNormal;
        mBrutalDecapitationUpperNormal = upperNormal;
        mBrutalDecapitationVelocity = inheritedVelocity;
        return true;
    }

    void EffectManager::removeEffect(std::string_view effectId)
    {
        mEffects.erase(std::remove_if(mEffects.begin(), mEffects.end(),
                           [effectId, this](Effect& effect) {
                               if (effectId == effect.mEffectId)
                               {
                                   mParentNode->removeChild(effect.mTransform);
                                   return true;
                               }

                               return false;
                           }),
            mEffects.end());
    }

    void EffectManager::queueCutBlood(std::string_view kind,const osg::Vec3f& position,
        const osg::Vec3f& direction,float intensity)
    {
        // A bone callback runs inside scene UPDATE. Defer graph insertion to
        // the normal effect update rather than invalidate an ancestor's child iterator.
        if (mPendingCutBlood.size() < 1024)
            mPendingCutBlood.push_back({std::string(kind), position, direction, intensity});
    }

    void EffectManager::updateBrutalParticleBatches(float dt)
    {
        using Key = std::pair<int, int>;
        std::map<Key, std::vector<BrutalParticleBatch::Particle>> particles;
        const bool blendFrames = dt > 0.f && dt < 0.015f;
        for (const auto& particle : mBrutalParticles)
        {
            const float progress = particle.life > 0.f ? std::clamp(particle.age / particle.life, 0.f, 1.f) : 1.f;
            const float size = particle.endSize > 0.f
                ? particle.size + (particle.endSize - particle.size) * progress
                : particle.size;
            float alpha = 0.f;
            if (particle.variant == 2 && particle.alignVelocity)
            {
                const float tailFade = progress < 0.6f ? 1.f : (1.f - (progress - 0.6f) / 0.4f);
                alpha = tailFade * particle.opacity;
            }
            else if (particle.variant == 4)
            {
                const float tailFade = progress < 0.72f ? 1.f : (1.f - (progress - 0.72f) / 0.28f);
                alpha = tailFade * particle.opacity;
            }
            else
            {
                const float fade = 1.f - progress;
                alpha = std::min(1.f, fade * fade * particle.opacity);
            }
            osg::Vec3f axis;
            float aspect = particle.aspect;
            if (particle.alignVelocity && particle.velocity.length2() > 1e-4f)
            {
                axis = particle.velocity;
                if (particle.spark)
                    aspect *= std::clamp(particle.velocity.length() / 130.f, 0.55f, 1.35f);
            }
            else if (particle.alignDirection && particle.direction.length2() > 1e-4f)
                axis = particle.direction;
            if (particle.variant == 4 && !mCutSprayFrames.empty())
            {
                const int maxFrame = int(mCutSprayFrames.size()) - 1;
                const float exact = std::clamp(progress * float(maxFrame), 0.f, float(maxFrame));
                const int frame0 = int(exact);
                const int frame1 = std::min(maxFrame, frame0 + 1);
                const float frac = exact - float(frame0);
                if (blendFrames && frame1 != frame0 && frac > 0.01f && frac < 0.99f)
                {
                    particles[{particle.variant, frame0}].push_back(
                        {particle.position, size, alpha * (1.f - frac), axis, aspect, particle.roll});
                    particles[{particle.variant, frame1}].push_back(
                        {particle.position, size, alpha * frac, axis, aspect, particle.roll});
                }
                else
                {
                    particles[{particle.variant, frame0}].push_back(
                        {particle.position, size, alpha, axis, aspect, particle.roll});
                }
            }
            else
            {
                particles[{particle.variant, -1}].push_back(
                    {particle.position, size, alpha, axis, aspect, particle.roll});
            }
        }
        for (auto it = mBrutalParticleBatches.begin(); it != mBrutalParticleBatches.end();)
            if (!particles.contains(it->first))
            {
                auto& batch = it->second;
                if (batch.attached)
                {
                    mParentNode->removeChild(batch.node);
                    static_cast<BrutalParticleBatch*>(batch.node.get())->setParticles({});
                    batch.attached = false;
                }
                // Keep VBOs across adjacent animation frames and repeated
                // bursts; idle batches take no part in scene traversal.
                batch.idle += std::max(dt, 0.f);
                if (batch.idle >= 2.f)
                    it = mBrutalParticleBatches.erase(it);
                else
                    ++it;
            }
            else ++it;
        for (auto& [key, points] : particles)
        {
            auto& batch = mBrutalParticleBatches[key];
            if (!batch.node)
            {
                auto* source = mBrutalImpactTemplates[key.first].get();
                batch.node = new BrutalParticleBatch(source,
                    key.second >= 0 ? mCutSprayFrames[key.second].get() : source->getStateSet());
                batch.node->setNodeMask(Mask_ParticleSystem);
                ++mBrutalBatchBuilds;
            }
            if (!batch.attached)
                mParentNode->addChild(batch.node);
            batch.attached = true;
            batch.idle = 0.f;
            static_cast<BrutalParticleBatch*>(batch.node.get())->setParticles(std::move(points));
        }
    }

    void EffectManager::update(float dt)
    {
        // Build and enqueue GPU resources during scene setup, before the first hit.
        prewarmBrutalImpacts();
        for(const auto& request:mPendingCutBlood)
            spawnBrutalImpact(request.kind,request.position,request.direction,request.intensity,false);
        mPendingCutBlood.clear();
        mBrutalParticles.erase(std::remove_if(mBrutalParticles.begin(), mBrutalParticles.end(),
            [this, dt](BrutalParticle& particle) {
                particle.age += dt;
                if (!Settings::game().mBrutalEnabled || (particle.spark ? !Settings::game().mBrutalSparkEffects : !Settings::game().mBrutalBloodEffects) || particle.age >= particle.life)
                {
                    return true;
                }
                particle.velocity.z() -= particle.gravity * dt;
                if (particle.drag > 0.f)
                    particle.velocity *= std::exp(-particle.drag * dt);
                particle.position += particle.velocity * dt;
                particle.roll += particle.rollRate * dt;
                return false;
            }), mBrutalParticles.end());
        updateBrutalParticleBatches(dt);

        mEffects.erase(std::remove_if(mEffects.begin(), mEffects.end(),
                           [dt, this](Effect& effect) {
                               bool remove = false;
                               effect.mAnimTime->addTime(dt);
                               if (effect.mAnimTime->getTime() >= effect.mMaxControllerLength)
                               {
                                   if (effect.mLoop)
                                   {
                                       float remainder = effect.mAnimTime->getTime() - effect.mMaxControllerLength;
                                       effect.mAnimTime->resetTime(remainder);
                                   }
                                   else
                                   {
                                       mParentNode->removeChild(effect.mTransform);
                                       remove = true;
                                   }
                               }

                               return remove;
                           }),
            mEffects.end());
    }

    void EffectManager::clear()
    {
        mPendingCutBlood.clear();
        for (const auto& [key, batch] : mBrutalParticleBatches)
            if (batch.attached)
                mParentNode->removeChild(batch.node);
        mBrutalParticleBatches.clear();
        mBrutalParticles.clear();

        for (const auto& effect : mEffects)
        {
            mParentNode->removeChild(effect.mTransform);
        }
        mEffects.clear();
    }

}
