#include "projectilemanager.hpp"
#include "worldbrutalinternal.hpp"

#include <components/esm3/saverecovery.hpp>

#include <iomanip>
#include <memory>
#include <optional>
#include <sstream>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

#include <osg/ComputeBoundsVisitor>
#include <osg/PositionAttitudeTransform>
#include <osg/Vec2f>

#include <components/debug/debuglog.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include <components/esm3/actoridconverter.hpp>
#include <components/esm3/esmreader.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadench.hpp>
#include <components/esm3/loadmgef.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/esm3/loadrace.hpp>
#include <components/esm3/loadskil.hpp>
#include <components/esm3/projectilestate.hpp>

#include <components/esm/quaternion.hpp>
#include <components/esm/vector3.hpp>

#include <components/misc/constants.hpp>
#include <components/misc/convert.hpp>
#include <components/misc/mathutil.hpp>
#include <components/misc/resourcehelpers.hpp>
#include <components/misc/rng.hpp>

#include <components/resource/resourcesystem.hpp>
#include <components/resource/scenemanager.hpp>

#include <components/sceneutil/controller.hpp>
#include <components/sceneutil/lightmanager.hpp>
#include <components/sceneutil/nodecallback.hpp>
#include <components/sceneutil/visitor.hpp>

#include <components/settings/values.hpp>

#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/inventorystore.hpp"
#include "../mwworld/manualref.hpp"
#include "../mwworld/surfacematerial.hpp"
#include "../mwworld/worldmodel.hpp"

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/soundmanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/brutaloptions.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/spellcasting.hpp"
#include "../mwmechanics/weapontype.hpp"

#include "../mwrender/animation.hpp"
#include "../mwrender/camera.hpp"
#include "../mwrender/npcanimation.hpp"
#include "../mwrender/projectilemodel.hpp"
#include "../mwrender/renderingmanager.hpp"
#include "../mwrender/util.hpp"
#include "../mwrender/vismask.hpp"

#include "../mwsound/sound.hpp"

#include "../mwphysics/actor.hpp"
#include "../mwphysics/physicssystem.hpp"
#include "../mwphysics/projectile.hpp"

namespace
{
    float getMagicBoltSpeed(float effectSpeed, const MWWorld::Ptr& caster, bool normaliseRaceSpeed)
    {
        const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();
        static const float fTargetSpellMaxSpeed
            = store.get<ESM::GameSetting>().find("fTargetSpellMaxSpeed")->mValue.getFloat();
        float speed = fTargetSpellMaxSpeed * effectSpeed;
        if (!normaliseRaceSpeed && !caster.isEmpty() && caster.getClass().isNpc())
        {
            const auto npc = caster.get<ESM::NPC>()->mBase;
            const auto race = store.get<ESM::Race>().find(npc->mRace);
            speed *= npc->isMale() ? race->mData.mMaleWeight : race->mData.mFemaleWeight;
        }
        return speed;
    }

    // Only lead on targets that are far enough away ( > 512 units) that have moved
    // more than 1 unit per frame. A high estimate of 30 fps is taken here
    bool shouldLeadTarget(const osg::Vec3f& casterPos, const MWMechanics::MovingTarget& target)
    {
        constexpr float minLeadDistance = 512.f;
        constexpr float minLeadSpeed = 30.f * 30.f;

        return target.mVelocity.length2() > minLeadSpeed && (target.mPosition - casterPos).length() > minLeadDistance;
    }

    // Predict where a moving target will be when a projectile launched from launchPos reaches it.
    // Like in Morrowind, the target is only led horizontally, but by its full speed,
    // so moving vertically (e.g. jumping) makes the lead longer.
    osg::Vec3f predictHitPosition(
        const osg::Vec3f& launchPos, const MWMechanics::MovingTarget& target, float projectileSpeed)
    {
        // Morrowind overestimates the speed of a target it leads by this factor
        constexpr float targetSpeedMultiplier = 1.25f;

        osg::Vec2f direction(target.mVelocity.x(), target.mVelocity.y());
        if (projectileSpeed <= 0.f || direction.normalize() <= 1e-6f)
            return target.mPosition;

        const osg::Vec3f leadVelocity = osg::Vec3f(direction, 0.f) * target.mVelocity.length() * targetSpeedMultiplier;

        // Estimate the flight time to the current position, then refine it once using the predicted position
        osg::Vec3f predicted = target.mPosition;
        for (int i = 0; i < 2; ++i)
        {
            const osg::Vec2f offset(predicted.x() - launchPos.x(), predicted.y() - launchPos.y());
            const float flightTime = offset.length() / projectileSpeed;
            predicted = target.mPosition + leadVelocity * flightTime;
        }
        return predicted;
    }

    ESM::EffectList getMagicBoltData(std::vector<ESM::RefId>& projectileIDs, std::set<ESM::RefId>& sounds, float& speed,
        VFS::Path::NormalizedView& texture, std::string& sourceName, const ESM::RefId& id)
    {
        const MWWorld::ESMStore& esmStore = *MWBase::Environment::get().getESMStore();
        const ESM::EffectList* effects;
        if (const ESM::Spell* spell = esmStore.get<ESM::Spell>().search(id)) // check if it's a spell
        {
            sourceName = spell->mName;
            effects = &spell->mEffects;
        }
        else // check if it's an enchanted item
        {
            MWWorld::ManualRef ref(esmStore, id);
            MWWorld::Ptr ptr = ref.getPtr();
            const ESM::Enchantment* ench = esmStore.get<ESM::Enchantment>().find(ptr.getClass().getEnchantment(ptr));
            sourceName = ptr.getClass().getName(ptr);
            effects = &ench->mEffects;
        }

        int count = 0;
        speed = 0.0f;
        ESM::EffectList projectileEffects;
        for (const ESM::IndexedENAMstruct& effect : effects->mList)
        {
            const ESM::MagicEffect* magicEffect
                = MWBase::Environment::get().getESMStore()->get<ESM::MagicEffect>().find(effect.mData.mEffectID);

            // Speed of multi-effect projectiles should be the average of the constituent effects,
            // based on observation of the original engine.
            speed += magicEffect->mData.mSpeed;
            count++;

            if (effect.mData.mRange != ESM::RT_Target)
                continue;

            if (magicEffect->mBolt.empty())
                projectileIDs.emplace_back(ESM::RefId::stringRefId("VFX_DefaultBolt"));
            else
                projectileIDs.push_back(magicEffect->mBolt);

            if (!magicEffect->mBoltSound.empty())
                sounds.emplace(magicEffect->mBoltSound);
            else
                sounds.emplace(MWBase::Environment::get()
                                   .getESMStore()
                                   ->get<ESM::Skill>()
                                   .find(magicEffect->mData.mSchool)
                                   ->mSchool->mBoltSound);
            projectileEffects.mList.push_back(effect);
        }

        if (count != 0)
            speed /= count;

        // the particle texture is only used if there is only one projectile
        if (projectileEffects.mList.size() == 1)
        {
            const ESM::MagicEffect* magicEffect
                = MWBase::Environment::get().getESMStore()->get<ESM::MagicEffect>().find(
                    effects->mList.begin()->mData.mEffectID);
            texture = magicEffect->mParticle.getNormalized();
        }

        // insert a VFX_Multiple projectile if there are multiple projectile effects
        if (projectileEffects.mList.size() > 1)
        {
            const ESM::RefId projectileId
                = ESM::RefId::stringRefId("VFX_Multiple" + std::to_string(effects->mList.size()));
            projectileIDs.insert(projectileIDs.begin(), projectileId);
        }

        return projectileEffects;
    }

    osg::Vec4 getMagicBoltLightDiffuseColor(const ESM::EffectList& effects)
    {
        if (effects.mList.empty())
            return osg::Vec4();

        // Calculate combined light diffuse color from magical effects
        osg::Vec4 lightDiffuseColor;
        for (const ESM::IndexedENAMstruct& enam : effects.mList)
        {
            const ESM::MagicEffect* magicEffect
                = MWBase::Environment::get().getESMStore()->get<ESM::MagicEffect>().find(enam.mData.mEffectID);
            lightDiffuseColor += magicEffect->getColor();
        }
        size_t numberOfEffects = effects.mList.size();
        lightDiffuseColor /= static_cast<float>(numberOfEffects);

        return lightDiffuseColor;
    }

    osg::Quat lookAt(const osg::Vec3f& pos, bool backward)
    {
        // Rotate the forward vector towards the position (used for gravity-affected projectiles)
        // Can't use Quat::makeRotate as the shortest angle contains undesirable local roll
        const float dist = pos.length();
        if (dist < 1e-4f)
            return {};

        const osg::Vec3f dir = (backward ? -pos : pos) / dist;
        osg::Vec3f right = dir ^ osg::Z_AXIS;
        if (right.normalize() < 1e-4f)
            right = osg::X_AXIS;

        const osg::Vec3f up = right ^ dir;

        osg::Matrixf mat(right.x(), right.y(), right.z(), 0.f, dir.x(), dir.y(), dir.z(), 0.f, up.x(), up.y(), up.z(),
            0.f, 0.f, 0.f, 0.f, 1.f);

        osg::Quat orient;
        orient.set(mat);
        return orient;
    }

    constexpr float sFinisherRadius = .07f; // Screen height units, measured from the crosshair.
    constexpr int sProjectileCover
        = MWPhysics::CollisionMask_Default | MWPhysics::Layers::DYNAMIC_WORLD;

    std::optional<osg::Vec3f> finisherAim(
        const MWWorld::Ptr& target, bool thrown, const MWPhysics::PhysicsSystem& physics)
    {
        auto world = MWBase::Environment::get().getWorld();
        if (target.isEmpty() || !target.isInCell() || target.getCellRef().getCount() <= 0
            || !target.getRefData().isEnabled() || target.getClass().getCreatureStats(target).isDead()
            || !world->isActorCollisionEnabled(target))
            return std::nullopt;
        const auto* animation = world->getAnimation(target);
        if (animation == nullptr)
            return std::nullopt;
        // Bows and crossbows track the body, including creatures with non-Biped rigs.
        // Keep the existing thrown-weapon headshot finisher.
        if (!thrown)
            return target.getClass().isNpc() ? MWMechanics::getMeleeTorsoPosition(target)
                                             : physics.getCollisionObjectPosition(target);
        const auto head = animation->getBoneWorldMatrix("Bip01 Head");
        if (!head)
            return std::nullopt;
        const auto neck = animation->getBoneWorldMatrix("Bip01 Neck");
        osg::Vec3f center = head->getTrans();
        if (neck)
            center += (center - neck->getTrans()) * .6f;
        return center;
    }

    struct FinisherTarget
    {
        MWWorld::Ptr mActor;
        osg::Vec3f mPoint;
        float mContactDistance;
    };

    std::optional<FinisherTarget> findFinisherTarget(const MWWorld::Ptr& player, const osg::Vec3f& muzzle,
        const MWRender::Camera& camera, const MWPhysics::PhysicsSystem& physics, bool thrown)
    {
        if (camera.getMode() != MWRender::Camera::Mode::FirstPerson
            && camera.getMode() != MWRender::Camera::Mode::ThirdPerson)
            return std::nullopt;

        const osg::Vec3f eye(camera.getPosition());
        const osg::Matrixf projection = camera.getViewMatrix() * camera.getProjectionMatrix();
        const float aspect = static_cast<float>(Settings::video().mResolutionX.get())
            / std::max(1, Settings::video().mResolutionY.get());
        std::vector<MWWorld::Ptr> actors;
        MWBase::Environment::get().getMechanicsManager()->getActorsInRange(
            eye, static_cast<float>(Settings::game().mActorsProcessingRange.get()), actors);

        std::optional<FinisherTarget> best;
        float bestOffset = sFinisherRadius * sFinisherRadius;
        float bestDepth = std::numeric_limits<float>::infinity();
        for (const auto& actor : actors)
        {
            if (actor == player)
                continue;
            const auto point = finisherAim(actor, thrown, physics);
            if (!point)
                continue;
            const osg::Vec4f clip = osg::Vec4f(*point, 1.f) * projection;
            if (clip.w() <= 0.f)
                continue;
            osg::Vec2f offset(clip.x() * aspect, clip.y());
            if (!thrown)
            {
                // At close range the head and legs can be far outside the small
                // lock radius around the chest. Score the nearest point of the
                // projected body axis, then guide to the torso.
                const osg::Vec3f center = physics.getCollisionObjectPosition(actor);
                const float halfHeight = physics.getHalfExtents(actor).z();
                osg::Vec4f low = osg::Vec4f(center - osg::Z_AXIS * halfHeight, 1.f) * projection;
                osg::Vec4f high = osg::Vec4f(center + osg::Z_AXIS * halfHeight, 1.f) * projection;
                constexpr float nearEps = 1e-3f;
                if (low.w() >= nearEps || high.w() >= nearEps)
                {
                    if (low.w() < nearEps)
                    {
                        const float alpha = (nearEps - low.w()) / (high.w() - low.w());
                        low = low + (high - low) * alpha;
                    }
                    else if (high.w() < nearEps)
                    {
                        const float alpha = (nearEps - high.w()) / (low.w() - high.w());
                        high = high + (low - high) * alpha;
                    }
                    const osg::Vec2f a = osg::Vec2f(low.x() * aspect, low.y()) / low.w();
                    const osg::Vec2f b = osg::Vec2f(high.x() * aspect, high.y()) / high.w();
                    const osg::Vec2f axis = b - a;
                    const float axisLen2 = axis.length2();
                    if (std::isfinite(a.x()) && std::isfinite(a.y()) && std::isfinite(b.x()) && std::isfinite(b.y())
                        && std::isfinite(axisLen2))
                    {
                        const float t = std::clamp(-(a * axis) / std::max(1e-8f, axisLen2), 0.f, 1.f);
                        const osg::Vec2f closest = (a + axis * t) * clip.w();
                        if (std::isfinite(closest.length2()) && closest.length2() < offset.length2())
                            offset = closest;
                    }
                }
            }
            const float score = (offset / (2.f * clip.w())).length2();
            if (score > bestOffset || (score == bestOffset && clip.w() >= bestDepth))
                continue;

            // Cover must be clear from both the camera and the actual launch position.
            const auto seen = physics.castRay(eye, *point, { player }, {}, sProjectileCover);
            if (seen.mHit && seen.mHitObject != actor)
                continue;
            const auto hit = physics.castRay(
                muzzle, *point, { player }, {}, sProjectileCover, MWPhysics::Layers::PROJECTILE);
            if (!hit.mHit || hit.mHitObject != actor)
                continue;
            best = FinisherTarget{ actor, *point, (hit.mHitPos - muzzle).length() };
            bestOffset = score;
            bestDepth = clip.w();
        }
        return best;
    }
}

namespace MWWorld
{

    ProjectileManager::ProjectileManager(osg::Group* parent, Resource::ResourceSystem* resourceSystem,
        MWRender::RenderingManager* rendering, MWPhysics::PhysicsSystem* physics)
        : mParent(parent)
        , mResourceSystem(resourceSystem)
        , mRendering(rendering)
        , mPhysics(physics)
        , mCleanupTimer(0.0f)
    {
    }

    /// Rotates an osg::PositionAttitudeTransform over time.
    class RotateCallback : public SceneUtil::NodeCallback<RotateCallback, osg::PositionAttitudeTransform*>
    {
    public:
        RotateCallback(const osg::Vec3f& axis = osg::Vec3f(0, -1, 0), float rotateSpeed = osg::PI * 2)
            : mAxis(axis)
            , mRotateSpeed(rotateSpeed)
        {
        }

        void operator()(osg::PositionAttitudeTransform* node, osg::NodeVisitor* nv)
        {
            double time = nv->getFrameStamp()->getSimulationTime();

            osg::Quat orient = osg::Quat(time * mRotateSpeed, mAxis);
            node->setAttitude(orient);

            traverse(node, nv);
        }

    private:
        osg::Vec3f mAxis;
        float mRotateSpeed;
    };

    void ProjectileManager::createModel(State& state, VFS::Path::NormalizedView model, const osg::Vec3f& pos,
        const osg::Quat& orient, bool rotate, bool createLight, osg::Vec4 lightDiffuseColor,
        VFS::Path::NormalizedView texture)
    {
        state.mNode = new osg::PositionAttitudeTransform;
        state.mNode->setNodeMask(MWRender::Mask_Effect);
        state.mNode->setPosition(pos);
        state.mNode->setAttitude(orient);

        osg::Group* attachTo = state.mNode;

        if (rotate)
        {
            osg::ref_ptr<osg::PositionAttitudeTransform> rotateNode(new osg::PositionAttitudeTransform);
            rotateNode->addUpdateCallback(new RotateCallback());
            state.mNode->addChild(rotateNode);
            attachTo = rotateNode;
        }

        osg::ref_ptr<osg::Node> projectile = mResourceSystem->getSceneManager()->getInstance(model, attachTo);

        if (state.mIdMagic.size() > 1)
        {
            for (size_t iter = 1; iter != state.mIdMagic.size(); ++iter)
            {
                std::ostringstream nodeName;
                nodeName << "Dummy" << std::setw(2) << std::setfill('0') << iter;
                const ESM::Weapon* weapon
                    = MWBase::Environment::get().getESMStore()->get<ESM::Weapon>().find(state.mIdMagic.at(iter));
                std::string nameToFind = nodeName.str();
                SceneUtil::FindByNameVisitor findVisitor(nameToFind);
                attachTo->accept(findVisitor);
                if (findVisitor.mFoundNode)
                    mResourceSystem->getSceneManager()->getInstance(
                        Misc::ResourceHelpers::correctMeshPath(weapon->mModel.getNormalized()), findVisitor.mFoundNode);
            }
        }

        if (createLight)
        {
            SceneUtil::Light projectileLight;
            projectileLight.setAmbient(osg::Vec4(1.0f, 1.0f, 1.0f, 1.0f));
            projectileLight.setDiffuse(lightDiffuseColor);
            projectileLight.setSpecular(osg::Vec4(0.0f, 0.0f, 0.0f, 0.0f));
            projectileLight.setConstantAttenuation(0.f);
            projectileLight.setLinearAttenuation(0.1f);
            projectileLight.setQuadraticAttenuation(0.f);
            projectileLight.setPosition(osg::Vec4(pos, 1.0));

            SceneUtil::LightSource* projectileLightSource = new SceneUtil::LightSource;
            projectileLightSource->setNodeMask(MWRender::Mask_Lighting);
            projectileLightSource->setRadius(66.f);

            state.mNode->addChild(projectileLightSource);
            projectileLightSource->setLight(projectileLight);
        }

        state.mNode->addCullCallback(new SceneUtil::LightListCallback);

        mParent->addChild(state.mNode);

        state.mEffectAnimationTime = std::make_shared<MWRender::EffectAnimationTime>();

        SceneUtil::AssignControllerSourcesVisitor assignVisitor(state.mEffectAnimationTime);
        state.mNode->accept(assignVisitor);

        MWRender::overrideFirstRootTexture(texture, mResourceSystem, *projectile);
    }

    void ProjectileManager::update(State& state, float duration)
    {
        state.mEffectAnimationTime->addTime(duration);
    }

    void ProjectileManager::launchMagicBolt(const ESM::RefId& spellId, const Ptr& caster,
        const osg::Vec3f& fallbackDirection, ESM::RefNum item,
        const std::optional<MWMechanics::MovingTarget>& movingTarget)
    {
        osg::Vec3f pos = caster.getRefData().getPosition().asVec3();
        if (caster.getClass().isActor())
        {
            // Note: we ignore the collision box offset, this is required to make some flying creatures work as
            // intended.
            pos.z() += mPhysics->getRenderingHalfExtents(caster).z() * 2 * Constants::TorsoHeight;
        }

        // Actors can't cast target spells underwater
        if (caster.getClass().isActor() && caster.isInCell()
            && MWBase::Environment::get().getWorld()->isUnderwater(caster.getCell(), pos))
            return;

        osg::Quat orient;
        if (caster.getClass().isActor())
            orient = osg::Quat(caster.getRefData().getPosition().rot[0], osg::Vec3f(-1, 0, 0))
                * osg::Quat(caster.getRefData().getPosition().rot[2], osg::Vec3f(0, 0, -1));
        else
            orient.makeRotate(osg::Vec3f(0, 1, 0), osg::Vec3f(fallbackDirection));

        MagicBoltState state;
        state.mSpellId = spellId;
        state.mCasterHandle = caster;
        state.mItem = item;
        MWBase::Environment::get().getWorldModel()->registerPtr(caster);
        state.mCaster = caster.getCellRef().getRefNum();

        VFS::Path::NormalizedView texture;

        state.mEffects = getMagicBoltData(
            state.mIdMagic, state.mSoundIds, state.mSpeed, texture, state.mSourceName, state.mSpellId);

        // Non-projectile should have been removed by getMagicBoltData
        if (state.mEffects.mList.empty())
            return;

        if (!caster.getClass().isActor() && fallbackDirection.length2() <= 0)
        {
            Log(Debug::Warning) << "Unable to launch magic bolt (direction to target is empty)";
            return;
        }

        if (movingTarget.has_value() && caster.getClass().isActor())
        {
            osg::Vec3f aimPosition = movingTarget->mPosition;
            if (shouldLeadTarget(caster.getRefData().getPosition().asVec3(), *movingTarget))
            {
                const float speed = getMagicBoltSpeed(state.mSpeed, caster, Settings::game().mNormaliseRaceSpeed);
                aimPosition = predictHitPosition(pos, *movingTarget, speed);
            }

            const osg::Vec3f direction = aimPosition - pos;
            if (direction.length2() > 0)
                orient.makeRotate(osg::Vec3f(0, 1, 0), direction);
        }

        const MWWorld::ESMStore& esmStore = *MWBase::Environment::get().getESMStore();
        MWWorld::ManualRef ref(esmStore, state.mIdMagic.at(0));
        MWWorld::Ptr ptr = ref.getPtr();

        osg::Vec4 lightDiffuseColor = getMagicBoltLightDiffuseColor(state.mEffects);

        VFS::Path::Normalized model = ptr.getClass().getCorrectedModel(ptr);
        createModel(state, model, pos, orient, true, true, lightDiffuseColor, texture);

        MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();
        for (const auto& soundid : state.mSoundIds)
        {
            MWBase::Sound* sound
                = sndMgr->playSound3D(pos, soundid, 1.0f, 1.0f, MWSound::Type::Sfx, MWSound::PlayMode::Loop);
            if (sound)
                state.mSounds.push_back(sound);
        }

        // in case there are multiple effects, the model is a dummy without geometry. Use the second effect for physics
        // shape
        if (state.mIdMagic.size() > 1)
        {
            model = Misc::ResourceHelpers::correctMeshPath(
                esmStore.get<ESM::Weapon>().find(state.mIdMagic[1])->mModel.getNormalized());
        }
        state.mProjectileId = mPhysics->addProjectile(caster, pos, model, true);
        state.mToDelete = false;
        mMagicBolts.push_back(std::move(state));
    }

    int ProjectileManager::computeStealthInitiation(const MWWorld::Ptr& actor)
    {
        if (actor.isEmpty() || actor != MWMechanics::getPlayer())
            return 0;
        const auto& stats = actor.getClass().getCreatureStats(actor);
        const auto world = MWBase::Environment::get().getWorld();
        const double simNow = world->getTimeManager()->getSimulationTime();
        if ((simNow - stats.mBrutalAttackStealthAt) <= 1.2)
            return stats.mBrutalAttackInitiatedInvisible ? 2 : (stats.mBrutalAttackStealthActive ? 1 : 0);
        const auto mech = MWBase::Environment::get().getMechanicsManager();
        const auto& effects = stats.getMagicEffects();
        if (effects.getOrDefault(ESM::MagicEffect::Invisibility).getMagnitude() > 0.f)
            return 2;
        if (mech->isSneaking(actor)
            || effects.getOrDefault(ESM::MagicEffect::Chameleon).getMagnitude() >= 50.f)
            return 1;
        return 0;
    }

    bool ProjectileManager::launchProjectile(const Ptr& actor, const ConstPtr& projectile, const osg::Vec3f& pos,
        const osg::Quat& orient, const Ptr& bow, float speed, float attackStrength, float attackWindUp,
        const Ptr& immediateTarget, float airLaunchSpeed, bool touchedWater, bool alreadyConverged)
    {
        ProjectileState state;
        state.mCaster = actor.getCellRef().getRefNum();
        state.mBowId = !bow.isEmpty() ? bow.getCellRef().getRefId() : ESM::RefId();
        state.mVelocity = orient * osg::Vec3f(0, 1, 0) * speed;
        state.mLastPosition = pos;
        state.mIdArrow = projectile.getCellRef().getRefId();
        state.mCasterHandle = actor;
        state.mAttackStrength = attackStrength;
        state.mAttackWindUp = attackWindUp;
        state.mAirLaunchSpeed = airLaunchSpeed > 0.f ? airLaunchSpeed : speed;
        const auto* projType = projectile.getType() == ESM::Weapon::sRecordId
            ? MWMechanics::getWeaponType(projectile.get<ESM::Weapon>()->mBase->mData.mType)
            : nullptr;
        state.mThrown = projType != nullptr && projType->mWeaponClass == ESM::WeaponType::Thrown;
        const auto waterHeight = mPhysics->getWaterHeight();
        state.mTouchedWater = touchedWater || (waterHeight && pos.z() < *waterHeight);

        std::optional<FinisherTarget> selected;
        if (actor == MWMechanics::getPlayer() && MWMechanics::physicalProjectiles() && speed > 0.f && !bow.isEmpty()
            && bow.getType() == ESM::Weapon::sRecordId
            && !MWBase::Environment::get().getWindowManager()->isGuiMode()
            && MWMechanics::supportsRangedFinisher(bow.get<ESM::Weapon>()->mBase->mData.mType))
        {
            const auto& stats = actor.getClass().getCreatureStats(actor);
            if (!stats.isDead() && !stats.mPowerStrike.token.empty() && stats.mPowerStrike.weapon.ptrOrEmpty() == bow)
                selected = findFinisherTarget(actor, pos, *mRendering->getCamera(), *mPhysics, state.mThrown);
        }
        if (!immediateTarget.isEmpty() && (!selected || selected->mActor != immediateTarget))
            return false;
        if (selected)
        {
            // Give close shots enough travel for the existing time-scale controller to engage
            // before collision, even when the ordinary bow speed crosses the gap in one frame.
            const float guidedSpeed = std::min(speed, std::max(1.f, selected->mContactDistance) / .22f);
            osg::Vec3f direction = selected->mPoint - pos;
            const float distance = direction.normalize();
            state.mVelocity = direction * guidedSpeed;
            state.mFinisherAttackId = MWMechanics::nextCombatAttackId();
            state.mFinisher
                = ProjectileState::Finisher{ MWWorld::SafePtr(selected->mActor), guidedSpeed, distance / guidedSpeed + 1.f };
        }

        bool converged = alreadyConverged;
        const bool bolt = projType && projectile.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::Bolt;
        const bool arrow = projType && projectile.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::Arrow;
        if (!selected && !alreadyConverged && speed > 0.f && actor == MWMechanics::getPlayer()
            && MWMechanics::brutalDmFirstPerson() && (bolt || arrow || state.mThrown)
            && MWMechanics::physicalProjectiles() && !MWBase::Environment::get().getWindowManager()->isGuiMode()
            && mRendering->getCamera()->getMode() == MWRender::Camera::Mode::FirstPerson)
        {
            // Converge first-person bow, crossbow, and thrown weapon shots onto the exact visible
            // point under the center crosshair for ALL solid surfaces (actors, containers, doors,
            // walls, props, terrain) so launches from the right hand/bow rail do not drift off-center
            // into empty capsule space or graze limbs when aiming at a target's torso.
            const float maxRange = std::max(4096.f, static_cast<float>(Settings::game().mActorsProcessingRange));
            const auto aim = mRendering->castCameraToViewportRay(.5f, .5f, maxRange, true);
            const auto* cam = mRendering->getCamera();
            const osg::Vec3f camPos(cam->getViewPosition());
            const osg::Vec3f camForward = cam->getOrient() * osg::Vec3f(0.f, 1.f, 0.f);
            const bool validTarget = aim.mHit
                && (aim.mHitObject.isEmpty()
                    || (aim.mHitObject != actor && aim.mHitObject != mPhysics->getHeldObject()));
            osg::Vec3f targetPt;
            float visualDist = maxRange;
            const bool visualHitActor = validTarget && !aim.mHitObject.isEmpty() && aim.mHitObject.getClass().isActor();
            if (validTarget)
            {
                targetPt = aim.mHitPointWorld;
                visualDist = std::clamp((targetPt - camPos).length(), 1.f, maxRange);
            }
            else
                targetPt = camPos + camForward * maxRange;
            if (!visualHitActor)
            {
                std::vector<MWWorld::ConstPtr> ignore{ actor };
                if (const auto held = mPhysics->getHeldObject(); !held.isEmpty())
                    ignore.push_back(held);
                const auto actorAim = mPhysics->castRay(camPos, camPos + camForward * visualDist, ignore, {},
                    MWPhysics::Layers::ACTOR, MWPhysics::Layers::PROJECTILE);
                if (actorAim.mHit && !actorAim.mHitObject.isEmpty() && actorAim.mHitObject != actor
                    && actorAim.mHitObject.getClass().isActor() && !actorAim.mHitObject.getClass().isNpc()
                    && !actorAim.mHitObject.getClass().getCreatureStats(actorAim.mHitObject).isDead())
                    targetPt = actorAim.mHitPos;
            }
            auto direction = targetPt - pos;
            const float dist = direction.normalize();
            if (dist >= 20.f && (direction * state.mVelocity) > .80f * speed)
            {
                state.mVelocity = direction * speed;
                converged = true;
            }
        }

        MWWorld::ManualRef ref(*MWBase::Environment::get().getESMStore(), projectile.getCellRef().getRefId());
        MWWorld::Ptr ptr = ref.getPtr();

        const VFS::Path::Normalized model = ptr.getClass().getCorrectedModel(ptr);
        state.mModelFacesBackward = MWRender::projectileModelFacesBackward(model);
        const osg::Quat attitude = selected || converged || state.mModelFacesBackward
            ? lookAt(state.mVelocity, state.mModelFacesBackward) : orient;
        createModel(state, model, pos, attitude, false, false, osg::Vec4(0, 0, 0, 0));
        if (state.mThrown && Log::sMinDebugLevel >= Debug::Debug && state.mVelocity.length2() > 0.f)
        {
            const osg::Vec3f axis = state.mNode->getAttitude() * osg::Vec3f(0, 1, 0);
            Log(Debug::Debug) << "Thrown projectile " << model.value()
                              << " localYDotFlight=" << (axis * state.mVelocity) / state.mVelocity.length();
        }
        if (!ptr.getClass().getEnchantment(ptr).empty())
            SceneUtil::addEnchantedGlow(state.mNode, mResourceSystem, ptr.getClass().getEnchantmentColor(ptr));

        // Track arrows/bolts in physics at the arrowhead tip (while keeping the visual node
        // centered at pos = tip - forward * tipOffset) so the visible tip triggers impact right
        // at the surface instead of burying 18-20u deep and snapping back on placeMissile().
        osg::Vec3f physicsPos = pos;
        if ((arrow || bolt) && MWMechanics::physicalProjectiles())
        {
            const float rawTip = missileTip(model, state.mModelFacesBackward);
            const float tipLen = state.mModelFacesBackward ? std::max(0.f, -rawTip) : std::max(0.f, rawTip);
            osg::Vec3f dir = state.mVelocity;
            if (tipLen > 1.f && dir.normalize() > 1e-4f)
            {
                const int mask = (0xff & ~MWPhysics::Layers::WATER) | MWPhysics::Layers::DYNAMIC_WORLD;
                const auto tipCheck = mPhysics->castRay(
                    pos, pos + dir * tipLen, { actor }, {}, mask, MWPhysics::Layers::PROJECTILE);
                if (!tipCheck.mHit)
                {
                    state.mModelTipOffset = tipLen;
                    physicsPos = pos + dir * tipLen;
                }
            }
        }
        state.mLastPosition = physicsPos;
        state.mProjectileId = mPhysics->addProjectile(actor, physicsPos, model, false);
        state.mToDelete = false;
        state.mStealthInitiation = computeStealthInitiation(actor);
        if (selected)
        {
            auto& stats = actor.getClass().getCreatureStats(actor);
            stats.mLastConsumedPowerStrikeToken = std::move(stats.mPowerStrike.token);
            stats.mPowerStrike = {};
            MWBase::Environment::get().getLuaManager()->projectileFinisher(
                actor, selected->mActor, state.mFinisherAttackId, "launched", stats.mLastConsumedPowerStrikeToken);
        }
        mProjectiles.push_back(std::move(state));
        return true;
    }

    namespace
    {
        // The rotation that points a missile model's +Y along a direction, as an ESM ZYX Euler rotation.
        // Using a 2-angle (pitch, 0, yaw) tuple breaks whenever yaw is near +-90 deg because ESM
        // rotations apply Z -> Y -> X, so world-X pitch collapses to zero along East/West headings.
        void missileRotation(const osg::Vec3f& direction, float (&rotation)[3])
        {
            osg::Vec3f d = direction;
            if (d.normalize() < 1e-4f)
                d.set(0.f, 1.f, 0.f);
            const osg::Quat q = lookAt(d, false);
            const osg::Vec3f angles = Misc::toEulerAnglesZYX(q);
            rotation[0] = angles.x();
            rotation[1] = angles.y();
            rotation[2] = angles.z();
        }

        void playMissileSound(const osg::Vec3f& position, std::string_view sound)
        {
            if (!sound.empty())
                MWBase::Environment::get().getSoundManager()->playSound3D(
                    position, ESM::RefId::stringRefId(sound), 1.f, 1.f);
        }
    }

    std::pair<float, float> ProjectileManager::missileYBounds(VFS::Path::NormalizedView model) const
    {
        if (const auto found = mMissileYBoundsCache.find(model.value()); found != mMissileYBoundsCache.end())
            return found->second;
        osg::ref_ptr<osg::Node> node = mResourceSystem->getSceneManager()->getInstance(model);
        if (!node)
            return { 0.f, 0.f };
        osg::ComputeBoundsVisitor bounds;
        node->accept(bounds);
        const auto& box = bounds.getBoundingBox();
        const std::pair<float, float> result = box.valid() ? std::pair(box.yMin(), box.yMax()) : std::pair(0.f, 0.f);
        mMissileYBoundsCache.emplace(std::string(model.value()), result);
        return result;
    }

    float ProjectileManager::missileTip(VFS::Path::NormalizedView model, bool backward) const
    {
        const auto [yMin, yMax] = missileYBounds(model);
        return backward ? yMin : yMax;
    }

    MWWorld::Ptr ProjectileManager::placeMissile(
        const ESM::RefId& id, const osg::Vec3f& tip, const osg::Vec3f& direction, float depth)
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::Ptr player = world->getPlayerPtr();
        if (player.isEmpty() || !player.isInCell())
            return {};
        MWWorld::CellStore* cell = player.getCell();
        if (cell->isExterior())
            cell = &MWBase::Environment::get().getWorldModel()->getExterior(
                ESM::positionToExteriorCellLocation(tip.x(), tip.y(), cell->getCell()->getWorldSpace()));
        osg::Vec3f d = direction;
        d.normalize();
        MWWorld::ManualRef ref(*MWBase::Environment::get().getESMStore(), id, 1);
        const auto model = ref.getPtr().getClass().getCorrectedModel(ref.getPtr());
        const bool backward = MWRender::projectileModelFacesBackward(model);
        const float modelTip = missileTip(model, backward);
        ESM::Position pos;
        missileRotation(backward ? -d : d, pos.rot);
        const osg::Vec3f forward = Misc::Convert::makeOsgQuat(pos.rot) * osg::Vec3f(0, 1, 0);
        const osg::Vec3f origin = tip + d * depth - forward * modelTip;
        pos.pos[0] = origin.x();
        pos.pos[1] = origin.y();
        pos.pos[2] = origin.z();
        return world->placeObject(ref.getPtr(), cell, pos);
    }

    MWWorld::Ptr ProjectileManager::deflectMissile(const MWWorld::Ptr& projectile, const osg::Vec3f& hitPosition,
        const osg::Vec3f& normal, const osg::Vec3f& velocity, float bounce, bool breakable, std::string_view sound)
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        if (breakable && Misc::Rng::rollProbability(world->getPrng()) < 0.35f)
        {
            playMissileSound(hitPosition, "Brutal Arrow Break");
            return {};
        }
        playMissileSound(hitPosition, sound);
        osg::Vec3f flight = velocity;
        if (flight.normalize() < 1e-4f)
            flight = osg::Vec3f(0.f, 1.f, 0.f);
        osg::Vec3f n = normal;
        if (n.normalize() < 1e-4f)
            n = -flight;
        else if (n * flight > 0.f)
            n = -n;
        // Reflected off the surface, losing most of its speed, with some scatter.
        osg::Vec3f reflected = velocity - n * (2.f * (velocity * n));
        reflected *= bounce;
        auto& prng = world->getPrng();
        const float scatter = reflected.length() * 0.35f;
        reflected += osg::Vec3f(Misc::Rng::deviate(0.f, scatter, prng), Misc::Rng::deviate(0.f, scatter, prng),
            Misc::Rng::deviate(0.f, scatter * 0.5f, prng));
        // Random scatter must never drive the deflected missile back into the hit surface
        // (especially on steep single-sided slopes where a grazing reflection has a small normal component).
        const float outward = reflected * n;
        if (outward < 15.f)
            reflected += n * (15.f - outward);
        constexpr float maximumSpeed = 650.f;
        if (reflected.length() > maximumSpeed)
            reflected *= maximumSpeed / reflected.length();
        osg::Vec3f spawnTip = hitPosition - flight * 6.f + n * 6.f;
        {
            MWWorld::ManualRef ref(*MWBase::Environment::get().getESMStore(), projectile.getCellRef().getRefId(), 1);
            const auto model = ref.getPtr().getClass().getCorrectedModel(ref.getPtr());
            const bool backward = MWRender::projectileModelFacesBackward(model);
            const auto [yMin, yMax] = missileYBounds(model);
            const float modelTip = backward ? yMin : yMax;
            float rot[3];
            missileRotation(backward ? -flight : flight, rot);
            const osg::Vec3f forward = Misc::Convert::makeOsgQuat(rot) * osg::Vec3f(0, 1, 0);
            const osg::Vec3f origin = spawnTip - forward * modelTip;
            const float end1 = ((origin + forward * yMin) - hitPosition) * n;
            const float end2 = ((origin + forward * yMax) - hitPosition) * n;
            const float minClear = std::min(end1, end2);
            if (minClear < 4.f)
                spawnTip += n * (4.f - minClear);
        }
        const MWWorld::Ptr placed = placeMissile(projectile.getCellRef().getRefId(), spawnTip, flight, 0.f);
        if (placed.isEmpty())
            return {};
        const float mass = std::clamp(placed.getClass().getWeight(placed), 0.1f, 5.f);
        try
        {
            world->applyObjectImpulse(placed, reflected * mass, mass);
        }
        catch (const std::exception& e)
        {
            Log(Debug::Verbose) << "Missile could not glance off: " << e.what();
            const osg::Vec3f from = hitPosition + n * 4.f;
            const auto ground = mPhysics->castRay(from, from - osg::Vec3f(0.f, 0.f, 4096.f), {}, {},
                MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP, MWPhysics::Layers::PROJECTILE);
            world->deleteObject(placed);
            if (!ground.mHit)
                return {};
            osg::Vec3f level(flight.x(), flight.y(), 0.f);
            if (level.normalize() < 1e-3f)
                level.set(0.f, 1.f, 0.f);
            return placeMissile(projectile.getCellRef().getRefId(), ground.mHitPos + osg::Vec3f(0.f, 0.f, 1.f), level, 0.f);
        }
        return placed;
    }

    MWWorld::Ptr ProjectileManager::dropSpentProjectile(ProjectileState& state, const osg::Vec3f& position)
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::Ptr player = world->getPlayerPtr();
        if (player.isEmpty() || !player.isInCell())
            return {};
        MWWorld::CellStore* cell = player.getCell();
        if (cell->isExterior())
            cell = &MWBase::Environment::get().getWorldModel()->getExterior(
                ESM::positionToExteriorCellLocation(position.x(), position.y(), cell->getCell()->getWorldSpace()));

        osg::Vec3f dir = state.mVelocity;
        if (dir.normalize() < 1e-4f)
            dir = state.mNode ? (state.mNode->getAttitude() * osg::Vec3f(0.f, 1.f, 0.f)) : osg::Vec3f(0.f, 1.f, 0.f);
        if (dir.normalize() < 1e-4f)
            dir.set(0.f, 1.f, 0.f);

        MWWorld::ManualRef ref(*MWBase::Environment::get().getESMStore(), state.mIdArrow, 1);
        if (!ref.getPtr().getClass().getEnchantment(ref.getPtr()).empty())
        {
            MWBase::Environment::get().getLuaManager()->missileLanded(
                state.getCaster(), {}, {}, state.mIdArrow, "spent", "water", position);
            return {};
        }
        const auto model = ref.getPtr().getClass().getCorrectedModel(ref.getPtr());
        const bool backward = MWRender::projectileModelFacesBackward(model);
        ESM::Position esmPos;
        missileRotation(backward ? -dir : dir, esmPos.rot);
        esmPos.pos[0] = position.x();
        esmPos.pos[1] = position.y();
        esmPos.pos[2] = position.z();

        MWWorld::Ptr placed = world->placeObject(ref.getPtr(), cell, esmPos);
        if (!placed.isEmpty())
        {
            const float mass = std::clamp(placed.getClass().getWeight(placed), 0.1f, 5.f);
            try
            {
                world->applyObjectImpulse(placed, state.mVelocity * mass, mass);
            }
            catch (const std::exception& e)
            {
                Log(Debug::Verbose) << "Spent underwater missile could not drop dynamically: " << e.what();
                const auto ground = mPhysics->castRay(position, position - osg::Vec3f(0.f, 0.f, 4096.f), {}, {},
                    MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP,
                    MWPhysics::Layers::PROJECTILE);
                world->deleteObject(placed);
                placed = {};
                if (ground.mHit)
                {
                    osg::Vec3f level(dir.x(), dir.y(), 0.f);
                    if (level.normalize() < 1e-3f)
                        level.set(0.f, 1.f, 0.f);
                    placed = placeMissile(state.mIdArrow, ground.mHitPos + osg::Vec3f(0.f, 0.f, 1.f), level, 0.f);
                }
            }
        }
        MWBase::Environment::get().getLuaManager()->missileLanded(
            state.getCaster(), {}, placed, state.mIdArrow, "water", "water", position);
        return placed;
    }

    std::optional<MWPhysics::ProjectileShield> ProjectileManager::collectActorProjectileShield(const Ptr& actor) const
    {
        if (actor.isEmpty() || !MWMechanics::canInterceptProjectileWithShield(actor))
            return std::nullopt;
        const auto* body = mPhysics->getActor(actor);
        const auto* animation = dynamic_cast<const MWRender::WeaponActorAnimation*>(
            MWBase::Environment::get().getWorld()->getAnimation(actor));
        if (!body || !animation)
            return std::nullopt;
        auto triangles = animation->getProjectileShieldTriangles();
        if (triangles.empty())
            return std::nullopt;
        osg::BoundingBox bounds;
        for (const auto& triangle : triangles)
            for (const auto& point : triangle)
                bounds.expandBy(point);
        const float yaw = actor.getRefData().getPosition().rot[2];
        return MWPhysics::ProjectileShield{ actor.getCellRef().getRefNum(), body->getCollisionObject(),
            osg::Vec3f(std::sin(yaw), std::cos(yaw), 0.f), bounds, std::move(triangles) };
    }

    std::vector<MWPhysics::ProjectileShield> ProjectileManager::collectProjectileShields(
        const osg::Vec3f& nearby, float radius) const
    {
        const auto& environment = MWBase::Environment::get();
        std::vector<Ptr> actors;
        environment.getMechanicsManager()->getActorsInRange(nearby, radius, actors);
        const Ptr player = MWMechanics::getPlayer();
        if (!player.isEmpty() && player.isInCell()
            && (player.getRefData().getPosition().asVec3() - nearby).length2() <= radius * radius
            && std::ranges::find(actors, player) == actors.end())
            actors.push_back(player);

        std::vector<MWPhysics::ProjectileShield> shields;
        for (const Ptr& actor : actors)
        {
            if (auto shield = collectActorProjectileShield(actor))
                shields.push_back(std::move(*shield));
        }
        return shields;
    }

    bool ProjectileManager::checkLaunchShield(const Ptr& caster, const osg::Vec3f& from, const osg::Vec3f& to,
        const std::vector<Ptr>& targets, MWPhysics::RayCastingResult& impact) const
    {
        if (!MWMechanics::physicalProjectiles())
            return false;
        const osg::Vec3f direction = to - from;
        const float length2 = direction.length2();
        if (length2 < 1e-4f)
            return false;
        float limit = impact.mHit ? std::clamp(((impact.mHitPos - from) * direction) / length2, 0.f, 1.f) : 1.f;
        bool intercepted = false;
        const auto worldModel = MWBase::Environment::get().getWorldModel();
        for (const auto& shield : collectProjectileShields((from + to) * .5f, std::sqrt(length2) * .5f + 256.f))
        {
            const Ptr defender = worldModel->getPtr(shield.mActor);
            if (defender.isEmpty() || defender == caster
                || (!targets.empty() && std::ranges::find(targets, defender) == targets.end()))
                continue;
            if (const auto contact = shield.intersect(from, to, limit))
            {
                limit = contact->mFraction;
                impact.mHit = true;
                impact.mHitObject = defender;
                impact.mHitPos = contact->mPoint;
                impact.mHitNormal = contact->mNormal;
                intercepted = true;
            }
        }
        return intercepted;
    }

    void ProjectileManager::landProjectile(const MWWorld::Ptr& caster, const MWWorld::Ptr& target,
        const MWWorld::Ptr& bow, const MWWorld::Ptr& projectile, osg::Vec3f hitPosition,
        osg::Vec3f hitNormal, const osg::Vec3f& velocity, float attackStrength, float attackWindUp, MWPhysics::ProjectileHitType hitType,
        std::uint64_t finisherId, bool finisherHit, float kineticEnergyScale, bool finisherResisted,
        bool counterAlreadyChecked, int stealthInitiation)
    {
        using MWPhysics::ProjectileHitType;
        const bool hitWater = hitType == ProjectileHitType::Water;
        bool shieldHit = hitType == ProjectileHitType::Shield;
        const bool clinchProtected = MWMechanics::isPairedHitProtected(target);
        std::pair<osg::Vec3f, osg::Vec3f> path;
        const std::pair<osg::Vec3f, osg::Vec3f>* flightPath = nullptr;
        auto world = MWBase::Environment::get().getWorld();
        const bool physical = MWMechanics::physicalProjectiles();
        const auto* type = projectile.getType() == ESM::Weapon::sRecordId
            ? MWMechanics::getWeaponType(projectile.get<ESM::Weapon>()->mBase->mData.mType)
            : nullptr;
        const bool actorHit = !target.isEmpty() && target.getClass().isActor();
        osg::Vec3f flight = velocity;
        MWRender::Animation* animation = nullptr;
        std::optional<MWRender::ProjectileContact> contact;
        if (physical && flight.normalize() > 0.01f)
        {
            // Far enough back to cover a shield held well out in front, on through the body.
            path = { hitPosition - flight * 140.f, hitPosition + flight * 80.f };
            flightPath = &path;
            if (actorHit)
            {
                animation = world->getAnimation(target);
                if (!hitWater && !shieldHit && !clinchProtected && animation != nullptr && target != MWMechanics::getPlayer())
                    contact = animation->findProjectileContact(hitPosition, flight);
                if (!hitWater && !shieldHit && MWMechanics::canInterceptProjectileWithShield(target))
                {
                    // The broad physics body may start in front of its own shield. Compare the actual
                    // material and visible skin along the same ray, without looking through other cover.
                    const float limit = contact
                        ? std::clamp(((contact->mPosition - path.first) * flight) / (path.second - path.first).length(),
                            0.f, 1.f)
                        : 1.f;
                    if (const auto shield = collectActorProjectileShield(target))
                    {
                        if (const auto hit = shield->intersect(path.first, path.second, limit))
                        {
                            const bool occluded = (hit->mPoint - hitPosition) * flight > .1f
                                && mPhysics->castRay(hitPosition, hit->mPoint, { target, caster }, {},
                                    MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR
                                        | MWPhysics::Layers::HEIGHTMAP, MWPhysics::Layers::PROJECTILE).mHit;
                            if (!occluded)
                            {
                                hitPosition = hit->mPoint;
                                hitNormal = hit->mNormal;
                                shieldHit = true;
                                contact.reset();
                            }
                        }
                    }
                }
            }
        }
        const bool deadActorHit = actorHit && target.getClass().getCreatureStats(target).isDead();
        MWMechanics::ProjectileOutcome outcome = MWMechanics::ProjectileOutcome::Body;
        const MWWorld::SafePtr safeTarget(target);
        const MWWorld::SafePtr safeCaster(caster);
        MWWorld::Ptr liveTarget = target;
        MWWorld::Ptr liveCaster = caster;
        if (!deadActorHit)
        {
            if (finisherHit && !target.isEmpty() && target.getClass().isNpc()
                && (shieldHit
                    || (type && type->mWeaponClass == ESM::WeaponType::Thrown
                        && (!contact || contact->mPart != ESM::PRT_Head))))
                finisherHit = false;
            // A guided shot keeps its launch receipt even if it reaches a different body part.
            const std::uint64_t attackId = finisherId != 0 ? finisherId
                : actorHit && caster != target && caster == MWMechanics::getPlayer() ? MWMechanics::nextCombatAttackId() : 0;
            outcome = MWMechanics::projectileHit(caster, target, bow, projectile, hitPosition, attackStrength, attackWindUp,
                flightPath, attackId, finisherHit, contact ? &*contact : nullptr, shieldHit, kineticEnergyScale,
                finisherResisted, counterAlreadyChecked, stealthInitiation);
            liveTarget = safeTarget.ptrOrEmpty();
            liveCaster = safeCaster.ptrOrEmpty();
        }
        const bool validTarget = !liveTarget.isEmpty() && liveTarget.isInCell()
            && !liveTarget.mRef->isDeleted() && liveTarget.getRefData().isEnabled();
        if (!validTarget)
        {
            liveTarget = MWWorld::Ptr();
            animation = nullptr;
        }
        else if (actorHit)
            animation = world->getAnimation(liveTarget);
        const auto applyDynamicPropHit = [&](const MWWorld::Ptr& struck, const osg::Vec3f& contactPos,
                                             const osg::Vec3f& flightDir) -> bool {
            if (!Settings::game().mBrutalDynamicProps || struck.isEmpty() || !struck.getClass().isItem(struck)
                || !mPhysics->canHoldObject(struck))
                return false;
            const float itemWeight = std::max(0.f, struck.getClass().getWeight(struck));
            const float existingMass = mPhysics->getDynamicMass(struck);
            const float itemMass = existingMass > 0.f ? existingMass : std::clamp(itemWeight * 0.5f, 0.25f, 50.f);
            const float projSpeed = velocity.length();
            const float speedFactor = std::clamp(projSpeed / 1400.f, 0.45f, 1.5f);
            const float missileWeight = std::clamp(projectile.getClass().getWeight(projectile), 0.1f, 5.f);
            const float missileFactor = std::clamp(0.85f + std::sqrt(missileWeight) * 0.35f, 0.9f, 1.6f);
            const float strengthFactor = 0.65f + 0.45f * std::clamp(attackStrength, 0.f, 1.f);
            const float pushSpeed = std::clamp(
                320.f * speedFactor * missileFactor * strengthFactor / std::sqrt(1.f + itemWeight / 6.f),
                110.f, 560.f);
            osg::Vec3f pushDir = flightDir;
            if (pushDir.normalize() < 1e-3f)
                return false;
            const float lift = std::clamp(pushSpeed * 0.25f, 40.f, 140.f);
            const osg::Vec3f impulse = (pushDir * pushSpeed + osg::Vec3f(0.f, 0.f, lift)) * itemMass;
            try
            {
                const MWWorld::Ptr impulseAttacker
                    = (!liveCaster.isEmpty() && liveCaster.getClass().isActor()) ? liveCaster : MWWorld::Ptr();
                world->applyObjectImpulse(struck, impulse, itemMass, contactPos, impulseAttacker);
                return true;
            }
            catch (const std::exception&)
            {
                return false;
            }
        };

        if (!physical)
        {
            if (!actorHit && !hitWater && velocity.length2() >= 1e-4f)
            {
                osg::Vec3f dir = velocity;
                if (dir.normalize() > 1e-3f)
                {
                    const bool targetIsItem
                        = validTarget && liveTarget.getClass().isItem(liveTarget) && mPhysics->canHoldObject(liveTarget);
                    MWWorld::Ptr struck = targetIsItem ? liveTarget : MWWorld::Ptr();
                    osg::Vec3f contactPos = hitPosition;
                    if (struck.isEmpty())
                    {
                        const MWRender::RenderingManager::SurfaceResult surface
                            = mRendering->castRayForSurface(hitPosition - dir * 24.f, hitPosition + dir * 64.f);
                        if (!surface.mObject.isEmpty() && surface.mObject.getClass().isItem(surface.mObject))
                        {
                            struck = surface.mObject;
                            if (surface.mHit)
                                contactPos = surface.mPosition;
                        }
                    }
                    applyDynamicPropHit(struck, contactPos, dir);
                }
            }
            return;
        }

        const ESM::RefId& id = projectile.getCellRef().getRefId();
        const auto report = [&](std::string_view result, std::string_view material, const MWWorld::Ptr& item,
                                const osg::Vec3f& where) {
            MWBase::Environment::get().getLuaManager()->missileLanded(
                liveCaster, liveTarget, item, id, result, material, where);
        };
        if (hitWater || velocity.length2() < 1e-4f)
        {
            report("water", "", {}, hitPosition);
            return;
        }

        const VFS::Path::Normalized model = projectile.getClass().getCorrectedModel(projectile);
        // An enchanted missile spends its enchantment and itself on whatever it strikes.
        const bool enchanted = !projectile.getClass().getEnchantment(projectile).empty();
        // Thrown weapons (stars, darts, knives) do not snap.
        const bool lowEnergy = kineticEnergyScale < 0.10f;
        const bool breakable = type && type->mWeaponClass == ESM::WeaponType::Ammo && !lowEnergy;
        const auto brokeOnCrowdedSurface = [&](MWRender::ProjectileAttachment attachment,
                                               const osg::Vec3f& where, std::string_view material) {
            if (attachment != MWRender::ProjectileAttachment::Crowded || !breakable)
                return false;
            playMissileSound(where, "Brutal Arrow Break");
            report("broken", material, {}, where);
            return true;
        };
        const auto glance = [&](const osg::Vec3f& where, const osg::Vec3f& normal, float bounce, bool canBreak,
                                std::string_view sound, std::string_view material) {
            if (enchanted)
            {
                report("spent", material, {}, where);
                return;
            }
            const MWWorld::Ptr loose = deflectMissile(projectile, where, normal, velocity, bounce, canBreak, sound);
            report(loose.isEmpty() ? "broken" : "glanced", material, loose, where);
        };

        const auto glanceShield = [&](const osg::Vec3f& where, const osg::Vec3f& normal) {
            bool metalShield = false;
            if (validTarget && liveTarget.getClass().hasInventoryStore(liveTarget))
            {
                const auto& inv = liveTarget.getClass().getInventoryStore(liveTarget);
                const auto shieldSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                if (shieldSlot != inv.end() && shieldSlot->getType() == ESM::Armor::sRecordId)
                {
                    const std::string shieldModel(shieldSlot->getClass().getCorrectedModel(*shieldSlot).value());
                    const auto skill = shieldSlot->getClass().getEquipmentSkill(*shieldSlot);
                    const auto fallback = skill == ESM::Skill::HeavyArmor
                        ? MWWorld::SurfaceMaterial::Metal : MWWorld::SurfaceMaterial::Wood;
                    metalShield = !MWWorld::takesMissiles(MWWorld::classifySurface({}, shieldModel, fallback));
                }
            }
            glance(where, normal, metalShield ? 0.2f : 0.15f, false,
                metalShield ? "Brutal Arrow Metal" : "Brutal Arrow Wood",
                metalShield ? "metal" : "wood");
        };
        const auto dropLoose = [&](const osg::Vec3f& where, bool missed) {
            const auto outcomeName = missed ? "missed" : "dropped";
            const auto material = missed ? "" : "flesh";
            if (enchanted)
            {
                report("spent", material, {}, where);
                return;
            }
            float dropDepth = 0.f;
            if (missed)
            {
                std::vector<MWWorld::ConstPtr> ignore;
                if (validTarget)
                    ignore.push_back(liveTarget);
                const auto wall = mPhysics->castRay(where, where + flight * 5.f, ignore, {},
                    MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR | MWPhysics::Layers::HEIGHTMAP,
                    MWPhysics::Layers::PROJECTILE);
                dropDepth = wall.mHit ? std::max(0.f, (wall.mHitPos - where) * flight - 0.5f) : 5.f;
            }
            const MWWorld::Ptr placed = placeMissile(id, where, flight, dropDepth);
            if (!placed.isEmpty())
            {
                const float mass = std::clamp(placed.getClass().getWeight(placed), 0.1f, 5.f);
                // Let a visual miss continue through the broad capsule. An actual
                // flesh hit that cannot embed loses momentum and falls forward.
                const osg::Vec3f drift = missed ? flight * std::clamp(velocity.length() * .35f, 120.f, 450.f)
                    : flight * 24.f - osg::Z_AXIS * 42.f;
                try
                {
                    world->applyObjectImpulse(placed, drift * mass, mass);
                    if (validTarget && actorHit)
                        mPhysics->excludeMissileFromActor(placed, liveTarget);
                }
                catch (const std::exception& e)
                {
                    Log(Debug::Verbose) << "Loose missile could not drop dynamically: " << e.what();
                    const auto ground = mPhysics->castRay(where, where - osg::Vec3f(0.f, 0.f, 4096.f), {}, {},
                        MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP, MWPhysics::Layers::PROJECTILE);
                    world->deleteObject(placed);
                    MWWorld::Ptr grounded;
                    if (ground.mHit)
                    {
                        osg::Vec3f level(flight.x(), flight.y(), 0.f);
                        if (level.normalize() < 1e-3f)
                            level.set(0.f, 1.f, 0.f);
                        grounded = placeMissile(id, ground.mHitPos + osg::Vec3f(0.f, 0.f, 1.f), level, 0.f);
                    }
                    report(outcomeName, material, grounded, where);
                    return;
                }
            }
            report(outcomeName, material, placed, where);
        };

        if (hitType == ProjectileHitType::Projectile)
        {
            glance(hitPosition, hitNormal, .12f, false, {}, "projectile");
            return;
        }
        if (clinchProtected || (shieldHit && !actorHit))
        {
            if (shieldHit)
                glanceShield(hitPosition, hitNormal);
            else
                dropLoose(hitPosition, true);
            return;
        }

        if (actorHit)
        {
            switch (outcome)
            {
                case MWMechanics::ProjectileOutcome::Missed:
                    if (shieldHit)
                        glanceShield(hitPosition, hitNormal);
                    else
                        dropLoose(hitPosition, true);
                    return;
                case MWMechanics::ProjectileOutcome::Body:
                case MWMechanics::ProjectileOutcome::NoActor:
                {
                    if (shieldHit)
                    {
                        glanceShield(hitPosition, hitNormal);
                        return;
                    }
                    // The player's own body is never shown with missiles in it (it would fill the view).
                    if (validTarget && liveTarget == MWMechanics::getPlayer())
                    {
                        playMissileSound(hitPosition, "Brutal Arrow Flesh");
                        report("body", "flesh", {}, hitPosition);
                        return;
                    }
                    const ESM::RefId item = enchanted ? ESM::RefId() : id;
                    if (validTarget && animation != nullptr && contact && !lowEnergy)
                    {
                        const auto attachment = animation->attachStuckProjectile(
                            model, *contact, flight, item, nullptr, -1.f, finisherHit ? finisherId : 0);
                        if (attachment == MWRender::ProjectileAttachment::Attached)
                        {
                            if (!item.empty())
                                liveTarget.getClass().getContainerStore(liveTarget).add(item, 1);
                            playMissileSound(contact->mPosition, "Brutal Arrow Flesh");
                            if (deadActorHit)
                            {
                                mPhysics->applyProjectileRagdollHit(liveTarget, contact->mPosition, velocity, projectile);
                                const bool redBlood = liveTarget.getClass().isNpc()
                                    ? liveTarget.get<ESM::NPC>()->mBase->mBloodType == 0
                                    : (liveTarget.getType() == ESM::REC_CREA
                                        && liveTarget.get<ESM::Creature>()->mBase->mBloodType == 0);
                                if (Settings::game().mBrutalEnabled && Settings::game().mNpcBloodDecals && redBlood)
                                {
                                    if (auto* actorAnim = dynamic_cast<MWRender::ActorAnimation*>(animation))
                                        actorAnim->addBloodDecal(contact->mPosition, contact->mNormal, "projectile",
                                            false, contact->mPart);
                                }
                            }
                            report("body", "flesh", {}, contact->mPosition);
                            return;
                        }
                        if (brokeOnCrowdedSurface(attachment, contact->mPosition, "flesh"))
                            return;
                    }
                    // Fall from the visible hit, not the capsule in front of it.
                    const osg::Vec3f& point = contact ? contact->mPosition : hitPosition;
                    if (!lowEnergy)
                        playMissileSound(point, "Brutal Arrow Flesh");
                    dropLoose(point, false);
                    return;
                }
                case MWMechanics::ProjectileOutcome::Shield:
                {
                    auto* npc = validTarget ? dynamic_cast<MWRender::WeaponActorAnimation*>(animation) : nullptr;
                    if (npc != nullptr && !lowEnergy)
                    {
                        const auto attachment = npc->attachStuckProjectileToShield(
                            model, hitPosition, flight, enchanted ? ESM::RefId() : id);
                        if (attachment == MWRender::ProjectileAttachment::Attached)
                        {
                            playMissileSound(hitPosition, "Brutal Arrow Wood");
                            report("shield", "wood", {}, hitPosition);
                            return;
                        }
                        if (brokeOnCrowdedSurface(attachment, hitPosition, "wood"))
                            return;
                    }
                    glance(hitPosition, -flight, 0.15f, breakable, {}, "wood");
                    return;
                }
                case MWMechanics::ProjectileOutcome::MetalShield:
                case MWMechanics::ProjectileOutcome::Parried:
                    glance(hitPosition, -flight, 0.25f, breakable, {}, "metal");
                    return;
            }
            return;
        }

        // The physical hit is on the collision shape, which can stand off from what is seen. Look along the
        // flight for the visible surface, a little either side of it. Never let a background wall/table surface
        // overwrite a direct physics hit on a loose item.
        const MWRender::RenderingManager::SurfaceResult surface
            = mRendering->castRayForSurface(hitPosition - flight * 24.f, hitPosition + flight * 64.f);
        const bool targetIsItem
            = validTarget && liveTarget.getClass().isItem(liveTarget) && mPhysics->canHoldObject(liveTarget);
        const bool surfaceIsItem = !surface.mObject.isEmpty() && surface.mObject.getClass().isItem(surface.mObject)
            && mPhysics->canHoldObject(surface.mObject);
        const MWWorld::Ptr struck = targetIsItem ? liveTarget
            : (surfaceIsItem ? surface.mObject : (!surface.mObject.isEmpty() ? surface.mObject : liveTarget));
        if (targetIsItem || surfaceIsItem)
        {
            const osg::Vec3f contactPos
                = (surface.mHit && surface.mObject == struck) ? surface.mPosition : hitPosition;
            applyDynamicPropHit(struck, contactPos, flight);
            const std::string itemModel = std::string(struck.getClass().getCorrectedModel(struck).value());
            const MWWorld::SurfaceMaterial itemMat = MWWorld::classifySurface(
                surface.mObject == struck ? surface.mTexture : std::string(), itemModel,
                MWWorld::SurfaceMaterial::Wood);
            const std::string_view itemSound = itemMat == MWWorld::SurfaceMaterial::Metal ? "Brutal Arrow Metal"
                : itemMat == MWWorld::SurfaceMaterial::Stone ? "Brutal Arrow Stone" : "Brutal Arrow Wood";
            glance(contactPos, -flight, 0.08f, false, itemSound, "item");
            return;
        }

        const bool terrain = surface.mTerrain || hitType == ProjectileHitType::Terrain;
        const bool door = !struck.isEmpty() && struck.getClass().isDoor();
        const std::string structure
            = !struck.isEmpty() ? std::string(struck.getClass().getCorrectedModel(struck).value()) : std::string();
        MWWorld::SurfaceMaterial material = MWWorld::classifySurface(surface.mTexture, structure,
            door ? MWWorld::SurfaceMaterial::Wood
                 : (terrain ? MWWorld::SurfaceMaterial::Earth : MWWorld::SurfaceMaterial::Stone));
        const osg::Vec3f point = surface.mHit ? surface.mPosition : hitPosition;
        const osg::Vec3f normal = surface.mHit ? surface.mNormal : hitNormal;
        // Prevent arrows/bolts from sticking into stone/metal walls covered by a thin static cloth
        // tapestry/carpet/banner.
        bool thinOverlayOnHardSurface = false;
        bool freeHangingCloth = false;
        if (material == MWWorld::SurfaceMaterial::Cloth)
        {
            const bool holdableSoft = !struck.isEmpty()
                && (mPhysics->isDynamicObject(struck) || mPhysics->canHoldObject(struck));
            if (!holdableSoft)
            {
                const MWWorld::SurfaceMaterial modelMat
                    = MWWorld::classifySurface({}, structure, MWWorld::SurfaceMaterial::Unknown);
                if (modelMat != MWWorld::SurfaceMaterial::Unknown && !MWWorld::takesMissiles(modelMat))
                {
                    thinOverlayOnHardSurface = true;
                    material = modelMat;
                }
                else
                {
                    const int backMask
                        = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR | MWPhysics::Layers::HEIGHTMAP;
                    bool struckIsClothOverlay = !struck.isEmpty()
                        && (modelMat == MWWorld::SurfaceMaterial::Cloth || (!liveTarget.isEmpty() && liveTarget != struck));
                    std::vector<MWWorld::ConstPtr> backIgnore;
                    if (struckIsClothOverlay)
                        backIgnore.push_back(struck);
                    auto backing = mPhysics->castRay(point - flight * 2.f, point + flight * 28.f,
                        backIgnore, {}, backMask);
                    if (!struckIsClothOverlay && !struck.isEmpty() && backing.mHit && backing.mHitObject == struck)
                    {
                        // A static cloth hanging with a neutral mesh name (modelMat == Unknown)
                        // can hit itself on the initial probe; check whether a solid surface sits
                        // directly behind it before classifying it as a solid stone wall.
                        const auto behind = mPhysics->castRay(
                            point - flight * 2.f, point + flight * 28.f, { struck }, {}, backMask);
                        if (behind.mHit)
                        {
                            struckIsClothOverlay = true;
                            backing = behind;
                        }
                    }
                    if (!backing.mHit)
                    {
                        thinOverlayOnHardSurface = true;
                        freeHangingCloth = true;
                    }
                    else
                    {
                        const float backGap = (backing.mHitPos - point) * flight;
                        const float backLead = std::min(6.f, std::max(0.5f, backGap * 0.5f));
                        struct ScopedMask
                        {
                            osg::Node* mNode = nullptr;
                            osg::Node::NodeMask mPrev = 0;
                            explicit ScopedMask(osg::Node* node)
                                : mNode(node)
                                , mPrev(node ? node->getNodeMask() : 0)
                            {
                                if (mNode)
                                    mNode->setNodeMask(0);
                            }
                            ~ScopedMask()
                            {
                                if (mNode)
                                    mNode->setNodeMask(mPrev);
                            }
                        };
                        const auto backSurf = [&] {
                            ScopedMask hideOverlay(
                                struckIsClothOverlay ? struck.getRefData().getBaseNode() : nullptr);
                            return mRendering->castRayForSurface(
                                backing.mHitPos - flight * backLead, backing.mHitPos + flight * 12.f);
                        }();
                        const bool hitSameCloth = !backSurf.mObject.isEmpty() && backSurf.mObject == struck;
                        const MWWorld::Ptr backObj = (!hitSameCloth && !backSurf.mObject.isEmpty())
                            ? backSurf.mObject : backing.mHitObject;
                        const bool backDoor = !backObj.isEmpty() && backObj.getClass().isDoor();
                        const bool backTerrain = backSurf.mTerrain
                            || backing.mCollisionGroup == MWPhysics::Layers::HEIGHTMAP;
                        const std::string backTex = hitSameCloth ? std::string() : backSurf.mTexture;
                        const std::string backModel = !backObj.isEmpty()
                            ? std::string(backObj.getClass().getCorrectedModel(backObj).value()) : std::string();
                        const MWWorld::SurfaceMaterial backMat = MWWorld::classifySurface(backTex, backModel,
                            backDoor ? MWWorld::SurfaceMaterial::Wood
                                     : (backTerrain ? MWWorld::SurfaceMaterial::Earth
                                                    : MWWorld::SurfaceMaterial::Stone));
                        if (!MWWorld::takesMissiles(backMat))
                        {
                            thinOverlayOnHardSurface = true;
                            material = backMat;
                        }
                    }
                }
            }
        }
        const std::string_view materialName = MWWorld::getSurfaceMaterialName(material);
        if (enchanted)
        {
            report("spent", materialName, {}, point);
            return;
        }
        if (MWWorld::takesMissiles(material) && !thinOverlayOnHardSurface && !lowEnergy)
        {
            // Driven in a little way, deeper into earth.
            const float depth = material == MWWorld::SurfaceMaterial::Earth ? 7.f : 5.f;
            const MWWorld::Ptr placed = placeMissile(id, point, flight, depth);
            if (!placed.isEmpty() && !struck.isEmpty() && struck.isInCell() && !struck.mRef->isDeleted())
            {
                const bool loadDoor = door && struck.getCellRef().getTeleport();
                const bool trackSurface = (door && !loadDoor) || mPhysics->isDynamicObject(struck)
                    || mPhysics->canHoldObject(struck);
                if (trackSurface)
                {
                    const auto& placedPos = placed.getRefData().getPosition();
                    MWBase::Environment::get().getWorld()->registerStuckSurfaceWeapon(
                        placed, struck, placedPos.asVec3(), Misc::Convert::makeOsgQuat(placedPos));
                }
            }
            playMissileSound(point,
                material == MWWorld::SurfaceMaterial::Wood ? "Brutal Arrow Wood" : "Brutal Arrow Flesh");
            report("stuck", materialName, placed, point);
            return;
        }
        if (lowEnergy)
        {
            // Spent underwater missiles lack energy to impale: drop off cleanly.
            glance(point, normal, 0.06f, false,
                material == MWWorld::SurfaceMaterial::Metal ? "Brutal Arrow Metal"
                    : (material == MWWorld::SurfaceMaterial::Stone ? "Brutal Arrow Stone" : "Brutal Arrow Wood"),
                materialName);
            return;
        }
        if (freeHangingCloth)
        {
            glance(point, normal, 0.12f, false, "Brutal Arrow Wood", materialName);
            return;
        }
        glance(point, normal, 0.25f, breakable,
            material == MWWorld::SurfaceMaterial::Metal ? "Brutal Arrow Metal" : "Brutal Arrow Stone", materialName);
    }

    void ProjectileManager::updateCasters()
    {
        for (auto& state : mProjectiles)
        {
            if (state.mToDelete)
                continue;
            state.mCasterHandle = state.getCaster();
            mPhysics->setCaster(state.mProjectileId, state.mCasterHandle);
        }

        for (auto& state : mMagicBolts)
        {
            if (state.mToDelete || !state.mCaster.isSet())
                continue;

            state.mCasterHandle = state.getCaster();
            if (state.mCasterHandle.isEmpty())
            {
                Log(Debug::Error) << "Couldn't find caster with ID " << state.mCaster;
                cleanupMagicBolt(state);
                continue;
            }
            mPhysics->setCaster(state.mProjectileId, state.mCasterHandle);
        }
    }

    void ProjectileManager::update(float dt)
    {
        periodicCleanup(dt);
        if (!mProjectiles.empty() && MWMechanics::physicalProjectiles())
        {
            const float step = std::clamp(dt, 0.f, 0.5f);
            const float gravityDrop = 0.5f * MWMechanics::getProjectileGravity() * step * step;
            mShieldBoxScratch.clear();
            osg::Vec3f allMin(std::numeric_limits<float>::max(), std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max());
            osg::Vec3f allMax(-std::numeric_limits<float>::max(), -std::numeric_limits<float>::max(),
                -std::numeric_limits<float>::max());

            for (const auto& state : mProjectiles)
            {
                if (state.mToDelete)
                    continue;
                const auto* proj = mPhysics->getProjectile(state.mProjectileId);
                if (!proj || !proj->isActive())
                    continue;
                const osg::Vec3f from = proj->getSimulationPosition();
                const osg::Vec3f to = from + state.mVelocity * step - osg::Vec3f(0.f, 0.f, gravityDrop);
                const osg::Vec3f lo(std::min(from.x(), to.x()) - 256.f, std::min(from.y(), to.y()) - 256.f,
                    std::min(from.z(), to.z()) - 256.f);
                const osg::Vec3f hi(std::max(from.x(), to.x()) + 256.f, std::max(from.y(), to.y()) + 256.f,
                    std::max(from.z(), to.z()) + 256.f);
                mShieldBoxScratch.emplace_back(lo, hi);
                allMin.set(std::min(allMin.x(), lo.x()), std::min(allMin.y(), lo.y()), std::min(allMin.z(), lo.z()));
                allMax.set(std::max(allMax.x(), hi.x()), std::max(allMax.y(), hi.y()), std::max(allMax.z(), hi.z()));
            }

            if (!mShieldBoxScratch.empty())
            {
                auto mechanics = MWBase::Environment::get().getMechanicsManager();
                const osg::Vec3f unionCenter = (allMin + allMax) * 0.5f;
                const float unionRadius = (allMax - allMin).length() * 0.5f + 1.f;
                mShieldActorScratch.clear();
                mechanics->getActorsInRange(unionCenter, unionRadius, mShieldActorScratch);

                const Ptr player = MWMechanics::getPlayer();
                const bool playerValid = !player.isEmpty() && player.isInCell();
                std::vector<MWPhysics::ProjectileShield> shields;

                const auto tryCollectShield = [&](const Ptr& actor) {
                    if (!MWMechanics::canInterceptProjectileWithShield(actor))
                        return;
                    const osg::Vec3f pos = actor.getRefData().getPosition().asVec3();
                    for (const auto& [lo, hi] : mShieldBoxScratch)
                    {
                        if (pos.x() >= lo.x() && pos.x() <= hi.x()
                            && pos.y() >= lo.y() && pos.y() <= hi.y()
                            && pos.z() >= lo.z() && pos.z() <= hi.z())
                        {
                            if (auto shield = collectActorProjectileShield(actor))
                                shields.push_back(std::move(*shield));
                            return;
                        }
                    }
                };

                for (const Ptr& actor : mShieldActorScratch)
                {
                    if (actor == player)
                        continue;
                    tryCollectShield(actor);
                }
                if (playerValid)
                    tryCollectShield(player);

                mPhysics->setProjectileShields(shields.empty() ? nullptr
                    : std::make_shared<const std::vector<MWPhysics::ProjectileShield>>(std::move(shields)));
            }
            else
                mPhysics->setProjectileShields(nullptr);
        }
        else
            mPhysics->setProjectileShields(nullptr);
        moveProjectiles(dt);
        moveMagicBolts(dt);
    }

    void ProjectileManager::getActiveProjectileBoxes(
        float dt, std::vector<std::pair<osg::Vec3f, osg::Vec3f>>& out) const
    {
        if (!Settings::game().mBrutalDynamicProps || mProjectiles.empty())
            return;
        const float step = std::clamp(dt, 1.f / 60.f, 0.1f);
        const osg::Vec3f pad(14.f, 14.f, 14.f);
        out.reserve(out.size() + mProjectiles.size());
        for (const auto& state : mProjectiles)
        {
            if (state.mToDelete)
                continue;
            const auto* proj = mPhysics->getProjectile(state.mProjectileId);
            if (!proj || !proj->isActive())
                continue;
            const osg::Vec3f from = proj->getSimulationPosition();
            const osg::Vec3f to = from + state.mVelocity * step;
            const osg::Vec3f lo(std::min(from.x(), to.x()), std::min(from.y(), to.y()), std::min(from.z(), to.z()));
            const osg::Vec3f hi(std::max(from.x(), to.x()), std::max(from.y(), to.y()), std::max(from.z(), to.z()));
            out.emplace_back(lo - pad, hi + pad);
        }
    }

    void ProjectileManager::periodicCleanup(float dt)
    {
        mCleanupTimer -= dt;
        if (mCleanupTimer <= 0.0f)
        {
            mCleanupTimer = 2.0f;

            const Ptr player = MWMechanics::getPlayer();
            if (player.isEmpty())
                return;
            const osg::Vec3 playerPos = player.getRefData().getPosition().asVec3();
            auto isCleanable = [&playerPos](const ProjectileManager::State& state) -> bool {
                constexpr float farawayThreshold = 72000.0f;
                return (state.mNode->getPosition() - playerPos).length2() >= farawayThreshold * farawayThreshold;
            };

            for (auto& projectileState : mProjectiles)
            {
                if (!projectileState.mToDelete && isCleanable(projectileState))
                    cleanupProjectile(projectileState);
            }

            for (auto& magicBoltState : mMagicBolts)
            {
                if (!magicBoltState.mToDelete && isCleanable(magicBoltState))
                    cleanupMagicBolt(magicBoltState);
            }
        }
    }

    void ProjectileManager::moveMagicBolts(float duration)
    {
        const bool normaliseRaceSpeed = Settings::game().mNormaliseRaceSpeed;
        for (auto& magicBoltState : mMagicBolts)
        {
            if (magicBoltState.mToDelete)
                continue;

            auto* projectile = mPhysics->getProjectile(magicBoltState.mProjectileId);
            if (!projectile)
            {
                magicBoltState.mToDelete = true;
                continue;
            }
            if (!projectile->isActive())
                continue;
            // If the actor caster is gone, the magic bolt needs to be removed from the scene during the next frame.
            MWWorld::Ptr caster = magicBoltState.getCaster();
            if (caster.isEmpty())
            {
                if (magicBoltState.mCaster.isSet())
                {
                    cleanupMagicBolt(magicBoltState);
                    continue;
                }
            }
            else if (caster.getClass().isActor())
            {
                if (caster.getCellRef().getCount() <= 0 || caster.getClass().getCreatureStats(caster).isDead())
                {
                    cleanupMagicBolt(magicBoltState);
                    continue;
                }
            }

            osg::Quat orient = magicBoltState.mNode->getAttitude();
            const float speed = getMagicBoltSpeed(magicBoltState.mSpeed, caster, normaliseRaceSpeed);
            osg::Vec3f direction = orient * osg::Vec3f(0, 1, 0);
            direction.normalize();
            projectile->setVelocity(direction * speed);

            update(magicBoltState, duration);

            for (const auto& sound : magicBoltState.mSounds)
            {
                sound->setVelocity(direction * speed);
            }

            // For AI actors, get combat targets to use in the ray cast. Only those targets will return a positive hit
            // result.
            std::vector<MWWorld::Ptr> targetActors;
            if (!caster.isEmpty() && caster.getClass().isActor() && caster != MWMechanics::getPlayer())
                caster.getClass().getCreatureStats(caster).getAiSequence().getCombatTargets(targetActors);
            projectile->setValidTargets(targetActors);
        }
    }

    bool ProjectileManager::guideFinisher(ProjectileState& state, float duration)
    {
        if (!state.mFinisher)
            return false;
        auto& finisher = *state.mFinisher;
        const auto target = finisher.mTarget.ptrOrEmpty();
        const auto player = state.getCaster();
        const auto point = finisherAim(target, state.mThrown, *mPhysics);
        finisher.mTimeLeft -= duration;
        if (!point || player.isEmpty() || player.getClass().getCreatureStats(player).isDead()
            || finisher.mTimeLeft <= 0.f || !MWMechanics::physicalProjectiles())
        {
            state.mFinisher.reset();
            return false;
        }
        const auto* projectile = mPhysics->getProjectile(state.mProjectileId);
        const osg::Vec3f position
            = projectile ? projectile->getSimulationPosition() : osg::Vec3f(state.mNode->getPosition());
        osg::Vec3f direction = *point - position;
        const float distance = direction.normalize();
        if (distance <= 1e-4f)
        {
            state.mFinisher.reset();
            return false;
        }
        if (const auto waterHeight = mPhysics->getWaterHeight())
        {
            const auto flight = mPhysics->projectileMedium().step(position, direction * finisher.mSpeed,
                duration, 0.f, waterHeight, state.mThrown);
            state.mTouchedWater |= flight.mTouchedWater;
            if (flight.mShouldDrop)
            {
                state.mFinisher.reset();
                return false;
            }
            finisher.mSpeed = flight.mVelocity.length();
        }
        state.mVelocity = direction * finisher.mSpeed;

        // Probe once the target is close enough for the actor's collision bounds to enter the last stretch.
        const float leadDistance = finisher.mSpeed * BrutalInternal::sSlowMotionLead;
        const float counterRange = std::max(leadDistance + 360.f, 450.f);
        if (!finisher.mCounterChecked && distance <= counterRange && player == MWMechanics::getPlayer()
            && target != player)
        {
            finisher.mCounterChecked = true;
            state.mFinisherCounterChecked = true;
            if (MWMechanics::isBrutalAdrenalineExecutionResisted(target, player))
            {
                state.mFinisherResisted = true;
                state.mResistedTarget = finisher.mTarget;
            }
            const float counterChance = MWMechanics::getBrutalAdrenalineCounterChance(target, player);
            auto world = MWBase::Environment::get().getWorld();
            if (counterChance > 0.f
                && (counterChance >= 1.f || Misc::Rng::rollProbability(world->getPrng()) < counterChance))
            {
                if (MWMechanics::tryCounterBrutalAdrenalineRanged(player, target, position, direction))
                {
                    // Strong target raised a shield or dodged aside: break homing so the missile
                    // continues straight instead of tracking their head through the evade.
                    state.mFinisher.reset();
                    return false;
                }
            }
        }
        if (!finisher.mSlowMotionRequested && !state.mFinisherResisted && distance <= leadDistance + 128.f)
        {
            const auto hit = mPhysics->castRay(
                position, *point, { player }, {}, sProjectileCover, MWPhysics::Layers::PROJECTILE);
            if (hit.mHit && hit.mHitObject == target
                && (hit.mHitPos - position).length2() <= leadDistance * leadDistance)
            {
                finisher.mSlowMotionRequested = true;
                MWBase::Environment::get().getLuaManager()->projectileFinisher(
                    player, target, state.mFinisherAttackId, "approach");
            }
        }
        return true;
    }

    void ProjectileManager::moveProjectiles(float duration)
    {
        const bool physical = MWMechanics::physicalProjectiles();
        const auto waterHeight = mPhysics->getWaterHeight();
        for (auto& projectileState : mProjectiles)
        {
            if (projectileState.mToDelete)
                continue;

            auto* projectile = mPhysics->getProjectile(projectileState.mProjectileId);
            if (!projectile)
            {
                projectileState.mToDelete = true;
                continue;
            }
            if (!projectile->isActive())
                continue;
            if (projectileState.mNeedsInitialWaterCheck)
            {
                projectileState.mNeedsInitialWaterCheck = false;
                if (waterHeight && projectileState.mLastPosition.z() < *waterHeight)
                    projectileState.mTouchedWater = true;
            }
            // Vanilla uses a tenth of gravity, since aerodynamics are not simulated; physical missiles
            // fall on a real arc and decelerate under quadratic drag when travelling through water.
            if (!guideFinisher(projectileState, duration))
            {
                if (physical)
                {
                    const auto step = mPhysics->projectileMedium().step(projectile->getSimulationPosition(),
                        projectileState.mVelocity, duration, MWMechanics::getProjectileGravity(), waterHeight,
                        projectileState.mThrown);
                    projectileState.mVelocity = step.mVelocity;
                    projectileState.mTouchedWater |= step.mTouchedWater;
                    projectileState.mDropPending = step.mShouldDrop;
                    projectile->setVelocity(step.mSweepVelocity);
                }
                else
                {
                    projectileState.mVelocity -= osg::Vec3f(0, 0, MWMechanics::getProjectileGravity()) * duration;
                    projectileState.mDropPending = false;
                    projectile->setVelocity(projectileState.mVelocity);
                }
            }
            else
            {
                projectileState.mDropPending = false;
                projectile->setVelocity(projectileState.mVelocity);
            }

            projectileState.mNode->setAttitude(
                lookAt(projectileState.mVelocity, projectileState.mModelFacesBackward));

            update(projectileState, duration);

            MWWorld::Ptr caster = projectileState.getCaster();

            // For AI actors, get combat targets to use in the ray cast. Only those targets will return a positive hit
            // result.
            std::vector<MWWorld::Ptr> targetActors;
            if (!caster.isEmpty() && caster.getClass().isActor() && caster != MWMechanics::getPlayer())
                caster.getClass().getCreatureStats(caster).getAiSequence().getCombatTargets(targetActors);
            projectile->setValidTargets(targetActors);
        }
    }

    void ProjectileManager::processHits()
    {
        const bool physical = MWMechanics::physicalProjectiles();
        const auto waterHeight = mPhysics->getWaterHeight();
        struct PendingProjectileImpact
        {
            SafePtr mCaster;
            SafePtr mTarget;
            bool mHadExplicitCaster = false;
            bool mHadTarget = false;
            ESM::RefId mIdArrow;
            ESM::RefId mBowId;
            osg::Vec3f mHitPosition;
            osg::Vec3f mHitNormal;
            osg::Vec3f mVelocity;
            float mAttackStrength = 0.f;
            float mAttackWindUp = -1.f;
            MWPhysics::ProjectileHitType mHitType = MWPhysics::ProjectileHitType::World;
            std::uint64_t mFinisherAttackId = 0;
            bool mFinisherHit = false;
            float mKineticEnergyScale = 1.f;
            bool mFinisherResisted = false;
            bool mFinisherCounterChecked = false;
            int mStealthInitiation = 0;
        };
        std::vector<PendingProjectileImpact> pendingProjectileImpacts;

        for (auto& projectileState : mProjectiles)
        {
            if (projectileState.mToDelete)
                continue;

            auto* projectile = mPhysics->getProjectile(projectileState.mProjectileId);
            if (!projectile)
            {
                projectileState.mToDelete = true;
                continue;
            }

            const auto pos = projectile->getSimulationPosition();
            osg::Vec3f visualDir = projectileState.mVelocity;
            if (visualDir.normalize() < 1e-4f)
                visualDir = osg::Vec3f(0.f, 1.f, 0.f);
            const osg::Vec3f visualPos = pos - visualDir * projectileState.mModelTipOffset;
            projectileState.mNode->setPosition(visualPos);

            const osg::Vec3f endPos
                = projectile->isActive() ? pos : projectile->getHitPosition();
            if (physical && waterHeight)
            {
                if (const auto cross = MWPhysics::intersectWaterSurface(projectileState.mLastPosition, endPos, *waterHeight))
                {
                    mRendering->emitWaterRipple(*cross);
                    const float speed = projectileState.mVelocity.length();
                    if (speed > 220.f)
                        MWBase::Environment::get().getSoundManager()->playSound3D(*cross,
                            ESM::RefId::stringRefId("DefaultLandWater"),
                            std::clamp(speed / 3500.f, 0.25f, 0.7f), 1.25f);
                    projectileState.mTouchedWater = true;
                }
                if (endPos.z() < *waterHeight)
                    projectileState.mTouchedWater = true;
            }
            projectileState.mLastPosition = pos;

            if (projectile->isActive())
            {
                if (physical && projectileState.mDropPending)
                {
                    dropSpentProjectile(projectileState, visualPos);
                    projectileState.mToDelete = true;
                }
                continue;
            }

            const auto target = projectile->getTarget();
            const auto originalCaster = projectileState.getCaster();
            assert(target.isEmpty() || target != originalCaster);

            const auto hitPosition = projectile->getHitPosition();

            // When a physical missile clips only the empty air margin of a humanoid's
            // broad collision capsule (no visible body mesh or shield contact), let the
            // real projectile keep flying past that actor instead of killing it mid-air
            // and spawning a tumbling/bouncing dynamic prop on their shoulder.
            if (physical && !target.isEmpty() && target.getClass().isNpc() && target != MWMechanics::getPlayer()
                && projectile->getHitType() == MWPhysics::ProjectileHitType::World
                && !target.getClass().getCreatureStats(target).isDead()
                && !MWMechanics::isPairedHitProtected(target)
                && projectileState.mSkippedActors < 4)
            {
                osg::Vec3f flight = projectileState.mVelocity;
                if (flight.normalize() > 0.01f)
                {
                    auto world = MWBase::Environment::get().getWorld();
                    auto* animation = world->getAnimation(target);
                    if (animation != nullptr && !animation->findProjectileContact(hitPosition, flight))
                    {
                        bool hitShield = false;
                        if (MWMechanics::canInterceptProjectileWithShield(target))
                        {
                            if (const auto shield = collectActorProjectileShield(target))
                                hitShield = shield->intersect(hitPosition - flight * 140.f, hitPosition + flight * 80.f, 1.f).has_value();
                        }
                        if (!hitShield)
                        {
                            const osg::Vec3f nextPos = hitPosition + flight * 1.5f;
                            projectile->addIgnoredActor(target);
                            projectile->resumeAfterMiss(nextPos);
                            projectileState.mLastPosition = nextPos;
                            projectileState.mNode->setPosition(nextPos - flight * projectileState.mModelTipOffset);
                            ++projectileState.mSkippedActors;
                            continue;
                        }
                    }
                }
            }

            if (projectile->getHitType() == MWPhysics::ProjectileHitType::Water)
                mRendering->emitWaterRipple(hitPosition);

            const float kineticEnergyScale = MWPhysics::projectileKineticEnergyScale(
                projectileState.mVelocity.length(), projectileState.mAirLaunchSpeed, projectileState.mTouchedWater);

            const bool isFinisherTarget = !target.isEmpty()
                && projectile->getHitType() == MWPhysics::ProjectileHitType::World && kineticEnergyScale >= 0.25f
                && ((projectileState.mFinisher && projectileState.mFinisher->mTarget.ptrOrEmpty() == target)
                    || (projectileState.mFinisherResisted
                        && projectileState.mResistedTarget.ptrOrEmpty() == target));
            bool finisherHit = isFinisherTarget;
            if (isFinisherTarget && projectileState.mThrown)
            {
                const auto head = finisherAim(target, true, *mPhysics);
                const float headHeight = std::clamp(mPhysics->getHalfExtents(target).z() * .25f, 8.f, 32.f);
                finisherHit = head && (target.getClass().isNpc() || std::abs(hitPosition.z() - head->z()) <= headHeight);
            }
            projectileState.mToDelete = true;
            pendingProjectileImpacts.push_back({ SafePtr(originalCaster), SafePtr(target), !originalCaster.isEmpty(),
                !target.isEmpty(), projectileState.mIdArrow, projectileState.mBowId, hitPosition,
                projectile->getHitNormal(), projectileState.mVelocity, projectileState.mAttackStrength,
                projectileState.mAttackWindUp, projectile->getHitType(), projectileState.mFinisherAttackId,
                finisherHit, kineticEnergyScale, projectileState.mFinisherResisted,
                projectileState.mFinisherCounterChecked, projectileState.mStealthInitiation });
        }

        // Resolve projectile impacts AFTER iterating mProjectiles so hit/spell/script
        // side effects (launching new projectiles or clearing mProjectiles) cannot invalidate iterators.
        if (!pendingProjectileImpacts.empty())
        {
            const auto& esmStore = *MWBase::Environment::get().getESMStore();
            for (const auto& impact : pendingProjectileImpacts)
            {
                Ptr target = impact.mTarget.ptrOrEmpty();
                bool finisherHit = impact.mFinisherHit;
                if (impact.mHadTarget
                    && (target.isEmpty() || !target.isInCell() || target.mRef->isDeleted()
                        || !target.getRefData().isEnabled()))
                {
                    target = Ptr();
                    finisherHit = false;
                }
                else if (target.isEmpty())
                {
                    finisherHit = false;
                }
                Ptr caster = impact.mCaster.ptrOrEmpty();
                if (impact.mHadExplicitCaster
                    && (caster.isEmpty() || !caster.isInCell() || caster.mRef->isDeleted()))
                    caster = Ptr();
                if (caster.isEmpty())
                    caster = target;

                // Try to get a Ptr to the bow or remaining thrown stack that was used. It might no longer exist.
                MWWorld::ManualRef projectileRef(esmStore, impact.mIdArrow);
                MWWorld::Ptr bow = projectileRef.getPtr();
                if (!caster.isEmpty() && caster.getClass().hasInventoryStore(caster) && !impact.mBowId.empty())
                {
                    MWWorld::InventoryStore& inv = caster.getClass().getInventoryStore(caster);
                    MWWorld::ContainerStoreIterator invIt = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                    if (invIt != inv.end() && invIt->getCellRef().getRefId() == impact.mBowId)
                        bow = *invIt;
                }

                landProjectile(caster, target, bow, projectileRef.getPtr(), impact.mHitPosition,
                    impact.mHitNormal, impact.mVelocity, impact.mAttackStrength, impact.mAttackWindUp,
                    impact.mHitType, impact.mFinisherAttackId, finisherHit,
                    impact.mKineticEnergyScale, impact.mFinisherResisted, impact.mFinisherCounterChecked,
                    impact.mStealthInitiation);
            }
        }

        struct PendingMagicBoltImpact
        {
            SafePtr mCaster;
            SafePtr mTarget;
            bool mHadTarget = false;
            osg::Vec3f mHitPos;
            osg::Vec3f mImpactDirection;
            ESM::RefId mSpellId;
            std::string mSourceName;
            ESM::RefNum mItem;
        };
        std::vector<PendingMagicBoltImpact> pendingBrutalBolts;

        for (auto& magicBoltState : mMagicBolts)
        {
            if (magicBoltState.mToDelete)
                continue;

            auto* projectile = mPhysics->getProjectile(magicBoltState.mProjectileId);
            if (!projectile)
            {
                magicBoltState.mToDelete = true;
                continue;
            }

            const auto pos = projectile->getSimulationPosition();
            magicBoltState.mNode->setPosition(pos);
            for (const auto& sound : magicBoltState.mSounds)
                sound->setPosition(pos);

            const Ptr caster = magicBoltState.getCaster();
            if (caster.isEmpty() && magicBoltState.mCaster.isSet())
            {
                magicBoltState.mToDelete = true;
                continue;
            }

            MWBase::World& world = *MWBase::Environment::get().getWorld();
            const bool active = projectile->isActive();
            const MWWorld::ConstPtr cellSource
                = !caster.isEmpty() && caster.isInCell() ? MWWorld::ConstPtr(caster) : MWWorld::ConstPtr(world.getPlayerPtr());
            const bool underwater
                = !cellSource.isEmpty() && cellSource.isInCell() && world.isUnderwater(cellSource.getCell(), pos);
            if (active && !underwater)
                continue;

            const Ptr target = !active ? projectile->getTarget() : Ptr();

            assert(target.isEmpty() || target != caster);

            const auto hitPos = !active ? projectile->getHitPosition() : pos;
            if (projectile->getHitType() == MWPhysics::ProjectileHitType::Water)
                mRendering->emitWaterRipple(hitPos);

            magicBoltState.mToDelete = true;

            if (Settings::game().mBrutalEnabled)
            {
                pendingBrutalBolts.push_back({ SafePtr(caster), SafePtr(target), !target.isEmpty(), hitPos,
                    magicBoltState.mNode->getAttitude() * osg::Vec3f(0.f, 1.f, 0.f), magicBoltState.mSpellId,
                    magicBoltState.mSourceName, magicBoltState.mItem });
            }
            else
            {
                const auto hitNormal = active ? magicBoltState.mNode->getAttitude() * osg::Vec3f(0.f, 1.f, 0.f)
                                              : projectile->getHitNormal();
                MWBase::Environment::get().getLuaManager()->magicProjectileHit(
                    magicBoltState.mSpellId, caster, magicBoltState.mItem, target, hitPos, hitNormal);
            }
        }

        // Resolve brutal magic bolt impacts AFTER iterating mMagicBolts so cast.inflict()
        // side effects (spawning new bolts or clearing projectiles) cannot invalidate iterators.
        if (!pendingBrutalBolts.empty())
        {
            const auto& esmStore = *MWBase::Environment::get().getESMStore();
            for (const auto& impact : pendingBrutalBolts)
            {
                const Ptr resolvedCaster = impact.mCaster.ptrOrEmpty();
                Ptr resolvedTarget = impact.mTarget.ptrOrEmpty();
                if (impact.mHadTarget
                    && (resolvedTarget.isEmpty() || !resolvedTarget.isInCell() || resolvedTarget.mRef->isDeleted()
                        || !resolvedTarget.getRefData().isEnabled()))
                    resolvedTarget = Ptr();
                MWMechanics::CastSpell cast(resolvedCaster, resolvedTarget);
                cast.mHitPosition = impact.mHitPos;
                cast.mImpactDirection = impact.mImpactDirection;
                cast.mId = impact.mSpellId;
                cast.mSourceName = impact.mSourceName;
                cast.mItem = impact.mItem;
                // Grab original effect list so the indices are correct
                const ESM::EffectList* effects = nullptr;
                if (const ESM::Spell* spell = esmStore.get<ESM::Spell>().search(impact.mSpellId))
                    effects = &spell->mEffects;
                else
                {
                    try
                    {
                        MWWorld::ManualRef ref(esmStore, impact.mSpellId);
                        const MWWorld::Ptr& ptr = ref.getPtr();
                        if (const ESM::Enchantment* ench
                            = esmStore.get<ESM::Enchantment>().search(ptr.getClass().getEnchantment(ptr)))
                            effects = &ench->mEffects;
                    }
                    catch (const std::exception& e)
                    {
                        Log(Debug::Warning) << "Failed to resolve magic bolt effects for '"
                                            << impact.mSpellId << "': " << e.what();
                    }
                }
                if (effects != nullptr)
                    cast.inflict(resolvedTarget, *effects, ESM::RT_Target);
                else
                    Log(Debug::Warning) << "Missing magic bolt spell/enchantment record '"
                                        << impact.mSpellId << "'";
            }
        }

        for (auto& projectileState : mProjectiles)
        {
            if (projectileState.mToDelete)
                cleanupProjectile(projectileState);
        }

        for (auto& magicBoltState : mMagicBolts)
        {
            if (magicBoltState.mToDelete)
                cleanupMagicBolt(magicBoltState);
        }
        mProjectiles.erase(std::remove_if(mProjectiles.begin(), mProjectiles.end(),
                               [](const State& state) { return state.mToDelete; }),
            mProjectiles.end());
        mMagicBolts.erase(
            std::remove_if(mMagicBolts.begin(), mMagicBolts.end(), [](const State& state) { return state.mToDelete; }),
            mMagicBolts.end());
    }

    void ProjectileManager::cleanupProjectile(ProjectileManager::ProjectileState& state)
    {
        mParent->removeChild(state.mNode);
        mPhysics->removeProjectile(state.mProjectileId);
        state.mToDelete = true;
    }

    void ProjectileManager::cleanupMagicBolt(ProjectileManager::MagicBoltState& state)
    {
        mParent->removeChild(state.mNode);
        mPhysics->removeProjectile(state.mProjectileId);
        state.mToDelete = true;
        auto sounds = std::move(state.mSounds);
        state.mSounds.clear();
        for (MWBase::Sound* sound : sounds)
            MWBase::Environment::get().getSoundManager()->stopSound(sound);
    }

    void ProjectileManager::clear()
    {
        for (auto& mProjectile : mProjectiles)
            cleanupProjectile(mProjectile);
        mProjectiles.clear();

        for (auto& mMagicBolt : mMagicBolts)
            cleanupMagicBolt(mMagicBolt);
        mMagicBolts.clear();
        mShieldActorScratch.clear();
        mShieldBoxScratch.clear();
        mMissileYBoundsCache.clear();
        mPhysics->setProjectileShields(nullptr);
    }

    namespace
    {
        bool validProjectile(const ESM::BaseProjectileState& state)
        {
            return !state.mId.empty() && std::ranges::all_of(state.mPosition.mValues,
                [](float value) { return std::abs(value) < 1.e8f; })
                && std::abs(osg::Quat(state.mOrientation).length2() - 1.) < .01;
        }

        bool validSnapshot(const ESM::ProjectileState& state)
        {
            return validProjectile(state) && std::ranges::all_of(state.mVelocity.mValues,
                [](float value) { return std::abs(value) < 1.e8f; })
                && std::isfinite(state.mAttackStrength) && std::isfinite(state.mAttackWindUp)
                && std::isfinite(state.mAirLaunchSpeed);
        }

        bool validSnapshot(const ESM::MagicBoltState& state)
        {
            return validProjectile(state) && std::isfinite(state.mSpeed);
        }
    }

    void ProjectileManager::write(ESM::ESMWriter& writer, Loading::Listener& progress) const
    {
        for (const ProjectileState& projectile : mProjectiles)
        {
            if (projectile.mToDelete)
                continue;
            ESM::ProjectileState state;
            state.mId = projectile.mIdArrow;
            state.mPosition = ESM::Vector3(osg::Vec3f(projectile.mNode->getPosition()));
            state.mOrientation = ESM::Quaternion(osg::Quat(projectile.mNode->getAttitude()));
            state.mCaster = projectile.mCaster;

            state.mBowId = projectile.mBowId;
            state.mVelocity = projectile.mVelocity;
            state.mAttackStrength = projectile.mAttackStrength;
            state.mAttackWindUp = projectile.mAttackWindUp;
            state.mFinisherAttackId = projectile.mFinisherAttackId;
            state.mFinisherCounterChecked = projectile.mFinisherCounterChecked;
            // A successful dodge clears homing, but the original target can still be hit.
            if (projectile.mFinisherResisted)
                state.mResistedTarget = projectile.mResistedTarget.id();
            if (projectile.mTouchedWater && projectile.mAirLaunchSpeed > 0.f)
                state.mAirLaunchSpeed = projectile.mAirLaunchSpeed;
            if (projectile.mFinisher)
            {
                state.mFinisherTarget = projectile.mFinisher->mTarget.id();
                state.mFinisherSpeed = projectile.mFinisher->mSpeed;
                state.mFinisherTimeLeft = projectile.mFinisher->mTimeLeft;
            }

            if (!validSnapshot(state))
            {
                ESM::SaveRecovery::discard("Invalid projectile on save");
                continue;
            }
            writer.startRecord(ESM::REC_PROJ);
            state.save(writer);
            writer.endRecord(ESM::REC_PROJ);
        }

        for (const MagicBoltState& bolt : mMagicBolts)
        {
            if (bolt.mToDelete)
                continue;
            ESM::MagicBoltState state;
            state.mId = bolt.mIdMagic.at(0);
            state.mPosition = ESM::Vector3(osg::Vec3f(bolt.mNode->getPosition()));
            state.mOrientation = ESM::Quaternion(osg::Quat(bolt.mNode->getAttitude()));
            state.mCaster = bolt.mCaster;
            state.mItem = bolt.mItem;
            state.mSpellId = bolt.mSpellId;
            state.mSpeed = bolt.mSpeed;

            if (!validSnapshot(state))
            {
                ESM::SaveRecovery::discard("Invalid projectile on save");
                continue;
            }
            writer.startRecord(ESM::REC_MPRJ);
            state.save(writer);
            writer.endRecord(ESM::REC_MPRJ);
        }
    }

    bool ProjectileManager::readRecord(ESM::ESMReader& reader, uint32_t type)
    {
        if (type == ESM::REC_PROJ)
        {
            ESM::ProjectileState esm;
            if (!ESM::SaveRecovery::readTransient(reader, [&] {
                    esm.load(reader);
                    if (!validSnapshot(esm) || reader.hasMoreSubs())
                        reader.fail("Invalid saved projectile");
                }))
                return true;

            ProjectileState state;
            state.mCaster = esm.mCaster;
            state.mBowId = esm.mBowId;
            state.mVelocity = esm.mVelocity;
            state.mLastPosition = osg::Vec3f(esm.mPosition);
            state.mIdArrow = esm.mId;
            state.mAttackStrength = esm.mAttackStrength;
            state.mAttackWindUp = esm.mAttackWindUp;
            const auto waterHeight = mPhysics->getWaterHeight();
            const bool loadedUnderwater = waterHeight && esm.mPosition.mValues[2] < *waterHeight;
            state.mTouchedWater = esm.mAirLaunchSpeed > 0.f || loadedUnderwater;
            state.mNeedsInitialWaterCheck = !state.mTouchedWater;
            state.mAirLaunchSpeed
                = esm.mAirLaunchSpeed > 0.f ? esm.mAirLaunchSpeed : osg::Vec3f(esm.mVelocity).length();
            state.mFinisherAttackId = esm.mFinisherAttackId;
            state.mFinisherCounterChecked = esm.mFinisherCounterChecked;
            if (esm.mResistedTarget.isSet())
            {
                state.mResistedTarget = SafePtr(esm.mResistedTarget);
                state.mFinisherResisted = true;
            }
            MWMechanics::restoreCombatAttackId(state.mFinisherAttackId);
            if (esm.mFinisherTarget.isSet() && esm.mFinisherAttackId != 0 && std::isfinite(esm.mFinisherSpeed)
                && esm.mFinisherSpeed > 0.f && std::isfinite(esm.mFinisherTimeLeft) && esm.mFinisherTimeLeft > 0.f)
            {
                // Lua resets its slow-motion lease on load. Let the restored shot request it again on approach.
                state.mFinisher = ProjectileState::Finisher{
                    SafePtr(esm.mFinisherTarget), esm.mFinisherSpeed, esm.mFinisherTimeLeft };
                state.mFinisher->mCounterChecked = state.mFinisherCounterChecked;
            }
            state.mToDelete = false;

            VFS::Path::Normalized model;
            try
            {
                MWWorld::ManualRef ref(*MWBase::Environment::get().getESMStore(), esm.mId);
                MWWorld::Ptr ptr = ref.getPtr();
                const auto* projType = ptr.getType() == ESM::Weapon::sRecordId
                    ? MWMechanics::getWeaponType(ptr.get<ESM::Weapon>()->mBase->mData.mType)
                    : nullptr;
                state.mThrown = projType != nullptr && projType->mWeaponClass == ESM::WeaponType::Thrown;
                const bool arrowOrBolt = projType != nullptr
                    && (ptr.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::Arrow
                        || ptr.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::Bolt);
                model = ptr.getClass().getCorrectedModel(ptr);
                state.mModelFacesBackward = MWRender::projectileModelFacesBackward(model);

                const MWWorld::Ptr caster = state.getCaster();
                osg::Vec3f physicsPos(esm.mPosition);
                if (arrowOrBolt && MWMechanics::physicalProjectiles())
                {
                    const float rawTip = missileTip(model, state.mModelFacesBackward);
                    const float tipLen
                        = state.mModelFacesBackward ? std::max(0.f, -rawTip) : std::max(0.f, rawTip);
                    osg::Vec3f dir = state.mVelocity;
                    if (tipLen > 1.f && dir.normalize() > 1e-4f)
                    {
                        std::vector<MWWorld::ConstPtr> ignore;
                        if (!caster.isEmpty())
                            ignore.push_back(caster);
                        const int mask = (0xff & ~MWPhysics::Layers::WATER) | MWPhysics::Layers::DYNAMIC_WORLD;
                        const auto tipCheck = mPhysics->castRay(physicsPos, physicsPos + dir * tipLen, ignore, {},
                            mask, MWPhysics::Layers::PROJECTILE);
                        if (!tipCheck.mHit)
                        {
                            state.mModelTipOffset = tipLen;
                            physicsPos += dir * tipLen;
                        }
                    }
                }
                state.mLastPosition = physicsPos;
                state.mProjectileId = mPhysics->addProjectile(caster, physicsPos, model, false);
            }
            catch (const std::exception& e)
            {
                Log(Debug::Warning) << "Failed to add projectile for " << esm.mId
                                    << " while reading projectile record: " << e.what();
                return true;
            }

            const osg::Quat attitude = state.mModelFacesBackward
                ? lookAt(state.mVelocity, true) : osg::Quat(esm.mOrientation);
            try
            {
                createModel(state, model, osg::Vec3f(esm.mPosition), attitude, false, false, osg::Vec4(0, 0, 0, 0));
            }
            catch (const std::runtime_error& error)
            {
                cleanupProjectile(state);
                ESM::SaveRecovery::discard(error.what());
                return true;
            }

            mProjectiles.push_back(std::move(state));
            return true;
        }
        if (type == ESM::REC_MPRJ)
        {
            ESM::MagicBoltState esm;
            if (!ESM::SaveRecovery::readTransient(reader, [&] {
                    esm.load(reader);
                    if (!validSnapshot(esm) || reader.hasMoreSubs())
                        reader.fail("Invalid saved projectile");
                }))
                return true;

            MagicBoltState state;
            state.mSpellId = esm.mSpellId;
            state.mCaster = esm.mCaster;
            state.mToDelete = false;
            state.mItem = esm.mItem;
            VFS::Path::NormalizedView texture;

            try
            {
                state.mEffects = getMagicBoltData(
                    state.mIdMagic, state.mSoundIds, state.mSpeed, texture, state.mSourceName, state.mSpellId);
            }
            catch (const std::exception& e)
            {
                Log(Debug::Warning) << "Failed to recreate magic projectile for " << esm.mId << " and spell "
                                    << state.mSpellId << " while reading projectile record: " << e.what();
                return true;
            }

            if (state.mEffects.mList.empty() || state.mIdMagic.empty())
                return true;

            state.mSpeed = esm.mSpeed; // speed is derived from non-projectile effects as well as
                                       // projectile effects, so we can't calculate it from the save
                                       // file's effect list, which is already trimmed of non-projectile
                                       // effects. We need to use the stored value.

            VFS::Path::Normalized model;
            try
            {
                MWWorld::ManualRef ref(*MWBase::Environment::get().getESMStore(), state.mIdMagic.at(0));
                MWWorld::Ptr ptr = ref.getPtr();
                model = ptr.getClass().getCorrectedModel(ptr);
            }
            catch (const std::exception& e)
            {
                Log(Debug::Warning) << "Failed to get model for " << state.mIdMagic.at(0)
                                    << " while reading projectile record: " << e.what();
                return true;
            }

            osg::Vec4 lightDiffuseColor = getMagicBoltLightDiffuseColor(state.mEffects);
            try
            {
                createModel(state, model, osg::Vec3f(esm.mPosition), osg::Quat(esm.mOrientation), true, true,
                    lightDiffuseColor, texture);
                state.mProjectileId = mPhysics->addProjectile(state.getCaster(), osg::Vec3f(esm.mPosition), model, true);
            }
            catch (const std::runtime_error& error)
            {
                if (state.mNode)
                    mParent->removeChild(state.mNode);
                ESM::SaveRecovery::discard(error.what());
                return true;
            }

            MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();
            for (const auto& soundid : state.mSoundIds)
            {
                MWBase::Sound* sound = sndMgr->playSound3D(
                    esm.mPosition, soundid, 1.0f, 1.0f, MWSound::Type::Sfx, MWSound::PlayMode::Loop);
                if (sound)
                    state.mSounds.push_back(sound);
            }

            mMagicBolts.push_back(std::move(state));
            return true;
        }

        return false;
    }

    size_t ProjectileManager::countSavedGameRecords() const
    {
        size_t count = 0;
        for (const auto& bolt : mMagicBolts)
            if (!bolt.mToDelete)
                ++count;
        for (const auto& projectile : mProjectiles)
            if (!projectile.mToDelete)
                ++count;
        return count;
    }

    void ProjectileManager::saveLoaded(const ESM::ESMReader& reader)
    {
        // Can't do this in readRecord because the vectors might get reallocated as they grow
        if (reader.mActorIdConverter)
        {
            for (ProjectileState& projectile : mProjectiles)
                reader.mActorIdConverter->convert(projectile.mCaster, projectile.mCaster.mIndex);
            for (MagicBoltState& bolt : mMagicBolts)
                reader.mActorIdConverter->convert(bolt.mCaster, bolt.mCaster.mIndex);
        }
    }

    MWWorld::Ptr ProjectileManager::State::getCaster()
    {
        if (!mCasterHandle.isEmpty())
            return mCasterHandle;

        return MWBase::Environment::get().getWorldModel()->getPtr(mCaster);
    }

}
