#include "worldimp.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <ranges>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <osg/Math>
#include <osg/Matrixf>
#include <osg/Vec3f>

#include <components/debug/debuglog.hpp>
#include <components/esm/util.hpp>
#include <components/esm3/cellref.hpp>
#include <components/esm3/loadcont.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadligh.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/esm3/loadstat.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/misc/constants.hpp>
#include <components/misc/rng.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/soundmanager.hpp"

#include "../mwmechanics/brutaloptions.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"

#include "../mwphysics/actor.hpp"
#include "../mwphysics/creaturerig.hpp"
#include "../mwphysics/joltlayers.hpp"
#include "../mwphysics/physicssystem.hpp"
#include "../mwphysics/ragdoll.hpp"
#include "../mwphysics/scenery.hpp"

#include "../mwrender/actoranimation.hpp"
#include "../mwrender/animation.hpp"
#include "../mwrender/camera.hpp"
#include "../mwrender/npcanimation.hpp"
#include "../mwrender/renderingmanager.hpp"
#include "../mwrender/weaponactoranimation.hpp"
#include "../mwrender/weaponsweepdebug.hpp"

#include "cellstore.hpp"
#include "class.hpp"
#include "datetimemanager.hpp"
#include "inventorystore.hpp"
#include "manualref.hpp"
#include "player.hpp"
#include "surfacematerial.hpp"

namespace MWWorld
{
    void World::addActorExternalVelocity(const Ptr& ptr, const osg::Vec3f& delta)
    {
        if (ptr.getClass().isActor())
        {
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            if (stats.isHeldByNpc()
                || (!stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty() && !stats.mBrutalClinchApplyingLossDamage))
                return;
        }
        if (auto* actor = mPhysics->getActor(ptr); actor && actor->isActive() && actor->getCollisionMode())
            actor->addExternalVelocity(delta);
    }

    void World::rejectActorOpposingLocomotion(const Ptr& ptr, const osg::Vec3f& pushDir)
    {
        if (ptr.getClass().isActor())
        {
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            if (stats.isHeldByNpc()
                || (!stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty() && !stats.mBrutalClinchApplyingLossDamage))
                return;
        }
        if (auto* actor = mPhysics->getActor(ptr); actor && actor->isActive() && actor->getCollisionMode())
            actor->rejectOpposingLocomotion(pushDir);
    }

    void World::clearActorExternalVelocity(const Ptr& ptr)
    {
        if (auto* actor = mPhysics->getActor(ptr))
            actor->clearExternalVelocity();
    }

    bool World::canStartNpcRagdoll(const Ptr& ptr)
    {
        if (!Settings::game().mBrutalRagdoll) return false;
        const auto* rig = MWPhysics::findCreatureRig(ptr);
        if ((ptr.getType() != ESM::REC_NPC_ && !rig) || !ptr.isInCell()
            || !ptr.getRefData().isEnabled() || !ptr.getRefData().getBaseNode())
            return false;
        const auto& stats = ptr.getClass().getCreatureStats(ptr);
        // Capture the current lethal-hit pose; do not wait for a canned death animation.
        if (!stats.isDead())
            return false;
        auto* animation = getAnimation(ptr);
        if (!animation || animation->isRagdollPose())
            return false;
        if (ptr == getPlayerPtr())
        {
            const auto* playerAnimation = dynamic_cast<const MWRender::NpcAnimation*>(animation);
            if (!playerAnimation || !playerAnimation->hasPlayerDeathView())
                return false;
        }
        const auto hasBone = [&](std::string_view bone) {
            if (animation->hasNodeMap())
                return animation->tryGetBoneWorldMatrixReadOnly(bone).has_value();
            return animation->getBoneWorldMatrix(bone).has_value();
        };
        if (rig)
        {
            for (const auto& part : rig->mParts)
                if (!hasBone(part.mBone))
                    return false;
            return true;
        }
        for (const auto& name : MWPhysics::Ragdoll::getRequiredBones())
        {
            if (!hasBone(name))
                return false;
        }
        return true;
    }

    bool World::startNpcRagdoll(const Ptr& ptr, const osg::Vec3f& kick,
        const std::optional<osg::Vec3f>& contact, const std::string& savedPose, bool fromSave, bool fitSavedPose)
    {
        return startNpcRagdollImpl(ptr, kick, contact, savedPose, fromSave, fitSavedPose, 0);
    }

    int World::placeRagdollAtCamera(const ESM::RefId& id, int count, float distance)
    {
        if (count <= 0)
            return 0;
        if (!Settings::game().mBrutalRagdoll)
            throw std::runtime_error("Brutal ragdoll is disabled");
        const MWWorld::Ptr player = getPlayerPtr();
        if (!player.isInCell())
            throw std::runtime_error("player not in a cell");

        MWWorld::ManualRef ref(mStore, id, 1);
        if (!ref.getPtr().getClass().isActor())
            throw std::runtime_error("object is not an actor");

        const auto* camera = mRendering->getCamera();
        const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();
        osg::Vec3f eye(camera->getViewPosition());
        osg::Vec3f forward = osg::Matrixf::transform3x3(camera->getViewMatrix(), osg::Vec3f(0.f, 0.f, -1.f));
        if ((eye - playerPos).length2() > 500.f * 500.f || forward.normalize() < 1e-4f)
        {
            const auto& rot = player.getRefData().getPosition().rot;
            eye = playerPos + osg::Vec3f(0.f, 0.f, 115.f);
            const float cp = std::cos(rot[0]);
            forward.set(std::sin(rot[2]) * cp, std::cos(rot[2]) * cp, -std::sin(rot[0]));
            forward.normalize();
        }

        const float requestedDist = std::max(0.f, distance);
        osg::Vec3f targetPos = eye + forward * requestedDist;
        if (requestedDist > 1.f)
        {
            constexpr int scenery = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;
            const auto ray = mPhysics->castRay(eye, targetPos, scenery);
            if (ray.mHit)
            {
                const float hitDist = (ray.mHitPos - eye).length();
                const float pullback = std::min(40.f, hitDist * 0.5f);
                targetPos = eye + forward * std::max(0.f, hitDist - pullback);
            }
        }

        osg::Vec3f right = forward ^ osg::Vec3f(0.f, 0.f, 1.f);
        if (right.normalize() < 1e-3f)
            right.set(1.f, 0.f, 0.f);
        const osg::Vec3f up = right ^ forward;
        const float yaw = std::atan2(-forward.x(), -forward.y());

        const int cols = std::max(1, static_cast<int>(std::ceil(std::sqrt(static_cast<double>(count)))));
        const int rows = (count + cols - 1) / cols;
        constexpr float spacing = 48.f;
        const bool exterior = player.getCell()->isExterior();
        const ESM::RefId worldspace = player.getCell()->getCell()->getWorldSpace();
        int ragdolled = 0;

        for (int i = 0; i < count; ++i)
        {
            osg::Vec3f spawnPos = targetPos;
            if (count > 1)
            {
                const int col = i % cols;
                const int row = i / cols;
                const float dx = (col - 0.5f * (cols - 1)) * spacing;
                const float dy = (row - 0.5f * (rows - 1)) * spacing;
                spawnPos += right * dx + up * dy;
            }

            ESM::Position pos{};
            pos.pos[0] = spawnPos.x();
            pos.pos[1] = spawnPos.y();
            pos.pos[2] = spawnPos.z();
            pos.rot[2] = yaw;

            CellStore* store = player.getCell();
            if (exterior)
            {
                const ESM::ExteriorCellLocation cellIndex
                    = ESM::positionToExteriorCellLocation(pos.pos[0], pos.pos[1], worldspace);
                store = &mWorldModel.getExterior(cellIndex);
            }

            MWWorld::ManualRef instance(mStore, id, 1);
            instance.getPtr().getCellRef().setPosition(pos);
            MWWorld::Ptr placed = placeObject(instance.getPtr(), store, pos);

            auto& stats = placed.getClass().getCreatureStats(placed);
            auto health = stats.getHealth();
            health.setCurrent(0.f);
            stats.setHealth(health);
            stats.setDeathAnimationFinished(true);

            if (auto* animation = getAnimation(placed))
                animation->runAnimation(0.f);

            if (startNpcRagdoll(placed, osg::Vec3f(0.f, 0.f, -1.f), std::nullopt, {}, false, false))
                ++ragdolled;
        }
        return ragdolled;
    }

    bool World::startNpcRagdollImpl(const Ptr& ptr, const osg::Vec3f& kick,
        const std::optional<osg::Vec3f>& contact, std::string_view savedPose, bool fromSave, bool fitSavedPose,
        unsigned reconnectLimbs, bool requirePose)
    {
        // A lethal kick can finish an already fallen, living actor. Keep that
        // body's pose/momentum and deliver this contact once instead of rebuilding it.
        if (!fromSave && contact && Settings::game().mBrutalRagdoll && ptr != getPlayerPtr() && ptr.isInCell()
            && ptr.getRefData().isEnabled() && ptr.getClass().isActor() && ptr.getClass().getCreatureStats(ptr).isDead()
            && mPhysics->applyNpcRagdollKick(ptr, kick, *contact))
            return true;
        if (!canStartNpcRagdoll(ptr))
            return false;
        auto* animation = getAnimation(ptr);
        if (!animation)
            return false;
        std::vector<std::string> boneNames;
        std::map<std::string, osg::Matrixf, std::less<>> bones;
        const auto* rig = MWPhysics::findCreatureRig(ptr);
        if (rig)
        {
            boneNames.reserve(rig->mParts.size());
            for (const auto& part : rig->mParts)
            {
                const auto mat = animation->getBoneWorldMatrix(part.mBone);
                if (!mat)
                    return false;
                boneNames.push_back(part.mBone);
                bones.emplace(part.mBone, *mat);
            }
        }
        else
        {
            boneNames = MWPhysics::Ragdoll::getRequiredBones();
            for (const auto& name : boneNames)
            {
                const auto mat = animation->getBoneWorldMatrix(name);
                if (!mat)
                    return false;
                bones.emplace(name, *mat);
            }
        }
        if (boneNames.empty())
            return false;
        const auto connected = reconnectLimbs ? bones : MWPhysics::Ragdoll::BoneMatrices{};
        const auto liveRoot = bones.at(boneNames.front()).getTrans();
        using Pose = MWPhysics::Ragdoll::BonePose;
        MWPhysics::Ragdoll::BoneMatrices welded;
        const auto pose = !ptr.getRefData().mBrutalCorpsePositionRepaired && fromSave && !savedPose.empty()
            ? MWPhysics::Ragdoll::decodeBonePose(ptr, boneNames, savedPose, bones, fitSavedPose, &welded) : Pose::Rejected;
        const bool poseRestored = pose != Pose::Rejected;
        if (requirePose && !poseRestored)
            return false;
        if (poseRestored && reconnectLimbs && rig)
            MWPhysics::Ragdoll::reconnectCreatureLimbs(*rig, reconnectLimbs, connected, bones);
        using Spawn = MWPhysics::PhysicsSystem::RagdollSpawn;
        auto spawn = Spawn::Death;
        if (fromSave)
            spawn = pose == Pose::LegacyCreature ? Spawn::LegacyPose : poseRestored ? Spawn::SavedPose
                : savedPose.empty() ? Spawn::MissingPose : Spawn::RejectedPose;
        if (fromSave && mSeparatedCorpses.contains(ptr.getCellRef().getRefNum()))
        {
            // A display in another cell has no character collision body.
            // Never fall back to fitting it from an unrelated death pose
            // if the saved skeleton no longer matches the installed model.
            if (!poseRestored)
                return false;
            spawn = Spawn::Separated;
        }
        animation->beginRagdollPose();
        try
        {
            // Fit the collision hulls to the saved skin. The previous cell's
            // hands or boots may be the only parts touching the ground. Using
            // a death animation here would reshape them on every visit.
            if (poseRestored)
            {
                // Apply the local transforms before the world poses of
                // physical descendants. A death animation can scatter the
                // individual meshes of an otherwise connected skeleton.
                if (rig && fitSavedPose && welded.empty() && !rig->mWeldedBones.empty())
                {
                    // A legacy save contains only physical bones. A new
                    // death animation may have scattered their attached
                    // meshes even though the saved root is lying elsewhere.
                    const auto& root = rig->mParts.front();
                    const auto offset = liveRoot - bones.at(root.mBone).getTrans();
                    if (offset.length() > root.mRadius + root.mHalfLength && rig->hasScatteredMeshes(*animation))
                        for (const auto& bone : rig->mWeldedBones)
                            animation->setBoneLocalMatrix(bone.mBone, bone.mBindLocal);
                }
                for (const auto& [name, local] : welded)
                    animation->setBoneLocalMatrix(name, local);
                // Drive the skin root in the same frame as the pelvis before
                // fitting shapes. Rigid siblings of the pelvis otherwise
                // contribute vertices from the death animation on load.
                if (rig && rig->mSkinRoot)
                {
                    const auto& root = *rig->mSkinRoot;
                    animation->setBoneWorldMatrix(root.mBone, root.mInRoot * bones.at(rig->mParts.front().mBone));
                }
                if (rig && rig->mRootPoseIndex > 0 && rig->mRootPoseIndex < boneNames.size())
                    std::rotate(boneNames.begin(), boneNames.begin() + 1, boneNames.begin() + rig->mRootPoseIndex + 1);
                for (const auto& name : boneNames)
                    animation->setBoneWorldMatrix(name, bones.at(name));
            }
            mPhysics->createNpcRagdoll(ptr, bones, kick, contact, spawn, fitSavedPose && poseRestored && spawn != Spawn::Separated);
        }
        catch (...)
        {
            animation->endRagdollPose();
            throw;
        }
        ptr.getRefData().mBrutalCorpsePositionRepaired = false;
        return true;
    }

    bool World::startNpcDecapitation(const Ptr& ptr, const osg::Vec3f& kick, const osg::Vec3f& cutDirection,
        CutSource source)
    {
        const bool corpseCut = source == CutSource::Corpse;
        if (!Settings::game().mBrutalRagdoll || !Settings::game().mBrutalDismemberment) return false;
        if (!ptr.getClass().isActor() || ptr == getPlayerPtr() || !ptr.isInCell()
            || !ptr.getRefData().isEnabled() || !ptr.getRefData().getBaseNode()
            || !ptr.getClass().getCreatureStats(ptr).isDead())
            return false;
        auto* animation = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(ptr));
        if (!animation)
            return false;
        const auto caps = MWPhysics::classifyDismemberment(ptr, animation,
            source == CutSource::Restore ? MWPhysics::CutUse::Rebuild : MWPhysics::CutUse::New);
        if (!caps.allowed || !caps.canDecapitate)
            return false;
        const bool freshCut = source != CutSource::Restore && cutDirection.length2() > 1e-6f;
        // Prepare and publish per-instance geometry within the same update action.
        // The next cull sees either a complete intact NPC or both closed cut surfaces.
        if (!animation->setHeadSevered(true))
        {
            // Unsupported cut geometry must not postpone the normal death handoff.
            if (!mPhysics->hasRagdoll(ptr))
                startNpcRagdoll(ptr, kick, std::nullopt, {}, !freshCut);
            return false;
        }
        osg::Vec3f cutVelocity;
        try
        {
            const auto existing = mPhysics->getNpcRagdollDynamics(ptr);
            if (existing.size() > 11 && existing[11].x() != 0.f)
                return true; // No second launch, spin, or random draw on scene retries.
            if (!mPhysics->hasRagdoll(ptr)
                && !startNpcRagdoll(ptr, kick, std::nullopt, {}, !freshCut))
            {
                animation->setHeadSevered(false);
                return false;
            }
            osg::Vec3f headAngularImpulse;
            if (freshCut)
            {
                // DM Cut sets every remaining/fragment body's velocity to
                // 250 Source units/s along damage force, replacing old linear motion.
                // Use the guard-to-native NPC root-height scale from our importer.
                // On an already-lying corpse, apply a lighter local launch to the head only.
                constexpr float lengthScale = 1.84265547703229f;
                constexpr float torqueScale = (lengthScale / .0254f) * (lengthScale / .0254f)
                    * .017453292519943295f;
                cutVelocity = cutDirection;
                cutVelocity.normalize();
                cutVelocity *= corpseCut ? 110.f : (250.f * lengthScale);
                const float spinScale = corpseCut ? 0.40f : 1.f;
                for (int axis = 0; axis < 3; ++axis)
                    headAngularImpulse[axis] = Misc::Rng::deviate(0.f, 100000.f, mPrng) * torqueScale * spinScale;
            }
            // A zero direction restores a saved cut without launching the corpse again.
            if (!mPhysics->detachNpcRagdollHead(ptr, cutVelocity, headAngularImpulse, corpseCut,
                    source == CutSource::Restore))
            {
                animation->setHeadSevered(false);
                return false;
            }
        }
        catch (...)
        {
            animation->setHeadSevered(false);
            throw;
        }
        if (freshCut)
        {
            // Emit only after a fresh successful geometry/physics transaction.
            // Zero-direction save restores and already-detached retries bypass
            // this path; neither can produce another wound burst.
            try
            {
                if (Settings::game().mBrutalEnabled && Settings::game().mBrutalDeathVoiceInterrupt)
                {
                    ptr.getClass().getCreatureStats(ptr).mBrutalDeferredDeathVoiceTicks = 0;
                    MWBase::Environment::get().getSoundManager()->stopSay(ptr);
                }
                if (Settings::game().mBrutalEnabled && Settings::game().mBrutalCombatSounds)
                    MWBase::Environment::get().getSoundManager()->playSound3D(
                        ptr, ESM::RefId::stringRefId("Brutal Dismember"), 1.f, 1.f);
                const float bloodScale = corpseCut ? (1.f / 3.f) : 1.f;
                animation->startCutBloodFlow(bloodScale);
                const auto surfaces = animation->getDecapitationSurfacesForAudit();
                if (surfaces.count("lowerCenter") && surfaces.count("lowerNormal")
                    && surfaces.count("upperCenter") && surfaces.count("upperNormal"))
                    mRendering->spawnBrutalDecapitation(surfaces.at("lowerCenter"), surfaces.at("lowerNormal"),
                        surfaces.at("upperCenter"), surfaces.at("upperNormal"), cutVelocity, bloodScale);
            }
            catch (const std::exception& error)
            {
                // A cosmetic resource failure must never roll back an already
                // detached physical head or restore the intact render model.
                Log(Debug::Warning) << "Could not emit decapitation blood: " << error.what();
            }
        }
        return true;
    }

    std::string World::getNpcBisectionPoseData(const Ptr& ptr) const
    { return mPhysics->getNpcBisectionPoseData(ptr); }

    bool World::startNpcBisection(const Ptr& ptr, const osg::Vec3f& kick, const osg::Vec3f& cutDirection,
        const std::string& savedPose, CutSource source)
    {
        const bool corpseCut = source == CutSource::Corpse;
        if (!Settings::game().mBrutalRagdoll || !Settings::game().mBrutalDismemberment) return false;
        const bool freshCut = source != CutSource::Restore && savedPose.empty() && cutDirection.length2() > 1e-6f;
        const osg::Vec3f initialKick = savedPose.empty() ? kick : osg::Vec3f();
        if (!ptr.getClass().isActor() || ptr == getPlayerPtr() || !ptr.isInCell()
            || !ptr.getRefData().isEnabled() || !ptr.getRefData().getBaseNode()
            || !ptr.getClass().getCreatureStats(ptr).isDead()) return false;
        auto* animation = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(ptr));
        if (!animation) return false;
        const auto caps = MWPhysics::classifyDismemberment(ptr, animation,
            source == CutSource::Restore ? MWPhysics::CutUse::Rebuild : MWPhysics::CutUse::New);
        if (!caps.allowed || !caps.canBisect) return false;
        if (!animation->setTorsoSevered(true))
        {
            if (!mPhysics->hasRagdoll(ptr))
                startNpcRagdoll(ptr, initialKick, std::nullopt, {}, !freshCut);
            return false;
        }
        osg::Vec3f velocity;
        std::map<std::string, osg::Vec3f> surfaces;
        try
        {
            surfaces = animation->getBisectionSurfacesForAudit();
            if (mPhysics->getNpcRagdollStatus(ptr).mTorsoDetached)
                return true;
            if (!mPhysics->hasRagdoll(ptr)
                && !startNpcRagdoll(ptr, initialKick, std::nullopt, {}, !freshCut))
            { animation->setTorsoSevered(false); return false; }
            osg::Vec3f separation;
            if (freshCut)
            {
                velocity = cutDirection;
                velocity.normalize();
                velocity *= corpseCut ? 90.f : (250.f * 1.84265547703229f);
                if (surfaces.count("lowerNormal"))
                    separation = surfaces.at("lowerNormal") * (corpseCut ? 55.f : 90.f);
            }
            if (!mPhysics->detachNpcRagdollTorso(ptr, velocity, separation, savedPose, corpseCut))
            { animation->setTorsoSevered(false); return false; }
        }
        catch (...)
        {
            if (!mPhysics->getNpcRagdollStatus(ptr).mTorsoDetached)
                animation->setTorsoSevered(false);
            throw;
        }
        if (freshCut)
            try
            {
                if (Settings::game().mBrutalEnabled && Settings::game().mBrutalCombatSounds)
                    MWBase::Environment::get().getSoundManager()->playSound3D(
                        ptr, ESM::RefId::stringRefId("Brutal Dismember"), 1.f, 1.f);
                const float bloodScale = corpseCut ? (1.f / 3.f) : 1.f;
                animation->startBisectionBloodFlow(bloodScale);
                if (surfaces.count("lowerCenter") && surfaces.count("lowerNormal")
                    && surfaces.count("upperCenter") && surfaces.count("upperNormal"))
                    mRendering->spawnBrutalDecapitation(surfaces.at("lowerCenter"), surfaces.at("lowerNormal"),
                        surfaces.at("upperCenter"), surfaces.at("upperNormal"), velocity, bloodScale);
            }
            catch (const std::exception& error)
            { Log(Debug::Warning) << "Could not emit bisection blood: " << error.what(); }
        return true;
    }

    std::pair<std::string, std::string> World::getNpcLimbSeveringPoseData(const Ptr& ptr) const
    { return mPhysics->getNpcLimbSeveringPoseData(ptr); }

    std::string World::getNpcRagdollPoseData(const Ptr& ptr) const
    {
        return mPhysics ? mPhysics->getNpcRagdollPoseData(ptr) : std::string{};
    }

    RagdollStatus World::getNpcRagdollStatus(const Ptr& ptr) const
    {
        return mPhysics->getNpcRagdollStatus(ptr);
    }

    bool World::startNpcLimbSevering(const Ptr& ptr, unsigned mask, const osg::Vec3f& kick,
        const osg::Vec3f& cutDirection, const std::string& savedPose, CutSource source, std::string_view bonePose)
    {
        const bool corpseCut = source == CutSource::Corpse;
        if (!Settings::game().mBrutalRagdoll || !Settings::game().mBrutalDismemberment) return false;
        if (!mask || (mask & ~15u) || !ptr.getClass().isActor() || ptr == getPlayerPtr()
            || !ptr.isInCell() || !ptr.getRefData().isEnabled() || !ptr.getRefData().getBaseNode()
            || !ptr.getClass().getCreatureStats(ptr).isDead()) return false;
        auto* animation = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(ptr));
        if (!animation) return false;
        const auto caps = MWPhysics::classifyDismemberment(ptr, animation,
            source == CutSource::Restore ? MWPhysics::CutUse::Rebuild : MWPhysics::CutUse::New);
        const unsigned physicalMask = mPhysics->getNpcRagdollStatus(ptr).mLimbsMask;
        const unsigned newMask = mask & ~physicalMask;
        if (!caps.allowed || (newMask & ~caps.mask()))
            return false;
        mask |= physicalMask;
        if (!newMask)
            return animation->setLimbsSevered(mask);
        const unsigned previousMask = animation->getSeveredLimbsMask();
        const bool fresh = source != CutSource::Restore && savedPose.empty() && cutDirection.length2() > 1e-6f;
        const osg::Vec3f initialKick = savedPose.empty() ? kick : osg::Vec3f();
        if (!animation->setLimbsSevered(mask))
        {
            if (!mPhysics->hasRagdoll(ptr))
                startNpcRagdoll(ptr, initialKick, std::nullopt, {}, !fresh);
            return false;
        }
        osg::Vec3f velocity;
        try
        {
            // LSP1/2 predate the separate connected assembly pose. Recover
            // the creature's spine and hip pivots from its companion RGB1.
            const bool legacy = ptr.getType() == ESM::REC_CREA && !savedPose.empty() && !bonePose.empty();
            if (!mPhysics->hasRagdoll(ptr)
                && !startNpcRagdollImpl(ptr, initialKick, std::nullopt, legacy ? bonePose : std::string_view(),
                    !fresh, false, legacy ? mask : 0))
            { animation->setLimbsSevered(previousMask); return false; }
            if (fresh)
            {
                velocity = cutDirection;
                velocity.normalize();
                velocity *= 40.f;
            }
            if (!mPhysics->detachNpcRagdollLimbs(ptr, mask, velocity, savedPose, bonePose))
            { animation->setLimbsSevered(previousMask); return false; }
        }
        catch (...)
        {
            if (mPhysics->getNpcRagdollStatus(ptr).mLimbsMask != mask) animation->setLimbsSevered(previousMask);
            throw;
        }
        if (fresh)
            try
            {
                if (Settings::game().mBrutalEnabled && Settings::game().mBrutalCombatSounds)
                    MWBase::Environment::get().getSoundManager()->playSound3D(
                        ptr, ESM::RefId::stringRefId("Brutal Dismember"), 1.f, 1.f);
                const float bloodScale = corpseCut ? (1.f / 3.f) : 1.f;
                animation->startLimbSeveringBloodFlow(bloodScale);
                const auto surfaces = animation->getLimbSeveringSurfacesForAudit();
                for (const auto& [bit, prefix] : std::array<std::pair<unsigned, std::string>, 4>{{
                    {1u,"leftLeg"}, {2u,"rightLeg"}, {4u,"leftArm"}, {8u,"rightArm"}}})
                {
                    if (!(newMask & bit)) continue;
                    if (surfaces.count(prefix+"StumpCenter") && surfaces.count(prefix+"StumpNormal")
                        && surfaces.count(prefix+"FragmentCenter") && surfaces.count(prefix+"FragmentNormal"))
                        mRendering->spawnBrutalDecapitation(surfaces.at(prefix+"StumpCenter"),
                            surfaces.at(prefix+"StumpNormal"), surfaces.at(prefix+"FragmentCenter"),
                            surfaces.at(prefix+"FragmentNormal"), velocity, bloodScale);
                }
            }
            catch (const std::exception& error)
            { Log(Debug::Warning) << "Could not emit severed-limb blood: " << error.what(); }
        return true;
    }

    bool World::throwPlayer(const Ptr& attacker, const osg::Vec3f& velocity)
    {
        return mPhysics->throwPlayer(attacker, velocity);
    }

    bool World::applyNpcKick(const Ptr& ptr, const osg::Vec3f& kick, const Ptr& attacker, bool knockDown,
        bool slideTrip, const std::optional<osg::Vec3f>& impactPoint)
    {
        if (MWMechanics::isPairedHitProtected(ptr))
            return false;
        return mPhysics->applyNpcKick(ptr, kick, attacker, false, knockDown, slideTrip, impactPoint);
    }
    bool World::applyNpcMeleeLedgePush(const Ptr& ptr, const osg::Vec3f& velocity, const Ptr& attacker)
    {
        if (ptr.isEmpty() || !ptr.getClass().isActor() || MWMechanics::isPairedHitProtected(ptr))
            return false;
        return mPhysics->applyNpcMeleeLedgePush(ptr, velocity, attacker);
    }
    int World::getNpcKickHazardBehind(const Ptr& ptr, const osg::Vec3f& direction) const
    {
        if (ptr.isEmpty() || !ptr.getClass().isActor() || MWMechanics::isPairedHitProtected(ptr))
            return 0;
        return mPhysics->getNpcKickHazardBehind(ptr, direction);
    }

    bool World::applyNpcSuperKick(const Ptr& ptr, const osg::Vec3f& kick, const Ptr& attacker, std::uint64_t kickId,
        const std::optional<osg::Vec3f>& impactPoint)
    {
        if (MWMechanics::isPairedHitProtected(ptr))
            return false;
        return mPhysics->applyNpcSuperKick(ptr, kick, attacker, kickId, impactPoint);
    }

    struct World::StrikeContact
    {
        enum class Kind { None, Actor, Ragdoll, Loose, Furniture, Wall };

        Kind mKind = Kind::None;
        float mFraction = 2.f;
        Ptr mTarget;
        osg::Vec3f mPoint;
        std::size_t mPart = 0;
        bool mHead = false;
    };

    struct World::StrikePath
    {
        osg::Vec3f mFrom, mTo;
        osg::Vec3f mVelocity; // World-space motion of the boot or shield, without sweep padding.
        osg::Vec3f mActorExtension{}; // Forward allowance at full leg extension for actors.
        osg::Vec3f mPropExtension{}; // Forward allowance at full leg extension for crates/furniture/props/ragdolls.
        float mSoleDrop = 0.f; // Extra downward sole reach for prone bodies/low actors on slopes (never hits floor).
    };

    // Share coarse bounds across all paths and contacts of this frame.
    struct World::StrikeItems
    {
        std::span<const StrikePath> mPaths;
        std::vector<ConstPtr> mIgnore;
        std::vector<std::pair<Ptr, osg::BoundingBox>> mNearby;
        bool mReady = false;
        bool mCheckActors = true;
        osg::Vec3f mActorExtension{};
        osg::Vec3f mPropExtension{};
        float mSoleDrop = 0.f;
    };

    World::StrikeContact World::sweepPlayerStrike(const Ptr& player, const osg::Vec3f& origin,
        const osg::Vec3f& from, const osg::Vec3f& to, float radius, bool ragdolls, bool props,
        StrikeItems& items) const
    {
        if (auto* sweepDebug = mRendering ? mRendering->getWeaponSweepDebug() : nullptr;
            sweepDebug && sweepDebug->isEnabled())
            sweepDebug->recordKickBootCollider(from, to, radius, items.mSoleDrop);
        const osg::Vec3f rawDelta = to - from;
        const auto fractionAlongRaw = [&](const MWPhysics::RayCastingResult& hit) {
            // Jolt reports the point on the target. Reconstruct the centre of
            // the sphere at impact to compare it with the other sweeps.
            const osg::Vec3f center = hit.mHitPos + hit.mHitNormal * radius;
            return ((center - from) * rawDelta) / std::max(rawDelta.length2(), 1e-8f);
        };

        const auto hasStaticLos = [&](const osg::Vec3f& targetPt, const Ptr& targetObj) {
            const osg::Vec3f delta = targetPt - origin;
            const float dist = delta.length();
            if (dist <= 3.f)
                return true;
            const osg::Vec3f dest = origin + delta * ((dist - std::min(dist * 0.12f, 2.5f)) / dist);
            items.mIgnore.push_back(targetObj);
            const auto hit = mPhysics->castRay(origin, dest, items.mIgnore, {}, MWPhysics::Layers::SCENERY);
            items.mIgnore.pop_back();
            if (!hit.mHit || hit.mHitObject == targetObj)
                return true;
            if (!hit.mHitObject.isEmpty() && mPhysics->canHoldObject(hit.mHitObject)
                && !hit.mHitObject.getClass().isActor() && getSceneryMass(hit.mHitObject) == 0.f)
                return true;
            return false;
        };

        const Ptr held = mPhysics->getHeldObject();
        const std::array<MWWorld::ConstPtr, 1> ignorePlayer{ player };

        // 1. Living actors along the strike path.
        bool hasActor = false;
        float fracActor = 2.f;
        Ptr actorTarget;
        osg::Vec3f actorContact;
        if (items.mCheckActors)
        {
            auto hit = mPhysics->castSphere(from, to + items.mActorExtension, radius,
                MWPhysics::Layers::ACTOR, 0xff, ignorePlayer);
            if (!hit.mHit && items.mSoleDrop > 0.f)
            {
                const osg::Vec3f drop(0.f, 0.f, -items.mSoleDrop);
                hit = mPhysics->castSphere(from + drop, to + drop, radius,
                    MWPhysics::Layers::ACTOR, 0xff, ignorePlayer);
            }
            if (hit.mHit && !hit.mHitObject.isEmpty() && hit.mHitObject != player
                && hit.mHitObject.getClass().isActor()
                && !hit.mHitObject.getClass().getCreatureStats(hit.mHitObject).isDead()
                && !MWMechanics::isPairedHitProtected(hit.mHitObject)
                && hasStaticLos(hit.mHitPos, hit.mHitObject))
            {
                hasActor = true;
                actorTarget = hit.mHitObject;
                actorContact = hit.mHitPos;
                // Keep fractions past 1.f unclamped so a wall before the end of
                // the segment still beats an actor hit inside mActorExtension.
                fracActor = std::max(0.f, fractionAlongRaw(hit));
            }
        }

        // 2. Ragdolls (corpses, severed heads, living ragdolls) via true 3D Jolt sphere sweep.
        bool hasRagdoll = false;
        float fracRagdoll = 2.f;
        Ptr ragdollTarget;
        std::size_t ragdollPart = 0;
        osg::Vec3f ragdollContact;
        bool ragdollHead = false;
        if (ragdolls && items.mCheckActors)
        {
            const osg::Vec3f ragTo = to + items.mPropExtension;
            float frac = mPhysics->sweepKickRagdoll(origin, from, ragTo, radius,
                ragdollTarget, ragdollPart, ragdollContact, ragdollHead);
            if (frac < 0.f && items.mSoleDrop > 0.f)
            {
                const osg::Vec3f drop(0.f, 0.f, -items.mSoleDrop);
                frac = mPhysics->sweepKickRagdoll(origin, from + drop, ragTo + drop, radius,
                    ragdollTarget, ragdollPart, ragdollContact, ragdollHead);
            }
            if (frac >= 0.f && !ragdollTarget.isEmpty())
            {
                hasRagdoll = true;
                fracRagdoll = frac;
            }
        }

        // 3. Jolt world, movable scenery, already-dynamic props, doors, walls, and floor.
        bool hasSceneryProp = false;
        float fracSceneryProp = 2.f;
        Ptr sceneryPropTarget;
        osg::Vec3f sceneryPropContact;
        bool sceneryPropIsFurniture = false;

        bool hasWall = false;
        float fracWall = 2.f;
        osg::Vec3f wallContact;

        {
            const osg::Vec3f propTo = to + items.mPropExtension;
            const auto hit = mPhysics->castSphereIgnoringFloor(from, propTo, radius,
                MWPhysics::Layers::SCENERY | MWPhysics::Layers::DYNAMIC_WORLD, 0xff, items.mIgnore);
            if (hit.mHit)
            {
                const float rawFrac = std::max(0.f, fractionAlongRaw(hit));
                const Ptr obj = hit.mHitObject;
                const bool isDynamicItem = !obj.isEmpty() && obj != held && props
                    && (obj.getClass().isItem(obj) || obj.getType() == ESM::REC_LIGH) && mPhysics->canHoldObject(obj);
                const bool isMovableScenery = !obj.isEmpty() && obj != held && props
                    && !isDynamicItem && getSceneryMass(obj) > 0.f;
                if (isDynamicItem || isMovableScenery)
                {
                    hasSceneryProp = true;
                    fracSceneryProp = rawFrac;
                    sceneryPropTarget = obj;
                    sceneryPropContact = hit.mHitPos;
                    sceneryPropIsFurniture = isMovableScenery;
                }
                else if (rawFrac <= 1.05f)
                {
                    const bool isDoorOrCont = !obj.isEmpty()
                        && (obj.getType() == ESM::REC_DOOR || obj.getType() == ESM::REC_CONT);
                    const bool isWalkableTerrain = (hit.mCollisionGroup & MWPhysics::Layers::HEIGHTMAP) != 0
                        && hit.mHitNormal.z() >= 0.45f;
                    if (isDoorOrCont || (!isWalkableTerrain && hit.mHitNormal.z() < 0.75f))
                    {
                        hasWall = true;
                        fracWall = std::min(rawFrac, 1.f);
                        wallContact = hit.mHitPos;
                    }
                }
            }
        }

        // 4. Untouched active-cell loose inventory items (no Jolt body until first impulse).
        bool hasLoose = hasSceneryProp && !sceneryPropIsFurniture;
        float fracLoose = hasLoose ? fracSceneryProp : 2.f;
        Ptr looseTarget = hasLoose ? sceneryPropTarget : Ptr();
        osg::Vec3f looseContact = hasLoose ? sceneryPropContact : osg::Vec3f();
        if (props)
        {
            const osg::Vec3f seg = to - from;
            const osg::Vec3f pad(radius, radius, radius);
            constexpr float range = 115.f;
            constexpr float range2 = range * range;
            osg::Vec3f pathsMin(std::numeric_limits<float>::max(), std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max());
            osg::Vec3f pathsMax(std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest(),
                std::numeric_limits<float>::lowest());
            for (const auto& path : items.mPaths)
            {
                for (int axis = 0; axis < 3; ++axis)
                {
                    pathsMin[axis] = std::min(pathsMin[axis], path.mTo[axis]);
                    pathsMax[axis] = std::max(pathsMax[axis], path.mTo[axis]);
                }
            }
            const osg::Vec3f queryMin = pathsMin - osg::Vec3f(range, range, range);
            const osg::Vec3f queryMax = pathsMax + osg::Vec3f(range, range, range);
            const auto testItem = [&](const Ptr& item, const osg::BoundingBox& bounds) {
                const osg::Vec3f bmin = bounds._min - pad;
                const osg::Vec3f bmax = bounds._max + pad;
                float tMin = 0.f, tMax = 1.f;
                for (int axis = 0; axis < 3; ++axis)
                {
                    const float d = seg[axis];
                    if (std::abs(d) < 1e-6f)
                    {
                        if (from[axis] < bmin[axis] || from[axis] > bmax[axis])
                            return;
                    }
                    else
                    {
                        float t1 = (bmin[axis] - from[axis]) / d;
                        float t2 = (bmax[axis] - from[axis]) / d;
                        if (t1 > t2)
                            std::swap(t1, t2);
                        tMin = std::max(tMin, t1);
                        tMax = std::min(tMax, t2);
                        if (tMin > tMax)
                            return;
                    }
                }
                // Empty corners of the broad-phase box (e.g. at the neck of
                // a bottle) cannot receive an impulse. Active bodies have
                // already been swept in the world query.
                if (tMin >= fracLoose || mPhysics->getDynamicMass(item) > 0.f
                    || std::ranges::find(items.mIgnore, item) != items.mIgnore.end())
                    return;
                osg::Vec3f contact;
                const float fraction = mPhysics->sweepKickItem(item, from, to, radius, contact);
                if (fraction < 0.f || fraction >= fracLoose || !hasStaticLos(contact, item))
                    return;
                hasLoose = true;
                looseTarget = item;
                looseContact = contact;
                fracLoose = fraction;
            };
            const auto visitItem = [&](const Ptr& item) {
                if (item == held || item.getCellRef().getCount() <= 0 || !item.getRefData().isEnabled()
                    || !item.getRefData().getBaseNode())
                    return true;
                const osg::Vec3f approx = item.getRefData().getPosition().asVec3();
                if (approx.x() < queryMin.x() || approx.x() > queryMax.x()
                    || approx.y() < queryMin.y() || approx.y() > queryMax.y()
                    || approx.z() < queryMin.z() || approx.z() > queryMax.z())
                    return true;
                if (std::ranges::none_of(items.mPaths,
                        [&](const auto& path) { return (approx - path.mTo).length2() <= range2; }))
                    return true;
                if (!mPhysics->canHoldObject(item))
                    return true;
                const auto bounds = mRendering->getCullSafeBoundingBox(item);
                if (!bounds.valid())
                    return true;
                items.mNearby.emplace_back(item, bounds);
                return true;
            };
            if (!items.mReady)
            {
                constexpr float cellMargin = 256.f;
                const float cellSize = static_cast<float>(Constants::CellSizeInUnits);
                for (CellStore* cell : mWorldScene->getActiveCells())
                {
                    if (cell->isExterior())
                    {
                        const float cellMinX = static_cast<float>(cell->getCell()->getGridX()) * cellSize;
                        const float cellMinY = static_cast<float>(cell->getCell()->getGridY()) * cellSize;
                        if (pathsMax.x() + cellMargin < cellMinX || pathsMin.x() - cellMargin > cellMinX + cellSize
                            || pathsMax.y() + cellMargin < cellMinY || pathsMin.y() - cellMargin > cellMinY + cellSize)
                            continue;
                    }
                    cell->forEachType<ESM::Book>(visitItem);
                    cell->forEachType<ESM::Miscellaneous>(visitItem);
                    cell->forEachType<ESM::Potion>(visitItem);
                    cell->forEachType<ESM::Ingredient>(visitItem);
                    cell->forEachType<ESM::Apparatus>(visitItem);
                    cell->forEachType<ESM::Clothing>(visitItem);
                    cell->forEachType<ESM::Armor>(visitItem);
                    cell->forEachType<ESM::Weapon>(visitItem);
                    cell->forEachType<ESM::Lockpick>(visitItem);
                    cell->forEachType<ESM::Probe>(visitItem);
                    cell->forEachType<ESM::Repair>(visitItem);
                    cell->forEachType<ESM::Light>(visitItem);
                }
                items.mReady = true;
            }
            for (const auto& [item, bounds] : items.mNearby)
                if ((item.getRefData().getPosition().asVec3() - to).length2() <= range2)
                    testItem(item, bounds);
        }

        const bool hasFurniture = hasSceneryProp && sceneryPropIsFurniture;
        const float fracFurniture = hasFurniture ? fracSceneryProp : 2.f;

        // Pick earliest dynamic target (tie-break within 0.05 fraction: Actor > Ragdoll > LooseItem > Furniture).
        using Winner = StrikeContact::Kind;
        Winner winner = Winner::None;
        float bestScore = 2.f;
        float bestRawFrac = 2.f;
        auto consider = [&](Winner kind, bool valid, float frac, float bias) {
            if (!valid)
                return;
            const float score = frac + bias;
            if (winner == Winner::None || score < bestScore)
            {
                winner = kind;
                bestScore = score;
                bestRawFrac = frac;
            }
        };
        consider(Winner::Actor, hasActor, fracActor, -0.05f);
        consider(Winner::Ragdoll, hasRagdoll, fracRagdoll, -0.03f);
        consider(Winner::Loose, hasLoose, fracLoose, -0.01f);
        consider(Winner::Furniture, hasFurniture, fracFurniture, 0.f);

        if (hasWall && (winner == Winner::None || fracWall + 0.02f < bestRawFrac))
            return { Winner::Wall, fracWall, {}, wallContact };
        if (winner == Winner::Actor)
            return { winner, std::min(bestRawFrac, 1.f), actorTarget, actorContact };
        if (winner == Winner::Ragdoll)
            return { winner, bestRawFrac, ragdollTarget, ragdollContact, ragdollPart, ragdollHead };
        if (winner == Winner::Furniture)
            return { winner, bestRawFrac, sceneryPropTarget, sceneryPropContact };
        if (winner == Winner::Loose)
            return { winner, bestRawFrac, looseTarget, looseContact };
        return {};
    }

    bool World::executePlayerKickBootSweep(const PlayerKickSweepInput& input)
    {
        const Ptr player = getPlayerPtr();
        if (player.isEmpty() || !player.isInCell() || !mPhysics)
            return false;

        const osg::Vec3f rawDelta = input.mCurrBoot - input.mPrevBoot;
        const float yaw = player.getRefData().getPosition().rot[2];
        const osg::Vec3f aimHoriz(std::sin(yaw), std::cos(yaw), 0.f);
        const float along = rawDelta * aimHoriz;
        const float vert = rawDelta.z();
        const float dt = std::max(input.mDt, 1e-4f);
        const float speedAlong = along / dt;
        const float speedVert = vert / dt;
        const float totalSpeed = rawDelta.length() / dt;

        // The leg decelerates just before full extension. Keep the last
        // outward sample (including high-FPS frames up to the 0.375s brutal_kick peak)
        // without turning the return stroke, apex jitter, or sideways turns into a hit.
        const bool extending = input.mKickTime >= .22f && input.mKickTime <= .38f;
        const float minExtendingForward = std::max(2.f, totalSpeed * 0.20f);
        if (speedAlong <= 0.f || (!extending && speedAlong < 35.f)
            || (extending && (totalSpeed < 3.f || speedAlong < minExtendingForward)))
            return false;

        // Near the floor, lowering the heel is still part of the windup.
        // Test the forward stroke, including downward/rising transitions as the
        // leg extends over flat or gently sloped ground.
        const bool drivingForward = input.mKickTime >= 0.21f
            && speedVert <= 0.85f * speedAlong && speedVert >= -1.2f * speedAlong;
        if (input.mKickElevRad <= osg::DegreesToRadians(-57.f) && !drivingForward)
            return false;

        // Shallower swings can strike elevated objects on the way out.
        // Avoid hitting actors on the initial knee lift.
        const bool checkActors = input.mKickElevRad >= osg::DegreesToRadians(-40.f)
            || speedVert <= 0.f || drivingForward;
        if (!input.mDynamicProps && !checkActors)
            return false;

        const auto* baseNode = player.getRefData().getBaseNode();
        const float heightScale = baseNode ? std::clamp(baseNode->getScale().z(), 0.7f, 1.4f) : 1.f;

        // The boot sample is halfway between ankle and toe. Allow generous
        // forward/vertical collider forgiveness on low floor kicks so prone
        // bodies and floor props connect reliably without distorting leg/pelvis
        // anatomy, while keeping lateral width tight enough to miss beside-boot props.
        const float extension = std::clamp((input.mKickTime - 0.18f) / 0.09f, 0.f, 1.f);
        const float downward = std::clamp(
            (-input.mKickElevRad - osg::DegreesToRadians(15.f)) / osg::DegreesToRadians(35.f), 0.f, 1.f);
        const float groundExtra = std::clamp(
            (-input.mKickElevRad - osg::DegreesToRadians(40.f)) / osg::DegreesToRadians(12.f), 0.f, 1.f);
        const float bootRadius = 8.5f * heightScale;
        const float toeReach = (8.f + 4.f * downward + 11.f * groundExtra) * heightScale * extension;
        const float soleDrop = 10.f * groundExtra * heightScale;
        // Phase in the last part of the toe only as the knee straightens.
        // Keep level actor reach and steep ground sweeps bounded while bridging
        // the mid-low crate/furniture angle band (-30..-48 deg).
        const float drive = std::clamp((input.mKickTime - .23f) / .065f, 0.f, 1.f);
        const float level = std::clamp((input.mKickElevRad + osg::DegreesToRadians(48.f))
            / osg::DegreesToRadians(48.f), 0.f, 1.f);
        const float propLevel = std::clamp((input.mKickElevRad + osg::DegreesToRadians(52.f))
            / osg::DegreesToRadians(22.f), 0.f, 1.f);
        const osg::Vec3f extra = aimHoriz * (12.f * heightScale * drive * level);
        const osg::Vec3f propExtra = aimHoriz * (10.f * heightScale * drive * propLevel);
        const StrikePath path{ input.mPrevBoot, input.mCurrBoot + aimHoriz * toeReach, rawDelta / dt, extra, propExtra, soleDrop };
        return processPlayerStrike(player, input.mHipWorld, std::span(&path, 1), bootRadius, input,
            false, checkActors);
    }

    bool World::processPlayerStrike(const Ptr& player, const osg::Vec3f& origin, std::span<const StrikePath> paths,
        float radius, const PlayerKickSweepInput& input, bool bash, bool checkActors)
    {
        using Kind = StrikeContact::Kind;
        auto& contacts = bash ? mPlayer->mShieldBash->mContacts : mPlayer->mKickContacts;
        StrikeItems items{ paths, { player }, {} };
        for (const auto& id : contacts.mProps)
            if (const auto item = mWorldModel.getPtr(id); !item.isEmpty())
                items.mIgnore.push_back(item);

        // A prop absorbs one impulse. Continue this segment and subsequent
        // frames, without repeating combat damage or the Lua action result.
        bool struck = false;
        while (true)
        {
            items.mCheckActors = checkActors && !contacts.mHitActor;
            StrikeContact first;
            osg::Vec3f velocity;
            for (const auto& path : paths)
            {
                items.mSoleDrop = path.mSoleDrop;
                items.mActorExtension = path.mActorExtension;
                items.mPropExtension = path.mPropExtension;
                const auto hit = sweepPlayerStrike(player, origin, path.mFrom, path.mTo, radius,
                    input.mRagdollEnabled, input.mDynamicProps, items);
                if (contacts.mResolved && hit.mKind == Kind::Wall)
                    continue;
                if (hit.mFraction < first.mFraction)
                {
                    first = hit;
                    velocity = path.mVelocity;
                }
            }
            if (first.mKind == Kind::None)
                break;

            const bool prop = first.mKind == Kind::Furniture || first.mKind == Kind::Loose;
            if (prop)
            {
                if (std::ranges::find(items.mIgnore, first.mTarget) != items.mIgnore.end())
                    break;
                items.mIgnore.push_back(first.mTarget);
            }
            else if (first.mKind == Kind::Actor || first.mKind == Kind::Ragdoll)
                contacts.mHitActor = true;

            const float speed = velocity.normalize();
            if (!resolvePlayerStrike(player, first, velocity, speed, input, bash, contacts.mResolved))
                continue;
            contacts.mResolved = true;
            struck = true;
            if (prop)
            {
                mWorldModel.registerPtr(first.mTarget);
                contacts.mProps.push_back(first.mTarget.getCellRef().getRefNum());
            }
            if (!input.mDynamicProps)
                break;
        }
        return struck;
    }

    void World::updatePlayerShieldBash(MWRender::NpcAnimation& animation)
    {
        auto& pending = mPlayer->mShieldBash;
        if (!pending || mTimeManager->isPaused())
            return;

        const Ptr player = getPlayerPtr();
        const auto& stats = player.getClass().getCreatureStats(player);
        const auto& inventory = player.getClass().getInventoryStore(player);
        const auto shield = inventory.getSlot(InventoryStore::Slot_CarriedLeft);
        const float time = animation.getCurrentTime("brutal_shieldbash");
        if (time < 0.f || time < pending->mPreviousTime || stats.isDead() || stats.isParalyzed()
            || stats.getKnockedDown() || stats.mBrutalClinchActive || stats.mBrutalCarryingObject
            || isSwimming(player) || shield == inventory.end() || shield->getType() != ESM::REC_ARMO
            || shield->getCellRef().getRefId() != pending->mShield)
        {
            pending.reset();
            return;
        }

        // The authored thrust follows the chamber at 0.15 s and ends at the 0.30 s impact.
        // Use animation time so the same window applies during slow motion.
        if (time < 0.1f || time == pending->mPreviousTime)
            return;
        const bool expiredBash = time > 0.38f;
        const auto finishExpiredBash = [&] {
            if (!pending->mContacts.mResolved)
                MWBase::Environment::get().getLuaManager()->playerKickResolved(
                    player, "bash-miss", {}, {}, {}, 0, false, false);
            pending.reset();
        };
        if (expiredBash && (pending->mPreviousTime < 0.1f || pending->mPreviousTime > 0.38f
                || pending->mContacts.mResolved))
        {
            finishExpiredBash();
            return;
        }

        const auto& pose = player.getRefData().getPosition();
        const osg::Vec3f position = pose.asVec3();
        const osg::Vec3f horizontal(std::sin(pose.rot[2]), std::cos(pose.rot[2]), 0.f);
        const float pitch = pose.rot[0];
        const osg::Vec3f forward = horizontal * std::cos(pitch) - osg::Vec3f(0, 0, std::sin(pitch));
        const osg::Vec3f up = horizontal * std::sin(pitch) + osg::Vec3f(0, 0, std::cos(pitch));

        // Use the same projected mesh as projectile blocking. Track the leading surface
        // across the face and both edges of each shield.
        auto triangles = animation.getProjectileShieldTriangles();
        if (triangles.empty())
        {
            if (expiredBash)
                finishExpiredBash();
            return;
        }
        const osg::Vec3f right(horizontal.y(), -horizontal.x(), 0.f);
        float low = std::numeric_limits<float>::max(), high = std::numeric_limits<float>::lowest();
        float left = low, rightmost = high;
        for (const auto& triangle : triangles)
            for (const auto& vertex : triangle)
            {
                const float x = (vertex - position) * right;
                left = std::min(left, x);
                rightmost = std::max(rightmost, x);
                const float h = (vertex - position) * up;
                low = std::min(low, h);
                high = std::max(high, h);
            }
        if (!(high > low))
        {
            if (expiredBash)
                finishExpiredBash();
            return;
        }

        const float radius = std::clamp((high - low) / 5.f, 4.f, 12.f);
        const float dt = time - pending->mPreviousTime;
        const auto movement = position - pending->mPreviousPosition;
        if (time >= 0.15f && dt > 0.f && movement.length2() < 220.f * 220.f
            && pending->mPreviousTriangles.size() == triangles.size())
        {
            std::array<StrikePath, 9> paths;
            std::size_t count = 0;
            for (std::size_t i = 0; i < paths.size(); ++i)
            {
                const float height = low + (high - low) * (i % 3 + 0.5f) / 3.f;
                const float x = left + (rightmost - left) * (i / 3 + 0.5f) / 3.f;
                float best = std::numeric_limits<float>::lowest();
                osg::Vec3f from, to;
                for (std::size_t t = 0; t < triangles.size(); ++t)
                {
                    for (std::size_t v = 0; v < triangles[t].size(); ++v)
                    {
                        const auto& vertex = triangles[t][v];
                        const osg::Vec3f rel = vertex - position;
                        const float distance = rel * up - height;
                        const float across = rel * right - x;
                        const float score = rel * forward - (distance * distance + across * across) / radius;
                        if (score > best)
                        {
                            best = score;
                            // Follow the same vertex across both poses. Switching
                            // the leading vertex must never create velocity.
                            from = pending->mPreviousTriangles[t][v];
                            to = vertex;
                        }
                    }
                }
                const auto delta = to - from;
                if ((delta - movement) * forward <= 10.f * dt || delta.length2() < 1e-8f)
                    continue;
                const auto inset = forward * (radius * 0.4f);
                const auto end = to - inset;
                const auto active = std::span(paths).first(count);
                if (std::ranges::none_of(active, [&](const StrikePath& path) { return path.mTo == end; }))
                    paths[count++] = { from - inset, end, delta / dt };
            }
            if (count > 0)
            {
                PlayerKickSweepInput input;
                input.mPushSpeed = pending->mPushSpeed;
                input.mRagdollKickSpeed = pending->mPushSpeed;
                input.mCombatSounds = false; // The player script selects wood or metal.
                input.mRagdollEnabled = pending->mRagdolls;
                input.mDynamicProps = pending->mDynamicProps;
                const osg::Vec3f origin = position + osg::Vec3f(0, 0, 88.f);
                processPlayerStrike(player, origin, std::span(paths).first(count), radius, input, true, true);
            }
        }
        if (expiredBash)
        {
            finishExpiredBash();
            return;
        }
        pending->mPreviousPosition = position;
        pending->mPreviousTriangles = std::move(triangles);
        pending->mPreviousTime = time;
    }

    bool World::resolvePlayerStrike(const Ptr& player, const StrikeContact& hit, const osg::Vec3f& direction,
        float speed, const PlayerKickSweepInput& input, bool bash, bool secondary)
    {
        using Winner = StrikeContact::Kind;
        const auto winner = hit.mKind;
        const auto& target = hit.mTarget;
        const auto& contact = hit.mPoint;
        MWBase::LuaManager* lua = MWBase::Environment::get().getLuaManager();
        MWBase::SoundManager* sndMgr = MWBase::Environment::get().getSoundManager();

        // Preserve the measured direction. Limit velocity spikes from long
        // frames and soften the effect of shield rotation on actor launches.
        const float impactSpeed = std::min(speed, 600.f);
        const float effectiveImpact = !bash ? std::max(impactSpeed, 240.f) : impactSpeed;
        const float strength = bash ? 1.8f * impactSpeed / (impactSpeed + 100.f) : effectiveImpact / 400.f;

        if (winner == Winner::Wall)
        {
            if (!secondary && input.mCombatSounds && sndMgr)
                sndMgr->playSound3D(contact, ESM::RefId::stringRefId("Brutal Kick Hit"), 1.f, 1.f);
            if (lua)
                lua->playerKickResolved(player, bash ? "bash-wall" : "wall", Ptr(), contact, direction, 0, false, false);
            return true;
        }

        if (winner == Winner::Actor)
        {
            bool superAccepted = false;
            if (!bash && input.mSuperKickId != 0)
            {
                const float superSpeed = std::min(input.mSuperKickSpeed * strength, 999.5f);
                const osg::Vec3f superVel = direction * superSpeed;
                superAccepted = applyNpcSuperKick(target, superVel, player, input.mSuperKickId, contact);
                if (superAccepted)
                {
                    if (lua)
                    {
                        lua->playerKickActorHit(player, target, contact, superVel,
                            input.mSuperKickHealthDamage, input.mFatigueDamage, true, true);
                        lua->playerKickResolved(player, "hit", target, contact, direction,
                            input.mSuperKickId, true, false, secondary);
                    }
                    return true;
                }
            }

            if (!bash && !input.mKickAlwaysRagdoll
                && MWMechanics::tryBlockPlayerKickWithShield(player, target, direction, contact))
            {
                if (lua && (!secondary || input.mSuperKickId != 0))
                    lua->playerKickResolved(player, "hit", target, contact, direction,
                        input.mSuperKickId, false, false, secondary);
                return true;
            }
            if (!bash && !input.mKickAlwaysRagdoll
                && MWMechanics::tryBraceCounterAgainstPlayerKick(player, target, direction, contact))
            {
                if (auto* anim = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(target)))
                    anim->addHitImpulse(contact, direction, -1, 1.0f, player.getRefData().getPosition().asVec3());
                if (lua && (!secondary || input.mSuperKickId != 0))
                    lua->playerKickResolved(player, "hit", target, contact, direction,
                        input.mSuperKickId, false, false, secondary);
                return true;
            }

            const auto& stats = target.getClass().getCreatureStats(target);
            bool fall = input.mKickAlwaysRagdoll
                || (stats.mBrutalNpcLeapDrop && !isOnGround(target));
            if (!fall && MWMechanics::isBrutalWoundedNpc(target))
                fall = Misc::Rng::rollClosedProbability(getPrng()) < 0.3f;

            const osg::Vec3f kickVel = direction * (input.mPushSpeed * strength);
            const bool ragdolled = applyNpcKick(target, kickVel, player, fall, false, contact);
            if (!ragdolled)
            {
                if (auto* anim = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(target)))
                    anim->addHitImpulse(contact, direction, -1, 1.35f, player.getRefData().getPosition().asVec3());
            }
            if (lua)
            {
                if (!bash)
                    lua->playerKickActorHit(player, target, contact, kickVel,
                        input.mHealthDamage, input.mFatigueDamage, false, ragdolled);
                if (!secondary || bash || input.mSuperKickId != 0)
                    lua->playerKickResolved(player, bash ? "bash-hit" : "hit", target, contact, direction,
                        input.mSuperKickId, false, false, secondary);
            }
            return true;
        }

        if (winner == Winner::Ragdoll)
        {
            const osg::Vec3f vel = direction * (input.mRagdollKickSpeed * strength);
            if (!mPhysics->applyNpcRagdollKickPart(target, hit.mPart, vel, contact))
                return false;
            if (lua)
            {
                lua->playerKickRagdollHit(target, hit.mHead, contact, direction, hit.mPart);
                if (!secondary)
                    lua->playerKickResolved(player, bash ? "bash-ragdoll" : (hit.mHead ? "ragdoll-head" : "ragdoll"),
                        target, contact, direction, 0, false, hit.mHead);
            }
            return true;
        }

        if (winner == Winner::Furniture || winner == Winner::Loose)
        {
            const bool furniture = winner == Winner::Furniture;
            const float weight = furniture ? 0.f : std::max(0.f, target.getClass().getWeight(target));
            float mass = furniture ? getSceneryMass(target) : mPhysics->getDynamicMass(target);
            if (!furniture && mass <= 0.f)
                mass = std::clamp(weight * 0.5f, 0.25f, 50.f);
            if (mass <= 0.f)
                return false;

            // J = (1 + restitution) * reduced mass * speed. The striking
            // mass includes the limb behind the boot or shield.
            const float effort = MWPhysics::propStrengthScale(player);
            const float strikingMass = (bash ? 9.f : furniture ? 25.f : 12.f) * effort;
            const float reducedMass = strikingMass * mass / (strikingMass + mass);
            constexpr float restitution = 0.25f;
            // A late contact near full extension still transfers the momentum
            // of the driver's body. Strength raises both effective mass and speed.
            const float strikeSpeed = !bash ? std::max(impactSpeed, furniture ? 460.f : 260.f) : impactSpeed;
            const float impulse = (1.f + restitution) * reducedMass * strikeSpeed * std::sqrt(effort);
            osg::Vec3f kickDir = direction;
            const float minKickZ = furniture ? 0.20f : 0.14f;
            if (kickDir.z() < minKickZ)
            {
                // A downward boot or shield strike against an item resting on the
                // ground glances it forward instead of pile-driving it into terrain.
                osg::Vec3f horiz(kickDir.x(), kickDir.y(), 0.f);
                if (horiz.normalize() < 1e-3f)
                {
                    const float yaw = player.getRefData().getPosition().rot[2];
                    horiz.set(std::sin(yaw), std::cos(yaw), 0.f);
                }
                kickDir = horiz + osg::Vec3f(0.f, 0.f, minKickZ);
                kickDir.normalize();
            }
            try
            {
                applyObjectImpulse(target, kickDir * impulse, mass, contact, player);
            }
            catch (const std::exception&)
            {
                return false;
            }
            if (!secondary && input.mCombatSounds && sndMgr)
                sndMgr->playSound3D(contact, ESM::RefId::stringRefId("Brutal Kick Hit"), 1.f, 1.f);
            if (!secondary && lua)
                lua->playerKickResolved(player, bash ? "bash-prop" : "prop", target, contact, direction, 0, false, false);
            return true;
        }

        return false;
    }
    std::map<std::string, double> World::getNpcSuperKickState(const Ptr& ptr) const
    { return mPhysics->getNpcSuperKickState(ptr); }
    std::vector<osg::Vec3f> World::getNpcRagdollDynamics(const Ptr& ptr) const
    { return mPhysics->getNpcRagdollDynamics(ptr); }

    bool World::isNpcGroundedRagdoll(const Ptr& ptr) const
    { return mPhysics->isNpcGroundedRagdoll(ptr); }

    MWWorld::RagdollState World::getNpcRagdollState(const Ptr& ptr) const
    {
        return mPhysics->getNpcRagdollState(ptr);
    }

    std::map<std::string, double> World::getNpcRagdollEnhancementState(const Ptr& ptr) const
    { return mPhysics->getNpcRagdollEnhancementState(ptr); }

    bool World::applyNpcRagdollImpact(const Ptr& ptr, std::size_t part, const osg::Vec3f& point,
        const osg::Vec3f& impulse, std::uint64_t id)
    { return mPhysics->applyNpcRagdollImpact(ptr, part, point, impulse, id); }

    bool World::applyNpcRagdollGroundFinisherImpulse(const Ptr& ptr, const osg::Vec3f& point,
        float strength, bool pullOut)
    {
        return mPhysics && mPhysics->applyNpcRagdollGroundFinisherImpulse(ptr, point, strength, pullOut);
    }

    bool World::applyMeleeRagdollHit(const Ptr& attacker, const Ptr& weapon, int attackType,
        float attackStrength, bool charged, bool weak, bool slashRight,
        const osg::Vec3f& origin, const osg::Vec3f& forward, float reach)
    {
        return mPhysics && mPhysics->applyMeleeRagdollHit(attacker, weapon, attackType, attackStrength,
            charged, weak, slashRight, origin, forward, reach);
    }

    bool World::applySingleMeleeRagdollHit(const Ptr& attacker, const Ptr& weapon, const Ptr& target,
        const osg::Vec3f& contactPoint, const osg::Vec3f& contactNormal, const osg::Vec3f& forward,
        int attackType, float attackStrength, bool charged, bool weak, bool slashRight,
        int contactPart, const MWMechanics::MeleeSweepHitInfo* sweepInfo)
    {
        return mPhysics && mPhysics->applySingleMeleeRagdollHit(attacker, weapon, target, contactPoint, contactNormal,
            forward, attackType, attackStrength, charged, weak, slashRight, contactPart, sweepInfo);
    }

    namespace
    {
        SurfaceMaterial meleeMaterial(const Ptr& target, const MWRender::RenderingManager::SurfaceResult& surface,
            SurfaceMaterial fallback)
        {
            // Paged scenery may supply only a texture. Never borrow a neighbouring object's material.
            const Ptr& struck = target.isEmpty() ? surface.mObject : target;
            if (struck.isEmpty())
            {
                if (!surface.mHit)
                    return classifySurface({}, {}, fallback);
                return classifySurface(surface.mTexture, {}, surface.mTerrain ? SurfaceMaterial::Earth : fallback);
            }
            const auto model = struck.getClass().getCorrectedModel(struck).value();
            const SurfaceMaterial defaultMaterial = struck.getClass().isDoor() ? SurfaceMaterial::Wood : fallback;
            if (!surface.mHit)
                return classifySurface({}, model, defaultMaterial);
            bool sameSurface = surface.mObject == struck;
            if (!sameSurface && surface.mObject.isEmpty() && !surface.mTerrain && struck.getType() == ESM::REC_STAT)
            {
                if (auto* rendering = MWBase::Environment::get().getWorld()->getRenderingManager())
                {
                    const auto bounds = rendering->getCullSafeBoundingBox(struck);
                    if (bounds.valid())
                    {
                        osg::BoundingBoxf expanded = bounds;
                        expanded.expandBy(bounds._min - osg::Vec3f(4.f, 4.f, 4.f));
                        expanded.expandBy(bounds._max + osg::Vec3f(4.f, 4.f, 4.f));
                        sameSurface = expanded.contains(surface.mPosition);
                    }
                }
            }
            const std::string_view texture = sameSurface ? std::string_view(surface.mTexture) : std::string_view();
            return classifySurface(texture, model, defaultMaterial);
        }

        bool playMeleeImpact(const osg::Vec3f& point, SurfaceMaterial material, float volume, float pitch)
        {
            if (!Settings::game().mBrutalEnabled || !Settings::game().mBrutalCombatSounds)
                return false;
            const bool soft = takesMissiles(material);
            const auto* sound = material == SurfaceMaterial::Metal ? "Brutal Sword Metal"
                : soft ? "Brutal Sword Wood" : "Brutal Sword Stone";
            MWBase::SoundManager* manager = MWBase::Environment::get().getSoundManager();
            if (!manager)
                return false;
            return manager->playSound3D(point, ESM::RefId::stringRefId(sound), volume, pitch)
                || manager->playSound3D(point, ESM::RefId::stringRefId(soft ? "Light Armor Hit" : "Heavy Armor Hit"),
                    volume, pitch);
        }
    }

    bool World::applySingleMeleePropHit(const Ptr& attacker, const Ptr& weapon, const Ptr& target,
        const osg::Vec3f& contactPoint, const osg::Vec3f& forward, int attackType,
        float attackStrength, bool charged, bool weak, bool slashRight)
    {
        if (!mPhysics || !Settings::game().mBrutalDynamicProps || attacker.isEmpty() || !attacker.isInCell()
            || target.isEmpty() || !target.isInCell() || !target.getRefData().isEnabled()
            || !target.getRefData().getBaseNode() || target == mPhysics->getHeldObject()
            || !contactPoint.valid() || !forward.valid())
            return false;
        const float sceneryMass = getSceneryMass(target);
        if (sceneryMass <= 0.f && !mPhysics->canHoldObject(target))
            return false;

        osg::Vec3f dir = forward;
        if (dir.normalize() < 1e-3f)
            return false;
        osg::Vec3f right = dir ^ osg::Vec3f(0.f, 0.f, 1.f);
        if (right.normalize() < 1e-3f)
        {
            const float yaw = attacker.getRefData().getPosition().rot[2];
            right.set(std::cos(yaw), -std::sin(yaw), 0.f);
        }
        osg::Vec3f horizForward(dir.x(), dir.y(), 0.f);
        if (horizForward.normalize() < 1e-3f)
        {
            const float yaw = attacker.getRefData().getPosition().rot[2];
            horizForward.set(std::sin(yaw), std::cos(yaw), 0.f);
        }

        const bool isSlash = attackType == ESM::Weapon::AT_Slash;
        const bool isChop = attackType == ESM::Weapon::AT_Chop;
        const float sideSign = slashRight ? -1.f : 1.f;
        osg::Vec3f pushDir;
        if (isSlash)
            pushDir = right * (sideSign * 0.76f) + horizForward * 0.62f;
        else if (isChop)
            pushDir = horizForward * 0.90f + right * 0.12f;
        else
            pushDir = dir;
        if (pushDir.normalize() < 1e-3f)
            pushDir = horizForward;
        if (!isSlash && !isChop && pushDir.z() < 0.08f)
        {
            pushDir.z() = 0.08f;
            pushDir.normalize();
        }

        float weapWeight = 2.f;
        if (!weapon.isEmpty() && weapon.getType() == ESM::REC_WEAP)
            weapWeight = std::clamp(weapon.get<ESM::Weapon>()->mBase->mData.mWeight, 1.f, 45.f);
        const float weightScale = std::clamp(0.75f + std::sqrt(weapWeight) * 0.16f, 0.85f, 1.85f);
        const float chargeScale = weak ? 0.45f
            : (charged ? 1.45f : (0.70f + 0.45f * std::clamp(attackStrength, 0.f, 1.f)));

        const float effort = attacker.getClass().isActor() ? MWPhysics::propStrengthScale(attacker) : 1.f;
        const float itemWeight
            = sceneryMass > 0.f ? sceneryMass * 2.f : std::max(0.f, target.getClass().getWeight(target));
        const float existingMass = mPhysics->getDynamicMass(target);
        const float mass = existingMass > 0.f ? existingMass : std::clamp(itemWeight * 0.5f, 0.25f, 50.f);
        const float speed = std::clamp(
            310.f * effort * weightScale * chargeScale / std::sqrt(1.f + itemWeight / 10.f), 130.f, 720.f);
        const float lift = std::clamp(speed * (isChop ? 0.34f : 0.28f), 50.f, 165.f);
        const osg::Vec3f impulse = sceneryMass > 0.f
            ? (pushDir + osg::Vec3f(0.f, 0.f, .12f))
                * std::min(sceneryMass * 380.f * effort, 1900.f * effort * weightScale * chargeScale)
            : (pushDir * speed + osg::Vec3f(0.f, 0.f, lift)) * mass;
        const osg::Vec3f contactOrigin = contactPoint - dir * 4.f;
        try
        {
            applyObjectImpulse(target, impulse, mass, contactOrigin, attacker);
        }
        catch (const std::exception&)
        {
            return false;
        }

        if (Settings::game().mBrutalCombatSounds)
        {
            const auto surface = mRendering->castRayForSurface(contactPoint - dir * 4.f, contactPoint + dir * 4.f);
            playMeleeImpact(contactPoint, meleeMaterial(target, surface, SurfaceMaterial::Wood), .72f,
                charged ? .92f : 1.04f);
        }
        return true;
    }

    bool World::applyMeleePropHit(const Ptr& attacker, const Ptr& weapon, int attackType,
        float attackStrength, bool charged, bool weak, bool slashRight,
        const osg::Vec3f& origin, const osg::Vec3f& forward, float reach)
    {
        if (!mPhysics || !Settings::game().mBrutalDynamicProps || attacker.isEmpty() || !attacker.isInCell()
            || !origin.valid() || !forward.valid() || reach <= 1.f)
            return false;

        osg::Vec3f dir = forward;
        if (dir.normalize() < 1e-3f)
            return false;
        osg::Vec3f right = dir ^ osg::Vec3f(0.f, 0.f, 1.f);
        if (right.normalize() < 1e-3f)
        {
            const float yaw = attacker.getRefData().getPosition().rot[2];
            right.set(std::cos(yaw), -std::sin(yaw), 0.f);
        }
        const osg::Vec3f up = right ^ dir;

        const Ptr held = mPhysics->getHeldObject();
        const float maxReach = reach + 12.f;

        // Check exact visual aim ray first so small/slender props right under the crosshair always register.
        const MWRender::RenderingManager::SurfaceResult centerSurface
            = mRendering->castRayForSurface(origin, origin + dir * maxReach);
        Ptr visualTarget;
        osg::Vec3f visualPoint;
        if (centerSurface.mHit && !centerSurface.mObject.isEmpty() && centerSurface.mObject != held
            && (mPhysics->canHoldObject(centerSurface.mObject) || getSceneryMass(centerSurface.mObject) > 0.f))
        {
            visualTarget = centerSurface.mObject;
            visualPoint = centerSurface.mPosition;
        }

        // Static-world LOS test: never strike props through walls, closed doors, or solid furniture.
        constexpr int staticMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR
            | MWPhysics::Layers::HEIGHTMAP;
        const auto hasStaticLos = [&](const Ptr& item, const osg::Vec3f& point) {
            if (item == visualTarget)
                return true;
            const osg::Vec3f delta = point - origin;
            const float dist = delta.length();
            if (dist <= 3.f)
                return true;
            const float trim = std::min(dist * 0.15f, 3.5f);
            const osg::Vec3f dest = origin + delta * ((dist - trim) / dist);
            const auto hit = mPhysics->castRay(origin, dest, { attacker, item }, {}, staticMask);
            if (!hit.mHit || hit.mHitObject == item)
                return true;
            // Allow striking through another loose dynamic prop (e.g. sweeping a row of cups/books).
            if (!hit.mHitObject.isEmpty() && mPhysics->canHoldObject(hit.mHitObject)
                && !hit.mHitObject.getClass().isActor() && getSceneryMass(hit.mHitObject) == 0.f)
                return true;
            return false;
        };

        struct PropCandidate
        {
            Ptr item;
            osg::Vec3f contactPoint;
            osg::Vec3f center;
            float along;
            float sortKey;
        };
        std::vector<PropCandidate> candidates;

        const osg::Vec3f searchCenter = origin + dir * (maxReach * 0.5f);
        const float searchRadius = maxReach * 0.75f + 48.f;
        const float searchRadius2 = searchRadius * searchRadius;
        const float cellPad = searchRadius + 120.f;
        const bool isSlash = attackType == ESM::Weapon::AT_Slash;
        const bool isChop = attackType == ESM::Weapon::AT_Chop;
        const float sideSign = slashRight ? -1.f : 1.f;

        const auto visit = [&](const Ptr& item) {
            if (item == held || item.getCellRef().getCount() <= 0 || !item.getRefData().isEnabled()
                || !item.getRefData().getBaseNode())
                return true;
            const osg::Vec3f approxPos = item.getRefData().getPosition().asVec3();
            if ((approxPos - searchCenter).length2() > searchRadius2 + 120.f * 120.f)
                return true;
            if (item != visualTarget && !mPhysics->canHoldObject(item))
                return true;
            const auto bounds = mRendering->getCullSafeBoundingBox(item);
            if (!bounds.valid())
                return true;
            const osg::Vec3f center = bounds.center();
            const osg::Vec3f half = (bounds._max - bounds._min) * 0.5f;
            const float radius = half.length();
            if ((center - searchCenter).length2() > (searchRadius + radius) * (searchRadius + radius))
                return true;

            // Find the point on the item's AABB nearest the aim ray (or exact visual hit).
            osg::Vec3f probe = center;
            if (item == visualTarget)
            {
                probe = visualPoint;
            }
            else
            {
                const float proj = std::clamp((center - origin) * dir, 0.f, maxReach);
                const osg::Vec3f rayPt = origin + dir * proj;
                for (int axis = 0; axis < 3; ++axis)
                    probe[axis] = std::clamp(rayPt[axis], bounds._min[axis], bounds._max[axis]);
            }

            const osg::Vec3f rel = probe - origin;
            const float along = rel * dir;
            if (along < 4.f || along > maxReach)
                return true;
            const float lat = rel * right;
            const float vert = rel * up;
            const float maxLat = isSlash ? std::max(24.f, along * 0.36f)
                : (isChop ? std::max(16.f, along * 0.22f) : std::max(14.f, along * 0.18f));
            const float maxVert = isSlash ? std::max(16.f, along * 0.24f)
                : (isChop ? std::max(24.f, along * 0.34f) : std::max(14.f, along * 0.18f));
            if (item != visualTarget && (std::abs(lat) > maxLat || std::abs(vert) > maxVert))
                return true;

            // Prioritize direct aim target first, then closeness / sweep order.
            float key = along + (std::abs(lat) + std::abs(vert)) * 0.6f;
            if (item == visualTarget)
                key -= 1000.f;
            else if (isSlash)
                key += lat * (-sideSign) * 0.25f;
            candidates.push_back({ item, probe, center, along, key });
            return true;
        };

        for (CellStore* cell : mWorldScene->getActiveCells())
        {
            if (cell->getCell()->isExterior())
            {
                const float minX = static_cast<float>(cell->getCell()->getGridX()) * Constants::CellSizeInUnits;
                const float minY = static_cast<float>(cell->getCell()->getGridY()) * Constants::CellSizeInUnits;
                const float maxX = minX + Constants::CellSizeInUnits;
                const float maxY = minY + Constants::CellSizeInUnits;
                if (searchCenter.x() + cellPad < minX || searchCenter.x() - cellPad > maxX
                    || searchCenter.y() + cellPad < minY || searchCenter.y() - cellPad > maxY)
                    continue;
            }
            cell->forEachType<ESM::Book>(visit);
            cell->forEachType<ESM::Miscellaneous>(visit);
            cell->forEachType<ESM::Potion>(visit);
            cell->forEachType<ESM::Ingredient>(visit);
            cell->forEachType<ESM::Apparatus>(visit);
            cell->forEachType<ESM::Clothing>(visit);
            cell->forEachType<ESM::Armor>(visit);
            cell->forEachType<ESM::Weapon>(visit);
            cell->forEachType<ESM::Lockpick>(visit);
            cell->forEachType<ESM::Probe>(visit);
            cell->forEachType<ESM::Repair>(visit);
            cell->forEachType<ESM::Light>(visit);
        }

        // Furniture is struck only by a direct, unobstructed hit. A sweep
        // through a cup should not automatically launch the supporting table.
        if (!visualTarget.isEmpty() && getSceneryMass(visualTarget) > 0.f)
            visit(visualTarget);
        if (candidates.empty())
            return false;

        std::sort(candidates.begin(), candidates.end(),
            [](const PropCandidate& a, const PropCandidate& b) { return a.sortKey < b.sortKey; });

        const std::size_t maxHits = isSlash ? 4u : 2u;
        std::vector<PropCandidate> visibleCandidates;
        visibleCandidates.reserve(maxHits);
        for (const auto& c : candidates)
        {
            if (hasStaticLos(c.item, c.contactPoint) || hasStaticLos(c.item, c.center))
            {
                visibleCandidates.push_back(c);
                if (visibleCandidates.size() >= maxHits)
                    break;
            }
        }
        if (visibleCandidates.empty())
            return false;
        candidates = std::move(visibleCandidates);

        osg::Vec3f horizForward(dir.x(), dir.y(), 0.f);
        if (horizForward.normalize() < 1e-3f)
        {
            const float yaw = attacker.getRefData().getPosition().rot[2];
            horizForward.set(std::sin(yaw), std::cos(yaw), 0.f);
        }
        osg::Vec3f pushDir;
        if (isSlash)
            pushDir = right * (sideSign * 0.76f) + horizForward * 0.62f;
        else if (isChop)
            pushDir = horizForward * 0.90f + right * 0.12f;
        else
            pushDir = dir;
        if (pushDir.normalize() < 1e-3f)
            pushDir = horizForward;
        if (!isSlash && !isChop && pushDir.z() < 0.08f)
        {
            pushDir.z() = 0.08f;
            pushDir.normalize();
        }

        float weapWeight = 2.f;
        if (!weapon.isEmpty() && weapon.getType() == ESM::REC_WEAP)
            weapWeight = std::clamp(weapon.get<ESM::Weapon>()->mBase->mData.mWeight, 1.f, 45.f);
        const float weightScale = std::clamp(0.75f + std::sqrt(weapWeight) * 0.16f, 0.85f, 1.85f);
        const float chargeScale = weak ? 0.45f
            : (charged ? 1.45f : (0.70f + 0.45f * std::clamp(attackStrength, 0.f, 1.f)));

        const float effort = attacker.getClass().isActor() ? MWPhysics::propStrengthScale(attacker) : 1.f;
        const PropCandidate* firstHit = nullptr;
        for (std::size_t idx = 0; idx < candidates.size(); ++idx)
        {
            const auto& c = candidates[idx];
            const float sceneryMass = getSceneryMass(c.item);
            const float itemWeight = sceneryMass > 0.f ? sceneryMass * 2.f : std::max(0.f, c.item.getClass().getWeight(c.item));
            const float existingMass = mPhysics->getDynamicMass(c.item);
            const float mass = existingMass > 0.f ? existingMass : std::clamp(itemWeight * 0.5f, 0.25f, 50.f);
            const float multiDecay = idx == 0 ? 1.f : std::max(0.65f, 1.f - 0.12f * float(idx));
            const float speed = std::clamp(
                310.f * effort * weightScale * chargeScale * multiDecay / std::sqrt(1.f + itemWeight / 10.f),
                130.f, 720.f);
            const float lift = std::clamp(speed * (isChop ? 0.34f : 0.28f), 50.f, 165.f);
            const osg::Vec3f impulse = sceneryMass > 0.f
                ? (pushDir + osg::Vec3f(0.f, 0.f, .12f))
                    * std::min(sceneryMass * 380.f * effort, 1900.f * effort * weightScale * chargeScale)
                : (pushDir * speed + osg::Vec3f(0.f, 0.f, lift)) * mass;
            // Slightly pull contact origin toward attacker so ObjectKick::apply computes a clean lever arm.
            const osg::Vec3f contactOrigin = c.contactPoint - dir * 4.f;
            try
            {
                applyObjectImpulse(c.item, impulse, mass, contactOrigin, attacker);
                if (!firstHit)
                    firstHit = &c;
            }
            catch (const std::exception&)
            {
            }
        }

        if (firstHit && Settings::game().mBrutalCombatSounds)
        {
            const auto material = meleeMaterial(firstHit->item, centerSurface, SurfaceMaterial::Wood);
            playMeleeImpact(firstHit->contactPoint, material, .72f, charged ? .92f : 1.04f);
        }
        return firstHit != nullptr;
    }

    Ptr World::kickNpcRagdoll(const osg::Vec3f& origin, const osg::Vec3f& forward, float reach, float minimumDot,
        const osg::Vec3f& velocity, bool& headHit, osg::Vec3f& hitPoint, std::size_t& hitPart)
    {
        return mPhysics->kickNpcRagdoll(origin, forward, reach, minimumDot, velocity, headHit, hitPoint, hitPart);
    }

    void World::sampleNpcRagdollAnimation(float duration)
    {
        mPhysics->sampleNpcRagdollAnimation(mTimeManager->isPaused() ? 0.f : duration);
    }

    void World::samplePlayerSwordWallContact(float duration, const osg::FrameStamp& frameStamp)
    {
        // Never run combat sweeps, mutate pose history, or fire hit callbacks while paused (C3).
        if (mTimeManager->isPaused())
            return;

        // The camera callback runs after the scene's UPDATE callbacks: both the evaluated
        // weapon and the final camera/FOV must be ready before testing visible contact.
        const float dt = duration;
        const auto player = mPlayer->getPlayer();
        auto* playerAnim = dynamic_cast<MWRender::NpcAnimation*>(getAnimation(player));
        if (playerAnim)
        {
            if (mPlayer->mShieldBash)
                updatePlayerShieldBash(*playerAnim);
            const bool blocked = playerAnim->sampleSwordWallContact(dt, frameStamp);
            playerAnim->finishSwordWallSweep(blocked);
            if (blocked)
            {
                const auto& contact = playerAnim->getSwordWallContactForAudit();
                // A close swing can cross the wall behind an inset door first.
                // Sample from the exposed face so the boards and iron straps of
                // the same door have distinct impacts, even on a return stroke.
                const auto surface = mRendering->castRayForSurface(
                    contact.position + contact.normal * 16.f, contact.position - contact.normal * 4.f);
                const bool door = surface.mHit && !surface.mObject.isEmpty() && surface.mObject.getClass().isDoor()
                    && (surface.mPosition - contact.position) * contact.normal >= 0.f
                    && surface.mNormal * contact.normal > 0.7f;
                const auto& point = door ? surface.mPosition : contact.position;
                const auto& normal = door ? surface.mNormal : contact.normal;
                const auto material = meleeMaterial(door ? surface.mObject : contact.target.ptrOrEmpty(),
                    surface, SurfaceMaterial::Stone);
                if (material == SurfaceMaterial::Stone || material == SurfaceMaterial::Metal)
                    spawnBrutalImpact("wall_sparks", point + normal * .6f, normal, 1.5f, false);
                playerAnim->recordSwordWallSound(
                    getSurfaceMaterialName(material), playMeleeImpact(point, material, 1.f, 1.f));
            }
        }

        // Unified swept weapon collision for actively swinging NPCs & armed creatures at ANY distance
        // via the active sweep registry (eliminates the 2048u split-brain cutoff and zero idle per-frame scans!).
        auto* sweepDebug = mRendering ? mRendering->getWeaponSweepDebug() : nullptr;
        const bool debugOn = sweepDebug && sweepDebug->isEnabled();
        if (Settings::game().mBrutalEnabled && Settings::game().mBrutalMeleeGeometry)
        {
            const auto activeAnims = MWRender::WeaponActorAnimation::snapshotActiveSweepAnimations();
            for (MWRender::WeaponActorAnimation* weaponAnim : activeAnims)
            {
                if (!weaponAnim || weaponAnim == playerAnim)
                    continue;
                if (!MWRender::WeaponActorAnimation::isActiveSweepAnimation(weaponAnim))
                    continue;
                weaponAnim->sampleActorWeaponSweep(dt, frameStamp);
            }

            // Only query nearby actors/props when 3D debug overlay is explicitly enabled (zero idle overhead when OFF!).
            if (debugOn && !player.isEmpty() && player.isInCell())
            {
                const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();
                // Slide foot/trip collider visualization when player is sliding
                const auto& pStats = player.getClass().getCreatureStats(player);
                if (pStats.mBrutalSlidePhase != 0)
                {
                    const float yaw = player.getRefData().getPosition().rot[2];
                    const osg::Vec3f fwd(std::sin(yaw), std::cos(yaw), 0.f);
                    sweepDebug->recordSlideFootCollider(playerPos, fwd, getHalfExtents(player, true),
                        pStats.mBrutalSlidePhase);
                }

                // Nearby actor colliders (hull + active guard shield), anatomical dismemberment zones, & idle weapons
                std::vector<MWWorld::Ptr> nearby;
                MWBase::Environment::get().getMechanicsManager()->getActorsInRange(playerPos, 450.f, nearby);
                for (const auto& actor : nearby)
                {
                    if (actor == player)
                        continue;
                    auto* anim = getAnimation(actor);
                    if (!anim)
                        continue;
                    const bool dead = actor.getClass().getCreatureStats(actor).isDead();
                    sweepDebug->recordActorCollider(
                        actor, anim, actor.getRefData().getPosition().asVec3(), getHalfExtents(actor, true), dead);
                    sweepDebug->recordActorAnatomicalZones(actor, anim);
                    if (dead)
                        continue;
                    auto* weaponAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(anim);
                    if (weaponAnim && !weaponAnim->hasActiveWeaponSweep())
                        weaponAnim->sampleActorWeaponSweep(dt, frameStamp);
                }

                // Nearby physical props & movable furniture colliders (cups, bottles, crates, barrels, cabinets)
                constexpr float propDebugRadius = 320.f;
                constexpr float propDebugRadius2 = propDebugRadius * propDebugRadius;
                std::size_t propBoxesDrawn = 0;
                constexpr std::size_t maxPropBoxes = 64;
                const auto visitDebugProp = [&](const Ptr& obj) {
                    if (propBoxesDrawn >= maxPropBoxes)
                        return false;
                    if (!obj.getRefData().isEnabled() || !obj.getRefData().getBaseNode())
                        return true;
                    if ((obj.getRefData().getPosition().asVec3() - playerPos).length2() > propDebugRadius2)
                        return true;
                    const float sceneryMass = getSceneryMass(obj);
                    const bool isFurniture = sceneryMass > 0.f;
                    if (!isFurniture && !canHoldObject(obj))
                        return true;
                    const auto bounds = mRendering->getCullSafeBoundingBox(obj);
                    if (bounds.valid())
                    {
                        sweepDebug->recordPropCollider(bounds, isFurniture);
                        ++propBoxesDrawn;
                    }
                    return true;
                };
                for (CellStore* cell : mWorldScene->getActiveCells())
                {
                    if (propBoxesDrawn >= maxPropBoxes)
                        break;
                    cell->forEachType<ESM::Book>(visitDebugProp);
                    cell->forEachType<ESM::Miscellaneous>(visitDebugProp);
                    cell->forEachType<ESM::Potion>(visitDebugProp);
                    cell->forEachType<ESM::Ingredient>(visitDebugProp);
                    cell->forEachType<ESM::Apparatus>(visitDebugProp);
                    cell->forEachType<ESM::Clothing>(visitDebugProp);
                    cell->forEachType<ESM::Armor>(visitDebugProp);
                    cell->forEachType<ESM::Weapon>(visitDebugProp);
                    cell->forEachType<ESM::Light>(visitDebugProp);
                    cell->forEachType<ESM::Container>(visitDebugProp);
                    cell->forEachType<ESM::Static>(visitDebugProp);
                }
            }
        }

        // Flush debug geometry right after this frame's sweeps/zones are recorded (zero 1-frame lag!).
        if (mRendering)
            mRendering->flushWeaponSweepDebug(dt);
    }
}
