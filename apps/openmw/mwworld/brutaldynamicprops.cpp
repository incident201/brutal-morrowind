#include "worldimp.hpp"
#include "worldbrutalinternal.hpp"

#include <algorithm>
#include <cmath>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <osg/BoundingBox>
#include <osg/BoundingSphere>
#include <osg/Math>
#include <osg/Matrixf>
#include <osg/Node>
#include <osg/Quat>
#include <osg/Vec3f>

#include <components/debug/debuglog.hpp>
#include <components/esm/util.hpp>
#include <components/esm3/cellref.hpp>
#include <components/esm3/loadcell.hpp>
#include <components/esm3/loadligh.hpp>
#include <components/esm3/releasedequipmentstate.hpp>
#include <components/misc/mathutil.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/inputmanager.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/windowmanager.hpp"

#include "../mwlua/localscripts.hpp"

#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"

#include "../mwphysics/actor.hpp"
#include "../mwphysics/joltlayers.hpp"
#include "../mwphysics/object.hpp"
#include "../mwphysics/physicssystem.hpp"
#include "../mwphysics/scenery.hpp"

#include "../mwrender/actoranimation.hpp"
#include "../mwrender/animation.hpp"
#include "../mwrender/camera.hpp"
#include "../mwrender/dynamicrigidbatcher.hpp"
#include "../mwrender/npcanimation.hpp"
#include "../mwrender/objects.hpp"
#include "../mwrender/renderingmanager.hpp"
#include "../mwrender/sackskin.hpp"
#include "../mwrender/vismask.hpp"

#include "actiontake.hpp"
#include "cellstore.hpp"
#include "class.hpp"
#include "containerstore.hpp"
#include "datetimemanager.hpp"
#include "manualref.hpp"
#include "player.hpp"
#include "projectilemanager.hpp"
#include "sceneryplacement.hpp"

namespace MWWorld
{
    int World::placePropAtCamera(const ESM::RefId& id, int count, float distance)
    {
        if (count <= 0)
            return 0;
        if (!(Settings::game().mBrutalDynamicProps || Settings::game().mBrutalObjectGrab))
            throw std::runtime_error("Brutal dynamic props are disabled");
        const MWWorld::Ptr player = getPlayerPtr();
        if (!player.isInCell())
            throw std::runtime_error("player not in a cell");

        MWWorld::ManualRef ref(mStore, id, 1);
        const MWWorld::ConstPtr sample = ref.getPtr();
        if (sample.getClass().isActor())
            throw std::runtime_error("object is an actor; use PlaceRagdoll");

        const unsigned int type = sample.getType();
        bool validType = (type == ESM::REC_MISC || type == ESM::REC_ALCH || type == ESM::REC_INGR
            || type == ESM::REC_BOOK || type == ESM::REC_APPA || type == ESM::REC_CLOT
            || type == ESM::REC_ARMO || type == ESM::REC_WEAP || type == ESM::REC_LOCK
            || type == ESM::REC_PROB || type == ESM::REC_REPA);
        if (type == ESM::REC_LIGH)
            validType = (sample.get<ESM::Light>()->mBase->mData.mFlags & ESM::Light::Carry) != 0;
        if (!validType)
            throw std::runtime_error("object is not a movable item");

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
                const float pullback = std::min(24.f, hitDist * 0.5f);
                targetPos = eye + forward * std::max(0.f, hitDist - pullback);
            }
        }

        osg::Vec3f right = forward ^ osg::Vec3f(0.f, 0.f, 1.f);
        if (right.normalize() < 1e-3f)
            right.set(1.f, 0.f, 0.f);
        const osg::Vec3f up = right ^ forward;
        const float yaw = std::atan2(-forward.x(), -forward.y());

        const int nx = count > 9
            ? std::max(1, static_cast<int>(std::ceil(std::cbrt(static_cast<double>(count)))))
            : std::max(1, static_cast<int>(std::ceil(std::sqrt(static_cast<double>(count)))));
        const int ny = count > 9 ? nx : (count + nx - 1) / nx;
        const int nz = count > 9 ? (count + nx * ny - 1) / (nx * ny) : 1;

        const bool exterior = player.getCell()->isExterior();
        const ESM::RefId worldspace = player.getCell()->getCell()->getWorldSpace();
        float spacing = 24.f;
        int activated = 0;

        for (int i = 0; i < count; ++i)
        {
            osg::Vec3f spawnPos = targetPos;
            if (count > 1)
            {
                const int ix = i % nx;
                const int iy = (i / nx) % ny;
                const int iz = i / (nx * ny);
                const float dx = (ix - 0.5f * (nx - 1)) * spacing;
                const float dy = (iy - 0.5f * (ny - 1)) * spacing;
                const float dz = (iz - 0.5f * (nz - 1)) * spacing;
                spawnPos += right * dx + up * dy + forward * dz;
            }

            ESM::Position pos{};
            pos.pos[0] = spawnPos.x();
            pos.pos[1] = spawnPos.y();
            pos.pos[2] = spawnPos.z();
            if (count > 1)
            {
                pos.rot[0] = 0.25f * std::sin(static_cast<float>(i) * 1.7f);
                pos.rot[1] = 0.25f * std::cos(static_cast<float>(i) * 2.3f);
                pos.rot[2] = yaw + static_cast<float>(i) * 0.6180339f * 2.f * static_cast<float>(osg::PI);
            }
            else
            {
                pos.rot[2] = yaw;
            }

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

            if (i == 0 && count > 1 && mPhysics)
            {
                const osg::BoundingBox bb = mPhysics->getBoundingBox(placed);
                if (bb.valid())
                    spacing = std::clamp(bb.radius() * 2.1f, 16.f, 48.f);
            }

            if (mPhysics && mPhysics->wakeDynamicProp(placed))
                ++activated;
        }
        return activated;
    }

    MWPhysics::PhysicsTelemetry World::getPhysicsTelemetry() const
    {
        auto t = mPhysics->getPhysicsTelemetry();
        if (mRendering)
            mRendering->fillRenderTelemetry(t);
        return t;
    }

    std::vector<MWPhysics::ActiveBodyDiagnostic> World::getActivePhysicsBodies(std::size_t maxCount) const
    {
        return mPhysics->getActivePhysicsBodies(maxCount);
    }

    float World::getSceneryMass(const ConstPtr& ptr) const
    {
        return mPhysics ? mPhysics->getSceneryMass(ptr) : 0.f;
    }

    bool World::prepareScenery(const Ptr& ptr, bool lifting)
    {
        std::vector<MWPhysics::PhysicsSystem::SceneryActivation> supports;
        if (!mPhysics->collectSceneryStack(ptr, supports, lifting))
            return false;
        std::vector<SupportedProp> cargo;
        for (const auto& entry : supports)
        {
            const auto& support = entry.ptr;
            const auto* object = mPhysics->getObject(support);
            if (!object || (!object->isDynamic() && !safeSceneryPlacement(support, *mPhysics, *mRendering)))
                return false;
            if (!collectSupportedProps(support, mRendering->getCullSafeBoundingBox(support), cargo,
                    object->isDynamic() ? nullptr : object, entry.shift))
                return false;
        }
        mPhysics->activateSceneryStack(supports);
        for (const auto& entry : supports)
            if (entry.ptr != ptr)
                mPhysics->wakeDynamicProp(entry.ptr);
        wakeCargo(cargo, true);
        return true;
    }

    World::PropMotion World::getPropMotion(const Ptr& ptr, const osg::Vec3f& point, bool queryMass) const
    {
        PropMotion result;
        if (!mPhysics || ptr.isEmpty() || !ptr.isInCell() || !ptr.getRefData().isEnabled()
            || ptr.getBase()->isDeleted() || !ptr.getRefData().getBaseNode())
            return result;
        result.pointVelocity = mPhysics->getPropPointVelocity(ptr, point);
        if (!queryMass || !Settings::game().mBrutalEnabled || !Settings::game().mBrutalDynamicProps
            || !ptr.getClass().isItem(ptr) || getHeldObject() == ptr || !mPhysics->canHoldObject(ptr)
            || isPinAttachment(ptr) || mAttachedShieldProjectileRefs.contains(ptr.getCellRef().getRefNum()))
            return result;
        // applyObjectImpulse also sets the mass. Preserve custom masses,
        // including released equipment, even after the body goes to sleep.
        const float mass = mPhysics->getDynamicMass(ptr);
        result.impulseMass = mass > 0 ? mass : MWPhysics::PhysicsSystem::looseItemMass(ptr);
        return result;
    }

    void World::applyObjectImpulse(const Ptr& ptr, const osg::Vec3f& impulse, float mass,
        const std::optional<osg::Vec3f>& contactOrigin, const Ptr& attacker)
    {
        if (!ptr.isInCell() || !ptr.getRefData().getBaseNode() || !ptr.getRefData().isEnabled())
            throw std::runtime_error("Dynamic prop must be enabled in an active scene");
        if (ptr.getType() == ESM::REC_STAT || ptr.getType() == ESM::REC_CONT)
        {
            if (prepareScenery(ptr))
            {
                const float actual = mPhysics->getDynamicMass(ptr);
                const float speed = impulse.length() / actual;
                constexpr float maxSpeed = 620.f;
                const auto bounded = speed > maxSpeed ? impulse * (maxSpeed / speed) : impulse;
                mPhysics->applyObjectImpulse(ptr, bounded, actual, contactOrigin, attacker);
            }
            return;
        }
        const auto bounds = mRendering->getCullSafeBoundingBox(ptr);
        std::vector<SupportedProp> cargo;
        if (bounds.valid())
            collectSupportedProps(ptr, bounds, cargo, nullptr);
        const osg::Vec3f supportLift = mPhysics->applyObjectImpulse(ptr, impulse, mass, contactOrigin, attacker);
        if (supportLift.z() > 0.05f)
            for (auto& entry : cargo)
                entry.shift.z() = std::max(entry.shift.z(), supportLift.z());
        if (!cargo.empty())
            wakeCargo(cargo, false);
    }

    bool World::canHoldObject(const ConstPtr& ptr) const
    {
        if (!mPhysics || !mPhysics->canHoldObject(ptr))
            return false;
        // A crate carrying a live attachment still participates in physics,
        // but the hand pose and cell transfer can only carry the crate itself.
        if (ptr.getType() == ESM::REC_CONT || ptr.getType() == ESM::REC_STAT)
        {
            for (const auto& pin : mWallPins)
                if (pin.surface.id().isSet() && pin.surface.id() == ptr.getCellRef().getRefNum())
                    return false;
            const auto* object = mPhysics->getObject(ptr);
            if (!object->isDynamic() && hasSceneryTether(object->getPtr(), *mRendering))
                return false;
        }
        return true;
    }

    // Allow one unit for motion between the Lua targeting frame and the queued native pickup.
    static constexpr float sGrabReach = 156.f;

    std::pair<Ptr, unsigned> World::findDetachedGrabFragment(const Ptr& player,
        const osg::Vec3f& from, const osg::Vec3f& to) const
    {
        if (!mPhysics || player != mPlayer->getPlayer() || (to - from).length2() > sGrabReach * sGrabReach)
            return {};
        return mPhysics->findDetachedGrabFragment(player, from, to);
    }

    bool World::grabControlsEnabled() const
    {
        const auto input = MWBase::Environment::get().getInputManager();
        return input->getControlSwitch("playercontrols")
            && (input->getControlSwitch("playerfighting") || mBrutalQuickLootHudOpen);
    }

    bool World::holdObject(const Ptr& ptr, const Ptr& holder, MWPhysics::HeldObjectInfo* info, unsigned fragment,
        const GrabRay* aim, HoldPurpose purpose)
    {
        const bool pocketTake = purpose == HoldPurpose::Pocket;
        if (!mPhysics || holder != getPlayerPtr() || mPhysics->hasHeldObject() || !grabControlsEnabled()
            || !ptr.isInCell() || !holder.isInCell()
            || (!fragment && ptr.getCell()->getCell()->getWorldSpace() != holder.getCell()->getCell()->getWorldSpace())
            || !ptr.getRefData().getBaseNode() || !ptr.getRefData().isEnabled())
            return false;
        const auto* camera = mRendering->getCamera();
        const osg::Vec3f eye(camera->getViewPosition());
        osg::BoundingBoxf supportBounds;
        if (fragment)
        {
            const auto* corpse = dynamic_cast<const MWRender::ActorAnimation*>(getAnimation(ptr));
            if (!corpse || corpse->getDetachedFragmentNodes(fragment).empty())
                return false;
            const auto forward = osg::Matrixf::transform3x3(camera->getViewMatrix(), osg::Vec3f(0, 0, -1));
            const auto target = std::make_pair(ptr, fragment);
            if (purpose == HoldPurpose::Resume)
            {
                // A carried part sits below the crosshair, sometimes in a different
                // cell from the torso. Check the restored part itself for reach.
                const auto distances = mPhysics->getDetachedFragmentDistances(ptr, eye);
                if (!mPhysics->hasResidentFragment(ptr, fragment)
                    || std::none_of(distances.begin(), distances.end(), [&](const auto& entry) {
                        return entry.fragment == fragment && entry.value <= sGrabReach;
                    }))
                    return false;
            }
            else if (mPhysics->findDetachedGrabFragment(holder, eye, eye + forward * sGrabReach) != target)
            {
                // A local input event reaches this queued action a frame later.
                // A small camera sway can now point at the other severed arm.
                // Repeat the original pick against the current scene, allowing
                // only nearby, unobstructed eye positions and the usual reach.
                if (!aim || (eye - aim->from).length2() > 8.f * 8.f)
                    return false;
                osg::Vec3f direction = aim->to - aim->from;
                constexpr int scenery = MWPhysics::Layers::WORLD | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DOOR;
                if (direction.normalize() < 1.f || direction * forward < .99f
                    || ((eye - aim->from).length2() > .001f && mPhysics->castRay(eye, aim->from, scenery).mHit)
                    || findDetachedGrabFragment(holder, aim->from, aim->to) != target)
                    return false;
            }
        }
        else
        {
            supportBounds = mRendering->getCullSafeBoundingBox(ptr);
            if (!supportBounds.valid())
                return false;
            osg::Vec3f closest;
            for (unsigned axis = 0; axis < 3; ++axis)
                closest[axis] = std::clamp(eye[axis], supportBounds._min[axis], supportBounds._max[axis]);
            const float reach = pocketTake ? std::max(sGrabReach, 205.f) : sGrabReach;
            if ((closest - eye).length2() > reach * reach)
                return false;
        }
        const bool scenery = !fragment && (ptr.getType() == ESM::REC_CONT || ptr.getType() == ESM::REC_STAT);
        if (scenery && (pocketTake || !canHoldObject(ptr) || !prepareScenery(ptr, true)))
            return false;
        resolveHeldThrow(false);
        const bool held = mPhysics->holdObject(ptr, holder, info, fragment, pocketTake);
        if (held)
        {
            mLastHeldObject = SafePtr(ptr);
            mHadHeldObject = true;
        }
        // Resuming an existing grip is not another theft or lock attempt.
        if (held && !fragment && purpose != HoldPurpose::Resume)
        {
            if (!scenery && supportBounds.valid())
                wakeSupportedProps(ptr, supportBounds);
            if (!pocketTake)
            {
                MWWorld::Ptr victim;
                auto mechanics = MWBase::Environment::get().getMechanicsManager();
                // Moving a secured container leaves the lock, trap and
                // inventory intact. Use the same ownership and witnesses as
                // a pick/probe attempt, without also charging for theft.
                if (ptr.getType() == ESM::REC_CONT
                    && (ptr.getCellRef().isLocked() || !ptr.getCellRef().getTrap().empty()))
                    mechanics->unlockAttempted(holder, ptr);
                else if (!mechanics->isAllowedToUse(holder, ptr, victim))
                {
                    const int count = std::max(1, ptr.getCellRef().getCount());
                    const int value = scenery ? 1 : count * std::max(0, ptr.getClass().getValue(ptr));
                    mechanics->commitCrime(holder, victim, MWBase::MechanicsManager::OT_Theft,
                        ptr.getCellRef().getFaction(), value);
                }
            }
        }
        return held;
    }

    bool World::releaseHeldObject(const Ptr& holder, const osg::Vec3f& eyePos, const osg::Vec3f& throwDir,
        float throwSpeed, bool adrenaline, std::uint64_t throwId, bool leaveInPlace)
    {
        const auto rejectThrow = [&] {
            if (throwId != 0)
                MWBase::Environment::get().getLuaManager()->objectThrowResolved(holder, throwId, false);
        };
        if (!mPhysics || holder != getPlayerPtr() || !mPhysics->hasHeldObject())
        {
            rejectThrow();
            return false;
        }
        resolveHeldThrow(false);
        if (!leaveInPlace && throwSpeed > 0.f && grabControlsEnabled() && Settings::game().mBrutalObjectGrab
            && !holder.getClass().getCreatureStats(holder).isDead())
        {
            mHeldThrow = HeldThrow{ SafePtr(mPhysics->getHeldObject()), throwSpeed, adrenaline, throwId };
            return true;
        }
        rejectThrow();
        const Ptr heldItem = mPhysics->getHeldObject();
        const osg::Matrixf pickupTransform = mPhysics->getHeldPickupTransform();
        clearHeldVisual();
        mLastHeldObject = {};
        mHadHeldObject = false;
        const bool released = mPhysics->releaseHeldObject(holder, eyePos, throwDir, 0.f, false, leaveInPlace);
        if (leaveInPlace && released && !heldItem.isEmpty() && heldItem.isInCell())
        {
            const osg::Vec3f pos = pickupTransform.getTrans();
            const osg::Quat rot = pickupTransform.getRotate();
            syncDynamicObject(heldItem, pos, rot, pos, rot, true);
        }
        return released;
    }

    bool World::deferBookPocketTake(const Ptr& book)
    {
        // Both readers call this only on Take. Keep the native action for container
        // and scripted books, occupied hands, or a missing/disabled pickup script.
        if (book.isEmpty() || book.getType() != ESM::REC_BOOK || !book.isInCell()
            || book.getCellRef().getCount() <= 0 || !book.getRefData().isEnabled()
            || !book.getClass().getScript(book).empty() || !mPhysics || mPhysics->hasHeldObject()
            || !isFirstPerson() || !Settings::game().mBrutalEnabled || !Settings::game().mBrutalObjectGrab
            || !grabControlsEnabled() || !canHoldObject(book))
            return false;
        const auto* camera = mRendering ? mRendering->getCamera() : nullptr;
        const auto bounds = mRendering ? mRendering->getCullSafeBoundingBox(book) : osg::BoundingBoxf();
        if (!camera || !bounds.valid())
            return false;
        const osg::Vec3f eye = camera->getPosition();
        osg::Vec3f closest;
        for (unsigned axis = 0; axis < 3; ++axis)
            closest[axis] = std::clamp(eye[axis], bounds._min[axis], bounds._max[axis]);
        const float reach = std::max(sGrabReach, 205.f);
        if ((closest - eye).length2() > reach * reach)
            return false;
        const Ptr player = getPlayerPtr();
        if (player.isEmpty()
            || !MWLua::LocalScripts::callPlayerInterface<bool>("BrutalObjectGrab", "canAnimateBookTake").value_or(false))
            return false;
        MWBase::Environment::get().getLuaManager()->bookTakeApproved(player, book);
        return true;
    }

    bool World::takeBookObject(const Ptr& book, const Ptr& actor)
    {
        if (book.isEmpty() || actor.isEmpty() || !book.isInCell() || !book.getRefData().isEnabled()
            || book.getContainerStore() != nullptr || book.getCellRef().getCount() <= 0)
            return false;
        if (actor == getPlayerPtr())
            MWBase::Environment::get().getWindowManager()->playSound(ESM::RefId::stringRefId("Item Book Up"));
        int count = book.getCellRef().getCount();
        if (book.getClass().isGold(book))
            count *= book.getClass().getValue(book);
        MWBase::Environment::get().getMechanicsManager()->itemTaken(actor, book, MWWorld::Ptr(), count);
        actor.getClass().getContainerStore(actor).add(book, count);
        deleteObject(book);
        return true;
    }

    void World::forceDropHeldObject()
    {
        if (!mPhysics || !mPhysics->hasHeldObject() || !mPlayer)
            return;
        const Ptr player = getPlayerPtr();
        const Ptr item = mPhysics->getHeldObject();
        clearHeldVisual();
        resolveHeldThrow(false);
        if (auto* animation = dynamic_cast<MWRender::NpcAnimation*>(getAnimation(player)))
            animation->setHeldGripHidden(false);
        const auto* camera = mRendering->getCamera();
        const osg::Vec3f eye = camera ? osg::Vec3f(camera->getPosition()) : osg::Vec3f();
        const osg::Vec3f forward
            = camera ? (camera->getOrient() * osg::Vec3f(0.f, 1.f, 0.f)) : osg::Vec3f(0.f, 1.f, 0.f);
        mPhysics->releaseHeldObject(player, eye, forward, 0.f, false);
        mLastHeldObject = {};
        mHadHeldObject = false;
        if (!player.isEmpty())
            MWBase::Environment::get().getLuaManager()->objectGripLost(player, item);
    }

    void World::changeCellWithHeldObject(const std::function<void()>& change, const ESM::Position* pendingPose)
    {
        if (!mPhysics->hasHeldObject())
        {
            change();
            updateSeparatedCorpses();
            return;
        }

        // A cell unload destroys both the scene node and its Jolt body. Retain
        // the actual reference and the hand pose in camera space across the
        // synchronous load. No new pickup, theft check or grip-lost event.
        const Ptr original = mPhysics->getHeldObject();
        const SafePtr held(original);
        const auto fragment = mPhysics->getHeldFragment();
        const auto id = original.getCellRef().getRefNum();

        const auto dropGripAndNotify = [&](const Ptr& lostItem) {
            clearHeldVisual();
            resolveHeldThrow(false);
            mLastHeldObject = {};
            mHadHeldObject = false;
            mPhysics->clearHeldObject();
            const Ptr player = getPlayerPtr();
            if (!player.isEmpty())
                MWBase::Environment::get().getLuaManager()->objectGripLost(player, lostItem);
        };

        const auto* node = original.getRefData().getBaseNode();
        if (!node)
        {
            dropGripAndNotify(original);
            change();
            updateSeparatedCorpses();
            return;
        }

        const auto* camera = mRendering->getCamera();
        const auto inverseView = camera->getOrient().inverse();
        const auto [origin, attitude] = fragment ? mPhysics->getHeldBodyPose()
            : std::make_pair(osg::Vec3f(node->getPosition()), node->getAttitude());
        const osg::Vec3f local = inverseView * (origin - osg::Vec3f(camera->getViewPosition()));
        const auto localRotation = attitude * inverseView;

        if (MWPhysics::Actor::isDetachedHandFragment(fragment))
        {
            // Detached wrist-wound hands belong to MWPhysics::Actor::mHands, not
            // CutLayout/Ragdoll (BFRG). Drop the grip cleanly before changing cells
            // so hand bits (64/128) never poison mSeparatedCorpses or save snapshots.
            clearHeldVisual();
            mPhysics->clearHeldObject();
            dropGripAndNotify(original);
            change();
            updateSeparatedCorpses();
            return;
        }

        bool insertedSeparated = false;
        if (fragment)
        {
            // Capture separated corpse before clearing held visual so the rig/pose snapshot stays intact.
            auto [it, inserted] = mSeparatedCorpses.try_emplace(id);
            insertedSeparated = inserted;
            if (!captureSeparatedCorpse(original, it->second))
            {
                if (inserted)
                    mSeparatedCorpses.erase(it);
                Log(Debug::Warning) << "Missing rig for held fragment of " << id;
                dropGripAndNotify(original);
                change();
                updateSeparatedCorpses();
                return;
            }
            clearHeldVisual();
            // End the old body's kinematic binding while all its joints
            // still exist. The gameplay grip remains active through loading.
            mPhysics->clearHeldObject();
        }
        else
        {
            clearHeldVisual();
        }
        try
        {
            change();
        }
        catch (...)
        {
            if (fragment)
            {
                if (auto it = mSeparatedCorpses.find(id);
                    it != mSeparatedCorpses.end() && (insertedSeparated || it->second.destinations.empty()))
                    mSeparatedCorpses.erase(it);
            }
            dropGripAndNotify(held.ptrOrEmpty());
            throw;
        }

        const Ptr player = getPlayerPtr();
        Ptr item = held.ptrOrEmpty();
        if (item.isEmpty() || !item.isInCell() || !item.getRefData().isEnabled() || item.mRef->isDeleted())
        {
            // A script may have removed the reference during activation.
            // Avoid serializing a transfer that never had a destination.
            if (fragment)
            {
                const auto it = mSeparatedCorpses.find(id);
                if (it != mSeparatedCorpses.end() && it->second.destinations.empty())
                    mSeparatedCorpses.erase(it);
            }
            dropGripAndNotify(item);
            updateSeparatedCorpses();
            return;
        }
        // Scripted teleports can load the cell first and move the player
        // afterwards. Using the source coordinates here would immediately
        // stream the carried reference into the wrong exterior cell.
        const auto& pose = pendingPose ? *pendingPose : player.getRefData().getPosition();
        const auto view = osg::Quat(-pose.rot[0], osg::Vec3f(1, 0, 0)) * osg::Quat(-pose.rot[2], osg::Vec3f(0, 0, 1));
        const auto eye = pose.asVec3() + osg::Vec3f(0, 0, 1.85f * mPhysics->getHalfExtents(player).z());
        const auto position = eye + view * local;
        const auto rotation = localRotation * view;
        if (fragment)
        {
            const auto it = mSeparatedCorpses.find(id);
            if (it == mSeparatedCorpses.end())
            {
                dropGripAndNotify(item);
                return;
            }
            auto& record = it->second;
            const auto destination = player.getCell()->getCell()->getId();
            if (destination == record.ownerCell)
                record.destinations.erase(fragment);
            else
                record.destinations[fragment] = destination;
            mFragmentCellsChanged = true;
            // The final returning fragment still needs its resident bodies restored.
            // Updating may also remove the record if a script resurrected its owner.
            updateSeparatedCorpses();
            const auto updated = mSeparatedCorpses.find(id);
            if (updated == mSeparatedCorpses.end())
            {
                dropGripAndNotify(item);
                return;
            }
            if (updated->second.destinations.empty())
                mSeparatedCorpses.erase(updated);
            if (!mPhysics->holdObject(item, player, nullptr, fragment))
            {
                Log(Debug::Warning) << "Unable to rebind held fragment " << fragment << " of " << id;
                dropGripAndNotify(item);
                return;
            }
            mLastHeldObject = SafePtr(item);
            mHadHeldObject = true;
            mPhysics->teleportHeldObject(position, rotation);
            if (auto* animation = getAnimation(item))
                mPhysics->poseHeldFragment(*animation);
        }
        else
        {
            item = moveObject(item, player.getCell(), position, false);
            updateSeparatedCorpses();
            if (!mPhysics->hasHeldObject())
            {
                if (item.isEmpty() || !item.isInCell() || !item.getRefData().isEnabled() || item.mRef->isDeleted())
                {
                    dropGripAndNotify(item);
                    return;
                }
                if (item.getType() == ESM::REC_STAT || item.getType() == ESM::REC_CONT)
                {
                    // Already-held scenery entering a new cell must not run safeSceneryPlacement()
                    // at eye height in the doorway; validate liftability and activate directly.
                    const auto* object = mPhysics->getObject(item);
                    if (!Settings::game().mBrutalDynamicProps || !Settings::game().mBrutalEnabled
                        || !object || !object->getScenery() || !object->sceneryLoad().liftable)
                    {
                        dropGripAndNotify(item);
                        return;
                    }
                    if (!object->isDynamic())
                        mPhysics->activateSceneryStack({ MWPhysics::PhysicsSystem::SceneryActivation{ item, {} } });
                }
                if (!mPhysics->holdObject(item, player))
                {
                    dropGripAndNotify(item);
                    return;
                }
            }
            mLastHeldObject = SafePtr(item);
            mHadHeldObject = true;
            mPhysics->teleportHeldObject(position, rotation);
            syncDynamicObject(item, position, rotation, position, rotation, true);
        }
    }

    Ptr World::getHeldObject() const
    {
        return mPhysics ? mPhysics->getHeldObject() : Ptr();
    }

    unsigned World::getHeldFragment() const
    {
        return mPhysics ? mPhysics->getHeldFragment() : 0;
    }

    bool World::wakeDynamicProp(const Ptr& ptr)
    {
        if (mRendering)
            mRendering->unbakeObject(ptr);
        if (!mPhysics)
            return false;
        if ((ptr.getType() == ESM::REC_STAT || ptr.getType() == ESM::REC_CONT) && !prepareScenery(ptr))
            return false;
        return mPhysics->wakeDynamicProp(ptr);
    }

    void World::syncDynamicObject(const Ptr& ptr, const osg::Vec3f& position, const osg::Quat& rotation,
        const osg::Vec3f& renderedPosition, const osg::Quat& renderedRotation, bool authoritativeChanged)
    {
        Ptr updated = ptr;
        const auto* object = mPhysics->getObject(ptr);
        if (authoritativeChanged)
        {
            // Fast path when a non-player prop stays inside its current cell: update
            // RefData once, blacklist paging once per object, and avoid the redundant
            // mRendering->moveObject() that moveAndRotateObject() immediately overwrites.
            CellStore* currCell = ptr.isInCell() ? ptr.getCell() : nullptr;
            bool sameCell = false;
            if (currCell && ptr != mPlayer->getPlayer())
            {
                if (!currCell->isExterior())
                {
                    sameCell = true;
                }
                else
                {
                    const auto* cellRecord = currCell->getCell();
                    const ESM::RefId worldspaceId = cellRecord->getWorldSpace();
                    const ESM::ExteriorCellLocation loc
                        = ESM::positionToExteriorCellLocation(position.x(), position.y(), worldspaceId);
                    sameCell = (loc.mX == cellRecord->getGridX() && loc.mY == cellRecord->getGridY());
                }
            }

            if (sameCell)
            {
                ESM::Position pose = updated.getRefData().getPosition();
                pose.pos[0] = position.x();
                pose.pos[1] = position.y();
                pose.pos[2] = position.z();
                const osg::Vec3f angles = Misc::toEulerAnglesZYX(rotation);
                for (int axis = 0; axis < 3; ++axis)
                    pose.rot[axis] = angles[axis];
                updated.getRefData().setPosition(pose);
                if (!object || !object->isPagingBlacklisted())
                {
                    mRendering->pagingBlacklistObject(mStore.find(updated.getCellRef().getRefId()), updated);
                    mWorldScene->removeFromPagedRefs(updated);
                    if (object)
                        object->setPagingBlacklisted(true);
                }
            }
            else
            {
                // World/cell/save state always follows the actual completed body.
                updated = moveObject(ptr, position, false, false);
                ESM::Position pose = updated.getRefData().getPosition();
                const osg::Vec3f angles = Misc::toEulerAnglesZYX(rotation);
                for (int axis = 0; axis < 3; ++axis)
                    pose.rot[axis] = angles[axis];
                updated.getRefData().setPosition(pose);
                object = mPhysics->getObject(updated);
                if (object)
                    object->setPagingBlacklisted(true);
            }
        }
        if (!updated.getRefData().getBaseNode())
            return;
        // Interpolate only the visible root, including frames with no new
        // physics step. Never feed this transform into RefData or Jolt.
        mRendering->moveAndRotateObject(updated, renderedPosition, renderedRotation);
        auto& links = updated.getRefData().getAnimationState().mShieldProjectiles;
        if (!links.empty())
        {
            const float scale = updated.getCellRef().getScale();
            const auto frame = BrutalInternal::shieldTransform(scale, rotation, position);
            const auto renderedFrame = BrutalInternal::shieldTransform(scale, renderedRotation, renderedPosition);
            std::erase_if(links, [&](const ESM::AnimationState::ShieldProjectile& link) {
                Ptr missile = mWorldModel.getPtr(link.mReference);
                if (missile.isEmpty())
                    return false;
                if (!missile.isInCell() || missile.mRef->isDeleted() || mPhysics->getObject(missile))
                {
                    mAttachedShieldProjectileRefs.erase(link.mReference);
                    return true;
                }
                const osg::Matrixf local(link.mTransform.data());
                if (authoritativeChanged)
                {
                    const auto pose = BrutalInternal::embeddedProjectilePose(local * frame);
                    if (missile.getCell() != updated.getCell())
                        missile = moveObject(missile, updated.getCell(), pose.asVec3(), false);
                    missile.getRefData().setPosition(pose);
                }
                if (missile.getRefData().getBaseNode())
                {
                    const auto visible = local * renderedFrame;
                    mRendering->moveObject(missile, visible.getTrans());
                    mRendering->rotateObject(missile, visible.getRotate());
                }
                return false;
            });
        }
        if (object)
        {
            if (const auto* profile = object->getScenery(); profile && profile->sections)
                MWRender::bendSack(*updated.getRefData().getBaseNode(), *profile->sections, object->sackPose());
            if (object->updateNavigationRequired(authoritativeChanged))
                updateNavigatorObject(*object);
        }
    }

    void World::setDynamicObjectSleeping(const Ptr& ptr, bool sleeping)
    {
        if (mRendering)
            mRendering->setDynamicObjectSleeping(ptr, sleeping);
    }

    void World::updateDynamicRigidBatch(unsigned int frameNumber)
    {
        if (mRendering)
            mRendering->updateDynamicRigidBatch(frameNumber);
    }

    void World::promoteUntouchedPropsInBoxes(const std::vector<std::pair<osg::Vec3f, osg::Vec3f>>& boxes)
    {
        if (boxes.empty() || !mPhysics || !(Settings::game().mBrutalDynamicProps || Settings::game().mBrutalObjectGrab))
            return;

        // Coalesce overlapping promotion boxes to avoid O(N_items * N_boxes) inner
        // checks when dozens of dynamic props move together in a pile.
        auto& merged = mPropPromotionMergedBoxes;
        merged.clear();
        if (merged.capacity() < boxes.size())
            merged.reserve(boxes.size());
        for (const auto& box : boxes)
        {
            bool combined = false;
            for (auto& m : merged)
            {
                if (box.first.x() <= m.second.x() && box.second.x() >= m.first.x()
                    && box.first.y() <= m.second.y() && box.second.y() >= m.first.y()
                    && box.first.z() <= m.second.z() && box.second.z() >= m.first.z())
                {
                    for (int axis = 0; axis < 3; ++axis)
                    {
                        m.first[axis] = std::min(m.first[axis], box.first[axis]);
                        m.second[axis] = std::max(m.second[axis], box.second[axis]);
                    }
                    combined = true;
                    break;
                }
            }
            if (!combined)
                merged.push_back(box);
        }

        osg::Vec3f allMin = merged.front().first;
        osg::Vec3f allMax = merged.front().second;
        for (std::size_t i = 1; i < merged.size(); ++i)
        {
            for (int axis = 0; axis < 3; ++axis)
            {
                allMin[axis] = std::min(allMin[axis], merged[i].first[axis]);
                allMax[axis] = std::max(allMax[axis], merged[i].second[axis]);
            }
        }
        constexpr float coarseMargin = 120.f;
        const auto intersectsAnyBox = [&](const osg::Vec3f& center, float radius) {
            const float r2 = radius * radius;
            for (const auto& [bMin, bMax] : merged)
            {
                const float dx = std::clamp(center.x(), bMin.x(), bMax.x()) - center.x();
                const float dy = std::clamp(center.y(), bMin.y(), bMax.y()) - center.y();
                const float dz = std::clamp(center.z(), bMin.z(), bMax.z()) - center.z();
                if (dx * dx + dy * dy + dz * dz <= r2)
                    return true;
            }
            return false;
        };

        const auto& activeCells = mWorldScene->getActiveCells();
        if (mAttachedShieldProjectilesDirty)
        {
            mAttachedShieldProjectileRefs.clear();
            const auto collectShieldProjectiles = [&](const Ptr& item) {
                if (item.getCellRef().getCount() <= 0 || !item.getRefData().isEnabled())
                    return true;
                for (const auto& link : item.getRefData().getAnimationState().mShieldProjectiles)
                    mAttachedShieldProjectileRefs.insert(link.mReference);
                return true;
            };
            for (CellStore* cell : activeCells)
                cell->forEachType<ESM::Armor>(collectShieldProjectiles);
            mAttachedShieldProjectilesDirty = false;
        }

        const auto isAttachedShieldProjectile = [&](const Ptr& item) {
            return item.getType() == ESM::REC_WEAP && !mAttachedShieldProjectileRefs.empty()
                && mAttachedShieldProjectileRefs.contains(item.getCellRef().getRefNum());
        };

        const auto visit = [&](const Ptr& item) {
            if (item.getCellRef().getCount() <= 0 || !item.getRefData().isEnabled())
                return true;
            const osg::Vec3f pos = item.getRefData().getPosition().asVec3();
            if (pos.x() < allMin.x() - coarseMargin || pos.x() > allMax.x() + coarseMargin
                || pos.y() < allMin.y() - coarseMargin || pos.y() > allMax.y() + coarseMargin
                || pos.z() < allMin.z() - coarseMargin || pos.z() > allMax.z() + coarseMargin)
                return true;
            const auto* baseNode = item.getRefData().getBaseNode();
            if (!baseNode)
                return true;
            const auto* object = mPhysics->getObject(item);
            if (object && object->isDynamic())
                return true;
            const osg::BoundingSphere bs = baseNode->getBound();
            const osg::Vec3f center = bs.valid() ? bs.center() : pos;
            const float radius = bs.valid() ? std::min(bs.radius(), 110.f) : 16.f;
            // Moving furniture must not turn its own attachment back into
            // loose cargo. Deliberate pickup still releases it normally.
            if (!intersectsAnyBox(center, radius) || isPinAttachment(item) || isAttachedShieldProjectile(item))
                return true;
            if (mPhysics->promoteSleepingProp(item))
                ++mPhysics->frameTelemetry().promotedPropsCount;
            return true;
        };

        auto& candidateCells = mPropPromotionCandidateCells;
        candidateCells.clear();
        if (candidateCells.capacity() < activeCells.size())
            candidateCells.reserve(activeCells.size());
        for (CellStore* cell : activeCells)
        {
            const auto* cellRecord = cell->getCell();
            if (cellRecord && cellRecord->isExterior())
            {
                const float cellSize = static_cast<float>(ESM::Cell::sSize);
                const float cellMinX = static_cast<float>(cellRecord->getGridX()) * cellSize;
                const float cellMinY = static_cast<float>(cellRecord->getGridY()) * cellSize;
                if (cellMinX + cellSize < allMin.x() - coarseMargin || cellMinX > allMax.x() + coarseMargin
                    || cellMinY + cellSize < allMin.y() - coarseMargin || cellMinY > allMax.y() + coarseMargin)
                    continue;
            }
            candidateCells.push_back(cell);
        }
        for (CellStore* cell : candidateCells)
        {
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
    }

    void World::promoteNearbyUntouchedProps(float duration)
    {
        if (!(Settings::game().mBrutalDynamicProps || Settings::game().mBrutalObjectGrab))
            return;
        if (Settings::game().mBrutalEnabled && Settings::game().mBrutalDynamicProps && duration > 0.f)
            for (const auto& item : mPhysics->getSceneryImpacts(duration))
                prepareScenery(item);
        auto boxes = mPhysics->getDynamicPropPromotionBoxes(duration);
        if (mProjectileManager && Settings::game().mBrutalDynamicProps)
            mProjectileManager->getActiveProjectileBoxes(duration, boxes);
        if (mPhysics->hasHeldObject())
        {
            const auto* camera = mRendering->getCamera();
            const osg::Vec3f p0(camera->getViewPosition());
            const osg::Vec3f p1 = p0 + camera->getOrient() * osg::Vec3f(0, 95.f, 0);
            const float pad = std::max(28.f, mPhysics->getHeldGrip().half.length() + 24.f);
            const osg::Vec3f lo(std::min(p0.x(), p1.x()) - pad, std::min(p0.y(), p1.y()) - pad,
                std::min(p0.z(), p1.z()) - pad);
            const osg::Vec3f hi(std::max(p0.x(), p1.x()) + pad, std::max(p0.y(), p1.y()) + pad,
                std::max(p0.z(), p1.z()) + pad);
            boxes.emplace_back(lo, hi);
        }
        promoteUntouchedPropsInBoxes(boxes);
    }

    void World::wakeSupportedProps(const Ptr& support, const osg::BoundingBoxf& supportBounds)
    {
        std::vector<SupportedProp> cargo;
        collectSupportedProps(support, supportBounds, cargo, nullptr);
        wakeCargo(cargo, support.getType() == ESM::REC_CONT || support.getType() == ESM::REC_STAT);
    }

    void World::wakeCargo(std::span<const SupportedProp> cargo, bool persistent)
    {
        for (auto [item, shift] : cargo)
        {
            if (shift.length2() > .05f * .05f)
            {
                // Pre-promoted sleeping props still have the authored pose.
                // Never teleport a live projectile passing through the footprint.
                const auto* body = mPhysics->getObject(item);
                if (!body || !body->isSimulatingDynamic() || !body->getCollisionObject()->IsActive())
                    item = moveObject(item, item.getRefData().getPosition().asVec3() + shift, true);
            }
            if (mPhysics->wakeDynamicProp(item) && persistent && !item.getRefData().getReleasedMotion())
                item.getRefData().setReleasedMotion({ ESM::ReleasedEquipmentMotion::State::Moving });
        }
    }

    bool World::collectSupportedProps(const Ptr& support, const osg::BoundingBoxf& supportBounds,
        std::vector<SupportedProp>& cargo, const MWPhysics::Object* proposed, const osg::Vec3f& shift) const
    {
        if (!mPhysics || !(Settings::game().mBrutalDynamicProps || Settings::game().mBrutalObjectGrab)
            || !supportBounds.valid())
            return true;
        const Ptr held = mPhysics->getHeldObject();
        constexpr float xyMargin = 90.f;
        constexpr float zBelow = 8.f;
        constexpr float zAbove = 140.f;
        const osg::Vec3f searchMin(supportBounds._min.x() - xyMargin, supportBounds._min.y() - xyMargin,
            supportBounds._min.z() - zBelow);
        const osg::Vec3f searchMax(supportBounds._max.x() + xyMargin, supportBounds._max.y() + xyMargin,
            supportBounds._max.z() + zAbove);

        struct Candidate
        {
            Ptr item;
            osg::BoundingBoxf bounds;
            bool woken = false;
        };
        std::vector<Candidate> candidates;
        const auto visit = [&](const Ptr& item) {
            if (item == support || item == held || item.getCellRef().getCount() <= 0 || !item.getRefData().isEnabled()
                || !item.getRefData().getBaseNode())
                return true;
            const osg::Vec3f pos = item.getRefData().getPosition().asVec3();
            if (pos.x() < searchMin.x() - 120.f || pos.x() > searchMax.x() + 120.f
                || pos.y() < searchMin.y() - 120.f || pos.y() > searchMax.y() + 120.f
                || pos.z() < searchMin.z() - 120.f || pos.z() > searchMax.z() + 120.f)
                return true;
            if (!mPhysics->canHoldObject(item) || isPinAttachment(item))
                return true;
            const auto bounds = mRendering->getCullSafeBoundingBox(item);
            if (!bounds.valid()
                || bounds._max.x() < searchMin.x() || bounds._min.x() > searchMax.x()
                || bounds._max.y() < searchMin.y() || bounds._min.y() > searchMax.y()
                || bounds._max.z() < searchMin.z() || bounds._min.z() > searchMax.z())
                return true;
            candidates.push_back({ item, bounds, false });
            return true;
        };

        for (CellStore* cell : mWorldScene->getActiveCells())
        {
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
        if (candidates.empty())
            return true;

        std::vector<std::pair<osg::BoundingBoxf, osg::Vec3f>> queue{ { supportBounds, shift } };
        for (std::size_t idx = 0; idx < queue.size(); ++idx)
        {
            const auto [a, inherited] = queue[idx];
            const float aWidthX = std::max(0.f, a._max.x() - a._min.x());
            const float aWidthY = std::max(0.f, a._max.y() - a._min.y());
            const float aHeight = std::max(0.f, a._max.z() - a._min.z());
            const float minStep = std::min(0.25f, aHeight * 0.15f);
            for (auto& c : candidates)
            {
                if (c.woken)
                    continue;
                const osg::BoundingBoxf& b = c.bounds;
                const float bWidthX = std::max(0.f, b._max.x() - b._min.x());
                const float bWidthY = std::max(0.f, b._max.y() - b._min.y());
                const float insetX = std::min(0.25f, 0.2f * std::min(aWidthX, bWidthX));
                const float insetY = std::min(0.25f, 0.2f * std::min(aWidthY, bWidthY));
                if (b._max.x() <= a._min.x() + insetX || b._min.x() >= a._max.x() - insetX
                    || b._max.y() <= a._min.y() + insetY || b._min.y() >= a._max.y() - insetY)
                    continue;
                osg::Vec3f delta = inherited;
                if (idx == 0 && proposed && b.zMin() < a.zMax() - .85f && b.zMax() > a.zMin() + .85f)
                {
                    const auto lift = mPhysics->sceneryCargoLift(*proposed, c.item);
                    if (!lift)
                    {
                        // An embedded arrow/bolt or static weapon (e.g. from a loaded save or untracked hit)
                        // must never lock a crate or stacked crates below it permanently in place.
                        if (MWMechanics::isMissileItem(c.item)
                            || (c.item.getType() == ESM::Weapon::sRecordId && !mPhysics->isDynamicObject(c.item)))
                            continue;
                        return false;
                    }
                    delta.z() += *lift;
                }
                const bool restingAbove = b._min.z() >= a._min.z() + minStep && b._min.z() <= a._max.z() + 3.5f;
                const float bCenterX = 0.5f * (b._min.x() + b._max.x());
                const float bCenterY = 0.5f * (b._min.y() + b._max.y());
                const bool nestedInside = bCenterX >= a._min.x() && bCenterX <= a._max.x()
                    && bCenterY >= a._min.y() && bCenterY <= a._max.y()
                    && bWidthX * bWidthY < aWidthX * aWidthY * 0.85f
                    && b._min.z() >= a._min.z() - 3.f && b._min.z() <= a._max.z() + 3.5f
                    && b._max.z() > a._min.z() + 0.25f;
                if (!restingAbove && !nestedInside)
                    continue;
                c.woken = true;
                const auto found = std::find_if(cargo.begin(), cargo.end(),
                    [&](const SupportedProp& prop) { return prop.item == c.item; });
                if (found == cargo.end())
                    cargo.push_back({ c.item, delta });
                else
                {
                    found->shift.z() = std::max(found->shift.z(), delta.z());
                    if (delta.x() != 0.f && std::abs(delta.x()) > std::abs(found->shift.x()))
                        found->shift.x() = delta.x();
                    if (delta.y() != 0.f && std::abs(delta.y()) > std::abs(found->shift.y()))
                        found->shift.y() = delta.y();
                }
                queue.emplace_back(b, delta);
            }
        }
        return true;
    }

    void World::clearHeldVisual()
    {
        for (const auto& entry : mHeldVisuals)
            if (entry.node.valid())
            {
                entry.node->setNodeMask(entry.mask);
                if (entry.fade)
                    entry.node->removeCullCallback(entry.fade);
                if (entry.cull)
                    entry.node->removeCullCallback(entry.cull);
            }
        mHeldVisuals.clear();
    }

    void World::resolveHeldThrow(bool released)
    {
        if (!mHeldThrow)
            return;
        const auto throwId = mHeldThrow->id;
        mHeldThrow.reset();
        if (throwId != 0)
            MWBase::Environment::get().getLuaManager()->objectThrowResolved(getPlayerPtr(), throwId, released);
    }

    void World::samplePlayerObjectGrip(float duration, float realFrameDuration, const osg::FrameStamp& frameStamp)
    {
        const bool paused = mTimeManager->isPaused();
        const float realDuration = paused ? 0.f : realFrameDuration;
        const Ptr player = getPlayerPtr();
        auto* animation = dynamic_cast<MWRender::NpcAnimation*>(getAnimation(player));
        if (animation)
        {
            animation->advanceHeldGripFade(realDuration);
            if (!paused)
                animation->setHeldGripHidden(false);
        }
        const Ptr item = mPhysics->getHeldObject();
        if (item.isEmpty())
        {
            if (animation)
            {
                animation->setHeldGripHidden(false);
                animation->clearHeldGripPocketStow();
            }
            clearHeldVisual();
            resolveHeldThrow(false);
            if (mHadHeldObject)
            {
                const Ptr lost = mLastHeldObject.ptrOrEmpty();
                mLastHeldObject = {};
                mHadHeldObject = false;
                if (!player.isEmpty())
                    MWBase::Environment::get().getLuaManager()->objectGripLost(player, lost);
            }
            return;
        }
        const auto* camera = mRendering->getCamera();
        auto* node = item.getRefData().getBaseNode();
        const unsigned fragment = mPhysics->getHeldFragment();
        auto* corpse = fragment ? dynamic_cast<MWRender::ActorAnimation*>(getAnimation(item)) : nullptr;
        const auto nodes = fragment
            ? (corpse ? corpse->getDetachedFragmentNodes(fragment) : std::vector<osg::Node*>())
            : std::vector<osg::Node*>{ node };
        if (!node || !item.getRefData().isEnabled() || !item.isInCell() || !player.isInCell()
            || (fragment ? !mPhysics->hasResidentFragment(item, fragment)
                         : item.getCell()->getCell()->getWorldSpace() != player.getCell()->getCell()->getWorldSpace())
            || !isFirstPerson() || nodes.empty() || !grabControlsEnabled() || !Settings::game().mBrutalObjectGrab
            || (mPhysics->getHeldGrip().scenery && !mPhysics->canHoldObject(item))
            || player.getClass().getCreatureStats(player).isDead())
        {
            if (animation)
                animation->clearHeldGripDisplayPose();
            clearHeldVisual();
            resolveHeldThrow(false);
            mPhysics->releaseHeldObject(player, camera->getPosition(), camera->getOrient() * osg::Vec3f(0, 1, 0), 0.f, false);
            mLastHeldObject = {};
            mHadHeldObject = false;
            if (!player.isEmpty())
                MWBase::Environment::get().getLuaManager()->objectGripLost(player, item);
            return;
        }
        mLastHeldObject = SafePtr(item);
        mHadHeldObject = true;
        if (animation)
        {
            // While paused (any menu open), freeze the already-solved first-person
            // grip pose instead of re-running IK and smoothing with dt == 0.
            // If the display pose was cleared (e.g. armor equipped in inventory),
            // fall through once to rebuild it cleanly.
            if (paused && animation->reapplyHeldGripPose(frameStamp))
            {
                if (corpse)
                    mPhysics->poseHeldFragment(*corpse);
                return;
            }
            const bool coasted = !paused && duration > 0.f && mPhysics->advanceHeldPickupCoast(duration);
            osg::Vec3f position;
            osg::Quat rotation;
            bool lifted = false;
            const osg::Vec3f eye(camera->getViewPosition());
            const auto sweep = [&](const osg::Vec3f& from, const osg::Vec3f& to, const osg::Quat& orientation,
                                   osg::Vec3f* normal) {
                return mPhysics->sweepHeldObject(from, to, orientation, normal);
            };
            const auto clear = [&](const osg::Vec3f& origin, const osg::Quat& orientation, osg::Vec3f* separation) {
                return mPhysics->heldObjectPoseClear(origin, orientation, eye, separation);
            };
            const auto result = animation->fitHeldObjectGrip(mPhysics->getHeldGrip(), mPhysics->getHeldPickupTransform(),
                eye, camera->getOrient(), sweep, clear, frameStamp, position, rotation, lifted, realDuration);
            // Failed visual fitting changes visibility, never ownership of the item.
            animation->setHeldGripHidden(result == MWRender::NpcAnimation::HeldGripResult::Occluded);
            if (result != MWRender::NpcAnimation::HeldGripResult::Waiting)
            {
                if (lifted)
                    mPhysics->markHeldPickupContacted();
                mPhysics->placeHeldObject(position, rotation, realDuration);
                if (corpse)
                    mPhysics->poseHeldFragment(*corpse);
                else if (lifted && !mPhysics->getHeldGrip().pocketTake)
                {
                    // Held bodies are excluded from dynamic transform readback.
                    // Keep the real reference in the hand's cell and pose too,
                    // so a save cannot put it back at the original pickup.
                    syncDynamicObject(item, position, rotation, position, rotation, true);
                }
                else
                {
                    mRendering->moveObject(item, position);
                    mRendering->rotateObject(item, rotation);
                }
            }
            else if (coasted)
            {
                const auto& pickup = mPhysics->getHeldPickupTransform();
                mPhysics->placeHeldObject(pickup.getTrans(), pickup.getRotate(), 0.f);
                if (corpse)
                    mPhysics->poseHeldFragment(*corpse);
                else
                {
                    mRendering->moveObject(item, pickup.getTrans());
                    mRendering->rotateObject(item, pickup.getRotate());
                }
            }
            if (lifted && result != MWRender::NpcAnimation::HeldGripResult::Waiting
                && (mHeldVisuals.size() != nodes.size()
                || !std::equal(nodes.begin(), nodes.end(), mHeldVisuals.begin(),
                    [](auto* current, const auto& tracked) { return current == tracked.node.get(); })))
            {
                clearHeldVisual();
                // A world-space batch bypasses the held node's first-person FOV and depth pass.
                // Restore its original masks before saving them. Mask_Player prevents re-registration
                // until clearHeldVisual hands the prop back to ordinary dynamic rendering.
                if (!fragment)
                    if (auto* batch = mRendering->getObjects().getDynamicRigidBatcher())
                        batch->unregister(item.mRef);
                for (auto* visual : nodes)
                {
                    auto callbacks = animation->makeHeldObjectCullCallback();
                    mHeldVisuals.push_back({ visual, visual->getNodeMask(), callbacks.fov, callbacks.fade });
                    visual->setNodeMask(MWRender::Mask_Player);
                    visual->addCullCallback(callbacks.fov);
                    visual->addCullCallback(callbacks.fade);
                }
            }
        }
        if (!mHeldThrow || mHeldThrow->item.ptrOrEmpty() != item)
        {
            resolveHeldThrow(false);
            return;
        }
        const auto& heldGrip = mPhysics->getHeldGrip();
        const std::string group = heldGrip.meleeWeapon ? "brutal_throw_weapon"
            : (heldGrip.dual ? "brutal_throw_dual" : "brutal_throw_solo");
        const float release = animation ? animation->getTextKeyTime(group + ": release") : -1.f;
        const float time = animation ? animation->getCurrentTime(group) : -1.f;
        const bool atRelease = release >= 0.f && time + .0001f >= release;
        if (paused)
            return;
        mHeldThrow->wait += realDuration;
        if (release >= 0.f && !atRelease && mHeldThrow->wait < .45f)
            return;
        clearHeldVisual();
        if (animation)
            animation->setHeldGripHidden(false);
        // Follow live player aim at release, without the throw animation's camera
        // pitch/yaw/roll. Its downward follow-through must not steer the object
        // into the floor. Use the same aim when the release-key fallback fires.
        const auto aimOrientation = osg::Quat(camera->getPitch(), osg::Vec3f(1, 0, 0))
            * osg::Quat(camera->getYaw(), osg::Vec3f(0, 0, 1));
        const osg::Vec3f aim = aimOrientation * osg::Vec3f(0, 1, 0);
        const osg::Vec3f eye(camera->getViewPosition());
        const bool released
            = mPhysics->releaseHeldObject(player, eye, aim, mHeldThrow->speed, mHeldThrow->adrenaline);
        mLastHeldObject = {};
        mHadHeldObject = false;
        resolveHeldThrow(released);
    }
}
