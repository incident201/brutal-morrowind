#include "worldimp.hpp"
#include "worldbrutalinternal.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <locale>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <osg/Group>
#include <osg/Matrixd>
#include <osg/Matrixf>
#include <osg/Node>

#include <Jolt/Jolt.h>
#include <Jolt/Physics/Body/Body.h>

#include <components/debug/debuglog.hpp>
#include <components/esm/util.hpp>
#include <components/esm3/cellref.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadligh.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/esm3/loadskil.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/esm3/releasedequipmentstate.hpp>
#include <components/misc/convert.hpp>
#include <components/misc/mathutil.hpp>
#include <components/misc/rng.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/soundmanager.hpp"

#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwmechanics/weapontype.hpp"

#include "../mwphysics/object.hpp"
#include "../mwphysics/physicssystem.hpp"

#include "../mwrender/actoranimation.hpp"
#include "../mwrender/animation.hpp"
#include "../mwrender/projectilemodel.hpp"
#include "../mwrender/renderingmanager.hpp"
#include "../mwrender/weaponactoranimation.hpp"

#include "cellstore.hpp"
#include "class.hpp"
#include "containerstore.hpp"
#include "datetimemanager.hpp"
#include "inventorystore.hpp"
#include "manualref.hpp"
#include "projectilemanager.hpp"
#include "surfacematerial.hpp"

namespace MWWorld
{
    osg::Vec3f World::getLooseEquipmentPosition(const Ptr& item) const
    {
        // A dropped weapon's mesh origin can be below the floor or
        // above knee height even while the shaft lies flat. Use the
        // same point for pursuit, the reach ray and the pickup clip.
        if (const auto* object = mPhysics->getObject(item); object && object->isDynamic())
            return Misc::Convert::toOsg(object->getCollisionObject()->GetCenterOfMassPosition());
        return item.getRefData().getPosition().asVec3();
    }

    void World::getLooseEquipmentInRange(const osg::Vec3f& center, float radius, std::vector<Ptr>& out)
    {
        const float radius2 = radius * radius;
        const auto visit = [&](const Ptr& item) {
            if (item.getCellRef().getCount() > 0 && item.getRefData().isEnabled()
                && item.getRefData().getBaseNode()
                && (getLooseEquipmentPosition(item) - center).length2() <= radius2)
                out.push_back(item);
            return true;
        };
        for (CellStore* cell : mWorldScene->getActiveCells())
        {
            cell->forEachType<ESM::Weapon>(visit);
            cell->forEachType<ESM::Armor>(visit);
        }
    }

    void World::releaseNpcRagdollEquipment(const Ptr& ptr, bool afterKnockdown)
    {
        releaseNpcEquipment(ptr, afterKnockdown, nullptr);
    }

    bool World::disarmNpcWeapon(const Ptr& ptr, const osg::Vec3f& velocity)
    {
        return releaseNpcEquipment(ptr, false, &velocity, InventoryStore::Slot_CarriedRight);
    }

    bool World::disarmNpcShield(const Ptr& ptr, const osg::Vec3f& velocity)
    {
        return releaseNpcEquipment(ptr, false, &velocity, InventoryStore::Slot_CarriedLeft);
    }

    bool World::releaseNpcEquipment(
        const Ptr& ptr, bool afterKnockdown, const osg::Vec3f* disarmVelocity, int disarmSlot)
    {
        const bool wristDrop = disarmVelocity && ptr.getClass().isNpc()
            && ptr.getClass().getCreatureStats(ptr).mWristWound.active();
        if ((!Settings::game().mBrutalEquipmentPhysics && !wristDrop) || !ptr.getClass().hasInventoryStore(ptr))
            return false;
        const bool player = ptr == getPlayerPtr();
        const bool dead = ptr.getClass().getCreatureStats(ptr).isDead();
        const bool isCreature = !ptr.getClass().isNpc();
        // Creatures (e.g. Golden Saint, Dremora) only drop held gear on death, never on living
        // knockdown/disarm; summoned creatures never drop permanent world gear at all.
        if (isCreature
            && (!dead || MWBase::Environment::get().getMechanicsManager()->isSummonedCreature(ptr)))
            return false;
        if (disarmVelocity ? (player || dead) : (player && !dead))
            return false;
        if (!dead && !player && !isCreature && !wristDrop && !Settings::game().mBrutalCompanionWeaponDrop)
        {
            const auto playerPtr = getPlayerPtr();
            if (!playerPtr.isEmpty() && !ptr.getClass().getCreatureStats(ptr).getAiSequence().isInCombat(playerPtr))
            {
                std::set<Ptr> playerAllies;
                MWBase::Environment::get().getMechanicsManager()->getActorsSidingWith(playerPtr, playerAllies);
                if (playerAllies.contains(ptr))
                    return false;
            }
        }
        const auto* animation = dynamic_cast<const MWRender::ActorAnimation*>(getAnimation(ptr));
        if (!animation || animation->isRagdollPose() == (disarmVelocity != nullptr))
            return false;
        auto& inventory = ptr.getClass().getInventoryStore(ptr);
        const float dropChance = Settings::game().mBrutalRagdollWeaponDrop.get();
        struct Candidate
        {
            Ptr item;
            int slot;
            int releaseCount;
            ESM::Position position;
            osg::Vec3f linear, angular;
            float error = 0.f;
            bool bound = false;
            bool allowGroundFallback = false;
            ESM::RefNum sourceObjectId;
            std::shared_ptr<const ESM::ReleasedEquipmentState> snapshot;
            std::shared_ptr<MWPhysics::PendingEquipmentHull> hull;
            osg::Matrixf shieldProjectilesToDropped;
        };
        std::vector<Candidate> candidates;
        // Snapshot both attachments before either inventory notification rebuilds
        // the actor's equipment nodes. One actual staff never becomes two items.
        for (const int slot : { InventoryStore::Slot_CarriedRight, InventoryStore::Slot_CarriedLeft,
                 InventoryStore::Slot_Ammunition })
        {
            if (disarmVelocity && slot != disarmSlot)
                continue;
            const auto equipped = inventory.getSlot(slot);
            if (equipped == inventory.end())
                continue;
            const Ptr item = *equipped;
            if (disarmVelocity && disarmSlot == InventoryStore::Slot_CarriedRight
                && item.getType() != ESM::Weapon::sRecordId)
                continue;
            if (std::any_of(candidates.begin(), candidates.end(), [&](const auto& candidate) { return candidate.item == item; }))
                continue;
            const bool inLeftHand = slot == InventoryStore::Slot_CarriedLeft && animation->getCarriedLeftShown();
            const bool shield = item.getType() == ESM::Armor::sRecordId
                && item.get<ESM::Armor>()->mBase->mData.mType == ESM::Armor::Shield;
            if (disarmVelocity && disarmSlot == InventoryStore::Slot_CarriedLeft && !shield)
                continue;
            const bool carriedLight = dead && inLeftHand && item.getType() == ESM::Light::sRecordId;
            bool heldWeapon = false;
            if (item.getType() == ESM::Weapon::sRecordId)
            {
                const auto* type = MWMechanics::getWeaponType(item.get<ESM::Weapon>()->mBase->mData.mType);
                if (disarmVelocity && disarmSlot == InventoryStore::Slot_CarriedRight
                    && type->mWeaponClass != ESM::WeaponType::Melee)
                    continue;
                heldWeapon = type->mWeaponClass != ESM::WeaponType::Ammo;
                if (!heldWeapon && slot != InventoryStore::Slot_Ammunition)
                    continue; // An ammo reference in a hand is ineligible.
            }
            else if (!shield && !carriedLight)
                continue;
            const bool guaranteed = dead && (heldWeapon || (inLeftHand && shield) || carriedLight);
            // Loaded NPC ammunition rolls once when the body first falls.
            if (!disarmVelocity && !guaranteed
                && (player || afterKnockdown || Misc::Rng::rollProbability(getPrng()) >= dropChance))
                continue;
            Candidate candidate;
            candidate.item = item;
            candidate.slot = slot;
            // The equipped throwing-weapon stack is one real held item
            // reference. Loaded ammunition releases only its visible unit.
            candidate.releaseCount = slot == InventoryStore::Slot_Ammunition
                ? 1 : item.getCellRef().getCount();
            candidate.sourceObjectId = item.getCellRef().getRefNum();
            candidate.bound = MWBase::Environment::get().getMechanicsManager()->isBoundItem(item);
            candidate.allowGroundFallback = (guaranteed || wristDrop) && !player;
            MWRender::WeaponActorAnimation::GuardPoseBackup guardPoseBackup;
            const auto* guardAnim = disarmVelocity
                ? dynamic_cast<const MWRender::WeaponActorAnimation*>(animation)
                : nullptr;
            try
            {
                if (guardAnim)
                    guardPoseBackup = guardAnim->applyPublishedGuardPoseForCapture();
                osg::Matrixf frame;
                const bool leftHand = animation->getReleasedEquipmentOwnerIsLeft(slot);
                bool hasFrame = false;
                if (disarmVelocity)
                {
                    auto hand = (shield && inLeftHand) ? animation->getBoneWorldMatrix("Shield Bone") : std::nullopt;
                    if (!hand)
                        hand = animation->getBoneWorldMatrix(leftHand ? "Bip01 L Hand" : "Bip01 R Hand");
                    if (hand)
                    {
                        frame = *hand;
                        candidate.linear = *disarmVelocity;
                        candidate.angular.set(3.f, 5.f, 2.f);
                        hasFrame = true;
                    }
                }
                else
                {
                    hasFrame = mPhysics->getRagdollEquipmentFrame(ptr, leftHand, frame, candidate.linear, candidate.angular);
                    // A shield/weapon dropped from a stationary creature arm would otherwise drop straight down
                    // onto its rim and balance vertically; add a small natural release tumble spin (creatures only).
                    if (hasFrame && !ptr.getClass().isNpc() && candidate.angular.length2() < 4.f)
                        candidate.angular += osg::Vec3f(2.5f, 1.5f, 1.0f);
                }
                if (hasFrame)
                {
                    const auto angles = Misc::toEulerAnglesZYX(frame);
                    const auto origin = frame.getTrans();
                    for (int axis = 0; axis < 3; ++axis)
                    {
                        candidate.position.pos[axis] = origin[axis];
                        candidate.position.rot[axis] = angles[axis];
                    }
                    // Use the exact representable engine root from the outset. Race
                    // scale, attachment offsets, mirror and skinning stay in arrays.
                    const float scale = item.getCellRef().getScale();
                    const auto itemRoot = BrutalInternal::shieldTransform(scale, Misc::Convert::makeOsgQuat(candidate.position), origin);
                    // Inventory weight is a gameplay encumbrance value, not the
                    // anatomical body's native mass. Use a local modest proxy mass.
                    const float mass = std::clamp(item.getClass().getWeight(item) * .1f, .05f, 20.f);
                    if (shield && inLeftHand
                        && !item.getRefData().getAnimationState().mEquippedShieldProjectiles.empty())
                        candidate.shieldProjectilesToDropped = animation->getShieldReleaseTransform(itemRoot);
                    candidate.snapshot = animation->captureReleasedEquipment(slot, itemRoot, mass, candidate.error);
                }
                if (guardAnim)
                    guardAnim->restorePublishedGuardPoseForCapture(guardPoseBackup);
            }
            catch (const std::exception& error)
            {
                if (guardAnim)
                    guardAnim->restorePublishedGuardPoseForCapture(guardPoseBackup);
                Log(Debug::Warning) << "Equipment release rejected for " << item.getCellRef().getRefId()
                    << ": " << error.what();
                if (!candidate.allowGroundFallback)
                    continue;
            }
            if (!candidate.snapshot)
            {
                if (!guaranteed || !ptr.getClass().isNpc())
                    continue;
                // A missing or unsupported hand attachment still leaves a real item to drop.
                candidate.position = getGroundDropPosition(ptr);
                candidate.error = 0.f;
            }
            else if (dead && !player && !isCreature && !candidate.bound && !candidates.empty()
                && candidates.front().snapshot && !candidates.front().bound)
            {
                // Build the first item inline. Later hulls can run while that
                // item is inserted, without dispatching lone weapons.
                candidate.hull = mPhysics->prepareReleasedEquipment(candidate.snapshot, item.getCellRef().getScale());
            }
            candidates.push_back(std::move(candidate));
        }
        const auto release = [&](const Candidate& candidate, bool& retryOnGround) {
            Ptr dropped;
            bool committed = false;
            bool published = false;
            std::optional<RefData> sourceBackup;
            const bool moveIdentity = !candidate.bound
                && candidate.releaseCount == candidate.item.getCellRef().getCount();
            const auto publish = [&] {
                if (dropped.isEmpty() || published)
                    return;
                // No active/inactive event or script auto-start is emitted
                // while the original inventory/equipment still owns this ID.
                published = true;
                if (moveIdentity)
                    mLocalScripts.remove(candidate.item);
                MWBase::Environment::get().getLuaManager()->objectAddedToScene(dropped);
                const auto& script = dropped.getClass().getScript(dropped);
                if (!script.empty())
                    mLocalScripts.add(script, dropped);
                addContainerScripts(dropped, dropped.getCell());
            };
            try
            {
                if (!candidate.bound)
                {
                    CellStore* cell = ptr.getCell();
                    if (cell->isExterior())
                        cell = &mWorldModel.getExterior(ESM::positionToExteriorCellLocation(candidate.position.pos[0],
                            candidate.position.pos[1], cell->getCell()->getWorldSpace()));
                    // Match native full-stack GUI drops: a complete held stack
                    // keeps its RefNum and LocalScripts. Loaded ammunition may
                    // copy one unit. Defer script scene publication until commit.
                    if (moveIdentity)
                    {
                        // RefData's copy constructor clears activation flags;
                        // assignment preserves the complete rollback state.
                        sourceBackup.emplace();
                        *sourceBackup = candidate.item.getRefData();
                        dropped = candidate.item.getClass().moveToCell(candidate.item, *cell, candidate.position);
                    }
                    else
                        dropped = candidate.item.getClass().copyToCell(
                            candidate.item, *cell, candidate.position, candidate.releaseCount);
                    if (dropped.getCellRef().getCharge() != candidate.item.getCellRef().getCharge()
                        || dropped.getCellRef().getEnchantmentCharge() != candidate.item.getCellRef().getEnchantmentCharge()
                        || dropped.getCellRef().getOwner() != candidate.item.getCellRef().getOwner()
                        || dropped.getCellRef().getSoul() != candidate.item.getCellRef().getSoul())
                        throw std::runtime_error("Released equipment instance data changed during copy");
                    // Initial NPC inventory items carry the NPC's ref as ownership. Equipment dropped
                    // via disarm, in combat, or on death must be lootable without being marked
                    // stolen (matching MechanicsManager::isAllowedToUse for dead/combat NPCs).
                    if (disarmVelocity || dead || ptr.getClass().getCreatureStats(ptr).getAiSequence().isInCombat())
                    {
                        dropped.getCellRef().setOwner(ESM::RefId());
                        dropped.getCellRef().setFaction(ESM::RefId());
                        dropped.getCellRef().setFactionRank(-2);
                        dropped.getCellRef().resetGlobalVariable();
                    }
                    dropped.getRefData().setReleasedEquipment(candidate.snapshot);
                    retryOnGround = candidate.allowGroundFallback && candidate.snapshot;
                    dropped = initObjectInCell(dropped, *cell, !candidate.snapshot, false);
                    if (!dropped.getRefData().getBaseNode())
                        throw std::runtime_error("Released equipment scene preparation failed");
                    if (candidate.snapshot)
                    {
                        if (!getAnimation(dropped))
                            throw std::runtime_error("Released equipment physics preparation failed");
                        mPhysics->initializeReleasedEquipment(dropped, ptr, candidate.linear, candidate.angular);
                        retryOnGround = false;
                        // Test hook: exercise rollback only
                        // after rendering, body creation and grip motion all exist.
                        if (const char* failure = std::getenv("OPENMW_RAGDOLL_RELEASE_TEST_FAIL");
                            failure && std::string_view(failure) == "prepared")
                            throw std::runtime_error("Injected released equipment preparation failure");
                    }
                }
                // Bound objects dissipate instead of becoming permanent loot:
                // native bound expiry only searches the original inventory.
                const int before = candidate.item.getCellRef().getCount();
                try
                {
                    inventory.remove(candidate.item, candidate.releaseCount, false);
                }
                catch (...)
                {
                    // Listener failures can occur after ContainerStore changed
                    // the count. Keep the successfully transferred real item.
                    committed = candidate.item.getCellRef().getCount() < before;
                    throw;
                }
                committed = true;
                publish();
                if (!dropped.isEmpty())
                {
                    if (!dead && !player && !isCreature
                        && (candidate.slot == InventoryStore::Slot_CarriedRight
                            || candidate.slot == InventoryStore::Slot_CarriedLeft))
                    {
                        mWorldModel.registerPtr(dropped);
                        if (dropped.getCellRef().getRefNum().isSet())
                            ptr.getClass().getCreatureStats(ptr).recordBrutalDroppedGear(
                                dropped.getCellRef().getRefNum(), candidate.slot, mTimeManager->getSimulationTime());
                    }
                    const auto [linear, angular] = candidate.snapshot ? mPhysics->getReleasedEquipmentVelocity(dropped)
                                                                     : std::pair<osg::Vec3f, osg::Vec3f>{};
                    auto& entries = mRagdollDroppedItems[ptr.getCellRef().getRefNum()];
                    entries.push_back({ SafePtr(dropped), candidate.item.getCellRef().getRefId(), candidate.slot,
                        linear, angular, candidate.error,
                        float(candidate.item.getCellRef().getCharge()), float(dropped.getCellRef().getCharge()),
                        candidate.item.getCellRef().getEnchantmentCharge(), dropped.getCellRef().getEnchantmentCharge(), true,
                        candidate.sourceObjectId });
                    if (entries.size() > 12)
                        entries.erase(entries.begin(), entries.begin() + (entries.size() - 12));
                    // Diagnostics do not retain an unbounded history of actors.
                    if (mRagdollDroppedItems.size() > 1024)
                        mRagdollDroppedItems.erase(mRagdollDroppedItems.begin());
                }
            }
            catch (const std::exception& error)
            {
                if (committed)
                {
                    // A post-removal listener failure must still publish the
                    // transferred real item with its original script identity.
                    try { publish(); }
                    catch (const std::exception& publicationError)
                    {
                        Log(Debug::Warning) << "Released equipment script publication failed: " << publicationError.what();
                    }
                }
                else
                {
                    if (!dropped.isEmpty())
                    {
                        const osg::ref_ptr<SceneUtil::PositionAttitudeTransform> preparedRoot = dropped.getRefData().getBaseNode();
                        // Never call ordinary deleteObject here: this object
                        // was not published to Lua and must emit no OnInactive.
                        if (preparedRoot || mPhysics->getObject(dropped))
                            mWorldScene->removeObjectFromScene(dropped, false, false);
                        // A renderer constructor may fail before registering
                        // its animation, leaving only the temporary root node.
                        if (preparedRoot)
                            while (preparedRoot->getNumParents())
                                preparedRoot->getParent(0)->removeChild(preparedRoot);
                        dropped.getCellRef().setCount(0);
                        dropped.getRefData().setLuaScripts(nullptr);
                        // Replace the existing same-ID registry entry before
                        // removing the failed reference; rollback need not
                        // allocate a new registry node after scene failure.
                        if (sourceBackup)
                        {
                            candidate.item.getRefData() = std::move(*sourceBackup);
                            mWorldModel.registerPtr(candidate.item);
                            sourceBackup.reset();
                        }
                        mWorldModel.deregisterLiveCellRef(*dropped.mRef);
                        dropped.getCellRef().unsetRefNum();
                    }
                    if (sourceBackup)
                    {
                        candidate.item.getRefData() = std::move(*sourceBackup);
                        mWorldModel.registerPtr(candidate.item);
                    }
                }
                Log(Debug::Warning) << "Equipment release failed for " << candidate.item.getCellRef().getRefId()
                    << ": " << error.what();
            }
            if (committed && !dropped.isEmpty())
                releaseShieldProjectiles(dropped, candidate.snapshot ? candidate.shieldProjectilesToDropped : osg::Matrixf());
            return committed;
        };
        bool released = false;
        for (auto& candidate : candidates)
        {
            bool retryOnGround = false;
            bool committed = release(candidate, retryOnGround);
            if (retryOnGround)
            {
                // The failed physical instance was rolled back. Use the ordinary
                // world model when the captured geometry cannot be restored.
                candidate.snapshot.reset();
                candidate.position = getGroundDropPosition(ptr);
                candidate.error = 0.f;
                committed = release(candidate, retryOnGround);
            }
            released = released || committed;
        }
        return released;
    }

    std::vector<RagdollDroppedItem> World::getNpcRagdollDroppedItems(const Ptr& ptr) const
    {
        const auto found = mRagdollDroppedItems.find(ptr.getCellRef().getRefNum());
        return found == mRagdollDroppedItems.end() ? std::vector<RagdollDroppedItem>() : found->second;
    }

    std::vector<osg::Vec3f> World::getReleasedEquipmentState(const Ptr& ptr) const
    {
        return mPhysics->getReleasedEquipmentState(ptr);
    }

    namespace
    {
        class ScopedNodeMask
        {
        public:
            ScopedNodeMask(osg::Node* node, osg::Node::NodeMask mask)
                : mNode(node)
                , mSavedMask(node ? node->getNodeMask() : 0)
            {
                if (mNode)
                    mNode->setNodeMask(mask);
            }

            ~ScopedNodeMask()
            {
                if (mNode)
                    mNode->setNodeMask(mSavedMask);
            }

            ScopedNodeMask(const ScopedNodeMask&) = delete;
            ScopedNodeMask& operator=(const ScopedNodeMask&) = delete;

        private:
            osg::Node* mNode;
            osg::Node::NodeMask mSavedMask;
        };
    }

    void World::processThrownObjects()
    {
        if (!mPhysics)
            return;
        auto lua = MWBase::Environment::get().getLuaManager();
        auto sounds = MWBase::Environment::get().getSoundManager();
        const auto playSound = [&](const osg::Vec3f& pos, std::string_view id) {
            if (sounds && !id.empty())
                sounds->playSound3D(pos, ESM::RefId::stringRefId(id), 1.f, 1.f);
        };
        const auto rayHitTriangle = [](const osg::Vec3f& orig, const osg::Vec3f& dir, float maxLen,
            const std::array<osg::Vec3f, 3>& tri, float& outT) -> bool {
            constexpr float eps = 1e-5f;
            const osg::Vec3f e1 = tri[1] - tri[0];
            const osg::Vec3f e2 = tri[2] - tri[0];
            const osg::Vec3f p = dir ^ e2;
            const float det = e1 * p;
            if (std::abs(det) < eps)
                return false;
            const float invDet = 1.f / det;
            const osg::Vec3f tvec = orig - tri[0];
            const float u = (tvec * p) * invDet;
            if (u < -0.02f || u > 1.02f)
                return false;
            const osg::Vec3f qvec = tvec ^ e1;
            const float v = (dir * qvec) * invDet;
            if (v < -0.02f || u + v > 1.02f)
                return false;
            const float t = (e2 * qvec) * invDet;
            if (t >= 0.f && t <= maxLen)
            {
                outT = t;
                return true;
            }
            return false;
        };

        const Ptr player = getPlayerPtr();
        if (const auto target = mPhysics->takeAdrenalineThrowTarget(player, BrutalInternal::sSlowMotionLead);
            !target.isEmpty())
            lua->projectileFinisher(player, target, MWMechanics::nextCombatAttackId(), "objectApproach");

        for (const auto& hit : mPhysics->takeThrownObjectHits())
        {
            osg::Vec3f flight = hit.velocity;
            const float speed = flight.normalize();
            if (speed < 1e-3f)
                flight = osg::Vec3f(0.f, 1.f, 0.f);

            // Thrown melee weapon striking world geometry / doors / furniture / soft objects / terrain.
            if (hit.spearWeapon && hit.worldHit)
            {
                if (hit.item.isEmpty() || !hit.item.isInCell() || hit.item.mRef->isDeleted())
                    continue;
                auto* itemNode = hit.item.getRefData().getBaseNode();
                auto surface = [&] {
                    ScopedNodeMask hideItem(itemNode, 0);
                    return mRendering->castRayForSurface(hit.hitPos - flight * 8.f, hit.hitPos + flight * 16.f);
                }();
                if (surface.mHit && (surface.mPosition - hit.hitPos).length2() > 16.f * 16.f)
                    surface = {};
                if (surface.mHit && !hit.worldTarget.isEmpty() && hit.targetLayer != MWPhysics::Layers::CAMERA_ONLY
                    && (surface.mObject.isEmpty() || surface.mObject != hit.worldTarget))
                    surface = {};

                const MWWorld::Ptr struck = !surface.mObject.isEmpty() ? surface.mObject : hit.worldTarget;
                const bool door = !struck.isEmpty() && struck.getClass().isDoor();
                const bool terrain = surface.mTerrain || hit.targetLayer == MWPhysics::Layers::HEIGHTMAP;
                const bool softFallback = !struck.isEmpty()
                    && (struck.getType() == ESM::REC_CLOT || struck.getType() == ESM::REC_BOOK);
                const std::string structure = !struck.isEmpty()
                    ? std::string(struck.getClass().getCorrectedModel(struck).value()) : std::string();
                MWWorld::SurfaceMaterial material = MWWorld::classifySurface(surface.mTexture, structure,
                    door ? MWWorld::SurfaceMaterial::Wood
                         : (terrain ? MWWorld::SurfaceMaterial::Earth
                                    : (softFallback ? MWWorld::SurfaceMaterial::Cloth
                                                    : MWWorld::SurfaceMaterial::Stone)));
                const osg::Vec3f point = surface.mHit ? surface.mPosition : hit.hitPos;
                osg::Vec3f normal = surface.mHit ? surface.mNormal : hit.hitNormal;
                if (normal.normalize() < 1e-4f)
                    normal = -flight;
                if (normal * flight > 0.f)
                    normal = -normal;

                // A thin static cloth wall hanging or floor rug (tapestry, banner, rug, carpet,
                // curtain, drape) cannot support an embedded weapon on its own and must never
                // let a weapon embed into stone/metal behind it.
                bool thinOverlayOnHardSurface = false;
                if (material == MWWorld::SurfaceMaterial::Cloth)
                {
                    const bool holdableSoft = !struck.isEmpty()
                        && (hit.targetDynamic || mPhysics->isDynamicObject(struck) || mPhysics->canHoldObject(struck));
                    if (!holdableSoft)
                    {
                        // If the struck object's own structural model is hard (e.g. a stone wall
                        // mesh with a carpet/tapestry texture sub-mesh), reject immediately.
                        const MWWorld::SurfaceMaterial modelMat
                            = MWWorld::classifySurface({}, structure, MWWorld::SurfaceMaterial::Unknown);
                        if (modelMat != MWWorld::SurfaceMaterial::Unknown && !MWWorld::takesMissiles(modelMat))
                        {
                            thinOverlayOnHardSurface = true;
                            material = modelMat;
                        }
                        else
                        {
                            // Separate static cloth hanging/rug: probe behind it along both flight
                            // and -normal (up to 28u) and only allow sticking if backed by a solid
                            // missile-taking surface (e.g. wood). Ignore `struck` only when `struck`
                            // itself is the cloth overlay, never ignoring a structural wall.
                            std::vector<MWWorld::ConstPtr> backIgnore{ hit.item };
                            bool struckIsClothOverlay = !struck.isEmpty()
                                && (hit.targetLayer == MWPhysics::Layers::CAMERA_ONLY
                                    || modelMat == MWWorld::SurfaceMaterial::Cloth);
                            if (struckIsClothOverlay)
                                backIgnore.push_back(struck);
                            const int backMask
                                = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR | MWPhysics::Layers::HEIGHTMAP;
                            auto backing = mPhysics->castRay(
                                point - flight * 2.f, point + flight * 28.f, backIgnore, {}, backMask);
                            if (!backing.mHit)
                                backing = mPhysics->castRay(
                                    point + normal * 2.f, point - normal * 28.f, backIgnore, {}, backMask);
                            if (!struckIsClothOverlay && !struck.isEmpty() && backing.mHit
                                && backing.mHitObject == struck)
                            {
                                std::vector<MWWorld::ConstPtr> behindIgnore{ hit.item, struck };
                                auto behind = mPhysics->castRay(
                                    point - flight * 2.f, point + flight * 28.f, behindIgnore, {}, backMask);
                                if (!behind.mHit)
                                    behind = mPhysics->castRay(
                                        point + normal * 2.f, point - normal * 28.f, behindIgnore, {}, backMask);
                                if (behind.mHit)
                                {
                                    struckIsClothOverlay = true;
                                    backing = behind;
                                }
                            }
                            if (!backing.mHit)
                            {
                                thinOverlayOnHardSurface = true;
                            }
                            else
                            {
                                const osg::Vec3f probeDir = (backing.mHitPos - point).length2() > 1e-4f
                                    ? [&] { osg::Vec3f d = backing.mHitPos - point; d.normalize(); return d; }()
                                    : flight;
                                auto backingSurface = [&] {
                                    ScopedNodeMask hideItem(itemNode, 0);
                                    ScopedNodeMask hideOverlay(
                                        struckIsClothOverlay ? struck.getRefData().getBaseNode() : nullptr, 0);
                                    return mRendering->castRayForSurface(
                                        backing.mHitPos - probeDir * 6.f, backing.mHitPos + probeDir * 12.f);
                                }();
                                const MWWorld::Ptr backObj = !backingSurface.mObject.isEmpty()
                                    ? backingSurface.mObject : backing.mHitObject;
                                const bool backDoor = !backObj.isEmpty() && backObj.getClass().isDoor();
                                const bool backTerrain = backingSurface.mTerrain
                                    || backing.mCollisionGroup == MWPhysics::Layers::HEIGHTMAP;
                                const std::string backModel = !backObj.isEmpty()
                                    ? std::string(backObj.getClass().getCorrectedModel(backObj).value())
                                    : std::string();
                                const MWWorld::SurfaceMaterial backMat = MWWorld::classifySurface(
                                    backingSurface.mTexture, backModel,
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

                const float closingSpeed = std::max(0.f, -(hit.velocity * normal));
                const bool grazing = std::abs(flight * normal) < 0.22f;
                const osg::Quat curRot = hit.hasPreImpactRot
                    ? hit.preImpactRot : (itemNode ? itemNode->getAttitude() : osg::Quat());
                const bool pointFirst = (!hit.hasPreImpactRot && !itemNode) || (curRot * hit.weaponAxis) * flight > 0.45f;

                if (hit.sharpWeapon && !thinOverlayOnHardSurface && MWWorld::takesMissiles(material)
                    && !grazing && pointFirst && speed >= 320.f)
                {
                    osg::Vec3f edgeHint = curRot * hit.weaponEdge;
                    edgeHint -= flight * (flight * edgeHint);
                    if (edgeHint.normalize() < 1e-3f)
                    {
                        edgeHint = flight ^ osg::Vec3f(0.f, 0.f, 1.f);
                        if (edgeHint.normalize() < 1e-3f)
                            edgeHint = osg::Vec3f(1.f, 0.f, 0.f);
                    }
                    const osg::Vec3f axisZ = edgeHint ^ flight;
                    const osg::Matrixf worldFrame(
                        edgeHint.x(), edgeHint.y(), edgeHint.z(), 0.f,
                        flight.x(), flight.y(), flight.z(), 0.f,
                        axisZ.x(), axisZ.y(), axisZ.z(), 0.f,
                        0.f, 0.f, 0.f, 1.f);
                    const osg::Matrixf localFrameT(
                        hit.weaponEdge.x(), hit.weaponAxis.x(), hit.weaponFlat.x(), 0.f,
                        hit.weaponEdge.y(), hit.weaponAxis.y(), hit.weaponFlat.y(), 0.f,
                        hit.weaponEdge.z(), hit.weaponAxis.z(), hit.weaponFlat.z(), 0.f,
                        0.f, 0.f, 0.f, 1.f);
                    const osg::Quat stuckRot = (localFrameT * worldFrame).getRotate();
                    const float depth = material == MWWorld::SurfaceMaterial::Earth
                        ? std::clamp(hit.weaponLength * .18f, 6.f, 14.f)
                        : std::clamp(hit.weaponLength * .14f, 5.f, 11.f);
                    const SafePtr safeItem(hit.item);
                    const osg::Vec3f origin = point + flight * (depth - hit.weaponTipY) - stuckRot * hit.shaftOffset;
                    syncDynamicObject(hit.item, origin, stuckRot, origin, stuckRot, true);
                    const Ptr movedItem = safeItem.ptrOrEmpty();
                    if (!movedItem.isEmpty() && movedItem.isInCell() && !movedItem.mRef->isDeleted())
                    {
                        const bool stuck = mPhysics->stickDynamicObject(movedItem, origin, stuckRot);
                        const bool loadDoor = door && struck.getCellRef().getTeleport();
                        const bool trackSurface = stuck && !struck.isEmpty() && struck.isInCell()
                            && !struck.mRef->isDeleted()
                            && ((door && !loadDoor) || hit.targetDynamic || mPhysics->isDynamicObject(struck)
                                || mPhysics->canHoldObject(struck));
                        if (trackSurface)
                            registerStuckSurfaceWeapon(movedItem, struck, origin, stuckRot);
                    }
                    playSound(point, material == MWWorld::SurfaceMaterial::Wood ? "Brutal Arrow Wood" : "Brutal Arrow Flesh");
                }
                else
                {
                    // Ricochet off hard surfaces or blunt/glancing bounce.
                    // At low closing speeds or gentle floor contacts, let Jolt settle the
                    // weapon naturally instead of injecting synthetic bounce/spin floors.
                    const bool gentleFloor = normal.z() > 0.7f && closingSpeed < 220.f;
                    if (closingSpeed >= 120.f && !gentleFloor)
                    {
                        const float bounce = material == MWWorld::SurfaceMaterial::Metal ? .30f
                            : (material == MWWorld::SurfaceMaterial::Stone ? .24f : .16f);
                        osg::Vec3f reflected = hit.velocity - normal * (2.f * (hit.velocity * normal));
                        reflected = reflected * bounce + normal * std::clamp(closingSpeed * .06f, 0.f, 45.f);
                        if (normal.z() < 0.7f)
                            reflected.z() += std::clamp(closingSpeed * .04f, 0.f, 16.f);
                        osg::Vec3f spinAxis = normal ^ flight;
                        if (spinAxis.normalize() < 1e-3f)
                            spinAxis = osg::Vec3f(1.f, 0.f, 0.f);
                        const osg::Vec3f ang = spinAxis * std::clamp(closingSpeed * .005f, 0.5f, 7.5f);
                        mPhysics->setDynamicObjectVelocity(hit.item, reflected, ang);
                    }
                    if (closingSpeed >= 60.f)
                    {
                        const std::string_view soundId = material == MWWorld::SurfaceMaterial::Metal
                            ? "Brutal Arrow Metal"
                            : (material == MWWorld::SurfaceMaterial::Stone ? "Brutal Arrow Stone" : "Brutal Arrow Wood");
                        playSound(point, soundId);
                    }
                    if ((material == MWWorld::SurfaceMaterial::Metal || material == MWWorld::SurfaceMaterial::Stone)
                        && closingSpeed >= 260.f)
                    {
                        spawnBrutalImpact("wall_sparks", point + normal * .6f, normal, 1.3f, false);
                    }
                }
                continue;
            }

            // Thrown melee weapon vs NPC shield check before body damage.
            if (hit.spearWeapon && !hit.victim.isEmpty() && MWMechanics::usesNpcMelee(hit.victim)
                && !hit.victim.getClass().getCreatureStats(hit.victim).isDead()
                && MWMechanics::canInterceptProjectileWithShield(hit.victim))
            {
                if (auto* npcAnim = dynamic_cast<MWRender::WeaponActorAnimation*>(getAnimation(hit.victim)))
                {
                    const auto triangles = npcAnim->getProjectileShieldTriangles();
                    const osg::Vec3f segStart = hit.hitPos - flight * 28.f;
                    constexpr float segLen = 64.f;
                    float bestT = segLen + 1.f;
                    for (const auto& tri : triangles)
                    {
                        float t = 0.f;
                        if (rayHitTriangle(segStart, flight, segLen, tri, t) && t < bestT)
                            bestT = t;
                    }
                    if (bestT <= segLen)
                    {
                        const osg::Vec3f shieldPos = segStart + flight * bestT;
                        const auto& inv = hit.victim.getClass().getInventoryStore(hit.victim);
                        const auto shieldSlot = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                        bool woodenShield = false;
                        if (shieldSlot != inv.end())
                        {
                            const std::string shieldModel(shieldSlot->getClass().getCorrectedModel(*shieldSlot).value());
                            const auto skill = shieldSlot->getClass().getEquipmentSkill(*shieldSlot);
                            const auto fallback = skill == ESM::Skill::HeavyArmor
                                ? MWWorld::SurfaceMaterial::Metal : MWWorld::SurfaceMaterial::Wood;
                            woodenShield = MWWorld::takesMissiles(MWWorld::classifySurface({}, shieldModel, fallback));
                        }
                        if (hit.sharpWeapon && woodenShield && speed >= 320.f && !hit.item.isEmpty()
                            && hit.item.isInCell() && !hit.item.mRef->isDeleted())
                        {
                            const auto& itemClass = hit.item.getClass();
                            const auto& cellRef = hit.item.getCellRef();
                            const auto model = itemClass.getCorrectedModel(hit.item);
                            const ESM::RefId itemId = cellRef.getRefId();
                            const bool enchanted = !itemClass.getEnchantment(hit.item).empty();
                            const int charge = cellRef.getCharge();
                            const bool damagedCondition
                                = (charge != -1
                                      && (!itemClass.hasItemHealth(hit.item)
                                          || charge != itemClass.getItemMaxHealth(hit.item)))
                                || cellRef.getChargeIntRemainder() != 0.f
                                || cellRef.getEnchantmentCharge() != -1.f;
                            const bool hasOwnership = !cellRef.getOwner().empty() || !cellRef.getFaction().empty()
                                || !cellRef.getGlobalVariable().empty();
                            const bool hasLocalScript = !itemClass.getScript(hit.item).empty()
                                || hit.item.getRefData().getLuaScripts() != nullptr;
                            const bool storeInInventory
                                = enchanted || damagedCondition || hasOwnership || hasLocalScript;
                            if (npcAnim->attachStuckProjectileToShield(
                                    model, shieldPos, flight, storeInInventory ? ESM::RefId() : itemId)
                                == MWRender::ProjectileAttachment::Attached)
                            {
                                // Default-state non-enchanted items are recorded in mEquippedShieldProjectiles
                                // and respawned by releaseShieldProjectiles() on shield drop; items with custom
                                // instance state (enchantment, damaged condition, ownership, or script) go to
                                // the victim's inventory with a visual-only shield mesh so state is preserved
                                // without duplicating the item.
                                if (storeInInventory)
                                    hit.victim.getClass().getContainerStore(hit.victim).add(hit.item, 1, false);
                                const int count = cellRef.getCount();
                                if (count > 1)
                                {
                                    hit.item.getCellRef().setCount(count - 1);
                                    const osg::Vec3f deflect = (-flight) * std::clamp(speed * .22f, 90.f, 260.f)
                                        + osg::Vec3f(0.f, 0.f, 35.f);
                                    mPhysics->setDynamicObjectVelocity(hit.item, deflect, osg::Vec3f(5.f, -3.f, 2.f));
                                }
                                else
                                    deleteObject(hit.item);
                                playSound(shieldPos, "Brutal Arrow Wood");
                                continue;
                            }
                        }
                        playSound(shieldPos, woodenShield ? "Brutal Arrow Wood" : "Brutal Arrow Metal");
                        if (!woodenShield && speed >= 360.f)
                            spawnBrutalImpact("sparks", shieldPos - flight * .6f, -flight, 1.3f, false, 0, "shield_block");
                        const osg::Vec3f deflect = (-flight) * std::clamp(speed * .22f, 90.f, 260.f)
                            + osg::Vec3f(0.f, 0.f, 35.f);
                        mPhysics->setDynamicObjectVelocity(hit.item, deflect, osg::Vec3f(5.f, -3.f, 2.f));
                        continue;
                    }
                }
            }

            const SafePtr safeItem(hit.item);
            const SafePtr safeVictim(hit.victim);
            const bool wasDead = !hit.victim.isEmpty() && hit.victim.getClass().isActor()
                && hit.victim.getClass().getCreatureStats(hit.victim).isDead();
            const auto res = mPhysics->applyNpcThrownHit(hit);
            if (res.applied)
            {
                Ptr item = safeItem.ptrOrEmpty();
                Ptr victim = safeVictim.ptrOrEmpty();
                bool wallPinStarted = false;
                if (hit.spearWeapon && hit.sharpWeapon && hit.pinWeapon && speed >= 320.f
                    && !item.isEmpty() && item.isInCell() && !item.mRef->isDeleted() && item.getRefData().isEnabled()
                    && !victim.isEmpty() && victim.isInCell() && !victim.mRef->isDeleted()
                    && victim.getRefData().isEnabled() && mPhysics->canPinVictim(victim))
                {
                    const auto& stats = victim.getClass().getCreatureStats(victim);
                    const bool killedByThrow = !wasDead && stats.isDead();
                    if (hit.adrenaline || killedByThrow)
                    {
                        const float maxRange = hit.adrenaline ? 340.f : 220.f;
                        std::vector<ConstPtr> ignore{ victim, item };
                        if (!hit.attacker.isEmpty())
                            ignore.push_back(hit.attacker);
                        // The hand is off the camera axis. The weapon converges on the
                        // crosshair at the victim. Extrapolating that convergence past a
                        // close target can push it sideways off a narrow wall or pillar.
                        // Continue down the sight line for an aimed throw, keeping the
                        // actual incoming direction for glancing or off-target throws.
                        const auto& direction = hit.pinAim * flight > .9f ? hit.pinAim : flight;
                        const auto probe = mPhysics->probeWallPinSurface(hit.hitPos, direction, maxRange, ignore);
                        if (probe.found)
                            wallPinStarted = tryStartWeaponWallPin(hit, item, victim, res, flight, speed, probe);
                    }
                }

                item = safeItem.ptrOrEmpty();
                victim = safeVictim.ptrOrEmpty();
                lua->thrownObjectHit(hit.attacker, item, victim, hit.hitPos, hit.hitNormal, hit.velocity,
                    hit.mass, hit.adrenaline, res.headHit, res.knockedDown || wallPinStarted, res.reaction,
                    res.damage, hit.thrown);

                item = safeItem.ptrOrEmpty();
                victim = safeVictim.ptrOrEmpty();
                if (!wallPinStarted && hit.spearWeapon
                    && !item.isEmpty() && item.isInCell() && !item.mRef->isDeleted()
                    && !victim.isEmpty() && victim.isInCell() && !victim.mRef->isDeleted()
                    && victim.getRefData().isEnabled() && victim != getPlayerPtr())
                {
                    if (hit.sharpWeapon && speed >= 320.f)
                    {
                        if (auto* animation = getAnimation(victim))
                        {
                            auto contact = animation->findProjectileContact(hit.hitPos, flight);
                            if (!contact)
                                contact = animation->findProjectileContact(hit.hitPos + flight * 12.f, flight);
                            if (contact)
                            {
                                const auto model = item.getClass().getCorrectedModel(item);
                                const ESM::RefId itemId = item.getCellRef().getRefId();
                                const float embed = std::clamp(
                                    hit.weaponLength * .42f * std::clamp(speed / 1200.f, .55f, 1.25f), 7.f, 28.f);
                                if (animation->attachStuckProjectile(model, *contact, flight, itemId, nullptr, embed)
                                    == MWRender::ProjectileAttachment::Attached)
                                {
                                    victim.getClass().getContainerStore(victim).add(item, 1, false);
                                    const int count = item.getCellRef().getCount();
                                    if (count > 1)
                                    {
                                        item.getCellRef().setCount(count - 1);
                                        mPhysics->setDynamicObjectVelocity(item, flight * 24.f - osg::Z_AXIS * 42.f,
                                            osg::Vec3f(5.f, -3.f, 2.f));
                                    }
                                    else
                                        deleteObject(item);
                                    playSound(contact->mPosition, "Brutal Arrow Flesh");
                                    const bool redBlood = victim.getClass().isNpc()
                                        ? victim.get<ESM::NPC>()->mBase->mBloodType == 0
                                        : (victim.getType() == ESM::REC_CREA
                                            && victim.get<ESM::Creature>()->mBase->mBloodType == 0);
                                    if (Settings::game().mBrutalEnabled && Settings::game().mNpcBloodDecals && redBlood)
                                    {
                                        if (auto* actorAnim = dynamic_cast<MWRender::ActorAnimation*>(animation))
                                            actorAnim->addBloodDecal(contact->mPosition, contact->mNormal, "projectile",
                                                false, contact->mPart);
                                    }
                                }
                            }
                        }
                    }
                    else if (!hit.sharpWeapon)
                    {
                        playSound(hit.hitPos, "Heavy Armor Hit");
                    }
                }
            }
        }
        for (const auto& impact : mPhysics->takeDynamicImpacts())
            if (!player.isEmpty())
                lua->dynamicObjectImpact(player, impact.item, impact.position, impact.normal, impact.speed);
    }

    namespace
    {
        void playPinSound(const osg::Vec3f& pos, std::string_view id)
        {
            if (auto sounds = MWBase::Environment::get().getSoundManager(); sounds && !id.empty())
                sounds->playSound3D(pos, ESM::RefId::stringRefId(id), 1.f, 1.f);
        }

        bool actorHasRedBlood(const MWWorld::Ptr& ptr)
        {
            if (ptr.isEmpty())
                return false;
            if (ptr.getClass().isNpc())
                return ptr.get<ESM::NPC>()->mBase->mBloodType == 0;
            return ptr.getType() == ESM::REC_CREA && ptr.get<ESM::Creature>()->mBase->mBloodType == 0;
        }

        osg::Quat alignWeaponToDirection(const osg::Quat& currentRot, const osg::Vec3f& dir,
            const osg::Vec3f& weaponEdge, const osg::Vec3f& weaponAxis, const osg::Vec3f& weaponFlat)
        {
            osg::Vec3f flight = dir;
            if (flight.normalize() < 1e-4f)
                flight = osg::Vec3f(0.f, 1.f, 0.f);
            osg::Vec3f edgeHint = currentRot * weaponEdge;
            edgeHint -= flight * (flight * edgeHint);
            if (edgeHint.normalize() < 1e-3f)
            {
                edgeHint = flight ^ osg::Vec3f(0.f, 0.f, 1.f);
                if (edgeHint.normalize() < 1e-3f)
                    edgeHint = osg::Vec3f(1.f, 0.f, 0.f);
            }
            const osg::Vec3f axisZ = edgeHint ^ flight;
            const osg::Matrixf worldFrame(
                edgeHint.x(), edgeHint.y(), edgeHint.z(), 0.f,
                flight.x(), flight.y(), flight.z(), 0.f,
                axisZ.x(), axisZ.y(), axisZ.z(), 0.f,
                0.f, 0.f, 0.f, 1.f);
            const osg::Matrixf localFrameT(
                weaponEdge.x(), weaponAxis.x(), weaponFlat.x(), 0.f,
                weaponEdge.y(), weaponAxis.y(), weaponFlat.y(), 0.f,
                weaponEdge.z(), weaponAxis.z(), weaponFlat.z(), 0.f,
                0.f, 0.f, 0.f, 1.f);
            return (localFrameT * worldFrame).getRotate();
        }

        osg::Vec3f carryWeaponOffset(
            const osg::Vec3f& pinDir, float partClearance, float weaponTipY, float weaponBladeLength)
        {
            // Keep the blade driven deeply through the impaled body during flight so the tip
            // clearly protrudes out the back while the hilt sits close to the front surface.
            const float partRadius = std::max(4.f, partClearance - 1.5f);
            const float excess = std::max(8.f, weaponBladeLength - partRadius * 2.f);
            const float tipAhead = std::min(weaponBladeLength * .5f,
                partRadius + std::clamp(excess * 0.65f, 6.f, 26.f));
            return pinDir * (tipAhead - weaponTipY);
        }
    }

    bool World::tryPinRangedKill(const Ptr& victim, const ESM::RefId& ammo, std::uint64_t attackId,
        const osg::Vec3f& point, const osg::Vec3f& flight, bool headHit)
    {
        if (!mPhysics || !mProjectileManager
            || !(Settings::game().mBrutalDynamicProps || Settings::game().mBrutalObjectGrab)
            || !mPhysics->canPinVictim(victim)
            || !victim.getClass().getCreatureStats(victim).isDead() || ammo.empty() || !attackId)
            return false;
        const auto* record = mStore.get<ESM::Weapon>().search(ammo);
        if (!record || !record->mEnchant.empty()
            || (record->mData.mType != ESM::WeaponType::Arrow && record->mData.mType != ESM::WeaponType::Bolt))
            return false;
        auto* animation = getAnimation(victim);
        osg::Vec3f dir = flight;
        if (!animation || !animation->hasStuckProjectile(ammo, attackId) || dir.normalize() < 1e-4f)
            return false;
        const Ptr player = getPlayerPtr();
        const auto probe = mPhysics->probeWallPinSurface(point, dir, 350.f, { victim, player });
        if (!probe.found)
            return false;
        const float preIncidence = -(probe.pinDir * probe.wallNormal);
        if (preIncidence <= 0.f)
            return false;

        // landProjectile already embedded a recoverable missile before the
        // asynchronous damage callback. Transfer that exact hit once. Spent
        // enchantments, broken missiles and earlier hits never create a copy.
        auto& store = victim.getClass().getContainerStore(victim);
        if (store.count(ammo) < 1)
            return false;
        ManualRef ref(mStore, ammo, 1);
        const auto model = ref.getPtr().getClass().getCorrectedModel(ref.getPtr());
        const auto [low, high] = mProjectileManager->missileYBounds(model);
        const bool reversed = MWRender::projectileModelFacesBackward(model);
        MWPhysics::ThrownObjectHit hit;
        hit.attacker = player;
        hit.hitPos = point;
        hit.pinWeapon = true;
        hit.adrenaline = true;
        hit.weaponLength = hit.weaponBladeLength = high - low;
        hit.weaponTipY = reversed ? -low : high;
        if (reversed)
        {
            hit.weaponAxis = -hit.weaponAxis;
            hit.weaponFlat = -hit.weaponFlat;
        }
        if (!(hit.weaponLength > 0.f) || !(hit.weaponTipY > 0.f && hit.weaponTipY <= 1024.f))
            return false;
        float estBodyThickness = headHit ? 16.f : 23.f;
        if (victim.getType() == ESM::REC_CREA)
        {
            const osg::Vec3f he = getHalfExtents(victim);
            estBodyThickness = std::clamp(std::min(he.x(), he.y()) * 1.4f, 14.f, 70.f);
        }
        else
        {
            estBodyThickness *= std::max(0.5f, victim.getCellRef().getScale());
        }
        if (hit.weaponBladeLength < (.5f * estBodyThickness + 1.5f) / preIncidence + 2.f)
            return false;
        const Ptr item = mProjectileManager->placeMissile(ammo, point, dir, 6.f);
        if (item.isEmpty())
            return false;
        if (store.remove(ammo, 1) != 1)
        {
            deleteObject(item);
            return false;
        }
        if (!animation->detachStuckProjectile(ammo, attackId))
            Log(Debug::Warning) << "Failed to detach stuck projectile " << ammo << " after inventory removal";

        const SafePtr safeItem(item);
        const SafePtr safeVictim(victim);
        MWPhysics::ThrownObjectHitResult result;
        result.headHit = headHit;
        if (tryStartWeaponWallPin(hit, item, victim, result, dir, 1200.f, probe))
            return true;
        const Ptr liveItem = safeItem.ptrOrEmpty();
        const Ptr liveVictim = safeVictim.ptrOrEmpty();
        if (!liveItem.isEmpty() && liveItem.isInCell() && !liveItem.mRef->isDeleted()
            && liveItem.getRefData().isEnabled())
        {
            mPhysics->wakeDynamicProp(liveItem);
            if (!liveVictim.isEmpty() && liveVictim.isInCell() && !liveVictim.mRef->isDeleted())
                mPhysics->excludeMissileFromActor(liveItem, liveVictim);
        }
        return false;
    }

    bool World::tryStartWeaponWallPin(const MWPhysics::ThrownObjectHit& hit, Ptr item, Ptr victim,
        const MWPhysics::ThrownObjectHitResult& res, const osg::Vec3f& flight, float speed,
        const MWPhysics::WallPinProbeResult& probe)
    {
        if (!mPhysics || !probe.found || !hit.pinWeapon
            || victim.isEmpty() || !victim.isInCell() || victim.mRef->isDeleted() || !victim.getRefData().isEnabled()
            || item.isEmpty() || !item.isInCell() || item.mRef->isDeleted() || !item.getRefData().isEnabled())
            return false;

        // Pre-check blade length vs body thickness at the struck region BEFORE dealing
        // adrenaline pin-kill damage, so a short dagger cannot pin through a torso or skull.
        constexpr float minWallPenetration = 6.f;
        const float preIncidence = -(probe.pinDir * probe.wallNormal);
        if (preIncidence <= 0.f)
            return false;
        float estBodyThickness = res.headHit ? 16.f : 23.f;
        if (victim.getType() == ESM::REC_CREA)
        {
            const osg::Vec3f he = getHalfExtents(victim);
            estBodyThickness = std::clamp(std::min(he.x(), he.y()) * 1.4f, 14.f, 70.f);
        }
        else
        {
            estBodyThickness *= std::max(0.5f, victim.getCellRef().getScale());
        }
        // The guard only needs to clear the front half of the body.
        // Obliqueness increases the distance from its center to the wall.
        const auto fitsBlade = [&](float thickness) {
            if (hit.spearWeapon)
                return hit.weaponBladeLength >= .5f * thickness * (1.f + 1.f / preIncidence) + minWallPenetration;
            return hit.weaponBladeLength >= (.5f * thickness + 1.5f) / preIncidence + 2.f;
        };
        if (!fitsBlade(estBodyThickness))
            return false;

        const SafePtr safeVictim(victim);
        const SafePtr safeItem(item);
        {
            auto& preStats = victim.getClass().getCreatureStats(victim);
            if (hit.adrenaline && !preStats.isDead())
            {
                const float lethalDmg = std::max(0.f, preStats.getHealth().getCurrent()) + 5.f;
                const ESM::RefId objId = item.getCellRef().getRefId();
                const bool prevPowered = std::exchange(preStats.mBrutalKillFromPowered, true);
                struct RestorePowered
                {
                    const SafePtr& victimRef;
                    bool previous;
                    ~RestorePowered()
                    {
                        if (const Ptr current = victimRef.ptrOrEmpty(); !current.isEmpty() && current.isInCell()
                            && !current.mRef->isDeleted() && current.getClass().isActor())
                            current.getClass().getCreatureStats(current).mBrutalKillFromPowered = previous;
                    }
                } restore{ safeVictim, prevPowered };
                victim.getClass().onHit(victim, { { "health", lethalDmg } }, objId, hit.attacker, true,
                    MWMechanics::DamageSourceType::Ranged);
            }
        }
        victim = safeVictim.ptrOrEmpty();
        item = safeItem.ptrOrEmpty();
        if (victim.isEmpty() || !victim.isInCell() || victim.mRef->isDeleted() || !victim.getRefData().isEnabled()
            || item.isEmpty() || !item.isInCell() || item.mRef->isDeleted() || !item.getRefData().isEnabled())
            return false;

        const auto& stats = victim.getClass().getCreatureStats(victim);
        if (!stats.isDead())
            return false;

        if (!mPhysics->hasRagdoll(victim))
        {
            if (!startNpcRagdoll(victim, {}, hit.hitPos))
                return false;
        }
        else if (mPhysics->promoteRagdollToCorpse(victim))
        {
            releaseNpcRagdollEquipment(victim, true);
        }

        std::size_t part = 0;
        float partClearance = 11.5f;
        if (!mPhysics->chooseRagdollWallPinPart(victim, hit.hitPos, res.headHit, part, partClearance))
            return false;

        // A sword must leave the guard outside the body. Unguarded
        // missiles (notably short bolts) may sink into the struck part.
        const float actualThickness = std::max(6.f, (partClearance - 1.5f) * 2.0f);
        if (!fitsBlade(actualThickness))
            return false;

        auto* itemNode = item.getRefData().getBaseNode();
        const osg::Quat curRot = itemNode ? itemNode->getAttitude() : osg::Quat();
        const osg::Quat weaponRot = alignWeaponToDirection(
            curRot, probe.pinDir, hit.weaponEdge, hit.weaponAxis, hit.weaponFlat);
        const float carrySpeed = hit.adrenaline
            ? std::clamp(speed * 0.85f, 880.f, 1280.f)
            : std::clamp(speed * 0.72f, 680.f, 1020.f);
        const float maxTime = std::clamp(probe.distance / carrySpeed + 0.25f, 0.22f, 0.68f);

        if (!mPhysics->startRagdollWallPinCarry(
                victim, part, probe.wallPos, probe.wallNormal, probe.pinDir, carrySpeed, maxTime, partClearance))
            return false;

        // Inventory missiles normally have no collision body. Their world
        // reference and render node still follow the same carry and save path.
        if (mPhysics->isDynamicObject(item))
            mPhysics->setDynamicObjectKinematicForPin(item);
        osg::Vec3f renderedCenter;
        const osg::Vec3f partCenter = mPhysics->getRagdollPartCenter(victim, part, &renderedCenter);
        const osg::Vec3f shaftOffset = weaponRot * hit.shaftOffset;
        const auto offset = carryWeaponOffset(probe.pinDir, partClearance, hit.weaponTipY, hit.weaponBladeLength)
            - shaftOffset;
        const osg::Vec3f carryOrigin = partCenter + offset;
        syncDynamicObject(item, carryOrigin, weaponRot, renderedCenter + offset, weaponRot, true);
        const Ptr movedWeapon = safeItem.ptrOrEmpty();
        victim = safeVictim.ptrOrEmpty();
        if (movedWeapon.isEmpty() || !movedWeapon.isInCell() || movedWeapon.mRef->isDeleted()
            || !movedWeapon.getRefData().isEnabled() || victim.isEmpty() || !victim.isInCell()
            || victim.mRef->isDeleted() || !victim.getRefData().isEnabled())
        {
            if (!victim.isEmpty())
                mPhysics->releaseRagdollWallPin(victim, false);
            return false;
        }
        mPhysics->setPinnedWeaponPose(movedWeapon, carryOrigin, weaponRot);

        // Arrows and bolts emitted their impact and wound in landProjectile.
        if (hit.spearWeapon)
            playPinSound(hit.hitPos, "Brutal Arrow Flesh");
        if (hit.spearWeapon && Settings::game().mBrutalEnabled && actorHasRedBlood(victim))
        {
            if (Settings::game().mBrutalBloodEffects)
                spawnBrutalImpact("blood", hit.hitPos, probe.pinDir, hit.adrenaline ? 1.8f : 1.3f, hit.adrenaline);
            if (Settings::game().mNpcBloodDecals)
            {
                if (auto* actorAnim = dynamic_cast<MWRender::ActorAnimation*>(getAnimation(victim)))
                {
                    if (const auto contact = actorAnim->findProjectileContact(hit.hitPos, flight))
                        actorAnim->addBloodDecal(contact->mPosition, contact->mNormal, "projectile",
                            hit.adrenaline, contact->mPart);
                }
            }
        }

        // Replace any existing wall-pin record referencing the same victim or weapon.
        std::erase_if(mWallPins, [&](const WallPinRecord& existing) {
            return existing.victim.ptrOrEmpty() == victim || existing.weapon.ptrOrEmpty() == movedWeapon;
        });

        WallPinRecord rec;
        rec.victim = safeVictim;
        rec.weapon = safeItem;
        if (!probe.surface.isEmpty())
        {
            rec.surface = SafePtr(probe.surface);
            if (const auto tm = mPhysics->getObjectTransform(probe.surface))
            {
                rec.surfaceLastTransform = *tm;
                rec.hasSurfaceTransform = true;
            }
        }
        rec.part = part;
        rec.wallPos = probe.wallPos;
        rec.wallNormal = probe.wallNormal;
        rec.pinDir = probe.pinDir;
        rec.pinWorldPos = probe.wallPos + probe.wallNormal * partClearance;
        rec.weaponOrigin = carryOrigin;
        rec.shaftOffset = shaftOffset;
        rec.weaponRot = weaponRot;
        rec.weaponTipY = hit.weaponTipY;
        rec.weaponLength = std::max(8.f, hit.weaponLength);
        rec.weaponBladeLength = hit.weaponBladeLength;
        rec.partClearance = partClearance;
        rec.carrying = true;
        rec.adrenaline = hit.adrenaline;
        mWallPins.push_back(std::move(rec));
        return true;
    }

    void World::updateWallPins()
    {
        if (!mPhysics || (mWallPins.empty() && mStuckSurfaceWeapons.empty()))
            return;

        for (auto it = mWallPins.begin(); it != mWallPins.end();)
        {
            auto& rec = *it;
            const Ptr victim = rec.victim.ptrOrEmpty();
            if (victim.isEmpty() || !victim.isInCell() || victim.mRef->isDeleted() || !mPhysics->hasRagdoll(victim))
            {
                if (rec.carrying)
                {
                    if (const Ptr weapon = rec.weapon.ptrOrEmpty();
                        !weapon.isEmpty() && weapon.isInCell() && !weapon.mRef->isDeleted())
                    {
                        mPhysics->stickDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot);
                        mPhysics->wakeDynamicProp(weapon);
                    }
                }
                it = mWallPins.erase(it);
                continue;
            }

            if (rec.carrying)
            {
                Ptr weapon = rec.weapon.ptrOrEmpty();
                if (weapon.isEmpty() || !weapon.isInCell() || weapon.mRef->isDeleted()
                    || weapon == mPhysics->getHeldObject())
                {
                    mPhysics->cancelRagdollWallPinCarry(victim);
                    it = mWallPins.erase(it);
                    continue;
                }

                osg::Vec3f arrivedWallPos;
                osg::Vec3f arrivedWallNormal;
                JPH::BodyID arrivedSurfaceId;
                const auto status = mPhysics->pollRagdollWallPinCarry(
                    victim, arrivedWallPos, arrivedWallNormal, arrivedSurfaceId);

                if (status == MWPhysics::WallPinCarryStatus::Carrying)
                {
                    osg::Vec3f renderedCenter;
                    const osg::Vec3f partCenter = mPhysics->getRagdollPartCenter(victim, rec.part, &renderedCenter);
                    const auto offset = carryWeaponOffset(
                        rec.pinDir, rec.partClearance, rec.weaponTipY, rec.weaponBladeLength) - rec.shaftOffset;
                    const osg::Vec3f carryOrigin = partCenter + offset;
                    rec.weaponOrigin = carryOrigin;
                    // This weapon is kinematic during carry. Follow the visible link
                    // between ticks while keeping the pin and collider on the real body.
                    syncDynamicObject(weapon, carryOrigin, rec.weaponRot, renderedCenter + offset, rec.weaponRot, true);
                    weapon = rec.weapon.ptrOrEmpty();
                    if (!weapon.isEmpty())
                        mPhysics->setPinnedWeaponPose(weapon, carryOrigin, rec.weaponRot);
                    ++it;
                    continue;
                }

                if (status == MWPhysics::WallPinCarryStatus::Arrived)
                {
                    osg::Vec3f normal = arrivedWallNormal;
                    if (normal.normalize() < 1e-4f)
                        normal = rec.wallNormal;
                    if (normal * rec.pinDir > 0.f)
                        normal = -normal;
                    const osg::Vec3f desiredPinPos = arrivedWallPos + normal * rec.partClearance;

                    if (!mPhysics->lockRagdollWallPin(victim, rec.part, desiredPinPos, rec.pinDir, normal, true))
                    {
                        mPhysics->cancelRagdollWallPinCarry(victim);
                        mPhysics->stickDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot);
                        mPhysics->wakeDynamicProp(weapon);
                        it = mWallPins.erase(it);
                        continue;
                    }

                    // The lock can push the link out from a sloped surface.
                    // Measure again from that final center, using the same ray
                    // for the length test and placement (never the old plane).
                    const osg::Vec3f pinBodyPos = mPhysics->getRagdollPartCenter(victim, rec.part);
                    const float partRadius = std::max(4.f, rec.partClearance - 1.5f);
                    const bool missile = weapon.getType() == ESM::REC_WEAP
                        && (weapon.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::Arrow
                            || weapon.get<ESM::Weapon>()->mBase->mData.mType == ESM::WeaponType::Bolt);
                    const auto surface = mPhysics->castRay(pinBodyPos - rec.pinDir * partRadius,
                        pinBodyPos + rec.pinDir * rec.weaponBladeLength, { victim, weapon }, {},
                        MWPhysics::Layers::SCENERY, MWPhysics::Layers::PROJECTILE);
                    const float distance = (surface.mHitPos - pinBodyPos) * rec.pinDir;
                    const float front = missile ? 0.f : partRadius;
                    const float excess = rec.weaponBladeLength - distance - front;
                    const float minEmbed = missile ? 2.f : 6.f;
                    const bool clutterSurface = !surface.mHitObject.isEmpty()
                        && (surface.mHitObject.getClass().isItem(surface.mHitObject)
                            || surface.mHitObject.getType() == ESM::REC_LIGH)
                        && mPhysics->canHoldObject(surface.mHitObject);
                    if (!surface.mHit || distance <= 0.f || excess < minEmbed || clutterSurface)
                    {
                        mPhysics->releaseRagdollWallPin(victim, true);
                        mPhysics->stickDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot);
                        mPhysics->wakeDynamicProp(weapon);
                        mPhysics->excludeMissileFromActor(weapon, victim);
                        it = mWallPins.erase(it);
                        continue;
                    }
                    arrivedWallPos = surface.mHitPos;
                    normal = surface.mHitNormal;
                    if (normal.normalize() < 1e-4f)
                        normal = -rec.pinDir;
                    else if (normal * rec.pinDir > 0.f)
                        normal = -normal;
                    const float maxEmbedKeepGuard = std::max(6.f, excess - 3.5f);
                    const float wallEmbed = missile ? std::clamp(excess * .16f, minEmbed, 8.f)
                        : std::clamp(excess * .78f, std::min(10.f, maxEmbedKeepGuard), std::min(46.f, maxEmbedKeepGuard));
                    const osg::Vec3f weaponOrigin = arrivedWallPos + rec.pinDir * (wallEmbed - rec.weaponTipY)
                        - rec.shaftOffset;

                    syncDynamicObject(weapon, weaponOrigin, rec.weaponRot, weaponOrigin, rec.weaponRot, true);
                    weapon = rec.weapon.ptrOrEmpty();
                    if (!weapon.isEmpty())
                    {
                        mPhysics->stickDynamicObject(weapon, weaponOrigin, rec.weaponRot);
                        mPhysics->excludeWeaponFromRagdoll(weapon, victim);
                    }

                    rec.surface = SafePtr(surface.mHitObject);
                    rec.hasSurfaceTransform = false;
                    if (const auto tm = mPhysics->getObjectTransform(surface.mHitObject))
                    {
                        rec.surfaceLastTransform = *tm;
                        rec.hasSurfaceTransform = true;
                    }

                    // Surface impact sound & VFX.
                    auto* itemNode = !weapon.isEmpty() ? weapon.getRefData().getBaseNode() : nullptr;
                    const auto surf = [&] {
                        ScopedNodeMask hideItem(itemNode, 0);
                        return mRendering->castRayForSurface(arrivedWallPos - rec.pinDir * 18.f,
                            arrivedWallPos + rec.pinDir * 24.f);
                    }();
                    const Ptr struck = surf.mObject;
                    const bool door = !struck.isEmpty() && struck.getClass().isDoor();
                    const std::string structure = !struck.isEmpty()
                        ? std::string(struck.getClass().getCorrectedModel(struck).value()) : std::string();
                    const MWWorld::SurfaceMaterial material = MWWorld::classifySurface(surf.mTexture, structure,
                        door ? MWWorld::SurfaceMaterial::Wood
                             : (surf.mTerrain ? MWWorld::SurfaceMaterial::Earth : MWWorld::SurfaceMaterial::Stone));
                    const std::string_view hitSound = material == MWWorld::SurfaceMaterial::Metal
                        ? "Brutal Arrow Metal"
                        : (material == MWWorld::SurfaceMaterial::Stone
                            ? "Brutal Arrow Stone"
                            : (material == MWWorld::SurfaceMaterial::Wood ? "Brutal Arrow Wood" : "Brutal Arrow Flesh"));
                    playPinSound(arrivedWallPos, hitSound);
                    if (material == MWWorld::SurfaceMaterial::Stone || material == MWWorld::SurfaceMaterial::Metal)
                        spawnBrutalImpact("wall_sparks", arrivedWallPos + normal * 0.6f, normal, 1.3f, false);
                    if (Settings::game().mBrutalEnabled && Settings::game().mBrutalBloodEffects
                        && actorHasRedBlood(victim))
                    {
                        spawnBrutalImpact("blood", arrivedWallPos + normal * 2.5f, rec.pinDir,
                            rec.adrenaline ? 2.0f : 1.5f, rec.adrenaline);
                        spawnBrutalImpact("blood", arrivedWallPos + normal * 2.5f, normal, 1.2f, false);
                    }

                    rec.wallPos = arrivedWallPos;
                    rec.wallNormal = normal;
                    rec.pinWorldPos = pinBodyPos;
                    rec.weaponOrigin = weaponOrigin;
                    rec.carrying = false;
                    ++it;
                    continue;
                }

                // Carry failed (timed out / blocked mid-flight): fall back cleanly to sticking in body or dropping.
                mPhysics->cancelRagdollWallPinCarry(victim);
                bool stuckInBody = false;
                if (auto* animation = getAnimation(victim))
                {
                    const osg::Vec3f partCenter = mPhysics->getRagdollPartCenter(victim, rec.part);
                    auto contact = animation->findProjectileContact(partCenter, rec.pinDir);
                    if (contact)
                    {
                        const auto model = weapon.getClass().getCorrectedModel(weapon);
                        const ESM::RefId itemId = weapon.getCellRef().getRefId();
                        const float embed = std::clamp(rec.weaponLength * .42f, 7.f, 28.f);
                        if (animation->attachStuckProjectile(model, *contact, rec.pinDir, itemId, nullptr, embed)
                            == MWRender::ProjectileAttachment::Attached)
                        {
                            victim.getClass().getContainerStore(victim).add(
                                weapon, std::max(1, weapon.getCellRef().getCount()), false);
                            deleteObject(weapon);
                            stuckInBody = true;
                        }
                    }
                }
                if (!stuckInBody)
                {
                    mPhysics->stickDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot);
                    mPhysics->wakeDynamicProp(weapon);
                }
                it = mWallPins.erase(it);
                continue;
            }

            // Locked pin: track movable surfaces (e.g. swinging doors) and release if the weapon is pulled out.
            if (!mPhysics->isRagdollWallPinned(victim))
            {
                it = mWallPins.erase(it);
                continue;
            }
            if (rec.surface.id().isSet())
            {
                const Ptr surfPtr = rec.surface.ptrOrEmpty();
                if (surfPtr.isEmpty() || !surfPtr.isInCell() || surfPtr.mRef->isDeleted()
                    || !surfPtr.getRefData().isEnabled())
                {
                    mPhysics->releaseRagdollWallPin(victim, true);
                    if (auto* anim = getAnimation(victim))
                        anim->setRagdollSleeping(false);
                    if (const Ptr weapon = rec.weapon.ptrOrEmpty();
                        !weapon.isEmpty() && weapon.isInCell() && !weapon.mRef->isDeleted()
                        && weapon != mPhysics->getHeldObject())
                        mPhysics->wakeDynamicProp(weapon);
                    it = mWallPins.erase(it);
                    continue;
                }
                if (const auto curTm = mPhysics->getObjectTransform(surfPtr))
                {
                    if (rec.hasSurfaceTransform)
                    {
                        const osg::Vec3d oldTrans = rec.surfaceLastTransform.getTrans();
                        const osg::Vec3d curTrans = curTm->getTrans();
                        const osg::Quat oldQ = rec.surfaceLastTransform.getRotate();
                        const osg::Quat curQ = curTm->getRotate();
                        const double rotDot = std::abs(
                            oldQ.x() * curQ.x() + oldQ.y() * curQ.y() + oldQ.z() * curQ.z() + oldQ.w() * curQ.w());
                        if ((curTrans - oldTrans).length2() > 1e-3 || rotDot < 0.999999)
                        {
                            const osg::Matrixd delta = osg::Matrixd::inverse(rec.surfaceLastTransform) * (*curTm);
                            rec.wallPos = osg::Vec3f(osg::Vec3d(rec.wallPos) * delta);
                            rec.pinWorldPos = osg::Vec3f(osg::Vec3d(rec.pinWorldPos) * delta);
                            rec.weaponOrigin = osg::Vec3f(osg::Vec3d(rec.weaponOrigin) * delta);
                            rec.wallNormal = osg::Vec3f(osg::Matrixd::transform3x3(osg::Vec3d(rec.wallNormal), delta));
                            rec.wallNormal.normalize();
                            rec.pinDir = osg::Vec3f(osg::Matrixd::transform3x3(osg::Vec3d(rec.pinDir), delta));
                            rec.pinDir.normalize();
                            rec.weaponRot = (osg::Matrixd::rotate(rec.weaponRot) * delta).getRotate();
                            rec.surfaceLastTransform = *curTm;

                            Ptr weapon = rec.weapon.ptrOrEmpty();
                            if (!weapon.isEmpty() && weapon.isInCell() && !weapon.mRef->isDeleted()
                                && weapon != mPhysics->getHeldObject())
                            {
                                syncDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot, rec.weaponOrigin,
                                    rec.weaponRot, true);
                                weapon = rec.weapon.ptrOrEmpty();
                                if (!weapon.isEmpty())
                                {
                                    mPhysics->stickDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot);
                                    mPhysics->excludeWeaponFromRagdoll(weapon, victim);
                                }
                            }
                            mPhysics->updateRagdollWallPinAnchor(victim, rec.pinWorldPos, rec.pinDir, rec.wallNormal);
                            if (auto* anim = getAnimation(victim))
                                anim->setRagdollSleeping(false);
                        }
                    }
                    else
                    {
                        rec.surfaceLastTransform = *curTm;
                        rec.hasSurfaceTransform = true;
                    }
                }
            }

            const Ptr weapon = rec.weapon.ptrOrEmpty();
            const bool weaponPulled = weapon.isEmpty() || !weapon.isInCell() || weapon.mRef->isDeleted()
                || !weapon.getRefData().isEnabled() || weapon == mPhysics->getHeldObject()
                || mPhysics->isDynamicObject(weapon)
                || (weapon.getRefData().getPosition().asVec3() - rec.weaponOrigin).length2() > 4.f * 4.f;
            if (weaponPulled)
            {
                mPhysics->releaseRagdollWallPin(victim, true);
                if (auto* anim = getAnimation(victim))
                    anim->setRagdollSleeping(false);
                playPinSound(rec.pinWorldPos, "Brutal Arrow Flesh");
                it = mWallPins.erase(it);
                continue;
            }
            ++it;
        }
        // Track weapons embedded in movable hosts (swinging doors, dynamic furniture, props).
        for (auto it = mStuckSurfaceWeapons.begin(); it != mStuckSurfaceWeapons.end();)
        {
            auto& rec = *it;
            Ptr weapon = rec.weapon.ptrOrEmpty();
            const bool weaponPulled = weapon.isEmpty() || !weapon.isInCell() || weapon.mRef->isDeleted()
                || !weapon.getRefData().isEnabled() || weapon == mPhysics->getHeldObject()
                || mPhysics->isDynamicObject(weapon)
                || (weapon.getRefData().getPosition().asVec3() - rec.weaponOrigin).length2() > 4.f * 4.f;
            if (weaponPulled)
            {
                it = mStuckSurfaceWeapons.erase(it);
                continue;
            }
            const Ptr surfPtr = rec.surface.ptrOrEmpty();
            if (surfPtr.isEmpty() || !surfPtr.isInCell() || surfPtr.mRef->isDeleted()
                || !surfPtr.getRefData().isEnabled() || surfPtr == mPhysics->getHeldObject())
            {
                mPhysics->wakeDynamicProp(weapon);
                it = mStuckSurfaceWeapons.erase(it);
                continue;
            }
            if (const auto curTm = mPhysics->getObjectTransform(surfPtr))
            {
                const bool surfDynamic = mPhysics->isDynamicObject(surfPtr);
                if (surfDynamic && !rec.surfaceWasDynamic)
                    mPhysics->excludeObjectCollision(weapon, surfPtr);
                rec.surfaceWasDynamic = surfDynamic;
                if (rec.hasSurfaceTransform)
                {
                    const osg::Vec3d oldTrans = rec.surfaceLastTransform.getTrans();
                    const osg::Vec3d curTrans = curTm->getTrans();
                    const osg::Quat oldQ = rec.surfaceLastTransform.getRotate();
                    const osg::Quat curQ = curTm->getRotate();
                    const double rotDot = std::abs(
                        oldQ.x() * curQ.x() + oldQ.y() * curQ.y() + oldQ.z() * curQ.z() + oldQ.w() * curQ.w());
                    if ((curTrans - oldTrans).length2() > 1e-3 || rotDot < 0.999999)
                    {
                        const osg::Matrixd delta = osg::Matrixd::inverse(rec.surfaceLastTransform) * (*curTm);
                        rec.weaponOrigin = osg::Vec3f(osg::Vec3d(rec.weaponOrigin) * delta);
                        rec.weaponRot = (osg::Matrixd::rotate(rec.weaponRot) * delta).getRotate();
                        rec.surfaceLastTransform = *curTm;
                        syncDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot, rec.weaponOrigin, rec.weaponRot, true);
                        weapon = rec.weapon.ptrOrEmpty();
                        if (!weapon.isEmpty() && weapon.isInCell() && !weapon.mRef->isDeleted())
                        {
                            if (mPhysics->getObject(weapon))
                                mPhysics->stickDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot);
                            mPhysics->excludeObjectCollision(weapon, surfPtr);
                        }
                    }
                }
                else
                {
                    rec.surfaceLastTransform = *curTm;
                    rec.hasSurfaceTransform = true;
                }
            }
            ++it;
        }
    }

    std::string World::getNpcWallPinData(const Ptr& ptr, Ptr& outWeapon, Ptr& outSurface) const
    {
        outWeapon = Ptr();
        outSurface = Ptr();
        if (ptr.isEmpty())
            return {};
        for (const auto& rec : mWallPins)
        {
            if (rec.carrying || rec.victim.ptrOrEmpty() != ptr)
                continue;
            const Ptr weapon = rec.weapon.ptrOrEmpty();
            if (weapon.isEmpty() || !weapon.isInCell() || weapon.mRef->isDeleted())
                return {};
            outWeapon = weapon;
            outSurface = rec.surface.ptrOrEmpty();
            std::ostringstream oss;
            oss.imbue(std::locale::classic());
            oss << std::setprecision(9)
                << "WPN1 " << rec.part
                << ' ' << rec.wallPos.x() << ' ' << rec.wallPos.y() << ' ' << rec.wallPos.z()
                << ' ' << rec.wallNormal.x() << ' ' << rec.wallNormal.y() << ' ' << rec.wallNormal.z()
                << ' ' << rec.pinDir.x() << ' ' << rec.pinDir.y() << ' ' << rec.pinDir.z()
                << ' ' << rec.pinWorldPos.x() << ' ' << rec.pinWorldPos.y() << ' ' << rec.pinWorldPos.z()
                << ' ' << rec.weaponOrigin.x() << ' ' << rec.weaponOrigin.y() << ' ' << rec.weaponOrigin.z()
                << ' ' << rec.weaponRot.x() << ' ' << rec.weaponRot.y() << ' ' << rec.weaponRot.z() << ' ' << rec.weaponRot.w()
                << ' ' << rec.weaponTipY << ' ' << rec.weaponLength << ' ' << rec.partClearance;
            return oss.str();
        }
        return {};
    }

    bool World::restoreNpcWallPin(const Ptr& ptr, std::string_view data, const Ptr& weapon, const Ptr& surface)
    {
        if (!mPhysics || ptr.isEmpty() || !ptr.isInCell() || !mPhysics->hasRagdoll(ptr)
            || weapon.isEmpty() || !weapon.isInCell() || weapon.mRef->isDeleted()
            || !weapon.getRefData().isEnabled() || weapon == mPhysics->getHeldObject()
            || data.size() > 512)
            return false;
        std::istringstream iss{ std::string(data) };
        iss.imbue(std::locale::classic());
        std::string magic;
        WallPinRecord rec;
        if (!(iss >> magic) || magic != "WPN1")
            return false;
        if (!(iss >> rec.part
                >> rec.wallPos.x() >> rec.wallPos.y() >> rec.wallPos.z()
                >> rec.wallNormal.x() >> rec.wallNormal.y() >> rec.wallNormal.z()
                >> rec.pinDir.x() >> rec.pinDir.y() >> rec.pinDir.z()
                >> rec.pinWorldPos.x() >> rec.pinWorldPos.y() >> rec.pinWorldPos.z()
                >> rec.weaponOrigin.x() >> rec.weaponOrigin.y() >> rec.weaponOrigin.z()
                >> rec.weaponRot.x() >> rec.weaponRot.y() >> rec.weaponRot.z() >> rec.weaponRot.w()
                >> rec.weaponTipY >> rec.weaponLength >> rec.partClearance))
            return false;
        auto finite3 = [](const osg::Vec3f& v) {
            return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
        };
        if (!finite3(rec.wallPos) || !finite3(rec.wallNormal) || !finite3(rec.pinDir)
            || !finite3(rec.pinWorldPos) || !finite3(rec.weaponOrigin)
            || !std::isfinite(rec.weaponRot.x()) || !std::isfinite(rec.weaponRot.y())
            || !std::isfinite(rec.weaponRot.z()) || !std::isfinite(rec.weaponRot.w())
            || !std::isfinite(rec.weaponTipY) || !std::isfinite(rec.weaponLength) || !std::isfinite(rec.partClearance))
            return false;
        const double rotLen2 = rec.weaponRot.length2();
        if (!std::isfinite(rotLen2) || std::abs(rotLen2 - 1.0) >= 0.01)
            return false;
        rec.weaponRot /= std::sqrt(rotLen2);
        if (rec.weaponTipY <= 0.f || rec.weaponTipY > 1024.f
            || rec.weaponLength <= 0.f || rec.weaponLength > 1024.f
            || rec.partClearance <= 0.f || rec.partClearance > 256.f)
            return false;
        if (rec.wallNormal.normalize() < 1e-4f || rec.pinDir.normalize() < 1e-4f)
            return false;
        if ((weapon.getRefData().getPosition().asVec3() - rec.weaponOrigin).length2() > 24.f * 24.f)
            return false;

        if (!mPhysics->lockRagdollWallPin(ptr, rec.part, rec.pinWorldPos, rec.pinDir, rec.wallNormal, false))
            return false;
        // Crossing an exterior boundary preserves the reference but changes its cell.
        // Capture the registry revision before the move, as in updateWallPins.
        rec.weapon = SafePtr(weapon);
        syncDynamicObject(weapon, rec.weaponOrigin, rec.weaponRot, rec.weaponOrigin, rec.weaponRot, true);
        const Ptr movedWeapon = rec.weapon.ptrOrEmpty();
        if (movedWeapon.isEmpty() || !movedWeapon.isInCell() || movedWeapon.mRef->isDeleted())
        {
            mPhysics->releaseRagdollWallPin(ptr, false);
            return false;
        }
        mPhysics->stickDynamicObject(movedWeapon, rec.weaponOrigin, rec.weaponRot);
        mPhysics->excludeWeaponFromRagdoll(movedWeapon, ptr);

        std::erase_if(mWallPins, [&](const WallPinRecord& existing) {
            return existing.victim.ptrOrEmpty() == ptr || existing.weapon.ptrOrEmpty() == movedWeapon;
        });
        rec.victim = SafePtr(ptr);
        if (!surface.isEmpty() && surface.isInCell() && !surface.mRef->isDeleted())
        {
            rec.surface = SafePtr(surface);
            if (const auto tm = mPhysics->getObjectTransform(surface))
            {
                rec.surfaceLastTransform = *tm;
                rec.hasSurfaceTransform = true;
            }
        }
        rec.carrying = false;
        mWallPins.push_back(std::move(rec));
        return true;
    }

    void World::registerStuckSurfaceWeapon(
        const Ptr& weapon, const Ptr& surface, const osg::Vec3f& origin, const osg::Quat& rot)
    {
        if (!mPhysics || weapon.isEmpty() || !weapon.isInCell() || weapon.mRef->isDeleted() || surface.isEmpty()
            || !surface.isInCell() || surface.mRef->isDeleted())
            return;
        mPhysics->excludeObjectCollision(weapon, surface);
        std::erase_if(mStuckSurfaceWeapons, [&](const StuckSurfaceWeapon& existing) {
            return existing.weapon.ptrOrEmpty() == weapon;
        });
        StuckSurfaceWeapon rec;
        rec.weapon = SafePtr(weapon);
        rec.surface = SafePtr(surface);
        rec.weaponOrigin = origin;
        rec.weaponRot = rot;
        rec.surfaceWasDynamic = mPhysics->isDynamicObject(surface);
        if (const auto tm = mPhysics->getObjectTransform(surface))
        {
            rec.surfaceLastTransform = *tm;
            rec.hasSurfaceTransform = true;
        }
        mStuckSurfaceWeapons.push_back(std::move(rec));
    }

    bool World::isPinAttachment(const Ptr& item) const
    {
        if (item.getType() != ESM::REC_WEAP)
            return false;
        const ESM::RefNum refNum = item.getCellRef().getRefNum();
        for (const auto& pin : mWallPins)
            if (pin.weapon.id() == refNum)
                return true;
        for (const auto& stuck : mStuckSurfaceWeapons)
            if (stuck.weapon.id() == refNum)
                return true;
        return false;
    }

    void World::releaseShieldProjectiles(const Ptr& shield, const osg::Matrixf& toDropped)
    {
        auto& animation = shield.getRefData().getAnimationState();
        auto& carried = animation.mEquippedShieldProjectiles;
        if (carried.empty())
            return;
        auto& released = animation.mShieldProjectiles;
        released.reserve(std::min(ESM::AnimationState::MaxStuckProjectiles, released.size() + carried.size()));
        const auto& pose = shield.getRefData().getPosition();
        const auto frame = BrutalInternal::shieldTransform(shield.getCellRef().getScale(), Misc::Convert::makeOsgQuat(pose), pose.asVec3());
        std::erase_if(carried, [&](const auto& entry) {
            if (released.size() >= ESM::AnimationState::MaxStuckProjectiles)
                return false;
            try
            {
                ManualRef projectile(mStore, entry.mItem, 1);
                const osg::Matrixf local = osg::Matrixf(entry.mTransform.data()) * toDropped;
                const Ptr missile = placeObject(
                    projectile.getPtr(), shield.getCell(), BrutalInternal::embeddedProjectilePose(local * frame));
                auto& link = released.emplace_back();
                link.mReference = missile.getCellRef().getRefNum();
                std::copy_n(local.ptr(), link.mTransform.size(), link.mTransform.begin());
                if (mWorldScene->getActiveCells().contains(shield.getCell()))
                    mAttachedShieldProjectileRefs.insert(link.mReference);
                return true;
            }
            catch (const std::exception& error)
            {
                Log(Debug::Warning) << "Could not release embedded projectile " << entry.mItem << ": " << error.what();
                return false;
            }
        });
    }
}
