#include "worldbindings.hpp"
#include <components/esm3/saverecovery.hpp>
#include "../mwrender/sackskin.hpp"
#include "../mwphysics/creaturerig.hpp"
#include "../mwphysics/limbsevering.hpp"
#include "../mwphysics/physicssystem.hpp"
#include "../mwphysics/raycasting.hpp"
#include "../mwphysics/ragdoll.hpp"
#include "../mwrender/animation.hpp"
#include "../mwrender/npcanimation.hpp"
#include "../mwrender/brutalblood.hpp"
#include "../mwworld/inventorystore.hpp"
#include <cmath>
#include <memory>
#include <mutex>

#include <osg/BoundingBox>

#include <components/lua/utilpackage.hpp>
#include <components/misc/rng.hpp>
#include <components/esm3/loadacti.hpp>
#include <components/esm3/loadalch.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadbook.hpp>
#include <components/esm3/loadclot.hpp>
#include <components/esm3/loadcont.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loaddoor.hpp>
#include <components/esm3/loadench.hpp>
#include <components/esm3/loadingr.hpp>
#include <components/esm3/loadlevlist.hpp>
#include <components/esm3/loadligh.hpp>
#include <components/esm3/loadmisc.hpp>
#include <components/esm3/loadnpc.hpp>
#include <components/esm3/loadprob.hpp>
#include <components/esm3/loadspel.hpp>
#include <components/esm3/loadstat.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/lua/luastate.hpp>
#include <components/misc/finitevalues.hpp>
#include <components/settings/values.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/statemanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"
#include "../mwmechanics/brutaloptions.hpp"
#include "../mwmechanics/creaturestats.hpp"
#include "../mwworld/action.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/manualref.hpp"
#include "../mwworld/store.hpp"
#include "../mwworld/worldmodel.hpp"

#include "luamanagerimp.hpp"

#include "animationbindings.hpp"
#include "context.hpp"
#include "corebindings.hpp"
#include "mwscriptbindings.hpp"

namespace MWLua
{
    struct CellsStore
    {
    };
}

namespace sol
{
    template <>
    struct is_automagical<MWLua::CellsStore> : std::false_type
    {
    };
}

namespace MWLua
{

    static MWBase::World::CutSource cutSource(sol::optional<bool> corpse, sol::optional<bool> restore)
    {
        using Source = MWBase::World::CutSource;
        if (restore.value_or(false))
            return Source::Restore;
        return corpse.value_or(false) ? Source::Corpse : Source::Attack;
    }

    static void checkGameInitialized(LuaUtil::LuaState* lua)
    {
        if (MWBase::Environment::get().getStateManager()->getState() == MWBase::StateManager::State_NoGame)
            throw std::runtime_error(
                "This function cannot be used until the game is fully initialized.\n" + lua->debugTraceback());
    }

    static void addWorldTimeBindings(sol::table& api, const Context& context)
    {
        using Misc::FiniteFloat;

        Misc::NotNullPtr<MWBase::World> world = MWBase::Environment::get().getWorld();
        MWWorld::DateTimeManager* timeManager = world->getTimeManager();

        api["advanceTime"] = [context, world](const FiniteFloat hours) {
            if (hours <= 0.0f)
                throw std::runtime_error("Time may only be advanced forward");

            context.mLuaManager->addAction([world, hours] {
                world->advanceTime(hours);
                MWBase::Environment::get().getMechanicsManager()->fastForwardAi();
            });
        };

        api["setGameTimeScale"] = [timeManager](const FiniteFloat scale) { timeManager->setGameTimeScale(scale); };
        api["setSimulationTimeScale"] = [context, timeManager](const FiniteFloat scale) {
            context.mLuaManager->addAction([scale, timeManager] { timeManager->setSimulationTimeScale(scale); });
        };

        api["pause"]
            = [timeManager](sol::optional<std::string_view> tag) { timeManager->pause(tag.value_or("paused")); };
        api["unpause"]
            = [timeManager](sol::optional<std::string_view> tag) { timeManager->unpause(tag.value_or("paused")); };
        api["getPausedTags"] = [timeManager](sol::this_state lua) {
            sol::table res(lua, sol::create);
            for (const std::string& tag : timeManager->getPausedTags())
                res[tag] = tag;
            return res;
        };
    }

    static void addCellGetters(sol::table& api, const Context& context)
    {
        api["getCellByName"] = [](std::string_view name) {
            return GCell{ &MWBase::Environment::get().getWorldModel()->getCell(name, /*forceLoad=*/false) };
        };
        api["getCellById"] = [](std::string_view stringId) {
            return GCell{ &MWBase::Environment::get().getWorldModel()->getCell(
                ESM::RefId::deserializeText(stringId), /*forceLoad=*/false) };
        };
        api["getExteriorCell"] = [](int x, int y, sol::object cellOrName) {
            ESM::RefId worldspace;
            if (cellOrName.is<GCell>())
                worldspace = cellOrName.as<GCell>().mStore->getCell()->getWorldSpace();
            else if (cellOrName.is<std::string_view>() && !cellOrName.as<std::string_view>().empty())
                worldspace = MWBase::Environment::get()
                                 .getWorldModel()
                                 ->getCell(cellOrName.as<std::string_view>())
                                 .getCell()
                                 ->getWorldSpace();
            else
                worldspace = ESM::Cell::sDefaultWorldspaceId;
            return GCell{ &MWBase::Environment::get().getWorldModel()->getExterior(
                ESM::ExteriorCellLocation(x, y, worldspace), /*forceLoad=*/false) };
        };

        const MWWorld::Store<ESM::Cell>* cells3Store = &MWBase::Environment::get().getESMStore()->get<ESM::Cell>();
        const MWWorld::Store<ESM4::Cell>* cells4Store = &MWBase::Environment::get().getESMStore()->get<ESM4::Cell>();
        auto view = context.sol();
        sol::usertype<CellsStore> cells = view.new_usertype<CellsStore>("Cells");
        cells[sol::meta_function::length]
            = [cells3Store, cells4Store](const CellsStore&) { return cells3Store->getSize() + cells4Store->getSize(); };
        cells[sol::meta_function::index]
            = [cells3Store, cells4Store](const CellsStore&, size_t index) -> sol::optional<GCell> {
            if (index > cells3Store->getSize() + cells4Store->getSize() || index == 0)
                return sol::nullopt;

            index--; // Translate from Lua's 1-based indexing.
            if (index < cells3Store->getSize())
            {
                const ESM::Cell* cellRecord = cells3Store->at(index);
                return GCell{ &MWBase::Environment::get().getWorldModel()->getCell(
                    cellRecord->mId, /*forceLoad=*/false) };
            }
            else
            {
                const ESM4::Cell* cellRecord = cells4Store->at(index - cells3Store->getSize());
                return GCell{ &MWBase::Environment::get().getWorldModel()->getCell(
                    cellRecord->mId, /*forceLoad=*/false) };
            }
        };
        cells[sol::meta_function::pairs] = view["ipairsForArray"].template get<sol::function>();
        cells[sol::meta_function::ipairs] = view["ipairsForArray"].template get<sol::function>();
        api["cells"] = CellsStore{};
    }

    sol::table initWorldPackage(const Context& context)
    {
        sol::table api(context.mLua->unsafeState(), sol::create);

        addCoreTimeBindings(api, context);
        addWorldTimeBindings(api, context);
        addCellGetters(api, context);
        api["mwscript"] = initMWScriptBindings(context);
        struct ShieldImpactPlacement
        {
            struct Data
            {
                osg::Vec3f position;
                bool anchored = false;
                bool surfaceHit = false;
                uint64_t anchors = 0;
                osg::Vec3f lastPosition;
                std::string lastKind;
                bool lastExact = false;
                uint64_t exactContacts = 0;
                uint64_t bloodProjections = 0, bloodProjectionFallbacks = 0, bloodProjectionMisses = 0;
                int bloodInputPart = -1, bloodSurfacePart = -1;
            };
            std::mutex mutex;
            Data data;
        };
        const auto shieldPlacement = std::make_shared<ShieldImpactPlacement>();
        api["spawnBrutalImpact"] = [context, shieldPlacement](std::string kind, Misc::FiniteVec3f position,
            Misc::FiniteVec3f direction, sol::optional<sol::table> options) {
            if (kind != "blood" && kind != "sparks") throw std::runtime_error("Impact kind must be blood or sparks");
            float intensity = 1.f;
            bool power = false;
            bool contactExact = false;
            sol::optional<GObject> actor;
            std::string attachment;
            std::string woundKind;
            std::uint64_t clinchId = 0;
            int woundPart=-1;
            int bloodType=-1;
            if (options)
            {
                intensity = float(options->get_or<Misc::FiniteFloat>("intensity", 1.f));
                power = options->get<sol::optional<bool>>("power").value_or(false);
                contactExact = options->get<sol::optional<bool>>("contactExact").value_or(false);
                actor = options->get<sol::optional<GObject>>("actor");
                attachment = options->get<sol::optional<std::string>>("attachment").value_or("");
                woundKind = options->get<sol::optional<std::string>>("woundKind").value_or("");
                if (kind == "sparks" && woundKind == "weapon_clinch")
                    clinchId = options->get<std::uint64_t>("clinchId");
                woundPart = options->get<sol::optional<int>>("woundPart").value_or(-1);
                bloodType = options->get<sol::optional<int>>("bloodType").value_or(-1);
            }
            if (!attachment.empty() && (attachment != "shield" || kind != "sparks" || !actor))
                throw std::runtime_error("Shield attachment requires sparks and an actor");
            if (!attachment.empty())
            {
                const auto ptr = actor->ptrOrEmpty();
                if (ptr.isEmpty() || !ptr.getClass().isActor() || !ptr.getClass().hasInventoryStore(ptr)) return false;
            }
            intensity = std::clamp(intensity, 0.1f, 3.f);
            const bool particles = Settings::game().mBrutalEnabled && Settings::game().mBrutalImpactEffects
                && (kind == "blood" ? Settings::game().mBrutalBloodEffects : Settings::game().mBrutalSparkEffects);
            const bool marks = Settings::game().mBrutalEnabled && kind == "blood" && actor
                && Settings::game().mNpcBloodDecals;
            if (!particles && !marks) return false;
            context.mLuaManager->addAction([kind=std::move(kind), position=osg::Vec3f(position),
                direction=osg::Vec3f(direction), intensity, power, contactExact, actor, attachment, woundKind, clinchId,
                woundPart, bloodType, shieldPlacement, context]() mutable {
                auto world = MWBase::Environment::get().getWorld();
                osg::Vec3f actualPosition = position;
                if (kind == "sparks" && woundKind == "weapon_clinch")
                {
                    // The Lua event and this action may cross frames. Never use a stale point after an exit.
                    const auto* animation = dynamic_cast<const MWRender::NpcAnimation*>(
                        world->getAnimation(world->getPlayerPtr()));
                    const auto contact = animation ? animation->getSwordClinchContact(clinchId) : std::nullopt;
                    if (!contact)
                        return;
                    actualPosition = *contact;
                }
                osg::Vec3f decalDirection = direction;
                int effectiveBloodType = bloodType;
                if (kind == "blood" && effectiveBloodType < 0 && actor)
                {
                    const auto ptr = actor->ptrOrEmpty();
                    if (!ptr.isEmpty())
                    {
                        if (ptr.getType() == ESM::Creature::sRecordId)
                            effectiveBloodType = ptr.get<ESM::Creature>()->mBase->mBloodType;
                        else if (ptr.getType() == ESM::NPC::sRecordId)
                            effectiveBloodType = ptr.get<ESM::NPC>()->mBase->mBloodType;
                    }
                }
                if (effectiveBloodType < 0)
                    effectiveBloodType = 0;
                const bool redBlood = (effectiveBloodType == 0);
                const auto projectBloodSurface = [&](const MWWorld::Ptr& ptr, const osg::Vec3f& point) {
                    osg::Vec3f outward = direction;
                    if (outward.normalize() <= .001f) return false;
                    osg::Vec3f start = point + outward * 128.f;
                    const osg::Vec3f end = point - outward * 128.f;
                    // Hair and carried equipment are not wound surfaces. A stock
                    // damage result can lie behind them, so inspect the actual skin.
                    for (unsigned attempt = 0; attempt < 4; ++attempt)
                    {
                        MWPhysics::RayCastingResult surface;
                        if (!world->castRenderingRay(surface, start, end, true, false, false, {}, true)
                            || surface.mHitObject != ptr) break;
                        if (surface.mHitPart != ESM::PRT_Hair && surface.mHitPart != ESM::PRT_Weapon
                            && surface.mHitPart != ESM::PRT_Shield)
                        {
                            actualPosition = surface.mHitPos;
                            decalDirection = surface.mHitNormal;
                            woundPart = surface.mHitPart; // the new visual surface owns its part
                            {
                                std::scoped_lock lock(shieldPlacement->mutex);
                                shieldPlacement->data.bloodSurfacePart = woundPart;
                                ++shieldPlacement->data.bloodProjections;
                            }
                            return true;
                        }
                        start = surface.mHitPos - outward * .5f;
                    }
                    {
                        std::scoped_lock lock(shieldPlacement->mutex);
                        ++shieldPlacement->data.bloodProjectionMisses;
                    }
                    return false;
                };
                if (kind == "blood" && redBlood && actor && !contactExact && Settings::game().mNpcBloodDecals)
                {
                    const auto ptr = actor->ptrOrEmpty();
                    if (!ptr.isEmpty() && ptr.isInCell() && ptr.getRefData().isEnabled())
                    {
                        // This changes wound presentation only. Stock target,
                        // skill roll and damage remain the original result.
                        {
                            std::scoped_lock lock(shieldPlacement->mutex);
                            shieldPlacement->data.bloodInputPart = woundPart;
                        }
                        projectBloodSurface(ptr, position);
                    }
                }
                if (attachment == "shield" && !contactExact)
                {
                    const auto ptr = actor->ptrOrEmpty();
                    if (ptr.isEmpty() || !ptr.isInCell() || !ptr.getRefData().isEnabled()
                        || !ptr.getRefData().getBaseNode()) return;
                    bool anchored = false;
                    bool surfaceHit = false;
                    const auto& inventory = ptr.getClass().getInventoryStore(ptr);
                    const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                    const auto* animation = world->getAnimation(MWWorld::ConstPtr(ptr));
                    if (left != inventory.end() && left->getType() == ESM::Armor::sRecordId
                        && left->get<ESM::Armor>()->mBase->mData.mType == ESM::Armor::Shield && animation)
                    {
                        // This is the exact attachment name used by NpcAnimation for the equipped shield.
                        if (const auto bone = animation->getBoneWorldMatrix("Shield Bone"))
                        {
                            const osg::Vec3f anchor(bone->getTrans());
                            if (std::isfinite(anchor.x()) && std::isfinite(anchor.y()) && std::isfinite(anchor.z()))
                            {
                                osg::Vec3f outward = direction;
                                if (outward.normalize() < 0.001f) outward.set(0,0,1);
                                actualPosition = anchor + outward * 8.f;
                                MWPhysics::RayCastingResult surface;
                                if (world->castRenderingRay(surface, anchor + outward * 120.f,
                                        anchor - outward * 20.f, true, false)
                                    && surface.mHitObject == ptr
                                    && std::isfinite(surface.mHitPos.x())
                                    && std::isfinite(surface.mHitPos.y())
                                    && std::isfinite(surface.mHitPos.z()))
                                {
                                    actualPosition = surface.mHitPos + outward * 2.f;
                                    surfaceHit = true;
                                }
                                anchored = true;
                            }
                        }
                    }
                    std::scoped_lock lock(shieldPlacement->mutex);
                    shieldPlacement->data.anchored = anchored;
                    shieldPlacement->data.surfaceHit = surfaceHit;
                    if (anchored)
                        ++shieldPlacement->data.anchors;
                    shieldPlacement->data.position = actualPosition;
                }
                {
                    std::scoped_lock lock(shieldPlacement->mutex);
                    shieldPlacement->data.lastPosition = actualPosition;
                    shieldPlacement->data.lastKind = kind;
                    shieldPlacement->data.lastExact = contactExact;
                    if (contactExact)
                        ++shieldPlacement->data.exactContacts;
                }
                if (Settings::game().mBrutalEnabled && Settings::game().mBrutalImpactEffects
                    && (kind == "blood" ? Settings::game().mBrutalBloodEffects : Settings::game().mBrutalSparkEffects))
                    world->spawnBrutalImpact(kind, actualPosition, direction, intensity, power, effectiveBloodType, woundKind);
                if (redBlood && Settings::game().mBrutalEnabled && Settings::game().mNpcBloodDecals
                    && kind == "blood" && actor)
                {
                    const auto ptr = actor->ptrOrEmpty();
                    if (!ptr.isEmpty() && ptr.isInCell() && ptr.getRefData().isEnabled())
                        if (auto* anim = dynamic_cast<MWRender::ActorAnimation*>(world->getAnimation(ptr)))
                        {
                            bool added = anim->addBloodDecal(actualPosition, decalDirection, woundKind, power, woundPart);
                            if (!added && !contactExact)
                            {
                                // The stock random bounds point can lie between the legs or
                                // outside the posed skin. Pick the single closest torso anchor
                                // rather than running multiple full CPU-skinned projections
                                // in one frame.
                                std::optional<osg::Vec3f> bestAnchor;
                                float bestDist2 = std::numeric_limits<float>::infinity();
                                for (const char* bone : { "Bip01 Spine1", "Bip01 Spine2", "Bip01 Pelvis" })
                                    if (const auto anchor = anim->getBoneWorldMatrix(bone))
                                    {
                                        const osg::Vec3f pos = anchor->getTrans();
                                        const float dist2 = (pos - actualPosition).length2();
                                        if (dist2 < bestDist2)
                                        {
                                            bestDist2 = dist2;
                                            bestAnchor = pos;
                                        }
                                    }
                                if (bestAnchor)
                                {
                                    if (projectBloodSurface(ptr, *bestAnchor)
                                        && anim->addBloodDecal(actualPosition, decalDirection, woundKind, power, woundPart))
                                    {
                                        added = true;
                                        std::scoped_lock lock(shieldPlacement->mutex);
                                        ++shieldPlacement->data.bloodProjectionFallbacks;
                                    }
                                }
                                if (!added && ptr.getType() == ESM::Creature::sRecordId)
                                {
                                    const auto half = world->getHalfExtents(ptr);
                                    const osg::Vec3f center = ptr.getRefData().getPosition().asVec3()
                                        + osg::Vec3f(0.f, 0.f, half.z());
                                    if (projectBloodSurface(ptr, center)
                                        && anim->addBloodDecal(actualPosition, decalDirection, woundKind, power, -1))
                                    {
                                        added = true;
                                        std::scoped_lock lock(shieldPlacement->mutex);
                                        ++shieldPlacement->data.bloodProjectionFallbacks;
                                    }
                                }
                            }
                            if (added)
                                context.mLuaManager->storeNpcBloodDecals(ptr, anim->getBloodDecalData());
                        }
                }
            }, "SpawnBrutalImpact");
            return true; // Queued; the renderer enforces the shared live-particle cap.
        };
        api["getBrutalImpactStats"] = [lua=context.mLua, shieldPlacement] {
            sol::table result(lua->unsafeState(), sol::create);
            for (const auto& [key, value] : MWBase::Environment::get().getWorld()->getBrutalImpactStats())
            {
                if (key == "enabled" || key == "bloodAvailable" || key == "sparksAvailable"
                    || key == "dmBloodAvailable" || key == "dmSparksAvailable") result[key] = value != 0;
                else result[key] = value;
            }
            ShieldImpactPlacement::Data snapshot;
            {
                std::scoped_lock lock(shieldPlacement->mutex);
                snapshot = shieldPlacement->data;
            }
            result["lastShieldAnchored"] = snapshot.anchored;
            result["lastShieldSurfaceHit"] = snapshot.surfaceHit;
            result["lastShieldPosition"] = snapshot.position;
            result["shieldAnchors"] = snapshot.anchors;
            result["lastContactPosition"] = snapshot.lastPosition;
            result["lastContactKind"] = snapshot.lastKind;
            result["lastContactExact"] = snapshot.lastExact;
            result["exactContacts"] = snapshot.exactContacts;
            result["bloodProjections"] = snapshot.bloodProjections;
            result["bloodProjectionFallbacks"] = snapshot.bloodProjectionFallbacks;
            result["bloodProjectionMisses"] = snapshot.bloodProjectionMisses;
            result["bloodInputPart"] = snapshot.bloodInputPart;
            result["bloodSurfacePart"] = snapshot.bloodSurfacePart;
            return result;
        };
        api["getNpcBloodDecalStats"] = [context](const GObject& object) {
            sol::table result(context.mLua->unsafeState(),sol::create);
            const auto ptr=object.ptrOrEmpty();
            if(!ptr.isEmpty())if(const auto* anim=dynamic_cast<const MWRender::ActorAnimation*>(
                    MWBase::Environment::get().getWorld()->getAnimation(ptr)))
                for(const auto& [key,value]:anim->getBloodDecalStats())result[key]=value;
            return result;
        };
        api["getNpcBloodDecalData"] = [](const GObject& object) {
            const auto ptr=object.ptrOrEmpty();
            if(!ptr.isEmpty())if(const auto* anim=dynamic_cast<const MWRender::ActorAnimation*>(
                    MWBase::Environment::get().getWorld()->getAnimation(ptr)))return anim->getBloodDecalData();
            return std::string();
        };
        api["restoreNpcBloodDecals"] = [context](const GObject& object, std::string data,
                                           sol::optional<std::uint64_t> requestId) {
            if(data.size()>400000)throw std::runtime_error("NPC blood data exceeds bounded save size");
            context.mLuaManager->addAction([context, object, data = std::move(data), requestId] {
                const auto ptr=object.ptrOrEmpty();if(ptr.isEmpty()||!ptr.isInCell()||!ptr.getRefData().isEnabled())return;
                if(auto* anim=dynamic_cast<MWRender::ActorAnimation*>(MWBase::Environment::get().getWorld()->getAnimation(ptr)))
                {
                    const bool restored=anim->restoreBloodDecals(data, requestId.has_value());
                    context.mLua->protectedCall([&](LuaUtil::LuaView& view){
                        sol::table receipt=view.newTable();receipt["restored"]=restored;
                        if (requestId)
                            receipt["requestId"] = *requestId;
                        if(restored)receipt["data"]=anim->getBloodDecalData();
                        context.mLuaManager->sendLocalEvent(ptr,"BrutalBloodDecalsStored",receipt);
                    });
                }
            },"RestoreNpcBloodDecals");
        };
        // Mark the weapon item that made contact with living flesh.
        api["addBrutalWeaponBlood"] = [context](const GObject& attacker, const GObject& victim,
                                          Misc::FiniteVec3f position, sol::optional<sol::table> options) {
            std::string kind;
            bool power = false;
            std::optional<GObject> weapon;
            if (options)
            {
                kind = options->get<sol::optional<std::string>>("kind").value_or("");
                power = options->get<sol::optional<bool>>("power").value_or(false);
                if (const auto value = options->get<sol::optional<GObject>>("weapon"))
                    weapon = *value;
            }
            if (!Settings::game().mBrutalEnabled || !Settings::game().mBrutalWeaponBlood)
                return;
            context.mLuaManager->addAction([attacker, victim, contact = osg::Vec3f(position), kind = std::move(kind),
                                               power, weapon] {
                auto* store = MWRender::BrutalBlood::get();
                const auto source = attacker.ptrOrEmpty(), target = victim.ptrOrEmpty();
                if (!store || source.isEmpty() || target.isEmpty() || !target.isInCell() || !source.isInCell())
                    return;
                // Only red blood stays: no skeleton dust or Dwemer sparks.
                int bloodType = 0;
                if (target.getType() == ESM::NPC::sRecordId)
                    bloodType = target.get<ESM::NPC>()->mBase->mBloodType;
                else if (target.getType() == ESM::Creature::sRecordId)
                    bloodType = target.get<ESM::Creature>()->mBase->mBloodType;
                else
                    return;
                if (bloodType != 0 || (contact - target.getRefData().getPosition().asVec3()).length() > 400.f)
                    return;
                const auto world = MWBase::Environment::get().getWorld();
                if (auto* npc = dynamic_cast<MWRender::NpcAnimation*>(world->getAnimation(source)))
                {
                    bool left = false;
                    if (weapon && source.getClass().hasInventoryStore(source))
                    {
                        auto& inventory = source.getClass().getInventoryStore(source);
                        const auto it = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                        const auto item = weapon->ptrOrEmpty();
                        left = it != inventory.end() && !item.isEmpty() && *it == item;
                    }
                    npc->addWeaponBlood(contact, kind, power, left);
                }
            });
        };
        api["getBrutalBloodStats"] = [context](sol::optional<GObject> object) {
            sol::table result(context.mLua->unsafeState(), sol::create);
            if (auto* store = MWRender::BrutalBlood::get())
                for (const auto& [key, value] : store->stats())
                    result[key] = value;
            if (object)
            {
                const auto ptr = object->ptrOrEmpty();
                if (!ptr.isEmpty())
                    if (const auto* npc = dynamic_cast<const MWRender::NpcAnimation*>(
                            MWBase::Environment::get().getWorld()->getAnimation(ptr)))
                        for (const auto& [key, value] : npc->getWeaponBloodStats())
                            result["weapon_" + key] = value;
            }
            return result;
        };
        api["_isLoadingSave"] = [context] { return context.mLuaManager->getGlobalSaveFileMapping() != nullptr; };
        api["getBrutalBloodData"] = []() {
            auto* store = MWRender::BrutalBlood::get();
            return store ? store->save() : std::string();
        };
        api["setBrutalBloodData"] = [context](std::string data, sol::optional<bool> fromSave) {
            const bool restoring = fromSave.value_or(false);
            if (!restoring && data.size() > MWRender::BrutalBlood::MaxSaveBytes)
                throw std::runtime_error("Blood data exceeds bounded save size");
            const auto* mapping = restoring ? context.mLuaManager->getGlobalSaveFileMapping() : nullptr;
            context.mLuaManager->addAction(
                [data = std::move(data), mapping] {
                    if (auto* store = MWRender::BrutalBlood::get(); store && !store->load(data, mapping))
                        ESM::SaveRecovery::discard("Could not decode saved world blood");
                },
                "SetBrutalBloodData");
        };
        // Cleaning, as in water; used by repairs done by scripts.
        api["clearBrutalWeaponBlood"] = [context](const GObject& item) {
            context.mLuaManager->addAction([item] {
                const auto ptr = item.ptrOrEmpty();
                if (auto* store = MWRender::BrutalBlood::get(); store && !ptr.isEmpty())
                    store->clearItem(ptr.getCellRef().getRefNum());
            });
        };
        api["applyNpcKick"] = [context](const GObject& object, Misc::FiniteVec3f value, const GObject& attacker,
                                       sol::optional<bool> knockDown, sol::optional<bool> slideTrip,
                                       sol::optional<bool> strike) {
            const osg::Vec3f kick=value;
            if (kick.length2()>1000.f*1000.f) throw std::runtime_error("NPC kick velocity must be <=1000 units/s");
            context.mLuaManager->addAction([object,attacker,kick,knockDown=knockDown.value_or(false),
                                              slideTrip=slideTrip.value_or(false),strike=strike.value_or(false)] {
                const auto ptr=object.ptrOrEmpty(), source=attacker.ptrOrEmpty();
                if (ptr.isEmpty() || !ptr.isInCell() || source.isEmpty())
                    return;
                // A kick or shield bash knocks a wounded NPC down three times in ten (WoundedFallChance).
                const auto world = MWBase::Environment::get().getWorld();
                // Only a connected strike in actual flight bypasses the normal
                // knockdown roll. The regular kick inherits simulation velocity.
                bool fall = knockDown || (strike && ptr.getClass().isActor()
                    && ptr.getClass().getCreatureStats(ptr).mBrutalNpcLeapDrop && !world->isOnGround(ptr));
                if (strike && !fall && MWMechanics::isBrutalWoundedNpc(ptr))
                    fall=Misc::Rng::rollClosedProbability(MWBase::Environment::get().getWorld()->getPrng())<.3f;
                world->applyNpcKick(ptr, kick, source, fall, slideTrip);
            },"ApplyNpcKick");
        };
        // The receipt reports the completed native handoff, rather than queue acceptance.
        api["applyNpcSuperKick"] = [context](const GObject& object, Misc::FiniteVec3f value,
                                            const GObject& attacker, double kickId) {
            const osg::Vec3f kick=value;
            if (kick.length2()>1000.f*1000.f || kick.length2()<1.f)
                throw std::runtime_error("Super kick velocity must be in 1..1000 units/s");
            if (!std::isfinite(kickId) || kickId<1 || kickId>9007199254740991. || std::floor(kickId)!=kickId)
                throw std::runtime_error("Super kick id must be a positive exactly representable integer");
            context.mLuaManager->addAction([context,object,attacker,kick,kickId] {
                const auto ptr=object.ptrOrEmpty(), source=attacker.ptrOrEmpty();
                auto world=MWBase::Environment::get().getWorld();
                bool accepted=false;
                if (!ptr.isEmpty() && ptr.isInCell() && ptr.getRefData().isEnabled()
                    && !source.isEmpty() && source==world->getPlayerPtr() && source.isInCell()
                    && ptr.getCell()==source.getCell() && !source.getClass().getCreatureStats(source).isDead()
                    // Reach ends at the body: a huge creature's centre lies beyond any boot.
                    && (ptr.getRefData().getPosition().asVec3()-source.getRefData().getPosition().asVec3()).length()
                        <=190.f+std::max(world->getHalfExtents(ptr).x(),world->getHalfExtents(ptr).y()))
                    accepted=world->applyNpcSuperKick(ptr,kick,source,static_cast<std::uint64_t>(kickId));
                if (!source.isEmpty()) context.mLua->protectedCall([&](LuaUtil::LuaView& view) {
                    sol::table receipt=view.newTable();receipt["kickId"]=kickId;receipt["accepted"]=accepted;
                    context.mLuaManager->sendLocalEvent(source,"BrutalSuperKickResolved",receipt);
                });
            },"ApplyNpcSuperKick");
        };
        api["getNpcSuperKickState"] = [lua=context.mLua](const GObject& object) -> sol::object {
            const auto ptr=object.ptrOrEmpty();
            if (ptr.isEmpty()) return sol::nil;
            const auto values=MWBase::Environment::get().getWorld()->getNpcSuperKickState(ptr);
            if (values.empty()) return sol::nil;
            sol::table state(lua->unsafeState(),sol::create);
            for (const auto& [key,value]:values) state[key]=value;
            return state;
        };
        api["startNpcRagdoll"]
            = [context](const GObject& object, Misc::FiniteVec3f value, sol::optional<std::string> savedPose,
                  sol::optional<bool> fromSave, sol::optional<unsigned> reconnectLimbs, sol::optional<bool> fitSavedPose) {
                  const osg::Vec3f kick = value;
                  if (kick.length2() > 1000.f * 1000.f)
                      throw std::runtime_error("Ragdoll velocity change must be <= 1000 units/s");
                  std::string pose = savedPose.value_or("");
                  if (pose.size() > MWPhysics::Ragdoll::MaxPoseBytes)
                      throw std::runtime_error("Ragdoll pose exceeds bounded save size");
                  const bool restore = fromSave.value_or(false) || !pose.empty();
                  if (!Settings::game().mBrutalRagdoll)
                      return false;
                  const auto initial = object.ptrOrEmpty();
                  if (initial.isEmpty() || !initial.isInCell() || !initial.getRefData().isEnabled()
                      || !initial.getRefData().getBaseNode() || !initial.getClass().isActor())
                      return false;
                  const bool isNpc = initial.getType() == ESM::REC_NPC_;
                  MWPhysics::CachedCreatureRigResult cachedRig;
                  if (!isNpc)
                  {
                      cachedRig = MWPhysics::tryFindCachedCreatureRig(initial);
                      if (cachedRig.mStatus == MWPhysics::CachedCreatureRigStatus::Unsupported)
                          return false;
                  }
                  if (!initial.getClass().getCreatureStats(initial).isDead())
                      return false;
                  auto initialWorld = MWBase::Environment::get().getWorld();
                  const auto* initialAnimation = initialWorld->getAnimation(initial);
                  if (!initialAnimation || initialAnimation->isRagdollPose())
                      return false;
                  if (initial == initialWorld->getPlayerPtr())
                  {
                      const auto* playerAnimation = dynamic_cast<const MWRender::NpcAnimation*>(initialAnimation);
                      if (!playerAnimation || !playerAnimation->hasPlayerDeathView())
                          return false;
                  }
                  // Read-only bone & rig check on the Lua worker thread: never mutate Animation::mNodeMap
                  // or build creature rigs concurrently with renderingTraversals(). If either is not yet
                  // initialized, schedule main-thread preparation and return false so callers (such as
                  // ragdoll_global.lua's save-restore retry loop) wait until readiness is confirmed.
                  const bool needsNodeMap = !initialAnimation->hasNodeMap();
                  const bool needsCreatureRig = !isNpc && cachedRig.mStatus == MWPhysics::CachedCreatureRigStatus::Uncached;
                  if (needsNodeMap || needsCreatureRig)
                  {
                      context.mLuaManager->addAction(
                          [object, isNpc] {
                              const auto ptr = object.ptrOrEmpty();
                              if (ptr.isEmpty() || !ptr.isInCell() || !ptr.getRefData().isEnabled())
                                  return;
                              if (auto* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr))
                              {
                                  if (isNpc)
                                      animation->getBoneWorldMatrix("Bip01 Pelvis");
                                  else if (const auto* rig = MWPhysics::findCreatureRig(ptr))
                                  {
                                      if (!rig->mParts.empty())
                                          animation->getBoneWorldMatrix(rig->mParts.front().mBone);
                                  }
                              }
                          },
                          "PrepareNpcRagdoll");
                      return false;
                  }
                  if (isNpc)
                  {
                      for (const auto& name : MWPhysics::Ragdoll::getRequiredBones())
                          if (!initialAnimation->tryGetBoneWorldMatrixReadOnly(name))
                              return false;
                  }
                  else
                  {
                      if (cachedRig.mStatus != MWPhysics::CachedCreatureRigStatus::Ready || !cachedRig.mRig)
                          return false;
                      for (const auto& part : cachedRig.mRig->mParts)
                          if (!initialAnimation->tryGetBoneWorldMatrixReadOnly(part.mBone))
                              return false;
                  }
                  const unsigned reconnect = restore ? reconnectLimbs.value_or(0) : 0;
                  if (reconnect > 15)
                      throw std::runtime_error("Invalid limb reconnect mask");
                  context.mLuaManager->addAction(
                      [object, kick, pose = std::move(pose), restore, reconnect, fit = fitSavedPose.value_or(false)] {
                          const auto ptr = object.ptrOrEmpty();
                          if (ptr.isEmpty())
                              return;
                          auto world = MWBase::Environment::get().getWorld();
                          auto* animation = world->getAnimation(ptr);
                          struct ConnectedBone
                          {
                              std::string bone, parent;
                              osg::Matrixf local;
                          };
                          std::vector<ConnectedBone> connected;
                          if (animation && reconnect && ptr.getType() == ESM::REC_NPC_)
                          {
                              const std::array<std::array<const char*, 4>, 4> chains{
                                  { { "Bip01 Pelvis", "Bip01 L Thigh", "Bip01 L Calf", "Bip01 L Foot" },
                                      { "Bip01 Pelvis", "Bip01 R Thigh", "Bip01 R Calf", "Bip01 R Foot" },
                                      { "Bip01 Spine1", "Bip01 L UpperArm", "Bip01 L Forearm", "Bip01 L Hand" },
                                      { "Bip01 Spine1", "Bip01 R UpperArm", "Bip01 R Forearm", "Bip01 R Hand" } }
                              };
                              for (unsigned bit = 0; bit < chains.size(); ++bit)
                                  if (reconnect & (1u << bit))
                                      // Knee cuts leave the thigh in the retained body.
                                      for (unsigned joint = bit < 2 ? 2u : 1u; joint < chains[bit].size(); ++joint)
                                      {
                                          const auto child = animation->getBoneWorldMatrix(chains[bit][joint]);
                                          const auto parent = animation->getBoneWorldMatrix(chains[bit][joint - 1]);
                                          if (child && parent)
                                              connected.push_back({ chains[bit][joint], chains[bit][joint - 1],
                                                  *child * osg::Matrixf::inverse(*parent) });
                                      }
                          }
                          if (world->startNpcRagdoll(ptr, kick, std::nullopt, pose, restore, fit && !reconnect) && animation)
                              // Clip limb meshes while their bone chains are still connected.
                              // The queued limb restore then publishes the saved detached transforms.
                              for (const auto& bone : connected)
                                  if (const auto parent = animation->getBoneWorldMatrix(bone.parent))
                                      animation->setBoneWorldMatrix(bone.bone, bone.local * *parent);
                      },
                      "StartNpcRagdoll");
                  return true; // accepted for queueing; object/state is checked again by the action
              };
        api["restoreNpcCutState"] = [context](const GObject& object, std::string state) {
            if (state.empty() || state.size() > MWPhysics::Ragdoll::MaxPoseBytes)
                throw std::runtime_error("Invalid saved cut state size");
            context.mLuaManager->addAction([context, object, state=std::move(state)] {
                const auto ptr = object.ptrOrEmpty();
                if (ptr.isEmpty())
                    return;
                auto world = MWBase::Environment::get().getWorld();
                if (world->canStartNpcRagdoll(ptr) && !world->restoreNpcCutState(ptr, state))
                    context.mLua->protectedCall([&](LuaUtil::LuaView& view) {
                        auto receipt = view.newTable();
                        receipt["snapshot"] = state;
                        context.mLuaManager->sendLocalEvent(ptr, "BrutalCutSnapshotRejected", receipt);
                    });
            }, "RestoreNpcCutState");
        };
        api["restoreNpcWallPin"] = [context](const GObject& object, std::string data, const GObject& weapon,
                                       sol::optional<GObject> surface) {
            if (data.empty() || data.size() > 512)
                throw std::runtime_error("Invalid saved wall pin data size");
            context.mLuaManager->addAction([object, data = std::move(data), weapon, surface] {
                const auto ptr = object.ptrOrEmpty();
                const auto weapPtr = weapon.ptrOrEmpty();
                const auto surfPtr = surface ? surface->ptrOrEmpty() : MWWorld::Ptr();
                if (!ptr.isEmpty() && !weapPtr.isEmpty())
                    MWBase::Environment::get().getWorld()->restoreNpcWallPin(ptr, data, weapPtr, surfPtr);
            }, "RestoreNpcWallPin");
        };
        api["startNpcDecapitation"] =
            [context](const GObject& object, Misc::FiniteVec3f value, sol::optional<Misc::FiniteVec3f> direction,
                sol::optional<bool> corpseCutValue, sol::optional<std::string> headCutPoseValue,
                sol::optional<bool> fromSave) {
                const osg::Vec3f kick = value;
                const osg::Vec3f cutDirection = direction ? osg::Vec3f(*direction) : osg::Vec3f();
                const auto source = cutSource(corpseCutValue, fromSave);
                if (kick.length2() > 1000.f * 1000.f)
                    throw std::runtime_error("Decapitation velocity change must be <= 1000 units/s");
                if (cutDirection.length2() > 1000.f * 1000.f)
                    throw std::runtime_error("Decapitation direction exceeds numeric safety bound");
                const std::string headCutPose = headCutPoseValue.value_or("");
                if (headCutPose.size() > 68)
                    throw std::runtime_error("Head cut pose exceeds size bound");
                context.mLuaManager->addAction(
                    [object, kick, cutDirection, source, headCutPose] {
                        const auto ptr = object.ptrOrEmpty();
                        if (!ptr.isEmpty())
                        {
                            auto world = MWBase::Environment::get().getWorld();
                            if (!headCutPose.empty())
                                if (auto* animation = dynamic_cast<MWRender::ActorAnimation*>(world->getAnimation(ptr)))
                                    animation->restoreHeadCutPoseData(headCutPose);
                            world->startNpcDecapitation(ptr, kick, cutDirection, source);
                        }
                    },
                    "StartNpcDecapitation");
            };
        api["startNpcBisection"] = [context](const GObject& object, Misc::FiniteVec3f value,
                                       sol::optional<Misc::FiniteVec3f> direction, sol::optional<std::string> savedPose,
                                       sol::optional<bool> corpseCutValue, sol::optional<bool> fromSave) {
            const osg::Vec3f kick = value;
            const osg::Vec3f cutDirection = direction ? osg::Vec3f(*direction) : osg::Vec3f();
            const auto source = cutSource(corpseCutValue, fromSave);
            if (kick.length2() > 1000.f * 1000.f || cutDirection.length2() > 1000.f * 1000.f)
                throw std::runtime_error("Bisection velocity and direction must be <= 1000 units/s");
            std::string pose = savedPose.value_or("");
            if (!pose.empty() && pose.size() != 60)
                pose = "!"; // Bounded invalid restore intent; never a fresh launch.
            context.mLuaManager->addAction([object, kick, cutDirection, pose=std::move(pose), source] {
                const auto ptr = object.ptrOrEmpty();
                if (!ptr.isEmpty())
                    MWBase::Environment::get().getWorld()->startNpcBisection(ptr, kick, cutDirection, pose, source);
            }, "StartNpcBisection");
        };
        api["startNpcLimbSevering"] = [context](const GObject& object, unsigned mask, Misc::FiniteVec3f value,
            sol::optional<Misc::FiniteVec3f> direction, sol::optional<std::string> savedPose,
            sol::optional<bool> corpse, sol::optional<std::string> bonePose, sol::optional<bool> fromSave) {
            const osg::Vec3f kick = value;
            const osg::Vec3f cutDirection = direction ? osg::Vec3f(*direction) : osg::Vec3f();
            if (!mask || (mask & ~15u) || kick.length2() > 1000.f * 1000.f
                || cutDirection.length2() > 1000.f * 1000.f)
                throw std::runtime_error("Invalid severed-limb mask or velocity");
            std::string pose = savedPose.value_or("");
            if (pose.size() > 2048 || (bonePose && bonePose->size() > MWPhysics::Ragdoll::MaxPoseBytes))
                throw std::runtime_error("Severed-limb pose exceeds bounded save size");
            const auto source = cutSource(corpse, fromSave);
            context.mLuaManager->addAction([object, mask, kick, cutDirection, pose = std::move(pose), source,
                                               bones = bonePose.value_or("")] {
                const auto ptr = object.ptrOrEmpty();
                if (!ptr.isEmpty())
                    MWBase::Environment::get().getWorld()->startNpcLimbSevering(
                        ptr, mask, kick, cutDirection, pose, source, bones);
            }, "StartNpcLimbSevering");
        };
        api["getNpcRagdollEnhancementState"] = [lua=context.mLua](const GObject& object) -> sol::object {
            const auto ptr = object.ptrOrEmpty();
            if (ptr.isEmpty())
                return sol::nil;
            const auto values = MWBase::Environment::get().getWorld()->getNpcRagdollEnhancementState(ptr);
            if (values.empty()) return sol::nil;
            sol::table state(lua->unsafeState(), sol::create);
            for (const auto& [name, value] : values) state[name] = value;
            return state;
        };
        api["getNpcRagdollDroppedItems"] = [lua=context.mLua](const GObject& object) {
            sol::table result(lua->unsafeState(), sol::create);
            const auto ptr = object.ptrOrEmpty();
            if (ptr.isEmpty())
                return result;
            const auto entries = MWBase::Environment::get().getWorld()->getNpcRagdollDroppedItems(ptr);
            int index = 1;
            for (const auto& entry : entries)
            {
                sol::table state(lua->unsafeState(), sol::create);
                state["object"] = GObject(entry.mObject.id());
                state["sourceItemId"] = entry.mSourceObjectId.toString();
                state["sourceRecordId"] = entry.mSourceItemId.serializeText();
                state["identityPreserved"] = entry.mSourceObjectId == entry.mObject.id();
                state["slot"] = entry.mSlot;
                state["initialLinearVelocity"] = entry.mInitialLinearVelocity;
                state["initialAngularVelocity"] = entry.mInitialAngularVelocity;
                state["maxWorldVertexError"] = entry.mMaxWorldVertexError;
                state["sourceCondition"] = entry.mSourceCondition;
                state["initialCondition"] = entry.mInitialCondition;
                state["sourceEnchantmentCharge"] = entry.mSourceEnchantmentCharge;
                state["initialEnchantmentCharge"] = entry.mInitialEnchantmentCharge;
                state["itemDataPreserved"] = entry.mItemDataPreserved;
                result[index++] = state;
            }
            return result;
        };
        api["getReleasedEquipmentState"] = [lua=context.mLua](const GObject& object) -> sol::object {
            const auto ptr = object.ptrOrEmpty();
            if (ptr.isEmpty())
                return sol::nil;
            const auto data = MWBase::Environment::get().getWorld()->getReleasedEquipmentState(ptr);
            if (data.size() < 5)
                return sol::nil;
            sol::table state(lua->unsafeState(), sol::create);
            state["centerOfMass"] = data[0];
            state["linearVelocity"] = data[1];
            state["angularVelocity"] = data[2];
            state["active"] = data[3].x() > 0.f;
            state["contacts"] = data[3].y();
            state["ignoredGripPairs"] = data[3].z();
            state["worldContacts"] = data[4].x();
            state["ragdollContacts"] = data[4].y();
            state["mass"] = data[4].z();
            if (data.size() > 5)
            {
                state["bendAngle"] = data[5].x();
                state["jointError"] = data[5].y();
                state["tipActive"] = data[5].z() > 0;
                if (const auto* node = ptr.getRefData().getBaseNode())
                    state["surfaceDeflection"] = MWRender::sackDeflection(*node);
            }
            // Actual scene-graph pose, distinct from authoritative item.position
            // and physics COM; scripts may read this every rendered frame.
            if (const auto* root = ptr.getRefData().getBaseNode())
            {
                const auto rotation = root->getAttitude();
                state["renderPosition"] = osg::Vec3f(root->getPosition());
                state["renderBasisX"] = osg::Vec3f(rotation * osg::Vec3f(1, 0, 0));
                state["renderBasisY"] = osg::Vec3f(rotation * osg::Vec3f(0, 1, 0));
                state["renderBasisZ"] = osg::Vec3f(rotation * osg::Vec3f(0, 0, 1));
                state["renderScale"] = osg::Vec3f(root->getScale());
            }
            return state;
        };
        api["applyNpcRagdollImpact"] = [context](const GObject& object, int part,
            Misc::FiniteVec3f pointValue, Misc::FiniteVec3f impulseValue, double eventId) {
            const osg::Vec3f point = pointValue, impulse = impulseValue;
            if (impulse.length2() > 200000.f * 200000.f || !std::isfinite(eventId) || eventId < 1
                || eventId > 9007199254740991.0 || std::floor(eventId) != eventId)
                throw std::runtime_error("Ragdoll impact requires a bounded impulse and a positive integer event ID");
            const auto target = object.ptrOrEmpty();
            if (target.isEmpty())
                return;
            const auto status = MWBase::Environment::get().getWorld()->getNpcRagdollStatus(target);
            // The start action may itself still be queued. In that case the
            // actual rig length is checked when the impact action executes.
            const auto maxParts = target.getType() == ESM::REC_CREA ? MWPhysics::LimbSevering::MaxParts
                                                                  : MWPhysics::LimbSevering::PartCount;
            const auto limit = status.mExists ? status.mParts : maxParts;
            if (part < 1 || static_cast<std::size_t>(part) > limit)
                throw std::runtime_error("Ragdoll impact part is outside the physical body array");
            context.mLuaManager->addAction([object, part, point, impulse, id=std::uint64_t(eventId)] {
                const auto ptr = object.ptrOrEmpty();
                if (!ptr.isEmpty()) MWBase::Environment::get().getWorld()->applyNpcRagdollImpact(ptr, part - 1, point, impulse, id);
            }, "ApplyNpcRagdollImpact");
        };
        // Query the NIF chain separately from the simulation. A mesh can be
        // weighted to additional bones between (or beyond) two rigid bodies.
        api["_getCreatureRigForAudit"] = [context, lua = context.mLua](const GObject& object, sol::table names) -> sol::object {
            const auto ptr = object.ptrOrEmpty();
            if (ptr.isEmpty() || ptr.getType() != ESM::REC_CREA)
                return sol::nil;
            const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr);
            if (!animation)
                return sol::nil;
            sol::table result(lua->unsafeState(), sol::create);
            const auto cachedRig = MWPhysics::tryFindCachedCreatureRig(ptr);
            if (cachedRig.mStatus == MWPhysics::CachedCreatureRigStatus::Uncached)
            {
                context.mLuaManager->addAction(
                    [object] {
                        const auto p = object.ptrOrEmpty();
                        if (!p.isEmpty())
                            MWPhysics::findCreatureRig(p);
                    },
                    "WarmCreatureRigForAudit");
            }
            const auto* rig = cachedRig.mRig;
            const auto addBone = [&](const std::string& name, std::size_t index) {
                const auto matrix = animation->tryGetBoneWorldMatrixReadOnly(name);
                if (!matrix)
                    return;
                sol::table bone(lua->unsafeState(), sol::create);
                bone["transform"] = LuaUtil::asTransform(*matrix);
                if (rig && index < rig->mParts.size())
                {
                    const auto parent = rig->mParts[index].mParent;
                    bone["parent"] = parent < 0 ? std::string() : rig->mParts[parent].mBone;
                    bone["part"] = index + 1;
                    // A chain can be connected while entire meshes are
                    // missing (e.g. the ball under a Sphere Centurion).
                    // Report collider bounds in the NIF bind frame.
                    const auto& part = rig->mParts[index];
                    osg::BoundingBoxf bounds;
                    for (const auto& hull : part.mHulls)
                        for (const auto& point : hull.mVertices)
                            bounds.expandBy(point * part.mBindWorld);
                    if (bounds.valid())
                    {
                        bone["bindMinimum"] = bounds._min;
                        bone["bindMaximum"] = bounds._max;
                    }
                }
                result[name] = std::move(bone);
            };
            // An empty selection requests every physical bone. Use the rig
            // definition as an independent check on the published pose order.
            if (names.size() == 0 && rig)
                for (std::size_t i = 0; i < rig->mParts.size(); ++i)
                    addBone(rig->mParts[i].mBone, i);
            for (std::size_t i = 1; i <= names.size(); ++i)
            {
                const auto name = names.get<std::string>(i);
                std::size_t part = 0;
                if (rig)
                    while (part < rig->mParts.size() && rig->mParts[part].mBone != name)
                        ++part;
                addBone(name, part);
            }
            return result;
        };
        api["_getDetachedBoundsForAudit"] = [lua = context.mLua](const GObject& object, unsigned fragment) -> sol::object {
            const auto ptr = object.ptrOrEmpty();
            if (ptr.isEmpty() || !ptr.getClass().isActor())
                return sol::nil;
            const auto* animation = dynamic_cast<const MWRender::ActorAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(ptr));
            if (!animation)
                return sol::nil;
            const auto bounds = animation->getDetachedBoundsForAudit(fragment);
            if (bounds.empty())
                return sol::nil;
            sol::table result(lua->unsafeState(), sol::create);
            for (const auto& [key, value] : bounds)
                result[key] = value;
            return result;
        };
        api["getNpcRagdollStatus"] = [lua = context.mLua](const GObject& object) -> sol::object {
            const auto ptr = object.ptrOrEmpty();
            if (ptr.isEmpty())
                return sol::nil;
            const auto status = MWBase::Environment::get().getWorld()->getNpcRagdollStatus(ptr);
            if (!status.mExists)
                return sol::nil;
            sol::table result(lua->unsafeState(), sol::create);
            result["headDetached"] = status.mHeadDetached;
            result["torsoDetached"] = status.mTorsoDetached;
            result["limbsMask"] = status.mLimbsMask;
            result["parts"] = status.mParts;
            return result;
        };
        api["getNpcRagdollState"] = [lua=context.mLua](const GObject& object) -> sol::object {
            const auto ptr = object.ptrOrEmpty();
            if (ptr.isEmpty())
                return sol::nil;
            auto world = MWBase::Environment::get().getWorld();
            const auto data = world->getNpcRagdollState(ptr);
            if (data.mParts == 0)
                return sol::nil;
            sol::table state(lua->unsafeState(), sol::create);
            state["parts"] = data.mParts;
            state["jointError"] = data.mJointError;
            state["retainedBodyBottom"] = data.mRetainedBodyBottom;
            state["wallPinned"] = data.mWallPinned;
            state["wallPinCarrying"] = data.mWallPinCarrying;
            state["wallPinPart"] = data.mWallPinPart;
            state["wallPinPos"] = data.mWallPinPos;
            const auto dynamics=world->getNpcRagdollDynamics(ptr);
            if (dynamics.size()>=8) {
                state["center"]=dynamics[0];state["velocity"]=dynamics[1];state["inheritedVelocity"]=dynamics[2];
                state["initialVelocity"]=dynamics[3];state["impulse"]=dynamics[4];state["contact"]=dynamics[5];
                state["initialPoseError"]=dynamics[6].x();state["maxSpeed"]=dynamics[6].y();state["maxAngularSpeed"]=dynamics[6].z();
                state["livingKnockdown"]=dynamics[7].x()!=0;state["age"]=dynamics[7].y();
                state["initialRotationError"]=dynamics[7].z();
                if (dynamics.size()>8) state["initialMatrixError"]=dynamics[8].x();
                if (dynamics.size()>9) {
                    state["landingCount"]=dynamics[9].x();state["lastFallHeight"]=dynamics[9].y();state["lastFallDamage"]=dynamics[9].z();
                }
                if (dynamics.size()>10) {
                    state["settledTime"]=dynamics[10].x();state["unsupportedTime"]=dynamics[10].y();state["supported"]=dynamics[10].z()!=0;
                }
                if (dynamics.size()>17) {
                    state["headDetached"]=dynamics[11].x()!=0;
                    state["constraintsRemaining"]=dynamics[11].y();
                    state["headSelfCollisionPairs"]=dynamics[11].z();
                    state["detachTransformError"]=dynamics[12].x();
                    state["detachLinearVelocityError"]=dynamics[12].y();
                    state["detachAngularVelocityError"]=dynamics[12].z();
                    state["headPosition"]=dynamics[13];state["headVelocity"]=dynamics[14];
                    state["headAngularVelocity"]=dynamics[15];
                    state["detachHeadVelocity"]=dynamics[16];state["detachHeadAngularVelocity"]=dynamics[17];
                }
                if (dynamics.size()>27) {
                    state["detachBodyVelocityBefore"]=dynamics[18];state["detachBodyVelocityAfter"]=dynamics[19];
                    state["detachBodyTransformError"]=dynamics[20].x();
                    state["detachBodyLinearVelocityError"]=dynamics[20].y();
                    state["detachBodyAngularVelocityError"]=dynamics[20].z();
                    state["detachBodyMomentumBefore"]=dynamics[21];state["detachBodyMomentumAfter"]=dynamics[22];
                    state["detachBodyAngularMomentumBefore"]=dynamics[23];state["detachBodyAngularMomentumAfter"]=dynamics[24];
                    state["detachBodyMass"]=dynamics[25].x();
                    state["detachBodyMomentumError"]=dynamics[25].y();
                    state["detachBodyAngularMomentumError"]=dynamics[25].z();
                    state["detachBodyCenterBefore"]=dynamics[26];state["detachBodyCenterAfter"]=dynamics[27];
                }
                if (dynamics.size()>46) {
                    state["cutTargetVelocity"]=dynamics[28];state["cutHeadVelocityAfter"]=dynamics[29];
                    state["cutHeadAngularVelocityAfter"]=dynamics[30];state["cutRequestedHeadTorque"]=dynamics[31];
                    state["cutHeadAngularDelta"]=dynamics[32];state["cutAllLinearTargetError"]=dynamics[33].x();
                    state["cutHeadAngularExpectedError"]=dynamics[33].y();state["cutRetainedAngularError"]=dynamics[33].z();
                    state["cutEffectiveHeadTorque"]=dynamics[34];state["cutLaunchApplied"]=dynamics[35].x()!=0;
                    state["cutAngularSpeedLimit"]=dynamics[35].y();state["cutUnclampedAngularSpeed"]=dynamics[35].z();
                    sol::table velocities(lua->unsafeState(), sol::create);
                    for (size_t i=36; i<47; ++i) velocities[i-35]=dynamics[i];
                    state["cutPartVelocities"]=std::move(velocities);
                }
            }
            sol::table bones(lua->unsafeState(), sol::create);
            for (std::size_t i = 0; i < data.mBones.size(); ++i)
            {
                const auto& pose = data.mBones[i];
                sol::table bone(lua->unsafeState(), sol::create);
                bone["name"] = pose.mName;
                bone["physics"] = pose.mPhysics;
                bone["rendered"] = pose.mRendered;
                bones[i + 1] = std::move(bone);
            }
            state["bones"] = std::move(bones);
            if (const auto* animation = dynamic_cast<MWRender::ActorAnimation*>(world->getAnimation(ptr)))
            {
                sol::table geometry(lua->unsafeState(), sol::create);
                for (const auto& [name, value] : animation->getDecapitationStats())
                    geometry[name] = value;
                state["decapitationGeometry"] = std::move(geometry);
                sol::table surfaces(lua->unsafeState(), sol::create);
                for (const auto& [name, value] : animation->getDecapitationSurfacesForAudit())
                    surfaces[name] = value;
                state["decapitationSurfaces"] = std::move(surfaces);
                sol::table bisection(lua->unsafeState(), sol::create);
                for (const auto& [name, value] : animation->getBisectionStats()) bisection[name] = value;
                state["bisectionGeometry"] = std::move(bisection);
                sol::table cutSurfaces(lua->unsafeState(), sol::create);
                for (const auto& [name, value] : animation->getBisectionSurfacesForAudit()) cutSurfaces[name] = value;
                state["bisectionSurfaces"] = std::move(cutSurfaces);
                const auto status = world->getNpcRagdollStatus(ptr);
                state["limbsMask"] = status.mLimbsMask;
                state["torsoDetached"] = status.mTorsoDetached;
                sol::table limbs(lua->unsafeState(), sol::create);
                for (const auto& [name, value] : animation->getLimbSeveringStats()) limbs[name] = value;
                state["limbGeometry"] = std::move(limbs);
                sol::table limbSurfaces(lua->unsafeState(), sol::create);
                for (const auto& [name, value] : animation->getLimbSeveringSurfacesForAudit()) limbSurfaces[name] = value;
                state["limbSurfaces"] = std::move(limbSurfaces);
                state["alpha"] = animation->getAlpha();
                state["torsoAlpha"] = animation->getTorsoVisibilityAlpha();
                sol::table fragAlpha(lua->unsafeState(), sol::create);
                for (const auto& [frag, val] : animation->getDetachedVisibilityAlphas())
                    fragAlpha[frag] = val;
                state["detachedFragmentAlpha"] = std::move(fragAlpha);
                state["detachedVisibilityValidNodes"] = animation->getDetachedVisibilityValidNodes();
                if (const auto* baseNode = ptr.getRefData().getBaseNode())
                    state["baseNodeMask"] = baseNode->getNodeMask();
            }
            return state;
        };
        // A player kick that found no living target can still strike a ragdoll corpse or a
        // severed head. Physics changes run on the main thread; the struck corpse receives
        // the local event BrutalRagdollKicked {head, position, direction, part}.
        api["kickNpcRagdoll"] = [context](Misc::FiniteVec3f originValue, Misc::FiniteVec3f forwardValue,
                                    Misc::FiniteFloat reachValue, Misc::FiniteVec3f velocityValue,
                                    sol::optional<GObject> attackerValue, sol::optional<GObject> fallbackPropValue) {
            osg::Vec3f forward = forwardValue;
            forward.z() = 0.f;
            const float reach = reachValue;
            const osg::Vec3f velocity = velocityValue;
            if (forward.normalize() < 1e-3f || reach <= 0.f || reach > 400.f || velocity.length() > 2000.f)
                throw std::runtime_error("Ragdoll kick: horizontal direction, reach 0..400 and speed <= 2000 required");
            context.mLuaManager->addAction([lua = context.mLua, manager = context.mLuaManager,
                                                origin = osg::Vec3f(originValue), forward, reach, velocity,
                                                attacker = std::move(attackerValue),
                                                fallbackProp = std::move(fallbackPropValue)] {
                bool head = false;
                osg::Vec3f point;
                std::size_t part = 0;
                // Kick cone matches the living-target cone (dot 0.8) of the mod's kick.
                const MWWorld::Ptr hit = MWBase::Environment::get().getWorld()->kickNpcRagdoll(
                    origin, forward, reach, .8f, velocity, head, point, part);
                if (hit.isEmpty())
                {
                    if (attacker && fallbackProp)
                    {
                        const MWWorld::Ptr attackerPtr = attacker->ptrOrEmpty();
                        const MWWorld::Ptr propPtr = fallbackProp->ptrOrEmpty();
                        if (!attackerPtr.isEmpty() && !propPtr.isEmpty())
                            lua->protectedCall([&](LuaUtil::LuaView& view) {
                                sol::table data = view.newTable();
                                data["item"] = *fallbackProp;
                                data["direction"] = forward;
                                manager->sendLocalEvent(attackerPtr, "BrutalRagdollKickMissed", data);
                            });
                    }
                    return;
                }
                lua->protectedCall([&](LuaUtil::LuaView& view) {
                    sol::table data = view.newTable();
                    data["head"] = head;
                    data["position"] = point;
                    data["direction"] = forward;
                    data["part"] = part;
                    manager->sendLocalEvent(hit, "BrutalRagdollKicked", data);
                });
            }, "KickNpcRagdoll");
        };
        api["applyObjectImpulse"] = [context](const GObject& object, Misc::FiniteVec3f value, Misc::FiniteFloat massValue,
            sol::optional<Misc::FiniteVec3f> originValue, sol::optional<GObject> attackerValue) {
            const std::optional<osg::Vec3f> contactOrigin = originValue
                ? std::optional<osg::Vec3f>(*originValue) : std::nullopt;
            const osg::Vec3f impulse = value;
            const float mass = massValue;
            if (mass < 0.05f || mass > 500.f || impulse.length2() > mass * mass * 2000.f * 2000.f)
                throw std::runtime_error("Dynamic prop: mass must be 0.05..500 and impulse/mass <= 2000");
            const auto ptr = object.ptrOrEmpty();
            if (ptr.isEmpty())
                return;
            const auto type = ptr.getType();
            if (type != ESM::REC_STAT && type != ESM::REC_CONT
                && type != ESM::REC_MISC && type != ESM::REC_BOOK && type != ESM::REC_WEAP
                && type != ESM::REC_ARMO && type != ESM::REC_CLOT && type != ESM::REC_ALCH
                && type != ESM::REC_APPA && type != ESM::REC_INGR && type != ESM::REC_LIGH
                && type != ESM::REC_LOCK && type != ESM::REC_PROB && type != ESM::REC_REPA)
                throw std::runtime_error("Dynamic prop: expected a loose inventory item or movable furnishing");
            context.mLuaManager->addAction([object, impulse, mass, contactOrigin, attackerValue] {
                const auto target = object.ptrOrEmpty();
                if (target.isEmpty())
                    return;
                MWWorld::Ptr attacker;
                if (attackerValue)
                {
                    const auto candidate = attackerValue->ptrOrEmpty();
                    if (!candidate.isEmpty() && candidate.getClass().isActor())
                        attacker = candidate;
                }
                MWBase::Environment::get().getWorld()->applyObjectImpulse(
                    target, impulse, mass, contactOrigin, attacker);
            }, "ApplyObjectImpulse");
        };
        api["canHoldObject"] = [](const GObject& object) {
            const auto ptr = object.ptrOrEmpty();
            return !ptr.isEmpty() && MWBase::Environment::get().getWorld()->canHoldObject(ptr);
        };
        api["setBrutalQuickLootHudOpen"] = [context](bool open) {
            context.mLuaManager->addAction([open] {
                MWBase::Environment::get().getWorld()->setBrutalQuickLootHudOpen(open);
            });
        };
        api["holdObject"] = [context](const GObject& object, const GObject& holder, sol::optional<unsigned> part,
                                sol::optional<Misc::FiniteVec3f> from, sol::optional<Misc::FiniteVec3f> to,
                                sol::optional<bool> pocketTake, sol::optional<bool> resume) {
            std::optional<MWBase::World::GrabRay> aim;
            if (from && to)
                aim = MWBase::World::GrabRay{ *from, *to };
            using Purpose = MWBase::World::HoldPurpose;
            const Purpose purpose = pocketTake.value_or(false) ? Purpose::Pocket
                : resume.value_or(false) ? Purpose::Resume : Purpose::Carry;
            context.mLuaManager->addAction([lua = context.mLua, manager = context.mLuaManager, object, holder,
                                               fragment = part.value_or(0), aim, purpose] {
                const auto itemPtr = object.ptrOrEmpty();
                const auto actorPtr = holder.ptrOrEmpty();
                MWPhysics::HeldObjectInfo info;
                const bool ok = !itemPtr.isEmpty() && !actorPtr.isEmpty()
                    && MWBase::Environment::get().getWorld()->holdObject(itemPtr, actorPtr, &info, fragment,
                        aim ? &*aim : nullptr, purpose);
                if (actorPtr.isEmpty())
                    return;
                lua->protectedCall([&](LuaUtil::LuaView& view) {
                    sol::table data = view.newTable();
                    data["object"] = object;
                    if (ok)
                    {
                        data["dualGrip"] = info.dualGrip;
                        data["meleeWeapon"] = info.meleeWeapon;
                        data["pocketTake"] = info.pocketTake;
                        data["radius"] = info.radius;
                        data["mass"] = info.mass;
                        data["halfExtents"] = info.halfExtents;
                        data["fragment"] = fragment;
                    }
                    manager->sendLocalEvent(actorPtr, ok ? "BrutalObjectHeld" : "BrutalObjectHoldFailed", data);
                });
            }, "HoldObject");
        };
        api["releaseHeldObject"] = [context](const GObject& holder, Misc::FiniteVec3f eyePos,
                                       Misc::FiniteVec3f throwDir, Misc::FiniteFloat throwSpeed, bool adrenaline,
                                       sol::optional<std::uint64_t> throwId, sol::optional<bool> leaveInPlace) {
            const float speed = std::clamp(float(throwSpeed), 0.f, 2000.f);
            const bool inPlace = leaveInPlace.value_or(false);
            context.mLuaManager->addAction([holder, eyePos, throwDir, speed, adrenaline, id = throwId.value_or(0), inPlace] {
                const auto ptr = holder.ptrOrEmpty();
                if (!ptr.isEmpty())
                    MWBase::Environment::get().getWorld()->releaseHeldObject(
                        ptr, eyePos, throwDir, speed, adrenaline, id, inPlace);
            }, "ReleaseHeldObject");
        };
        api["takeBookObject"] = [context](const GObject& object, const GObject& actor) {
            context.mLuaManager->addAction([object, actor] {
                const auto itemPtr = object.ptrOrEmpty();
                const auto actorPtr = actor.ptrOrEmpty();
                if (!itemPtr.isEmpty() && !actorPtr.isEmpty())
                    MWBase::Environment::get().getWorld()->takeBookObject(itemPtr, actorPtr);
            }, "TakeBookObject");
        };
        api["getHeldObject"] = []() -> sol::optional<GObject> {
            const auto ptr = MWBase::Environment::get().getWorld()->getHeldObject();
            if (ptr.isEmpty())
                return sol::nullopt;
            return GObject(ptr);
        };
        api["getHeldFragment"] = []() -> sol::optional<unsigned> {
            const unsigned fragment = MWBase::Environment::get().getWorld()->getHeldFragment();
            if (fragment == 0)
                return sol::nullopt;
            return fragment;
        };
        api["wakeDynamicProp"] = [context](const GObject& object) {
            context.mLuaManager->addAction([object] {
                const auto ptr = object.ptrOrEmpty();
                if (!ptr.isEmpty())
                    MWBase::Environment::get().getWorld()->wakeDynamicProp(ptr);
            }, "WakeDynamicProp");
        };
        api["triggerBrutalNpcMove"] = [context](const GObject& npc, std::string move) {
            std::transform(move.begin(), move.end(), move.begin(),
                [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            context.mLuaManager->addAction([lua = context.mLua, manager = context.mLuaManager, npc, move = std::move(move)] {
                const auto world = MWBase::Environment::get().getWorld();
                const auto player = world->getPlayerPtr();
                const auto npcPtr = npc.ptrOrEmpty();
                std::string reason;
                const bool ok = !npcPtr.isEmpty() && !player.isEmpty()
                    && MWBase::Environment::get().getMechanicsManager()->tryForceBrutalNpcMove(
                        npcPtr, player, move, reason);
                if (player.isEmpty())
                    return;
                lua->protectedCall([&](LuaUtil::LuaView& view) {
                    sol::table data = view.newTable();
                    data["ok"] = ok;
                    data["move"] = move;
                    data["actor"] = npc;
                    data["reason"] = reason;
                    manager->sendLocalEvent(player, "BrutalNpcMoveResult", data);
                });
            }, "TriggerBrutalNpcMove");
        };
        api["getPhysicsTelemetry"] = [lua = context.mLua]() -> sol::table {
            const auto t = MWBase::Environment::get().getWorld()->getPhysicsTelemetry();
            sol::table out(lua->unsafeState(), sol::create);
            out["frameDtMs"] = t.frameDtMs;
            out["worldDoPhysicsMs"] = t.worldDoPhysicsMs;
            out["promotePropsMs"] = t.promotePropsMs;
            out["stepSimulationMs"] = t.stepSimulationMs;
            out["stepPrepMs"] = t.stepPrepMs;
            out["actorMoveMs"] = t.actorMoveMs;
            out["dynamicsTotalMs"] = t.dynamicsTotalMs;
            out["joltUpdateMs"] = t.joltUpdateMs;
            out["joltUpdateCpuMs"] = t.joltUpdateCpuMs;
            out["ragdollHooksMs"] = t.ragdollHooksMs;
            out["substepDecisionMs"] = t.substepDecisionMs;
            out["contactProcessMs"] = t.contactProcessMs;
            out["transformHistoryMs"] = t.transformHistoryMs;
            out["syncAndLosMs"] = t.syncAndLosMs;
            out["moveActorsMs"] = t.moveActorsMs;
            out["moveDynamicObjectsMs"] = t.moveDynamicObjectsMs;
            out["moveNpcRagdollsMs"] = t.moveNpcRagdollsMs;
            out["worldMiscMs"] = t.worldMiscMs;
            out["outerSteps"] = t.outerSteps;
            out["dynamicsSteps"] = t.dynamicsSteps;
            out["joltUpdateCalls"] = t.joltUpdateCalls;
            out["joltCollisionSteps"] = t.joltCollisionSteps;
            out["effectiveVelSteps"] = t.effectiveVelSteps;
            out["effectivePosSteps"] = t.effectivePosSteps;
            out["heavyLoad"] = t.heavyLoad;
            out["crowdIsolation"] = t.crowdIsolation;
            out["totalBodies"] = t.totalBodies;
            out["activeBodies"] = t.activeBodies;
            out["dynamicBodiesTotal"] = t.dynamicBodiesTotal;
            out["sleepingDynamicBodies"] = t.sleepingDynamicBodies;
            out["trackedRagdollBodies"] = t.trackedRagdollBodies;
            out["activeRagdollBodies"] = t.activeRagdollBodies;
            out["trackedPropBodies"] = t.trackedPropBodies;
            out["activePropBodies"] = t.activePropBodies;
            out["ragdollCount"] = t.ragdollCount;
            out["linearCastActiveBodies"] = t.linearCastActiveBodies;
            out["contactsAdded"] = t.contactsAdded;
            out["contactsPersisted"] = t.contactsPersisted;
            out["contactsRemoved"] = t.contactsRemoved;
            out["contactsValidated"] = t.contactsValidated;
            out["contactsRejected"] = t.contactsRejected;
            out["queuedContactEvents"] = t.queuedContactEvents;
            out["totalConstraints"] = t.totalConstraints;
            out["activeConstraints"] = t.activeConstraints;
            out["activeIslands"] = t.activeIslands;
            out["largestIslandBodies"] = t.largestIslandBodies;
            out["workerThreads"] = t.workerThreads;
            out["joltParallelism"] = t.joltParallelism;
            out["activations"] = t.activations;
            out["deactivations"] = t.deactivations;
            out["maxPenetration"] = t.maxPenetration;
            out["totalKineticEnergy"] = t.totalKineticEnergy;
            out["maxLinearSpeed"] = t.maxLinearSpeed;
            out["maxAngularSpeed"] = t.maxAngularSpeed;
            out["maxJointError"] = t.maxJointError;
            out["dynamicTransformSyncs"] = t.dynamicTransformSyncs;
            out["dynamicAuthoritativeSyncs"] = t.dynamicAuthoritativeSyncs;
            out["ragdollPoseSyncs"] = t.ragdollPoseSyncs;
            out["ragdollBoneWrites"] = t.ragdollBoneWrites;
            out["ragdollMoveObjectCalls"] = t.ragdollMoveObjectCalls;
            out["promotedPropsCount"] = t.promotedPropsCount;
            out["osgEventMs"] = t.osgEventMs;
            out["osgUpdateMs"] = t.osgUpdateMs;
            out["osgUpdateWallMs"] = t.osgUpdateWallMs;
            out["osgCullMs"] = t.osgCullMs;
            out["osgDrawMs"] = t.osgDrawMs;
            out["osgGpuMs"] = t.osgGpuMs;
            out["osgRenderingTraversalsWallMs"] = t.osgRenderingTraversalsWallMs;
            out["postUpdateSamplesMs"] = t.postUpdateSamplesMs;
            out["luaFinishWaitMs"] = t.luaFinishWaitMs;
            out["engineMechanicsMs"] = t.engineMechanicsMs;
            out["engineWorldMs"] = t.engineWorldMs;
            out["engineGuiMs"] = t.engineGuiMs;
            out["engineFocusMs"] = t.engineFocusMs;
            out["engineScriptMs"] = t.engineScriptMs;
            out["engineLuaSyncMs"] = t.engineLuaSyncMs;
            out["engineLuaMs"] = t.engineLuaMs;
            out["rigSkinMs"] = t.rigSkinMs;
            out["rigCullOtherMs"] = t.rigCullOtherMs;
            out["rigUpdateBoundsMs"] = t.rigUpdateBoundsMs;
            out["lightListMs"] = t.lightListMs;
            out["corpseBatchUpdateMs"] = t.corpseBatchUpdateMs;
            out["rigCullCalls"] = t.rigCullCalls;
            out["rigSkinExecuted"] = t.rigSkinExecuted;
            out["rigSkinSkippedFrame"] = t.rigSkinSkippedFrame;
            out["rigSkinSkippedPose"] = t.rigSkinSkippedPose;
            out["rigVerticesSkinned"] = t.rigVerticesSkinned;
            out["rigBoundsCalls"] = t.rigBoundsCalls;
            out["rigBoundsUpdated"] = t.rigBoundsUpdated;
            out["lightListCalls"] = t.lightListCalls;
            out["lightListRecomputed"] = t.lightListRecomputed;
            out["corpseBatchBaked"] = t.corpseBatchBaked;
            out["corpseBatchBuckets"] = t.corpseBatchBuckets;
            out["corpseBatchDrawables"] = t.corpseBatchDrawables;
            out["corpseBatchRebuilds"] = t.corpseBatchRebuilds;
            out["corpseBatchUnbakes"] = t.corpseBatchUnbakes;
            out["osgVisibleDrawables"] = t.osgVisibleDrawables;
            out["osgStateGraphs"] = t.osgStateGraphs;
            out["osgOrderedLeaves"] = t.osgOrderedLeaves;
            out["osgVisibleVertices"] = t.osgVisibleVertices;
            out["osgVisiblePrimitives"] = t.osgVisiblePrimitives;
            return out;
        };
        api["getActivePhysicsBodies"] = [lua = context.mLua](sol::optional<int> maxCount) -> sol::table {
            const std::size_t limit = static_cast<std::size_t>(std::clamp(maxCount.value_or(256), 1, 2048));
            const auto list = MWBase::Environment::get().getWorld()->getActivePhysicsBodies(limit);
            sol::table out(lua->unsafeState(), sol::create);
            for (std::size_t i = 0; i < list.size(); ++i)
            {
                const auto& d = list[i];
                sol::table row(lua->unsafeState(), sol::create);
                row["bodyIndex"] = d.bodyIndex;
                row["layer"] = d.layer;
                row["kind"] = d.kind;
                row["refId"] = d.refId;
                row["linearSpeed"] = d.linearSpeed;
                row["angularSpeed"] = d.angularSpeed;
                row["posX"] = d.posX;
                row["posY"] = d.posY;
                row["posZ"] = d.posZ;
                row["islandIndex"] = d.islandIndex;
                row["velStepsOverride"] = d.velStepsOverride;
                row["posStepsOverride"] = d.posStepsOverride;
                row["linearCast"] = d.linearCast;
                row["mass"] = d.mass;
                out[i + 1] = std::move(row);
            }
            return out;
        };

        ObjectLists* objectLists = context.mObjectLists;
        api["activeActors"] = GObjectList{ objectLists->getActorsInScene() };
        api["players"] = GObjectList{ objectLists->getPlayers() };

        api["getObjectsInRange"] = [](osg::Vec3f position, Misc::FiniteFloat range) -> GObjectList {
            std::vector<MWWorld::Ptr> objects;
            MWBase::Environment::get().getMechanicsManager()->getObjectsInRange(position, range, objects);
            GObjectList objList;
            objList.mIds = std::make_shared<std::vector<ObjectId>>();
            objList.mIds->reserve(objects.size());
            for (const auto& object : objects)
                objList.mIds->push_back(getId(object));
            return objList;
        };
        api["createObject"] = [lua = context.mLua](std::string_view recordId, sol::optional<int> count) -> GObject {
            checkGameInitialized(lua);
            MWWorld::ManualRef mref(*MWBase::Environment::get().getESMStore(), ESM::RefId::deserializeText(recordId));
            const MWWorld::Ptr& ptr = mref.getPtr();
            ptr.getRefData().disable();
            MWWorld::CellStore& cell = MWBase::Environment::get().getWorldModel()->getDraftCell();
            MWWorld::Ptr newPtr = ptr.getClass().copyToCell(ptr, cell, count.value_or(1));
            return GObject(newPtr);
        };
        api["getObjectByFormId"] = [](std::string_view formIdStr) -> GObject {
            ESM::RefId refId = ESM::RefId::deserializeText(formIdStr);
            if (!refId.is<ESM::FormId>())
                throw std::runtime_error("FormId expected, got " + std::string(formIdStr) + "; use core.getFormId");
            return GObject(*refId.getIf<ESM::FormId>());
        };
        api["getObjectsByRecordId"]
            = [](sol::this_state thisState, std::string_view serializedId, std::optional<std::string_view> worldSpace,
                  std::optional<bool> loadedOnly) -> sol::table {
            ESM::RefId id = ESM::RefId::deserializeText(serializedId);
            sol::table objects(thisState, sol::create);
            if (id.empty())
                return objects;
            ESM::RefId worldSpaceId;
            if (worldSpace)
            {
                worldSpaceId = ESM::RefId::deserializeText(*worldSpace);
                if (worldSpaceId.empty())
                    return objects;
            }
            const bool searchUnloaded = !loadedOnly.value_or(false);
            std::vector<MWWorld::Ptr> ptrs
                = MWBase::Environment::get().getWorldModel()->getAll(id, worldSpaceId, searchUnloaded);
            for (const MWWorld::Ptr& ptr : ptrs)
                objects.add(GObject(ptr));
            return objects;
        };

        // Creates a new record in the world database.
        api["createRecord"] = sol::overload(
            [lua = context.mLua](const ESM::Activator& activator) -> const ESM::Activator* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(activator);
            },
            [lua = context.mLua](const ESM::Armor& armor) -> const ESM::Armor* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(armor);
            },
            [lua = context.mLua](const ESM::Clothing& clothing) -> const ESM::Clothing* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(clothing);
            },
            [lua = context.mLua](const ESM::CreatureLevList& list) -> const ESM::CreatureLevList* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(list);
            },
            [lua = context.mLua](const ESM::Book& book) -> const ESM::Book* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(book);
            },
            [lua = context.mLua](const ESM::Enchantment& enchantment) -> const ESM::Enchantment* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(enchantment);
            },
            [lua = context.mLua](const ESM::Ingredient& ingred) -> const ESM::Ingredient* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(ingred);
            },
            [lua = context.mLua](const ESM::ItemLevList& list) -> const ESM::ItemLevList* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(list);
            },
            [lua = context.mLua](const ESM::Miscellaneous& misc) -> const ESM::Miscellaneous* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(misc);
            },
            [lua = context.mLua](const ESM::Potion& potion) -> const ESM::Potion* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(potion);
            },
            [lua = context.mLua](const ESM::Probe& probe) -> const ESM::Probe* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(probe);
            },
            [lua = context.mLua](const ESM::Spell& spell) -> const ESM::Spell* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(spell);
            },
            [lua = context.mLua](const ESM::Static& stat) -> const ESM::Static* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(stat);
            },
            [lua = context.mLua](const ESM::NPC& npc) -> const ESM::NPC* {
                checkGameInitialized(lua);
                if (npc.mId.empty())
                    return MWBase::Environment::get().getESMStore()->insert(npc);
                ESM::NPC copy = npc;
                copy.mId = {};
                return MWBase::Environment::get().getESMStore()->insert(copy);
            },
            [lua = context.mLua](const ESM::Creature& crea) -> const ESM::Creature* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(crea);
            },
            [lua = context.mLua](const ESM::Container& cont) -> const ESM::Container* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(cont);
            },
            [lua = context.mLua](const ESM::Door& cont) -> const ESM::Door* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(cont);
            },
            [lua = context.mLua](const ESM::Weapon& weapon) -> const ESM::Weapon* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(weapon);
            },
            [lua = context.mLua](const ESM::Light& light) -> const ESM::Light* {
                checkGameInitialized(lua);
                return MWBase::Environment::get().getESMStore()->insert(light);
            });

        api["_runStandardActivationAction"] = [context](const GObject& object, const GObject& actor) {
            if (!object.ptr().getRefData().activate())
                return;
            context.mLuaManager->addAction(
                [object, actor] {
                    const MWWorld::Ptr objPtr = object.ptrOrEmpty();
                    const MWWorld::Ptr actorPtr = actor.ptrOrEmpty();
                    if (objPtr.isEmpty() || actorPtr.isEmpty())
                        return;
                    objPtr.getClass().activate(objPtr, actorPtr)->execute(actorPtr);
                },
                "_runStandardActivationAction");
        };
        api["_runStandardUseAction"] = [context](const GObject& object, const GObject& actor, bool force) {
            context.mLuaManager->addAction(
                [object, actor, force] {
                    const MWWorld::Ptr actorPtr = actor.ptrOrEmpty();
                    const MWWorld::Ptr objectPtr = object.ptrOrEmpty();
                    if (actorPtr.isEmpty() || objectPtr.isEmpty())
                        return;
                    if (actorPtr == MWBase::Environment::get().getWorld()->getPlayerPtr())
                        MWBase::Environment::get().getWindowManager()->useItem(objectPtr, force);
                    else
                    {
                        std::unique_ptr<MWWorld::Action> action = objectPtr.getClass().use(objectPtr, force);
                        action->execute(actorPtr, true);
                    }
                },
                "_runStandardUseAction");
        };

        api["vfx"] = initWorldVfxBindings(context);

        return LuaUtil::makeReadOnly(api);
    }
}
