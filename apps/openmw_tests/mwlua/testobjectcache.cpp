#include "apps/openmw/mwbase/environment.hpp"
#include "apps/openmw/mwclass/container.hpp"
#include "apps/openmw/mwclass/creature.hpp"
#include "apps/openmw/mwclass/misc.hpp"
#include "apps/openmw/mwlua/context.hpp"
#include "apps/openmw/mwlua/magicbindings.hpp"
#include "apps/openmw/mwlua/object.hpp"
#include "apps/openmw/mwlua/objectbindings.hpp"
#include "apps/openmw/mwmechanics/creaturestats.hpp"
#include "apps/openmw/mwscript/scriptmanagerimp.hpp"
#include "apps/openmw/mwworld/esmstore.hpp"
#include "apps/openmw/mwworld/livecellref.hpp"
#include "apps/openmw/mwworld/worldimp.hpp"
#include "apps/openmw/mwworld/worldmodel.hpp"

#include <cstddef>
#include <string>
#include <tuple>

#include <gtest/gtest.h>

#include <components/esm3/activespells.hpp>
#include <components/esm3/loadcont.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loadmgef.hpp>
#include <components/esm3/loadmisc.hpp>
#include <components/esm3/loadscpt.hpp>
#include <components/lua/luastate.hpp>
#include <components/resource/resourcesystem.hpp>
#include <components/testing/util.hpp>

#include "../mwscript/testutils.hpp"

namespace MWLua
{
    namespace
    {
        // Cache keys never dereference cells.
        MWWorld::CellStore* asCell(std::max_align_t& storage)
        {
            return reinterpret_cast<MWWorld::CellStore*>(&storage);
        }

        template <class T>
        sol::object push(sol::state_view& lua, const T& value)
        {
            return sol::make_object(lua, value);
        }

        TEST(MWLuaObjectCacheTest, shouldPushOneUserdataForRepeatedLocalObjects)
        {
            LuaUtil::LuaState state{ nullptr, nullptr };
            sol::state_view lua = state.unsafeState();
            const ObjectId id{ 42, 0 };

            const sol::object first = push(lua, LObject(id));
            const sol::object second = push(lua, LObject(id));

            EXPECT_EQ(first.pointer(), second.pointer());
        }

        TEST(MWLuaObjectCacheTest, shouldPushOneUserdataForRepeatedGlobalObjects)
        {
            LuaUtil::LuaState state{ nullptr, nullptr };
            sol::state_view lua = state.unsafeState();
            const ObjectId id{ 42, 0 };

            const sol::object first = push(lua, GObject(id));
            const sol::object second = push(lua, GObject(id));

            EXPECT_EQ(first.pointer(), second.pointer());
        }

        TEST(MWLuaObjectCacheTest, shouldPushDifferentUserdataForDifferentObjectIds)
        {
            LuaUtil::LuaState state{ nullptr, nullptr };
            sol::state_view lua = state.unsafeState();

            const sol::object first = push(lua, LObject(ObjectId{ 42, 0 }));
            const sol::object second = push(lua, LObject(ObjectId{ 43, 0 }));

            EXPECT_NE(first.pointer(), second.pointer());
        }

        TEST(MWLuaObjectCacheTest, shouldPushDifferentUserdataForIdsDifferingOnlyInContentFile)
        {
            LuaUtil::LuaState state{ nullptr, nullptr };
            sol::state_view lua = state.unsafeState();

            const sol::object first = push(lua, LObject(ObjectId{ 42, -1 }));
            const sol::object second = push(lua, LObject(ObjectId{ 42, 0 }));

            EXPECT_NE(first.pointer(), second.pointer());
        }

        TEST(MWLuaObjectCacheTest, shouldPushDifferentUserdataForALocalAndAGlobalObjectWithOneId)
        {
            LuaUtil::LuaState state{ nullptr, nullptr };
            sol::state_view lua = state.unsafeState();
            const ObjectId id{ 42, 0 };

            const sol::object local = push(lua, LObject(id));
            const sol::object global = push(lua, GObject(id));

            EXPECT_NE(local.pointer(), global.pointer());
        }

        TEST(MWLuaObjectCacheTest, shouldPushOneUserdataForRepeatedLocalCells)
        {
            LuaUtil::LuaState state{ nullptr, nullptr };
            sol::state_view lua = state.unsafeState();
            std::max_align_t storage;

            const sol::object first = push(lua, LCell{ asCell(storage) });
            const sol::object second = push(lua, LCell{ asCell(storage) });

            EXPECT_EQ(first.pointer(), second.pointer());
        }

        TEST(MWLuaObjectCacheTest, shouldPushOneUserdataForRepeatedGlobalCells)
        {
            LuaUtil::LuaState state{ nullptr, nullptr };
            sol::state_view lua = state.unsafeState();
            std::max_align_t storage;

            const sol::object first = push(lua, GCell{ asCell(storage) });
            const sol::object second = push(lua, GCell{ asCell(storage) });

            EXPECT_EQ(first.pointer(), second.pointer());
        }

        TEST(MWLuaObjectCacheTest, shouldPushDifferentUserdataForDifferentCells)
        {
            LuaUtil::LuaState state{ nullptr, nullptr };
            sol::state_view lua = state.unsafeState();
            std::max_align_t storage;
            std::max_align_t otherStorage;

            const sol::object first = push(lua, LCell{ asCell(storage) });
            const sol::object second = push(lua, LCell{ asCell(otherStorage) });

            EXPECT_NE(first.pointer(), second.pointer());
        }

        TEST(MWLuaObjectCacheTest, shouldPushDifferentUserdataForALocalAndAGlobalCellWithOneStore)
        {
            LuaUtil::LuaState state{ nullptr, nullptr };
            sol::state_view lua = state.unsafeState();
            std::max_align_t storage;

            const sol::object local = push(lua, LCell{ asCell(storage) });
            const sol::object global = push(lua, GCell{ asCell(storage) });

            EXPECT_NE(local.pointer(), global.pointer());
        }

        TEST(MWLuaObjectCacheTest, shouldPushANewUserdataAfterTheCacheIsCleared)
        {
            LuaUtil::LuaState state{ nullptr, nullptr };
            sol::state_view lua = state.unsafeState();
            std::max_align_t storage;

            const sol::object before = push(lua, LCell{ asCell(storage) });
            clearObjectCaches(lua.lua_state());
            const sol::object after = push(lua, LCell{ asCell(storage) });

            EXPECT_NE(before.pointer(), after.pointer());
        }

        TEST(MWLuaObjectCacheTest, shouldNotClearTheCacheOfAnotherLuaState)
        {
            LuaUtil::LuaState clearedState{ nullptr, nullptr };
            LuaUtil::LuaState keptState{ nullptr, nullptr };
            sol::state_view cleared = clearedState.unsafeState();
            sol::state_view kept = keptState.unsafeState();
            const ObjectId id{ 42, 0 };

            const sol::object clearedBefore = push(cleared, LObject(id));
            const sol::object keptBefore = push(kept, LObject(id));
            clearObjectCaches(cleared.lua_state());
            const sol::object clearedAfter = push(cleared, LObject(id));
            const sol::object keptAfter = push(kept, LObject(id));

            ASSERT_NE(clearedBefore.pointer(), clearedAfter.pointer());
            EXPECT_EQ(keptBefore.pointer(), keptAfter.pointer());
        }

        // Weak probes do not retain userdata.
        TEST(MWLuaObjectCacheTest, shouldNotKeepAnUnreferencedObjectAlive)
        {
            LuaUtil::LuaState state{ nullptr, nullptr };
            sol::state_view lua = state.unsafeState();
            sol::table probe = lua.create_table();
            probe[sol::metatable_key] = lua.create_table_with("__mode", "v");

            probe[1] = push(lua, LObject(ObjectId{ 42, 0 }));
            lua.collect_garbage();
            lua.collect_garbage();

            EXPECT_TRUE(probe.raw_get<sol::object>(1) == sol::nil);
        }

        TEST(MWLuaMoveInto, LostDestinationPreservesRestockingStackAndScript)
        {
            MWBase::Environment env;
            MWWorld::World world{ nullptr, -1, {}, {} };
            auto& model = world.getWorldModel();
            TestCompilerContext compiler;
            MWScript::ScriptManager scripts{ world.getStore(), compiler, 0 };
            env.setScriptManager(scripts);
            env.setWorld(world);
            env.setESMStore(world.getStore());
            env.setWorldModel(model);
            MWClass::Miscellaneous::registerSelf();
            MWClass::Container::registerSelf();

            ESM::Script script;
            script.blank();
            script.mId = ESM::RefId::stringRefId("move_script");
            script.mScriptText = "begin move_script\nshort runs\nend\n";
            world.getStore().insertStatic(script);
            ESM::Miscellaneous item;
            item.blank();
            item.mId = ESM::RefId::stringRefId("move_item");
            item.mScript = script.mId;
            ESM::Container container;
            container.blank();
            container.mId = ESM::RefId::stringRefId("move_target");
            ESM::CellRef ref;
            ref.blank();
            ref.mRefID = container.mId;
            MWWorld::LiveCellRef<ESM::Container> target(ref, &container);
            ref.mRefID = item.mId;
            ref.mCount = -5;
            MWWorld::LiveCellRef<ESM::Miscellaneous> stack(ref, &item);
            const MWWorld::Ptr source(&stack);
            const MWWorld::Ptr dest(&target);
            model.registerPtr(source);
            model.registerPtr(dest);
            source.getRefData().disable();
            world.getLocalScripts().add(script.mId, source);
            ASSERT_TRUE(world.getLocalScripts().isRunning(script.mId, source));

            auto move = prepareMoveInto(GObject(source), GObject(dest));
            EXPECT_EQ(source.getCellRef().getCount(), 0);
            EXPECT_THROW(prepareMoveInto(GObject(source), GObject(dest)), std::runtime_error);
            dest.getRefData().setDeletedByContentFile(true);
            move();
            EXPECT_EQ(source.getCellRef().getCount(false), -5);
            EXPECT_FALSE(source.getRefData().isEnabled());
            EXPECT_TRUE(world.getLocalScripts().isRunning(script.mId, source));

            dest.getRefData().setDeletedByContentFile(false);
            source.getRefData().enable();
            source.getCellRef().setCount(3);
            move = prepareMoveInto(GObject(source), GObject(dest));
            model.deregisterLiveCellRef(target);
            move();
            EXPECT_EQ(source.getCellRef().getCount(false), 3);
            EXPECT_TRUE(source.getRefData().isEnabled());
            EXPECT_TRUE(world.getLocalScripts().isRunning(script.mId, source));
        }

        TEST(MWLuaMoveInto, SameFrameTeleportZeroCountDestinationStillReceivesItem)
        {
            MWBase::Environment env;
            MWWorld::World world{ nullptr, -1, {}, {} };
            auto& model = world.getWorldModel();
            TestCompilerContext compiler;
            MWScript::ScriptManager scripts{ world.getStore(), compiler, 0 };
            env.setScriptManager(scripts);
            env.setWorld(world);
            env.setESMStore(world.getStore());
            env.setWorldModel(model);
            MWClass::Miscellaneous::registerSelf();
            MWClass::Container::registerSelf();

            ESM::Miscellaneous item;
            item.blank();
            item.mId = ESM::RefId::stringRefId("teleport_move_item");
            world.getStore().insertStatic(item);
            ESM::Container srcContainerRec;
            srcContainerRec.blank();
            srcContainerRec.mId = ESM::RefId::stringRefId("teleport_move_src");
            world.getStore().insertStatic(srcContainerRec);
            ESM::Container dstContainerRec;
            dstContainerRec.blank();
            dstContainerRec.mId = ESM::RefId::stringRefId("teleport_move_dst");
            world.getStore().insertStatic(dstContainerRec);
            world.getStore().setUp();

            ESM::CellRef ref;
            ref.blank();
            ref.mRefID = srcContainerRec.mId;
            MWWorld::LiveCellRef<ESM::Container> srcRef(ref, world.getStore().get<ESM::Container>().find(srcContainerRec.mId));
            ref.mRefID = dstContainerRec.mId;
            MWWorld::LiveCellRef<ESM::Container> dstRef(ref, world.getStore().get<ESM::Container>().find(dstContainerRec.mId));
            ref.mRefID = item.mId;
            ref.mCount = 2;
            MWWorld::LiveCellRef<ESM::Miscellaneous> itemRef(ref, world.getStore().get<ESM::Miscellaneous>().find(item.mId));

            const MWWorld::Ptr srcPtr(&srcRef);
            const MWWorld::Ptr dstPtr(&dstRef);
            model.registerPtr(srcPtr);
            model.registerPtr(dstPtr);

            auto& srcStore = srcPtr.getClass().getContainerStore(srcPtr);
            const MWWorld::Ptr movedItem = *srcStore.add(MWWorld::Ptr(&itemRef), 2, false);
            model.registerPtr(movedItem);

            auto move = prepareMoveInto(GObject(movedItem), GObject(dstPtr));
            // Simulate dst:teleport(...) queued after item:moveInto(dst) in the same frame.
            dstPtr.getCellRef().setCount(0);
            move();
            dstPtr.getCellRef().setCount(1);

            EXPECT_EQ(srcStore.count(item.mId), 0);
            EXPECT_EQ(dstPtr.getClass().getContainerStore(dstPtr).count(item.mId), 2);
        }

        TEST(MWLuaMagicBindingsTest, activeSpellsAndEffectsPairsSurviveCoroutineCollection)
        {
            MWBase::Environment environment;
            const auto vfs = TestingOpenMW::createTestVFS({});
            Resource::ResourceSystem resourceSystem(vfs.get(), 1.0, nullptr);
            MWWorld::World world{ nullptr, -1, {}, {} };
            MWWorld::ESMStore& store = world.getStore();
            MWWorld::WorldModel& worldModel = world.getWorldModel();
            environment.setResourceSystem(resourceSystem);
            environment.setWorld(world);
            environment.setESMStore(store);
            environment.setWorldModel(worldModel);
            MWClass::Creature::registerSelf();

            ESM::MagicEffect effectRec;
            effectRec.blank();
            effectRec.mId = ESM::MagicEffect::WaterBreathing;
            effectRec.mName = "Water Breathing";
            effectRec.mData.mFlags = 0;
            store.insertStatic(effectRec);

            ESM::Creature creatureRec;
            creatureRec.blank();
            creatureRec.mId = ESM::RefId::stringRefId("pairs_test_creature");
            creatureRec.mData.mHealth = 50;
            store.insertStatic(creatureRec);
            store.setUp();

            ESM::CellRef cellRef;
            cellRef.blank();
            cellRef.mRefID = creatureRec.mId;
            MWWorld::LiveCellRef<ESM::Creature> liveRef(cellRef, store.get<ESM::Creature>().find(creatureRec.mId));
            const MWWorld::Ptr ptr(&liveRef);
            worldModel.registerPtr(ptr);

            auto& stats = ptr.getClass().getCreatureStats(ptr);
            ESM::ActiveSpells activeSpellsState;
            ESM::ActiveSpells::ActiveSpellParams spellParams{};
            spellParams.mActiveSpellId = ESM::RefId::stringRefId("pairs_active_1");
            spellParams.mSourceSpellId = ESM::RefId::stringRefId("pairs_source_spell");
            spellParams.mDisplayName = "Pairs Test Spell";
            spellParams.mFlags = ESM::ActiveSpells::Flag_Temporary;
            activeSpellsState.mSpells.push_back(spellParams);
            stats.getActiveSpells().readState(activeSpellsState);
            stats.getMagicEffects().modifyBase(MWMechanics::EffectKey(ESM::MagicEffect::WaterBreathing), 5);

            LuaUtil::LuaState luaState{ nullptr, nullptr };
            Context context;
            context.mType = Context::Global;
            context.mLua = &luaState;
            sol::state_view lua = luaState.unsafeState();
            lua["magic"] = initCoreMagicBindings(context);
            sol::table actorApi(lua, sol::create);
            addActorMagicBindings(actorApi, context);
            lua["actorApi"] = actorApi;
            lua["target"] = GObject(ptr);

            const sol::protected_function_result result = lua.safe_script(R"lua(
                local spellsIter, spellsState, spellsInit
                local effectsIter, effectsState, effectsInit
                do
                    local co = coroutine.create(function()
                        spellsIter, spellsState, spellsInit = pairs(actorApi.activeSpells(target))
                        effectsIter, effectsState, effectsInit = pairs(actorApi.activeEffects(target))
                    end)
                    assert(coroutine.resume(co))
                end
                collectgarbage('collect')
                collectgarbage('collect')

                local spellCount, spellId, spellName = 0, nil, nil
                for id, params in spellsIter, spellsState, spellsInit do
                    spellCount = spellCount + 1
                    spellId = id
                    spellName = params.name
                end

                local effectCount, effectKey, effectMag = 0, nil, nil
                for key, effect in effectsIter, effectsState, effectsInit do
                    effectCount = effectCount + 1
                    effectKey = key
                    effectMag = effect.magnitude
                end

                return spellCount, spellId, spellName, effectCount, effectKey, effectMag
            )lua");
            ASSERT_TRUE(result.valid());
            const auto [spellCount, spellId, spellName, effectCount, effectKey, effectMag]
                = result.get<std::tuple<int, std::string, std::string, int, std::string, float>>();
            EXPECT_EQ(spellCount, 1);
            EXPECT_EQ(spellId, "pairs_source_spell");
            EXPECT_EQ(spellName, "Pairs Test Spell");
            EXPECT_EQ(effectCount, 1);
            EXPECT_EQ(effectKey, "Water Breathing");
            EXPECT_FLOAT_EQ(effectMag, 5.f);
        }
    }
}
