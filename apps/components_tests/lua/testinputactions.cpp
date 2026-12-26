#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <components/lua/inputactions.hpp>
#include <components/lua/scriptscontainer.hpp>
#include <components/testing/util.hpp>

namespace
{
    using namespace testing;
    using namespace TestingOpenMW;

    TEST(LuaInputActionsTest, BranchesAndSharedDependenciesRunOnce)
    {
        LuaUtil::LuaState state{ nullptr, nullptr };
        state.protectedCall([](LuaUtil::LuaView& view) {
            auto& lua = view.sol();
            LuaUtil::InputAction::Registry registry;
            sol::table hidden(lua, sol::create);
            hidden[LuaUtil::ScriptsContainer::sScriptIdKey] = LuaUtil::ScriptId{};
            for (const char* name : { "a", "b", "end", "root" })
                registry.insert({ name, LuaUtil::InputAction::Type::Number, "test", "", "", sol::make_object(lua, 0), false });
            LuaUtil::Callback increment{ lua.load("return function(dt, prev) return prev + dt end")(), hidden };
            LuaUtil::Callback sum{ lua.load("return function(dt, prev, a, b) return prev + a + b end")(), hidden };
            ASSERT_TRUE(registry.bind("root", increment, {}));
            ASSERT_TRUE(registry.bind("a", increment, { "root" }));
            ASSERT_TRUE(registry.bind("b", increment, { "root" }));
            ASSERT_TRUE(registry.bind("end", sum, { "a", "b" }));
            EXPECT_FALSE(registry.bind("root", increment, { "end" }));
            registry.update(1.0);
            for (const char* name : { "root", "a", "b" })
                EXPECT_EQ(registry.valueOfType(name, LuaUtil::InputAction::Type::Number).as<int>(), 1) << name;
            EXPECT_EQ(registry.valueOfType("end", LuaUtil::InputAction::Type::Number).as<int>(), 2);
        });
    }

    TEST(LuaInputActionsTest, RegisterWhileDispatching)
    {
        LuaUtil::LuaState state{ nullptr, nullptr };
        state.protectedCall([](LuaUtil::LuaView& view) {
            auto& lua = view.sol();
            LuaUtil::InputAction::Registry actions;
            LuaUtil::InputTrigger::Registry triggers;
            sol::table hidden(lua, sol::create);
            hidden[LuaUtil::ScriptsContainer::sScriptIdKey] = LuaUtil::ScriptId{};
            actions.insert({ "a", LuaUtil::InputAction::Type::Number, "test", "", "", sol::make_object(lua, 0), false });
            triggers.insert({ "t", "test", "", "", false });
            lua["calls"] = 0;
            LuaUtil::Callback extra{ lua.load("return function() calls = calls + 1 end")(), hidden };
            LuaUtil::Callback extraBinding{ lua.load("return function(_, prev) return prev + 10 end")(), hidden };
            lua["extend"] = [&] {
                for (int i = 0; i < 8; ++i)
                {
                    actions.registerHandler("a", extra);
                    triggers.registerHandler("t", extra);
                    EXPECT_TRUE(actions.bind("a", extraBinding, {}));
                }
            };
            LuaUtil::Callback handler{ lua.load("return function() extend() end")(), hidden };
            LuaUtil::Callback binding{ lua.load("return function(_, prev) extend() return prev + 1 end")(), hidden };
            actions.registerHandler("a", handler);
            actions.registerHandler("a", extra);
            triggers.registerHandler("t", handler);
            triggers.registerHandler("t", extra);
            ASSERT_TRUE(actions.bind("a", binding, {}));
            ASSERT_TRUE(actions.bind("a", extraBinding, {}));
            triggers.activate("t");
            EXPECT_EQ(lua["calls"].get<int>(), 1);
            actions.update(1);
            EXPECT_EQ(actions.valueOfType("a", LuaUtil::InputAction::Type::Number).as<int>(), 91);
            EXPECT_EQ(lua["calls"].get<int>(), 18);
            triggers.activate("t");
            EXPECT_EQ(lua["calls"].get<int>(), 43);
        });
    }

    TEST(LuaInputActionsTest, MultiTree)
    {
        {
            LuaUtil::InputAction::MultiTree tree;
            auto a = tree.insert();
            auto b = tree.insert();
            auto c = tree.insert();
            auto d = tree.insert();
            EXPECT_TRUE(tree.multiEdge(c, { a, b }));
            EXPECT_TRUE(tree.multiEdge(a, { d }));
            EXPECT_FALSE(tree.multiEdge(d, { c }));
        }

        {
            LuaUtil::InputAction::MultiTree tree;
            auto a = tree.insert();
            auto b = tree.insert();
            auto c = tree.insert();
            EXPECT_TRUE(tree.multiEdge(b, { a }));
            EXPECT_TRUE(tree.multiEdge(c, { a, b }));
        }
    }

    TEST(LuaInputActionsTest, Registry)
    {
        sol::state lua;
        LuaUtil::InputAction::Registry registry;
        LuaUtil::InputAction::Info a({ "a", LuaUtil::InputAction::Type::Boolean, "test", "a_name", "a_description",
            sol::make_object(lua, false), false });
        registry.insert(a);
        LuaUtil::InputAction::Info b({ "b", LuaUtil::InputAction::Type::Boolean, "test", "b_name", "b_description",
            sol::make_object(lua, false), false });
        registry.insert(b);
        LuaUtil::Callback bindA({ lua.load("return function() return true end")(), sol::table(lua, sol::create) });
        LuaUtil::Callback bindBToA(
            { lua.load("return function(_, _, aValue) return aValue end")(), sol::table(lua, sol::create) });
        EXPECT_TRUE(registry.bind("a", bindA, {}));
        EXPECT_TRUE(registry.bind("b", bindBToA, { "a" }));
        registry.update(1.0);
        sol::object bValue = registry.valueOfType("b", LuaUtil::InputAction::Type::Boolean);
        EXPECT_TRUE(bValue.is<bool>());
        LuaUtil::Callback badA(
            { lua.load("return function() return 'not_a_bool' end")(), sol::table(lua, sol::create) });
        EXPECT_TRUE(registry.bind("a", badA, {}));
        registry.update(1.0);
        sol::object aValue = registry.valueOfType("a", LuaUtil::InputAction::Type::Boolean);
        EXPECT_TRUE(aValue.is<bool>());
        bValue = registry.valueOfType("b", LuaUtil::InputAction::Type::Boolean);
        EXPECT_TRUE(bValue.is<bool>() && bValue.as<bool>() == aValue.as<bool>());
    }
}
