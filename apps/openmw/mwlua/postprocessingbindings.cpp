#include "postprocessingbindings.hpp"

#include "MyGUI_LanguageManager.h"

#include <components/lua/util.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/world.hpp"
#include "../mwrender/postprocessor.hpp"

#include "context.hpp"
#include "luamanagerimp.hpp"

#include <atomic>
#include <cstdint>
#include <format>
#include <optional>

namespace
{
    std::string getLocalizedMyGUIString(std::string_view unlocalized)
    {
        return MyGUI::LanguageManager::getInstance().replaceTags(MyGUI::UString(unlocalized)).asUTF8();
    }
}

namespace MWLua
{
    struct Shader;
}

namespace sol
{
    template <>
    struct is_automagical<MWLua::Shader> : std::false_type
    {
    };
}

namespace MWLua
{
    struct Shader
    {
        std::shared_ptr<Fx::Technique> mShader;

        Shader(std::shared_ptr<Fx::Technique> shader)
            : mShader(std::move(shader))
        {
        }

        std::string toString() const
        {
            if (!mShader)
                return "Shader(nil)";

            return std::format("Shader({}, {})", mShader->getName(), mShader->getFileName().value());
        }

        enum QueuedAction : std::uint64_t
        {
            Action_None = 0,
            Action_Enable = 1,
            Action_Disable = 2
        };
        struct QueuedState
        {
            static constexpr std::uint64_t sActionMask = 0x3u;
            static constexpr std::uint64_t sGenStep = 0x4u;
            std::atomic<std::uint64_t> mPacked{ Action_None };

            std::uint64_t queue(QueuedAction action)
            {
                std::uint64_t cur = mPacked.load(std::memory_order_relaxed);
                while (true)
                {
                    const std::uint64_t nextGen = (cur & ~sActionMask) + sGenStep;
                    const std::uint64_t next = nextGen | static_cast<std::uint64_t>(action);
                    if (mPacked.compare_exchange_weak(cur, next, std::memory_order_acq_rel, std::memory_order_relaxed))
                        return next;
                }
            }

            void clearIfMatches(std::uint64_t expected)
            {
                const std::uint64_t cleared = (expected & ~sActionMask) | Action_None;
                mPacked.compare_exchange_strong(
                    expected, cleared, std::memory_order_acq_rel, std::memory_order_relaxed);
            }

            QueuedAction action() const
            {
                return static_cast<QueuedAction>(mPacked.load(std::memory_order_acquire) & sActionMask);
            }
        };
        std::shared_ptr<QueuedState> mQueuedState = std::make_shared<QueuedState>();
    };

    template <class T>
    auto getSetter(const Context& context)
    {
        return [context](const Shader& shader, const std::string& name, const T& value) {
            context.mLuaManager->addAction(
                [=] {
                    MWBase::Environment::get().getWorld()->getPostProcessor()->setUniform(shader.mShader, name, value);
                },
                "SetUniformShaderAction");
        };
    }

    template <class T>
    auto getArraySetter(const Context& context)
    {
        return [context](const Shader& shader, const std::string& name, const sol::table& table) {
            auto targetSize
                = MWBase::Environment::get().getWorld()->getPostProcessor()->getUniformSize(shader.mShader, name);

            if (!targetSize.has_value())
                throw std::runtime_error(std::format("Failed setting uniform array '{}'", name));

            if (*targetSize != table.size())
                throw std::runtime_error(
                    std::format("Mismatching uniform array size, got {} expected {}", table.size(), *targetSize));

            std::vector<T> values;
            values.reserve(*targetSize);

            for (size_t i = 0; i < *targetSize; ++i)
            {
                sol::object obj = table[LuaUtil::toLuaIndex(i)];
                if (!obj.is<T>())
                    throw std::runtime_error("Invalid type for uniform array");
                values.push_back(obj.as<T>());
            }

            context.mLuaManager->addAction(
                [shader, name, values = std::move(values)] {
                    MWBase::Environment::get().getWorld()->getPostProcessor()->setUniform(shader.mShader, name, values);
                },
                "SetUniformShaderAction");
        };
    }

    sol::table initPostprocessingPackage(const Context& context)
    {
        sol::state_view lua = context.sol();
        sol::table api(lua, sol::create);

        {
            sol::usertype<Shader> shader = lua.new_usertype<Shader>("Shader");
            shader[sol::meta_function::to_string] = [](const Shader& self) { return self.toString(); };

            shader["enable"] = [context](Shader& self, sol::optional<int> optPos) {
                std::optional<int> pos = std::nullopt;
                if (optPos)
                    pos = optPos.value();

                std::optional<std::uint64_t> token;
                if (self.mShader && self.mShader->isValid())
                    token = self.mQueuedState->queue(Shader::Action_Enable);

                context.mLuaManager->addAction(
                    [technique = self.mShader, queuedState = self.mQueuedState, token, pos] {
                        if (token)
                            queuedState->clearIfMatches(*token);
                        if (!technique)
                            return;

                        if (MWBase::Environment::get().getWorld()->getPostProcessor()->enableTechnique(technique, pos)
                            == MWRender::PostProcessor::Status_Error)
                            throw std::runtime_error(std::format("Failed enabling shader '{}'", technique->getName()));
                    });
            };

            shader["disable"] = [context](Shader& self) {
                std::optional<std::uint64_t> token;
                if (self.mShader && self.mShader->isValid())
                    token = self.mQueuedState->queue(Shader::Action_Disable);

                context.mLuaManager->addAction([technique = self.mShader, queuedState = self.mQueuedState, token] {
                    if (token)
                        queuedState->clearIfMatches(*token);
                    if (!technique)
                        return;

                    if (MWBase::Environment::get().getWorld()->getPostProcessor()->disableTechnique(technique)
                        == MWRender::PostProcessor::Status_Error)
                        throw std::runtime_error(std::format("Failed disabling shader '{}'", technique->getName()));
                });
            };

            shader["isEnabled"] = [](const Shader& self) {
                const Shader::QueuedAction queued = self.mQueuedState->action();
                if (queued == Shader::Action_Enable)
                    return true;
                else if (queued == Shader::Action_Disable)
                    return false;
                return MWBase::Environment::get().getWorld()->getPostProcessor()->isTechniqueEnabled(self.mShader);
            };

            shader["setActive"] = [context](const Shader& self, bool active) {
                context.mLuaManager->addAction([technique = self.mShader, active] {
                    if (technique)
                        technique->setActive(active);
                }, "SetShaderActive");
            };

            shader["name"] = sol::readonly_property(
                [](const Shader& self) { return getLocalizedMyGUIString(self.mShader->getName()); });
            shader["author"] = sol::readonly_property(
                [](const Shader& self) { return getLocalizedMyGUIString(self.mShader->getAuthor()); });
            shader["description"] = sol::readonly_property(
                [](const Shader& self) { return getLocalizedMyGUIString(self.mShader->getDescription()); });
            shader["version"] = sol::readonly_property(
                [](const Shader& self) { return getLocalizedMyGUIString(self.mShader->getVersion()); });

            shader["setBool"] = getSetter<bool>(context);
            shader["setFloat"] = getSetter<float>(context);
            shader["setInt"] = getSetter<int>(context);
            shader["setVector2"] = getSetter<osg::Vec2f>(context);
            shader["setVector3"] = getSetter<osg::Vec3f>(context);
            shader["setVector4"] = getSetter<osg::Vec4f>(context);

            shader["setFloatArray"] = getArraySetter<float>(context);
            shader["setIntArray"] = getArraySetter<int>(context);
            shader["setVector2Array"] = getArraySetter<osg::Vec2f>(context);
            shader["setVector3Array"] = getArraySetter<osg::Vec3f>(context);
            shader["setVector4Array"] = getArraySetter<osg::Vec4f>(context);
        }

        api["load"] = [](const std::string& name) {
            Shader shader{ MWBase::Environment::get().getWorld()->getPostProcessor()->loadTechnique(name, false) };

            if (!shader.mShader || !shader.mShader->isValid())
                throw std::runtime_error(std::format("Failed loading shader '{}'", name));

            return shader;
        };

        api["getChain"] = [context]() {
            sol::table chain(context.sol(), sol::create);

            for (const auto& shader : MWBase::Environment::get().getWorld()->getPostProcessor()->getChain())
            {
                // Don't expose internal shaders to the API, they should be invisible to the user
                if (shader->getInternal())
                    continue;
                chain.add(Shader(shader));
            }

            return chain;
        };

        return LuaUtil::makeReadOnly(api);
    }

}
