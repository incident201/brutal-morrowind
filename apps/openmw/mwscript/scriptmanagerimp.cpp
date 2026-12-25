#include "scriptmanagerimp.hpp"

#include <algorithm>
#include <cassert>
#include <exception>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

#include <components/debug/debuglog.hpp>

#include <components/esm/refid.hpp>
#include <components/esm3/loadscpt.hpp>

#include <components/misc/strings/lower.hpp>

#include <components/compiler/context.hpp>
#include <components/compiler/exception.hpp>
#include <components/compiler/generator.hpp>
#include <components/compiler/opcodes.hpp>
#include <components/compiler/quickfileparser.hpp>
#include <components/compiler/scanner.hpp>

#include "../mwworld/esmstore.hpp"

#include "extensions.hpp"
#include "interpretercontext.hpp"

namespace MWScript
{
    namespace
    {
        constexpr Interpreter::Type_Code kOpIntToFloat = 0xc8000000u | 3u;
        constexpr Interpreter::Type_Code kOpFetchIntLiteral = 0xc8000000u | 4u;
        constexpr Interpreter::Type_Code kOpFetchFloatLiteral = 0xc8000000u | 5u;
        constexpr Interpreter::Type_Code kOpNegateInt = 0xc8000000u | 7u;
        constexpr Interpreter::Type_Code kOpNegateFloat = 0xc8000000u | 8u;
        constexpr Interpreter::Type_Code kOpIntToFloat1 = 0xc8000000u | 17u;
        constexpr Interpreter::Type_Code kOpCompareFloatFirst = 0xc8000000u | 32u;
        constexpr Interpreter::Type_Code kOpCompareFloatLast = 0xc8000000u | 37u;

        bool isPushRawInt(Interpreter::Type_Code code, std::size_t& outArg)
        {
            if ((code & 0xff000000u) != 0)
                return false;
            outArg = static_cast<std::size_t>(code & 0x00ffffffu);
            return true;
        }

        bool isFloatCompare(Interpreter::Type_Code code)
        {
            return code >= kOpCompareFloatFirst && code <= kOpCompareFloatLast;
        }

        bool readNumericLiteralForward(
            const Interpreter::Program& program, std::size_t pos, float& outValue, std::size_t& outAfterPos)
        {
            const auto& code = program.mInstructions;
            const std::size_t n = code.size();
            std::size_t idx = 0;
            if (pos + 1 >= n || !isPushRawInt(code[pos], idx))
                return false;

            std::size_t cur = pos + 2;
            if (code[pos + 1] == kOpFetchIntLiteral)
            {
                if (idx >= program.mIntegers.size())
                    return false;
                float value = static_cast<float>(program.mIntegers[idx]);
                if (cur < n && code[cur] == kOpNegateInt)
                {
                    value = -value;
                    ++cur;
                }
                if (cur < n && code[cur] == kOpIntToFloat)
                    ++cur;
                if (cur < n && code[cur] == kOpNegateFloat)
                {
                    value = -value;
                    ++cur;
                }
                outValue = value;
                outAfterPos = cur;
                return true;
            }
            if (code[pos + 1] == kOpFetchFloatLiteral)
            {
                if (idx >= program.mFloats.size())
                    return false;
                float value = program.mFloats[idx];
                if (cur < n && code[cur] == kOpNegateFloat)
                {
                    value = -value;
                    ++cur;
                }
                outValue = value;
                outAfterPos = cur;
                return true;
            }
            return false;
        }

        bool readNumericLiteralBackward(
            const Interpreter::Program& program, std::size_t endPos, float& outValue, std::size_t& outStartPos)
        {
            const auto& code = program.mInstructions;
            std::size_t cur = endPos;
            bool negate = false;
            if (cur > 0 && code[cur - 1] == kOpNegateFloat)
            {
                negate = !negate;
                --cur;
            }
            if (cur > 0 && code[cur - 1] == kOpIntToFloat)
                --cur;
            if (cur > 0 && code[cur - 1] == kOpNegateInt)
            {
                negate = !negate;
                --cur;
            }
            std::size_t idx = 0;
            if (cur < 2 || !isPushRawInt(code[cur - 2], idx))
                return false;
            if (code[cur - 1] == kOpFetchIntLiteral)
            {
                if (idx >= program.mIntegers.size())
                    return false;
                float value = static_cast<float>(program.mIntegers[idx]);
                outValue = negate ? -value : value;
                outStartPos = cur - 2;
                return true;
            }
            if (code[cur - 1] == kOpFetchFloatLiteral)
            {
                if (idx >= program.mFloats.size())
                    return false;
                float value = program.mFloats[idx];
                outValue = negate ? -value : value;
                outStartPos = cur - 2;
                return true;
            }
            return false;
        }

        bool readExplicitTargetBackward(
            const Interpreter::Program& program, std::size_t opIndex, ESM::RefId& outTarget, std::size_t& outBeforePos)
        {
            const auto& code = program.mInstructions;
            std::size_t intIdx = 0;
            if (opIndex < 2 || code[opIndex - 1] != kOpFetchIntLiteral || !isPushRawInt(code[opIndex - 2], intIdx)
                || intIdx >= program.mIntegers.size())
                return false;
            const Interpreter::Type_Integer strIdx = program.mIntegers[intIdx];
            if (strIdx < 0 || static_cast<std::size_t>(strIdx) >= program.mStrings.size())
                return false;
            outTarget = ESM::RefId::stringRefId(program.mStrings[static_cast<std::size_t>(strIdx)]);
            outBeforePos = opIndex - 2;
            return true;
        }

        bool isTrivialHealthBoundaryCompare(
            const Interpreter::Program& program, std::size_t opIndex, std::size_t beforePos, float maxTrivialThreshold)
        {
            const auto& code = program.mInstructions;
            const std::size_t n = code.size();

            float lit = 0.f;
            std::size_t afterLit = 0;
            if (readNumericLiteralForward(program, opIndex + 1, lit, afterLit) && afterLit < n
                && isFloatCompare(code[afterLit]) && lit <= maxTrivialThreshold)
                return true;

            std::size_t cmpPos = opIndex + 1;
            if (cmpPos < n && code[cmpPos] == kOpIntToFloat1)
                ++cmpPos;
            std::size_t startLit = 0;
            if (cmpPos < n && isFloatCompare(code[cmpPos])
                && readNumericLiteralBackward(program, beforePos, lit, startLit) && lit <= maxTrivialThreshold)
                return true;

            return false;
        }

        std::unordered_map<const ScriptManager*, std::unordered_set<ESM::RefId>>& failedHealthAnalysisCache()
        {
            static std::unordered_map<const ScriptManager*, std::unordered_set<ESM::RefId>> cache;
            return cache;
        }
    }

    HealthThresholdAnalysis analyzeHealthThresholdProtection(const Interpreter::Program& program)
    {
        HealthThresholdAnalysis result;
        const auto& code = program.mInstructions;
        if (code.empty())
            return result;

        using Compiler::Generator::segment5;
        const Interpreter::Type_Code kGetHealth = segment5(Compiler::Stats::opcodeGetDynamic + 0);
        const Interpreter::Type_Code kGetHealthExplicit = segment5(Compiler::Stats::opcodeGetDynamicExplicit + 0);
        const Interpreter::Type_Code kGetHealthRatio = segment5(Compiler::Stats::opcodeGetDynamicGetRatio + 0);
        const Interpreter::Type_Code kGetHealthRatioExplicit
            = segment5(Compiler::Stats::opcodeGetDynamicGetRatioExplicit + 0);
        const Interpreter::Type_Code kSetHealth = segment5(Compiler::Stats::opcodeSetDynamic + 0);
        const Interpreter::Type_Code kSetHealthExplicit = segment5(Compiler::Stats::opcodeSetDynamicExplicit + 0);
        const Interpreter::Type_Code kModHealth = segment5(Compiler::Stats::opcodeModDynamic + 0);
        const Interpreter::Type_Code kModHealthExplicit = segment5(Compiler::Stats::opcodeModDynamicExplicit + 0);
        const Interpreter::Type_Code kModCurrentHealth = segment5(Compiler::Stats::opcodeModCurrentDynamic + 0);
        const Interpreter::Type_Code kModCurrentHealthExplicit
            = segment5(Compiler::Stats::opcodeModCurrentDynamicExplicit + 0);
        const Interpreter::Type_Code kResurrect = segment5(Compiler::Stats::opcodeResurrect);
        const Interpreter::Type_Code kResurrectExplicit = segment5(Compiler::Stats::opcodeResurrectExplicit);

        static const ESM::RefId sPlayerId = ESM::RefId::stringRefId("player");

        auto markTarget = [&](bool isExplicit, const ESM::RefId& targetId) {
            if (!isExplicit)
            {
                result.mProtectsSelf = true;
                return;
            }
            if (targetId.empty() || targetId == sPlayerId)
                return;
            if (std::find(result.mExplicitTargets.begin(), result.mExplicitTargets.end(), targetId)
                == result.mExplicitTargets.end())
                result.mExplicitTargets.push_back(targetId);
        };

        for (std::size_t i = 0; i < code.size(); ++i)
        {
            const Interpreter::Type_Code op = code[i];
            const bool isGet = (op == kGetHealth || op == kGetHealthExplicit);
            const bool isRatio = (op == kGetHealthRatio || op == kGetHealthRatioExplicit);
            const bool isWrite = (op == kSetHealth || op == kSetHealthExplicit || op == kModHealth
                || op == kModHealthExplicit || op == kModCurrentHealth || op == kModCurrentHealthExplicit);
            const bool isResurrect = (op == kResurrect || op == kResurrectExplicit);
            if (!isGet && !isRatio && !isWrite && !isResurrect)
                continue;

            const bool isExplicit = (op == kGetHealthExplicit || op == kGetHealthRatioExplicit
                || op == kSetHealthExplicit || op == kModHealthExplicit || op == kModCurrentHealthExplicit
                || op == kResurrectExplicit);

            ESM::RefId explicitTarget;
            std::size_t beforePos = i;
            if (isExplicit)
            {
                if (!readExplicitTargetBackward(program, i, explicitTarget, beforePos))
                {
                    result.mProtectsSelf = true;
                    continue;
                }
                if (explicitTarget == sPlayerId)
                    continue;
            }

            if (isResurrect)
            {
                markTarget(isExplicit, explicitTarget);
                continue;
            }

            if (isGet)
            {
                // OpenMW kills actors as soon as current health drops below 1.0, so literal
                // comparisons against <= 1.0 are dead/alive checks rather than surrender thresholds.
                if (!isTrivialHealthBoundaryCompare(program, i, beforePos, 1.0f))
                    markTarget(isExplicit, explicitTarget);
                continue;
            }

            if (isRatio)
            {
                if (!isTrivialHealthBoundaryCompare(program, i, beforePos, 0.0f))
                    markTarget(isExplicit, explicitTarget);
                continue;
            }

            if (isWrite)
            {
                float lit = 0.f;
                std::size_t litStart = 0;
                if (readNumericLiteralBackward(program, beforePos, lit, litStart) && lit <= 0.f)
                    continue;
                markTarget(isExplicit, explicitTarget);
            }
        }

        return result;
    }

    ScriptManager::ScriptManager(const MWWorld::ESMStore& store, Compiler::Context& compilerContext, int warningsMode)
        : mErrorHandler()
        , mStore(store)
        , mCompilerContext(compilerContext)
        , mParser(mErrorHandler, mCompilerContext)
        , mGlobalScripts(store)
    {
        installOpcodes(mInterpreter);

        mErrorHandler.setWarningsMode(warningsMode);
        failedHealthAnalysisCache().erase(this);
    }

    bool ScriptManager::compile(const ESM::RefId& name)
    {
        mParser.reset();
        mErrorHandler.reset();

        if (const ESM::Script* script = mStore.get<ESM::Script>().find(name))
        {
            mErrorHandler.setContext(script->mId.getRefIdString());

            bool success = true;
            try
            {
                std::istringstream input(script->mScriptText);

                Compiler::Scanner scanner(mErrorHandler, input, mCompilerContext.getExtensions());

                scanner.scan(mParser);

                if (!mErrorHandler.isGood())
                    success = false;
            }
            catch (const Compiler::SourceException&)
            {
                // error has already been reported via error handler
                success = false;
            }
            catch (const std::exception& error)
            {
                Log(Debug::Error) << "Error: An exception has been thrown: " << error.what();
                success = false;
            }

            if (!success)
            {
                Log(Debug::Error) << "Error: script compiling failed: " << name;
            }

            if (success)
            {
                if (auto it = failedHealthAnalysisCache().find(this); it != failedHealthAnalysisCache().end())
                    it->second.erase(name);
                mScripts.emplace(name, CompiledScript(mParser.getProgram(), mParser.getLocals()));

                return true;
            }
        }

        return false;
    }

    bool ScriptManager::run(const ESM::RefId& name, Interpreter::Context& interpreterContext)
    {
        // compile script
        auto iter = mScripts.find(name);

        if (iter == mScripts.end())
        {
            if (!compile(name))
            {
                // failed -> ignore script from now on.
                mScripts.emplace(name, CompiledScript({}, Compiler::Locals()));
                return false;
            }

            iter = mScripts.find(name);
            assert(iter != mScripts.end());
        }

        // execute script
        const auto& target = interpreterContext.getTarget();
        if (!iter->second.mProgram.mInstructions.empty()
            && iter->second.mInactive.find(target) == iter->second.mInactive.end())
        {
            try
            {
                mInterpreter.run(iter->second.mProgram, interpreterContext);
                return true;
            }
            catch (const MissingImplicitRefError& e)
            {
                Log(Debug::Error) << "Execution of script " << name << " failed: " << e.what();
            }
            catch (const std::exception& e)
            {
                Log(Debug::Error) << "Execution of script " << name << " failed: " << e.what();

                iter->second.mInactive.insert(target); // don't execute again.
            }
        }
        return false;
    }

    void ScriptManager::clear()
    {
        for (auto& script : mScripts)
        {
            script.second.mInactive.clear();
        }

        failedHealthAnalysisCache().erase(this);
        mGlobalScripts.clear();
    }

    std::pair<int, int> ScriptManager::compileAll()
    {
        int count = 0;
        int success = 0;

        for (auto& script : mStore.get<ESM::Script>())
        {
            ++count;

            if (compile(script.mId))
                ++success;
        }

        return std::make_pair(count, success);
    }

    const Compiler::Locals& ScriptManager::getLocals(const ESM::RefId& name)
    {
        {
            auto iter = mScripts.find(name);

            if (iter != mScripts.end())
                return iter->second.mLocals;
        }

        {
            auto iter = mOtherLocals.find(name);

            if (iter != mOtherLocals.end())
                return iter->second;
        }

        if (const ESM::Script* script = mStore.get<ESM::Script>().search(name))
        {
            Compiler::Locals locals;

            const Compiler::ContextOverride override(mErrorHandler, name.getRefIdString() + "[local variables]");

            std::istringstream stream(script->mScriptText);
            Compiler::QuickFileParser parser(mErrorHandler, mCompilerContext, locals);
            Compiler::Scanner scanner(mErrorHandler, stream, mCompilerContext.getExtensions());
            try
            {
                scanner.scan(parser);
            }
            catch (const Compiler::SourceException&)
            {
                // error has already been reported via error handler
                locals.clear();
            }
            catch (const std::exception& error)
            {
                Log(Debug::Error) << "Error: An exception has been thrown: " << error.what();
                locals.clear();
            }

            auto iter = mOtherLocals.emplace(name, locals).first;

            return iter->second;
        }

        throw std::logic_error("script " + name.toDebugString() + " does not exist");
    }

    bool ScriptManager::protectsHealthThresholds(const ESM::RefId& name, const ESM::RefId& target)
    {
        if (name.empty())
            return false;

        auto iter = mScripts.find(name);
        if (iter == mScripts.end())
        {
            auto& failed = failedHealthAnalysisCache()[this];
            if (failed.contains(name))
                return false;
            if (!compile(name))
            {
                failed.insert(name);
                return false;
            }
            iter = mScripts.find(name);
            assert(iter != mScripts.end());
        }

        const auto& analysis = iter->second.mHealthAnalysis;
        if (analysis.mProtectsSelf)
            return true;
        return !target.empty()
            && std::find(analysis.mExplicitTargets.begin(), analysis.mExplicitTargets.end(), target)
                != analysis.mExplicitTargets.end();
    }

    GlobalScripts& ScriptManager::getGlobalScripts()
    {
        return mGlobalScripts;
    }

    const Compiler::Extensions& ScriptManager::getExtensions() const
    {
        return *mCompilerContext.getExtensions();
    }
}
