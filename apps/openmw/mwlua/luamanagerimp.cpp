#include "luamanagerimp.hpp"
#include "waistcontact.hpp"
#include "limbcontact.hpp"

#include <cassert>
#include <chrono>
#include <filesystem>
#include <algorithm>
#include <cmath>
#include <optional>
#include <functional>

#include <MyGUI_InputManager.h>

#include <sol/object.hpp>
#include <sol/table.hpp>
#include <sol/types.hpp>

#include <components/debug/debuglog.hpp>

#include <components/esm/luascripts.hpp>
#include <components/esm3/effectlist.hpp>
#include <components/esm3/esmreader.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/esm3/saverecovery.hpp>
#include <components/esm3/loadskil.hpp>
#include <components/esm3/loadweap.hpp>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadcrea.hpp>

#include <components/misc/framestats.hpp>
#include <components/settings/values.hpp>

#include <components/l10n/manager.hpp>

#include <components/lua/util.hpp>
#include <components/lua_ui/registerscriptsettings.hpp>
#include <components/lua_ui/util.hpp>

#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"
#include "../mwstate/statemanagerimp.hpp"

#include "../mwrender/bonegroup.hpp"
#include "../mwrender/actoranimation.hpp"
#include "../mwrender/animation.hpp"
#include "../mwrender/npcanimation.hpp"
#include "../mwphysics/creaturerig.hpp"
#include "../mwrender/postprocessor.hpp"
#include "../mwmechanics/brutaloptions.hpp"
#include "../mwmechanics/weapontype.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwworld/class.hpp"
#include "../mwmechanics/creaturestats.hpp"

#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/player.hpp"
#include "../mwworld/ptr.hpp"
#include "../mwworld/scene.hpp"
#include "../mwworld/worldmodel.hpp"

#include "luabindings.hpp"
#include "playerscripts.hpp"
#include "types/types.hpp"
#include "userdataserializer.hpp"

namespace MWLua
{
    namespace
    {
        std::string_view rangedHitZone(int part)
        {
            switch (part)
            {
                case ESM::PRT_Head:
                case ESM::PRT_Neck:
                    return "head";
                case ESM::PRT_Skirt:
                case ESM::PRT_RHand:
                case ESM::PRT_LHand:
                case ESM::PRT_RWrist:
                case ESM::PRT_LWrist:
                case ESM::PRT_RForearm:
                case ESM::PRT_LForearm:
                case ESM::PRT_RUpperarm:
                case ESM::PRT_LUpperarm:
                case ESM::PRT_RFoot:
                case ESM::PRT_LFoot:
                case ESM::PRT_RAnkle:
                case ESM::PRT_LAnkle:
                case ESM::PRT_RKnee:
                case ESM::PRT_LKnee:
                case ESM::PRT_RLeg:
                case ESM::PRT_LLeg:
                case ESM::PRT_RPauldron:
                case ESM::PRT_LPauldron:
                case ESM::PRT_Tail:
                    return "limb";
                default:
                    return "body";
            }
        }

        struct BoolScopeGuard
        {
            bool& mValue;
            BoolScopeGuard(bool& value)
                : mValue(value)
            {
                mValue = true;
            }

            ~BoolScopeGuard() { mValue = false; }
        };

        LocalScripts* asLocal(const LuaUtil::ScriptsContainerWeakPtr& ptr)
        {
            auto scripts = static_cast<LocalScripts*>(*ptr);
            if (scripts == nullptr)
                Log(Debug::Warning) << "Found local Lua script that outlived its object";
            return scripts;
        }

        struct MeleeHeadContact
        {
            osg::Vec3f origin, direction, head, neck, boundary, axis;
            std::optional<osg::Vec3f> point;
            bool anatomical = false;
            bool direct = false;
        };

        struct MeleeWaistContact
        {
            osg::Vec3f center, axis;
            float halfWidth = 0.f, lower = 0.f, upper = 0.f, radius = 0.f;
            bool anatomical = false, hit = false, aimAssisted = false;
        };

        struct MeleeLimbContact
        {
            bool legHit = false, legsAllowed = false, armHit = false;
            unsigned closestArm = 0;
        };

        MeleeLimbContact classifyMeleeLimbContact(const MWWorld::Ptr& attacker, const MWRender::Animation& animation,
            const MWPhysics::DismemberCapabilities& caps, const osg::Vec3f& hitPosition, int contactPart,
            const MWMechanics::MeleeSweepHitInfo* sweepInfo)
        {
            MeleeLimbContact result;
            result.legsAllowed = caps.canSeverLegs;
            const auto bone = [&animation](const char* name) -> std::optional<osg::Vec3f> {
                const std::string resolved = MWPhysics::resolveHumanoidBoneName(animation, name);
                if (resolved.empty()) return {};
                if (const auto m = animation.getBoneWorldMatrix(resolved)) return osg::Vec3f(m->getTrans());
                return {};
            };
            const auto pelvis = bone("Bip01 Pelvis"), neck = bone("Bip01 Neck");
            const auto leftFoot = bone("Bip01 L Foot"), rightFoot = bone("Bip01 R Foot");
            // Coverage changes what may detach, not where the blow landed.
            // A slide into the hem must not turn into a waist finisher.
            if (pelvis && neck && leftFoot && rightFoot)
                if (const auto region = LimbContact::legs(*pelvis, *neck, *leftFoot, *rightFoot))
                    result.legHit = region->contains(hitPosition, contactPart);
            if (caps.canSeverArms)
            {
                const auto ls = bone("Bip01 L UpperArm"), le = bone("Bip01 L Forearm"), lh = bone("Bip01 L Hand");
                const auto rs = bone("Bip01 R UpperArm"), re = bone("Bip01 R Forearm"), rh = bone("Bip01 R Hand");
                if (ls && le && lh && rs && re && rh)
                {
                    result.closestArm = LimbContact::closestArm(hitPosition, *ls, *le, *lh, *rs, *re, *rh);
                    const bool explicitLeftArm = contactPart == ESM::PRT_LUpperarm || contactPart == ESM::PRT_LForearm
                        || contactPart == ESM::PRT_LWrist || contactPart == ESM::PRT_LHand;
                    const bool explicitRightArm = contactPart == ESM::PRT_RUpperarm || contactPart == ESM::PRT_RForearm
                        || contactPart == ESM::PRT_RWrist || contactPart == ESM::PRT_RHand;
                    const bool headOrNeck = contactPart == ESM::PRT_Head || contactPart == ESM::PRT_Hair
                        || contactPart == ESM::PRT_Neck;
                    if (!headOrNeck)
                    {
                        if (explicitLeftArm)
                        {
                            result.armHit = true;
                            result.closestArm = 4u;
                        }
                        else if (explicitRightArm)
                        {
                            result.armHit = true;
                            result.closestArm = 8u;
                        }
                        else if (!result.legHit && pelvis && neck && LimbContact::finite(hitPosition))
                        {
                            osg::Vec3f axis = *neck - *pelvis;
                            const float span = axis.normalize();
                            const bool belowNeck = std::isfinite(span) && span >= 1.f
                                && (hitPosition - *neck) * axis < -3.f * caps.torsoScale;
                            if (belowNeck)
                            {
                                if (contactPart == ESM::PRT_LPauldron)
                                {
                                    result.armHit = true;
                                    result.closestArm = 4u;
                                }
                                else if (contactPart == ESM::PRT_RPauldron)
                                {
                                    result.armHit = true;
                                    result.closestArm = 8u;
                                }
                                else
                                {
                                    const float leftDist2 = std::min(LimbContact::segmentDistance2(hitPosition, *ls, *le),
                                        LimbContact::segmentDistance2(hitPosition, *le, *lh));
                                    const float rightDist2 = std::min(LimbContact::segmentDistance2(hitPosition, *rs, *re),
                                        LimbContact::segmentDistance2(hitPosition, *re, *rh));
                                    const float armDist2 = std::min(leftDist2, rightDist2);
                                    const float torsoDist2 = LimbContact::segmentDistance2(hitPosition, *pelvis, *neck);
                                    const float armRadius = 14.f * caps.torsoScale;
                                    if (armDist2 < torsoDist2 && armDist2 <= armRadius * armRadius)
                                        result.armHit = true;
                                    else if (sweepInfo && sweepInfo->mFromWeaponSweep)
                                    {
                                        // If the player's aim ray or swept blade segment passes right across an arm
                                        // while grazing the outer chest/tunic edge, do not let the torso steal the arm cut!
                                        const auto [eye, aimDir] = MWMechanics::getMeleeAim(attacker);
                                        const float depth = std::max(0.f, (hitPosition - eye) * aimDir);
                                        const osg::Vec3f aimedPt = eye + aimDir * depth;
                                        const float aimLeft2 = std::min(LimbContact::segmentDistance2(aimedPt, *ls, *le),
                                            LimbContact::segmentDistance2(aimedPt, *le, *lh));
                                        const float aimRight2 = std::min(LimbContact::segmentDistance2(aimedPt, *rs, *re),
                                            LimbContact::segmentDistance2(aimedPt, *re, *rh));
                                        const float aimArm2 = std::min(aimLeft2, aimRight2);
                                        const float aimTorso2 = LimbContact::segmentDistance2(aimedPt, *pelvis, *neck);
                                        const float aimArmRad = 11.5f * caps.torsoScale;
                                        if (aimArm2 < aimTorso2 && aimArm2 <= aimArmRad * aimArmRad)
                                        {
                                            result.armHit = true;
                                            result.closestArm = aimLeft2 <= aimRight2 ? 4u : 8u;
                                        }
                                        else if (sweepInfo->mHasSweepSegment)
                                        {
                                            // Sample closest point along the actual swept segment near hitPosition
                                            // (avoids raw midpoint drift on long static edges!).
                                            const osg::Vec3f seg = sweepInfo->mSweepTo - sweepInfo->mSweepFrom;
                                            const float len2 = seg.length2();
                                            const float tHit = len2 > 1e-6f
                                                ? std::clamp(((hitPosition - sweepInfo->mSweepFrom) * seg) / len2, 0.f, 1.f)
                                                : 0.5f;
                                            const osg::Vec3f sampleA = sweepInfo->mSweepFrom + seg * std::max(0.f, tHit - 0.15f);
                                            const osg::Vec3f sampleB = sweepInfo->mSweepFrom + seg * std::min(1.f, tHit + 0.15f);
                                            const auto testPt = [&](const osg::Vec3f& pt) {
                                                const float swLeft2 = std::min(LimbContact::segmentDistance2(pt, *ls, *le),
                                                    LimbContact::segmentDistance2(pt, *le, *lh));
                                                const float swRight2 = std::min(LimbContact::segmentDistance2(pt, *rs, *re),
                                                    LimbContact::segmentDistance2(pt, *re, *rh));
                                                const float swArm2 = std::min(swLeft2, swRight2);
                                                const float swTorso2 = LimbContact::segmentDistance2(pt, *pelvis, *neck);
                                                if (swArm2 < swTorso2 && swArm2 <= aimArmRad * aimArmRad)
                                                {
                                                    result.armHit = true;
                                                    result.closestArm = swLeft2 <= swRight2 ? 4u : 8u;
                                                    return true;
                                                }
                                                return false;
                                            };
                                            if (!testPt(sampleA))
                                                testPt(sampleB);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            return result;
        }

        MeleeWaistContact classifyMeleeWaistContact(const MWWorld::Ptr& attacker,
            const MWRender::Animation& animation, const osg::Vec3f& hitPosition, int contactPart)
        {
            MeleeWaistContact result;
            const std::string pName = MWPhysics::resolveHumanoidBoneName(animation, "Bip01 Pelvis");
            const std::string wName = MWPhysics::resolveHumanoidBoneName(animation, "Bip01 Spine1");
            const std::string nName = MWPhysics::resolveHumanoidBoneName(animation, "Bip01 Neck");
            if (pName.empty() || wName.empty() || nName.empty()) return result;
            const auto pelvis = animation.getBoneWorldMatrix(pName);
            const auto waist = animation.getBoneWorldMatrix(wName);
            const auto neck = animation.getBoneWorldMatrix(nName);
            if (!pelvis || !waist || !neck) return result;
            const auto region = WaistContact::make(pelvis->getTrans(), waist->getTrans(), neck->getTrans());
            if (!region) return result;
            result.center = region->center;
            result.axis = region->axis;
            result.anatomical = true;
            result.halfWidth = region->halfWidth;
            result.lower = region->lower;
            result.upper = region->upper;
            result.radius = region->radius;
            result.hit = region->contains(hitPosition, contactPart);
            if (!result.hit)
            {
                const auto [origin, direction] = MWMechanics::getMeleeAim(attacker);
                result.hit = region->containsAimedContact(hitPosition, contactPart, origin, direction);
                result.aimAssisted = result.hit;
            }
            return result;
        }

        // Classify the same aimed contact that selected the melee victim as a neck/head blow.
        MeleeHeadContact classifyMeleeHeadContact(const MWWorld::Ptr& attacker,
            const MWRender::Animation& animation, float scale, const osg::Vec3f& hitPosition, int contactPart,
            const MWMechanics::MeleeSweepHitInfo* sweepInfo = nullptr)
        {
            MeleeHeadContact result;
            const auto [origin, direction] = MWMechanics::getMeleeAim(attacker);
            result.origin = origin;
            result.direction = direction;
            const std::string hName = MWPhysics::resolveHumanoidBoneName(animation, "Bip01 Head");
            const std::string nName = MWPhysics::resolveHumanoidBoneName(animation, "Bip01 Neck");
            if (hName.empty() || nName.empty()) return result;
            const auto head=animation.getBoneWorldMatrix(hName);
            const auto neck=animation.getBoneWorldMatrix(nName);
            if(!head || !neck)return result;
            result.head=head->getTrans();result.neck=neck->getTrans();
            result.axis=result.head-result.neck;
            const float length=result.axis.normalize();
            if(!(length>.01f) || !std::isfinite(length))return result;
            result.boundary=result.head-result.axis*(length*.25f);
            result.anatomical=true;
            // Any blow into the neck or head counts: a head, hair or neck mesh, a contact at or
            // above the base of the neck (collars and pauldrons), a swept blade arc passing across
            // the neck-to-skull segment, or an aim line passing close to the neck-to-skull segment.
            const float neckMargin = 5.5f * scale;
            const float aimTolerance = 14.f * scale;
            const float hitAlongNeck = (hitPosition - result.neck) * result.axis;
            if (contactPart == ESM::PRT_Head || contactPart == ESM::PRT_Hair || contactPart == ESM::PRT_Neck
                || hitAlongNeck >= -neckMargin)
            {
                result.point = hitPosition;
                result.direct = true;
                return result;
            }
            const osg::Vec3f top = result.head + result.axis * (length * .6f);
            const osg::Vec3f segment = top - result.neck;
            // Under swept weapon collision, a horizontal slash across the neck/head often touches
            // the protruding shoulder or collar slightly before the neck. If the swept blade segment
            // itself passed close to the neck/head while striking the upper body, treat it as direct.
            if (sweepInfo && sweepInfo->mHasSweepSegment && hitAlongNeck >= -18.f * scale)
            {
                const osg::Vec3f u = sweepInfo->mSweepTo - sweepInfo->mSweepFrom;
                const osg::Vec3f v = segment;
                const osg::Vec3f w0 = sweepInfo->mSweepFrom - result.neck;
                const float a = u * u, b = u * v, c = v * v, d = u * w0, e = v * w0;
                const float denom = a * c - b * b;
                float sc = 0.f, tc = 0.f;
                if (denom > 1e-5f)
                {
                    sc = std::clamp((b * e - c * d) / denom, 0.f, 1.f);
                    tc = std::clamp((a * e - b * d) / denom, 0.f, 1.f);
                }
                else if (c > 1e-5f)
                {
                    tc = std::clamp(e / c, 0.f, 1.f);
                }
                if (a > 1e-5f)
                    sc = std::clamp((b * tc - d) / a, 0.f, 1.f);
                if (c > 1e-5f)
                    tc = std::clamp((b * sc + e) / c, 0.f, 1.f);
                const osg::Vec3f onBlade = sweepInfo->mSweepFrom + u * sc;
                const osg::Vec3f onHead = result.neck + v * tc;
                if ((onBlade - onHead).length() <= 12.f * scale)
                {
                    result.point = onHead;
                    result.direct = true;
                    return result;
                }
            }
            const osg::Vec3f w=origin-result.neck;
            const float b=direction*segment, c=segment*segment, d=direction*w, e=segment*w;
            const float denominator=c-b*b; // direction is unit length
            float s=denominator>1e-4f ? std::clamp((e-b*d)/denominator,0.f,1.f) : 0.f;
            float along=std::max(0.f,b*s-d);
            s=std::clamp((along*b+e)/c,0.f,1.f); // re-project after clamping the ray parameter
            along=std::max(0.f,b*s-d);
            const osg::Vec3f onSegment=result.neck+segment*s;
            if((origin+direction*along-onSegment).length()<=aimTolerance)
                result.point=onSegment;
            return result;
        }


        // std::less rather than <: comparing pointers into unrelated objects with < is
        // unspecified, and lower_bound needs an order it can rely on.
        auto findActive(std::vector<LuaUtil::ScriptsContainerWeakPtr>& scripts, const LuaUtil::ScriptsContainer* target)
        {
            return std::lower_bound(scripts.begin(), scripts.end(), target,
                [](const LuaUtil::ScriptsContainerWeakPtr& e, const LuaUtil::ScriptsContainer* t) {
                    return std::less<const LuaUtil::ScriptsContainer*>{}(*e, t);
                });
        }

        void insertActive(std::vector<LuaUtil::ScriptsContainerWeakPtr>& scripts, LuaUtil::ScriptsContainerWeakPtr ptr)
        {
            const auto it = findActive(scripts, *ptr);
            if (it == scripts.end() || *(*it) != *ptr)
                scripts.insert(it, std::move(ptr));
        }

        // By index, not iterator: the bodies run script handlers, and a handler reaching
        // insertActive would reallocate underneath one.
        template <class F>
        void forEachActive(std::vector<LuaUtil::ScriptsContainerWeakPtr>& scripts, F&& f)
        {
            [[maybe_unused]] const std::size_t before = scripts.size();
            for (std::size_t i = 0; i < scripts.size(); ++i)
                f(asLocal(scripts[i]));
            assert(scripts.size() == before && "active local scripts changed while iterating");
        }
    }

    static LuaUtil::LuaStateSettings createLuaStateSettings()
    {
        if (!Settings::lua().mLuaProfiler)
            LuaUtil::LuaState::disableProfiler();
        return { .mInstructionLimit = Settings::lua().mInstructionLimitPerCall,
            .mMemoryLimit = Settings::lua().mMemoryLimit,
            .mSmallAllocMaxSize = Settings::lua().mSmallAllocMaxSize,
            .mLogMemoryUsage = Settings::lua().mLogMemoryUsage };
    }

    LuaManager::LuaManager(const VFS::Manager* vfs, const std::filesystem::path& libsDir)
        : mLua(vfs, &mConfiguration, createLuaStateSettings())
    {
        Log(Debug::Info) << "Lua version: " << LuaUtil::getLuaVersion();
        mLua.addInternalLibSearchPath(libsDir);

        mGlobalSerializer = createUserdataSerializer(false);
        mLocalSerializer = createUserdataSerializer(true);
        mGlobalLoader = createUserdataSerializer(false, &mContentFileMapping);
        mLocalLoader = createUserdataSerializer(true, &mContentFileMapping);

        mGlobalScripts.setSerializer(mGlobalSerializer.get());
    }

    LuaManager::~LuaManager()
    {
        LuaUi::clearSettings();
    }

    void LuaManager::initConfiguration(bool reload)
    {
        mConfiguration.init(MWBase::Environment::get().getESMStore()->getLuaScriptsCfg(), reload);
        Log(Debug::Verbose) << "Lua scripts configuration (" << mConfiguration.size() << " scripts):";
        for (size_t i = 0; i < mConfiguration.size(); ++i)
            Log(Debug::Verbose) << "#" << i << " " << LuaUtil::scriptCfgToString(mConfiguration[i]);
        mMenuScripts.setAutoStartConf(mConfiguration.getMenuConf());
        mGlobalScripts.setAutoStartConf(mConfiguration.getGlobalConf());
    }

    void LuaManager::initPreLoad()
    {
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            Context context;
            context.mType = Context::Load;
            context.mLuaManager = this;
            context.mLua = &mLua;

            for (const auto& [name, package] : initCommonPackages(context))
                mLua.addCommonPackage(name, package);

            for (const auto& [name, package] : initLoadPackages(context))
                mLoadScripts.addPackage(name, package);

            mLoadScripts.addPackage("openmw.storage", LuaUtil::LuaStorage::initLoadPackage(view, &mPlayerStorage));

            LuaUtil::LuaStorage::initLuaBindings(view);
        });
    }

    void LuaManager::contentFilesLoaded()
    {
        initConfiguration(false);
        mLoadScripts.setAutoStartConf(mConfiguration.getLoadConf());
        mLoadScripts.addAutoStartedScripts();
        mLoadScripts.contentFilesLoaded();
        mLoadScripts.removeAllScripts();
    }

    void LuaManager::initPostLoad()
    {
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            Context globalContext;
            globalContext.mType = Context::Global;
            globalContext.mLuaManager = this;
            globalContext.mLua = &mLua;
            globalContext.mObjectLists = &mObjectLists;
            globalContext.mLuaEvents = &mLuaEvents;
            globalContext.mSerializer = mGlobalSerializer.get();

            Context localContext = globalContext;
            localContext.mType = Context::Local;
            localContext.mSerializer = mLocalSerializer.get();

            Context menuContext = globalContext;
            menuContext.mType = Context::Menu;

            for (const auto& [name, package] : initGlobalPackages(globalContext))
                mGlobalScripts.addPackage(name, package);
            for (const auto& [name, package] : initMenuPackages(menuContext))
                mMenuScripts.addPackage(name, package);

            mLocalPackages = initLocalPackages(localContext);

            mPlayerPackages = initPlayerPackages(localContext);
            mPlayerPackages.insert(mLocalPackages.begin(), mLocalPackages.end());

            mGlobalScripts.addPackage("openmw.storage", LuaUtil::LuaStorage::initGlobalPackage(view, &mGlobalStorage));
            mMenuScripts.addPackage(
                "openmw.storage", LuaUtil::LuaStorage::initMenuPackage(view, &mGlobalStorage, &mPlayerStorage));
            mLocalPackages["openmw.storage"] = LuaUtil::LuaStorage::initLocalPackage(view, &mGlobalStorage);
            mPlayerPackages["openmw.storage"]
                = LuaUtil::LuaStorage::initPlayerPackage(view, &mGlobalStorage, &mPlayerStorage);

            mPlayerStorage.setActive(true);
            mGlobalStorage.setActive(false);

            mInitialized = true;
            mMenuScripts.addAutoStartedScripts();
        });
    }

    void LuaManager::loadPermanentStorage(const std::filesystem::path& userConfigPath)
    {
        mPlayerStorage.setActive(true);
        mGlobalStorage.setActive(true);
        const auto globalPath = userConfigPath / "global_storage.bin";
        const auto playerPath = userConfigPath / "player_storage.bin";

        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            if (std::filesystem::exists(globalPath))
                mGlobalStorage.load(view.sol(), globalPath);
            if (std::filesystem::exists(playerPath))
                mPlayerStorage.load(view.sol(), playerPath);
        });
    }

    void LuaManager::savePermanentStorage(const std::filesystem::path& userConfigPath)
    {
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            if (mGlobalScriptsStarted)
                mGlobalStorage.save(view.sol(), userConfigPath / "global_storage.bin");
            mPlayerStorage.save(view.sol(), userConfigPath / "player_storage.bin");
        });
    }

    void LuaManager::sendLocalEvent(
        const MWWorld::Ptr& target, const std::string& name, const std::optional<sol::table>& data)
    {
        LuaUtil::BinaryData binary = {};
        if (data)
        {
            binary = LuaUtil::serialize(*data, mLocalSerializer.get());
        }
        mLuaEvents.addLocalEvent({ getId(target), name, std::move(binary) });
    }

    namespace
    {
        struct PostLoadRecoveryScope
        {
            std::optional<ESM::SaveRecovery::Report> mReport;
            unsigned& mDiscarded;
            unsigned& mScriptErrors;
            bool* mMarkRan = nullptr;

            PostLoadRecoveryScope(bool active, unsigned& discarded, unsigned& scriptErrors, bool* markRan = nullptr)
                : mDiscarded(discarded)
                , mScriptErrors(scriptErrors)
                , mMarkRan(markRan)
            {
                if (active)
                    mReport.emplace();
            }

            ~PostLoadRecoveryScope()
            {
                if (mReport)
                {
                    mDiscarded += mReport->mDiscarded;
                    mScriptErrors += mReport->mScriptErrors;
                    if (mMarkRan)
                        *mMarkRan = true;
                }
            }
        };
    }

    void LuaManager::beginPostLoadRecovery()
    {
        // Cover the first post-load Lua update/apply cycle (global/local onLoad,
        // SetBrutalBloodData, _mergeBloodDecalData) and the follow-up cycle for
        // local-to-global restore events (BrutalRestoreBloodDecals -> RestoreNpcBloodDecals).
        mPostLoadRecoveryTicks = 2;
        mPostLoadUpdateRan = false;
        mPostLoadDiscarded = 0;
        mPostLoadScriptErrors = 0;
    }

    void LuaManager::update()
    {
        if (mPlayer.isEmpty())
            return; // The game is not started yet.

        PostLoadRecoveryScope recoveryScope(
            mPostLoadRecoveryTicks > 0, mPostLoadDiscarded, mPostLoadScriptErrors, &mPostLoadUpdateRan);

        MWWorld::Ptr newPlayerPtr = MWBase::Environment::get().getWorld()->getPlayerPtr();
        if (!(getId(mPlayer) == getId(newPlayerPtr)))
            throw std::logic_error("Player RefNum was changed unexpectedly");
        if (!mPlayer.isInCell() || !newPlayerPtr.isInCell() || mPlayer.getCell() != newPlayerPtr.getCell())
        {
            mPlayer = newPlayerPtr; // player was moved to another cell, update ptr in registry
            MWBase::Environment::get().getWorldModel()->registerPtr(mPlayer);
        }

        mObjectLists.update();

        for (const LuaUtil::ScriptsContainerWeakPtr& ptr : mQueuedAutoStartedScripts)
        {
            if (LocalScripts* scripts = asLocal(ptr))
                scripts->addAutoStartedScripts();
        }
        mQueuedAutoStartedScripts.clear();

        std::erase_if(mActiveLocalScripts, [](const LuaUtil::ScriptsContainerWeakPtr& ptr) {
            LocalScripts* l = asLocal(ptr);
            return l == nullptr || l->getPtrOrEmpty().isEmpty() || l->getPtrOrEmpty().mRef->isDeleted();
        });

        if (LuaUtil::LuaState::isProfilerEnabled())
        {
            mGlobalScripts.statsNextFrame();
            forEachActive(mActiveLocalScripts, [](LocalScripts* scripts) { scripts->statsNextFrame(); });
        }

        mLuaEvents.finalizeEventBatch();

        MWWorld::DateTimeManager& timeManager = *MWBase::Environment::get().getWorld()->getTimeManager();
        const double realTime = LuaUtil::getRealTime();

        const bool timersPaused = timeManager.isPaused();
        const double simulationTime = timeManager.getSimulationTime();
        const double gameTime = timeManager.getGameTime();

        // Always process real-time timers (runs even when paused), but only process game/simulation timers when not
        // paused
        mMenuScripts.processTimers(simulationTime, gameTime, realTime, timersPaused);
        mGlobalScripts.processTimers(simulationTime, gameTime, realTime, timersPaused);
        forEachActive(mActiveLocalScripts,
            [&](LocalScripts* scripts) { scripts->processTimers(simulationTime, gameTime, realTime, timersPaused); });

        // Run event handlers for events that were sent before `finalizeEventBatch`.
        mLuaEvents.callEventHandlers();

        mLua.protectedCall([&](LuaUtil::LuaView& lua) {
            // Run queued callbacks
            for (CallbackWithData& c : mQueuedCallbacks)
                c.mCallback.tryCall(c.mArg);
            mQueuedCallbacks.clear();

            // Run engine handlers
            mEngineEvents.callEngineHandlers();
            bool isPaused = timeManager.isPaused();

            float frameDuration = MWBase::Environment::get().getFrameDuration();
            forEachActive(mActiveLocalScripts,
                [&](LocalScripts* scripts) { scripts->updateLocalScripts(isPaused ? 0 : frameDuration); });
            mGlobalScripts.update(isPaused ? 0 : frameDuration);

            mScriptTracker.unloadInactiveScripts(lua);
        });
    }

    bool LuaManager::gcStep(int steps)
    {
        return lua_gc(mLua.unsafeState(), LUA_GCSTEP, steps) == 1;
    }

    void LuaManager::objectTeleported(const MWWorld::Ptr& ptr)
    {
        if (ptr == mPlayer)
        {
            // For player run the onTeleported handler immediately,
            // so it can adjust camera position after teleporting.
            PlayerScripts* playerScripts = dynamic_cast<PlayerScripts*>(mPlayer.getRefData().getLuaScripts());
            if (playerScripts)
                playerScripts->onTeleported();
        }
        else
            mEngineEvents.addToQueue(EngineEvents::OnTeleported{ getId(ptr) });
    }

    void LuaManager::questUpdated(const ESM::RefId& questId, int stage)
    {
        if (mPlayer.isEmpty())
            return; // The game is not started yet.
        PlayerScripts* playerScripts = dynamic_cast<PlayerScripts*>(mPlayer.getRefData().getLuaScripts());
        if (playerScripts)
        {
            playerScripts->onQuestUpdate(questId.serializeText(), stage);
        }
    }

    void LuaManager::synchronizedUpdate()
    {
        mLua.protectedCall([&](LuaUtil::LuaView&) { synchronizedUpdateUnsafe(); });
    }

    void LuaManager::synchronizedUpdateUnsafe()
    {
        if (mNewGameStarted)
        {
            mNewGameStarted = false;
            // Run onNewGame handler in synchronizedUpdate (at the beginning of the frame), so it
            // can teleport the player to the starting location before the first frame is rendered.
            mGlobalScripts.newGameStarted();
        }
        BoolScopeGuard updateGuard(mRunningSynchronizedUpdates);

        MWBase::WindowManager* windowManager = MWBase::Environment::get().getWindowManager();
        PlayerScripts* playerScripts
            = mPlayer.isEmpty() ? nullptr : dynamic_cast<PlayerScripts*>(mPlayer.getRefData().getLuaScripts());
        // We apply input events in `synchronizedUpdate` rather than in `update` in order to reduce input latency.
        {
            PostLoadRecoveryScope recoveryScope(
                mPostLoadRecoveryTicks > 0, mPostLoadDiscarded, mPostLoadScriptErrors);
            BoolScopeGuard processingGuard(mProcessingInputEvents);

            for (const auto& event : mMenuInputEvents)
                mMenuScripts.processInputEvent(event);
            mMenuInputEvents.clear();
            if (playerScripts && !windowManager->containsMode(MWGui::GM_MainMenu))
            {
                for (const auto& event : mInputEvents)
                    playerScripts->processInputEvent(event);
            }
            mInputEvents.clear();
            mLuaEvents.callMenuEventHandlers();
            float frameDuration = MWBase::Environment::get().getWorld()->getTimeManager()->isPaused()
                ? 0.f
                : MWBase::Environment::get().getFrameDuration();
            mInputActions.update(frameDuration);
            mMenuScripts.onFrame(frameDuration);
            if (playerScripts)
                playerScripts->onFrame(frameDuration);
        }

        for (const auto& [message, mode] : mUIMessages)
            windowManager->messageBox(message, mode);
        mUIMessages.clear();
        for (auto& [msg, color] : mInGameConsoleMessages)
            windowManager->printToConsole(msg, "#" + color.toHex());
        mInGameConsoleMessages.clear();

        applyDelayedActions();

        if (mReloadAllScriptsRequested)
        {
            // Reloading right after `applyDelayedActions` to guarantee that no delayed actions are currently queued.
            reloadAllScriptsImpl();
            mReloadAllScriptsRequested = false;
        }

        if (mDelayedUiModeChangedArg)
        {
            if (playerScripts)
                playerScripts->uiModeChanged(*mDelayedUiModeChangedArg, true);
            mDelayedUiModeChangedArg = std::nullopt;
        }
    }

    void LuaManager::applyDelayedActions()
    {
        const bool trackingPostLoad = mPostLoadRecoveryTicks > 0;
        {
            PostLoadRecoveryScope recoveryScope(trackingPostLoad, mPostLoadDiscarded, mPostLoadScriptErrors);
            BoolScopeGuard applyingGuard(mApplyingDelayedActions);
            for (DelayedAction& action : mActionQueue)
                action.apply();
            mActionQueue.clear();

            if (mTeleportPlayerAction)
                mTeleportPlayerAction->apply();
            mTeleportPlayerAction.reset();
        }
        if (trackingPostLoad)
        {
            if (mPostLoadDiscarded > 0 || mPostLoadScriptErrors > 0)
            {
                const unsigned discarded = mPostLoadDiscarded;
                const unsigned scriptErrors = mPostLoadScriptErrors;
                mPostLoadDiscarded = 0;
                mPostLoadScriptErrors = 0;
                mPostLoadRecoveryTicks = 0;
                mPostLoadUpdateRan = false;
                if (auto* stateManager
                    = dynamic_cast<MWState::StateManager*>(&*MWBase::Environment::get().getStateManager()))
                    stateManager->notifyPostLoadRecovery(discarded, scriptErrors);
            }
            else if (mPostLoadUpdateRan)
            {
                mPostLoadUpdateRan = false;
                if (--mPostLoadRecoveryTicks <= 0)
                {
                    mPostLoadRecoveryTicks = 0;
                    if (auto* stateManager
                        = dynamic_cast<MWState::StateManager*>(&*MWBase::Environment::get().getStateManager()))
                        stateManager->finishPostLoadRecovery();
                }
            }
        }
    }

    void LuaManager::clear()
    {
        mPostLoadRecoveryTicks = 0;
        mPostLoadUpdateRan = false;
        mPostLoadDiscarded = 0;
        mPostLoadScriptErrors = 0;
        mActionQueue.clear();
        mTeleportPlayerAction.reset();
        LuaUi::clearGameInterface();
        for (const std::string& name : mUiResourceManager.gameCursorNames())
            MWBase::Environment::get().getWindowManager()->removeLuaCursor(name);
        mUiResourceManager.clearGameResources();
        MWBase::Environment::get().getWorld()->getPostProcessor()->disableDynamicShaders();
        mActiveLocalScripts.clear();
        mLuaEvents.clear();
        mEngineEvents.clear();
        mInputEvents.clear();
        mMenuInputEvents.clear();
        mObjectLists.clear();
        mGlobalScripts.removeAllScripts();
        mGlobalScriptsStarted = false;
        mNewGameStarted = false;
        mDelayedUiModeChangedArg = std::nullopt;
        if (!mPlayer.isEmpty())
        {
            mPlayer.getCellRef().unsetRefNum();
            mPlayer.getRefData().setLuaScripts(nullptr);
            mPlayer = MWWorld::Ptr();
        }
        mGlobalStorage.setActive(true);
        mGlobalStorage.clearTemporaryAndRemoveCallbacks();
        mGlobalStorage.setActive(false);
        mPlayerStorage.clearTemporaryAndRemoveCallbacks();
        mInputActions.clear();
        mInputTriggers.clear();
        mQueuedAutoStartedScripts.clear();
        clearObjectCaches(mLua.unsafeState());
        expireDynamicRecords(mLua.unsafeState());
        for (int i = 0; i < 5; ++i)
            lua_gc(mLua.unsafeState(), LUA_GCCOLLECT, 0);
    }

    void LuaManager::setupPlayer(const MWWorld::Ptr& ptr)
    {
        if (!mInitialized)
            return;
        if (!mPlayer.isEmpty())
            throw std::logic_error("Player is initialized twice");
        mObjectLists.objectAddedToScene(ptr);
        mObjectLists.setPlayer(ptr);
        mPlayer = ptr;
        LocalScripts* localScripts = ptr.getRefData().getLuaScripts();
        if (!localScripts)
        {
            localScripts = createLocalScripts(ptr);
            mQueuedAutoStartedScripts.push_back(localScripts->getWeakPointer());
        }
        insertActive(mActiveLocalScripts, localScripts->getWeakPointer());
        mEngineEvents.addToQueue(EngineEvents::OnActive{ getId(ptr) });
    }

    void LuaManager::newGameStarted()
    {
        mPostLoadRecoveryTicks = 0;
        mPostLoadUpdateRan = false;
        mPostLoadDiscarded = 0;
        mPostLoadScriptErrors = 0;
        mGlobalStorage.setActive(true);
        mInputEvents.clear();
        mGlobalScripts.addAutoStartedScripts();
        mGlobalScriptsStarted = true;
        mNewGameStarted = true;
    }

    void LuaManager::gameLoaded()
    {
        mGlobalStorage.setActive(true);
        if (!mGlobalScriptsStarted)
            mGlobalScripts.addAutoStartedScripts();
        mGlobalScriptsStarted = true;
        mMenuScripts.stateChanged();
    }

    void LuaManager::gameEnded()
    {
        // TODO: disable scripts and global storage when the game is actually unloaded
        // mGlobalStorage.setActive(false);
        mMenuScripts.stateChanged();
    }

    void LuaManager::noGame()
    {
        clear();
        mMenuScripts.stateChanged();
    }

    void LuaManager::uiModeChanged(const MWWorld::Ptr& arg)
    {
        if (mPlayer.isEmpty())
            return;
        ObjectId argId = arg.isEmpty() ? ObjectId() : getId(arg);
        if (mApplyingDelayedActions)
        {
            mDelayedUiModeChangedArg = argId;
            return;
        }
        PlayerScripts* playerScripts = dynamic_cast<PlayerScripts*>(mPlayer.getRefData().getLuaScripts());
        if (playerScripts)
            playerScripts->uiModeChanged(argId, false);
    }

    void LuaManager::viewportResized(int width, int height)
    {
        if (!mPlayer.isEmpty())
        {
            PlayerScripts* playerScripts = dynamic_cast<PlayerScripts*>(mPlayer.getRefData().getLuaScripts());
            if (playerScripts)
                playerScripts->onViewportResized(width, height);
        }

        mMenuScripts.onViewportResized(width, height);
    }

    void LuaManager::actorDied(const MWWorld::Ptr& actor)
    {
        if (actor.isEmpty())
            return;
        mLuaEvents.addLocalEvent({ getId(actor), "Died", {} });
    }

    void LuaManager::onDialogueResponse(
        const MWWorld::Ptr& actor, const ESM::DialInfo& info, const ESM::Dialogue& record)
    {
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            data["actor"] = LObject(actor);
            if (record.mType == ESM::Dialogue::Type::Greeting)
                data["type"] = "greeting";
            else if (record.mType == ESM::Dialogue::Type::Journal)
                data["type"] = "journal";
            else if (record.mType == ESM::Dialogue::Type::Persuasion)
                data["type"] = "persuasion";
            else if (record.mType == ESM::Dialogue::Type::Topic)
                data["type"] = "topic";
            else if (record.mType == ESM::Dialogue::Type::Voice)
                data["type"] = "voice";
            data["infoId"] = info.mId.serializeText();
            data["recordId"] = record.mId.serializeText();
            sendLocalEvent(mPlayer, "DialogueResponse", data);
        });
    }

    void LuaManager::applyMagicEffects(ESM::RefId id, const MWWorld::Ptr& caster, ESM::RefNum item,
        const MWWorld::Ptr& target, const std::vector<ESM::IndexedENAMstruct>& effects, bool ignoreReflect,
        bool ignoreSpellAbsorption, bool stackable, bool isReflect)
    {
        if (!target.isEmpty() && !effects.empty())
        {
            mLua.protectedCall([&](LuaUtil::LuaView& view) {
                // Preserve calculated magnitudes and durations, e.g. when consuming an ingredient.
                sol::table luaEffects = view.newTable();
                for (const ESM::IndexedENAMstruct& enam : effects)
                    luaEffects.add(view.sol().create_table_with("index", enam.mIndex, "magnitudeMin",
                        enam.mData.mMagnMin, "magnitudeMax", enam.mData.mMagnMax, "duration", enam.mData.mDuration));
                sol::table data = view.newTable();
                if (!caster.isEmpty())
                    data["caster"] = LObject(caster);
                if (!item.isZeroOrUnset())
                    data["item"] = LObject(item);
                data["id"] = id.serializeText();
                data["target"] = LObject(target);
                data["effects"] = luaEffects;
                data["ignoreReflect"] = ignoreReflect;
                data["ignoreSpellAbsorption"] = ignoreSpellAbsorption;
                data["stackable"] = stackable;
                data["isReflect"] = isReflect;
                sendLocalEvent(target, "ApplyMagicEffects", data);
            });
        }
    }

    void LuaManager::magicProjectileHit(ESM::RefId spellId, const MWWorld::Ptr& caster, ESM::RefNum item,
        const MWWorld::Ptr& victim, const osg::Vec3f& position, const osg::Vec3f& normal)
    {
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table projectile = view.newTable();
            sol::table hitResult = view.newTable();
            sol::table spellcast = view.newTable();
            hitResult["hit"] = true;
            hitResult["hitPos"] = position;
            hitResult["hitNormal"] = normal;
            if (!victim.isEmpty())
                hitResult["hitObject"] = GObject(victim);
            spellcast["id"] = spellId.serializeText();
            if (!caster.isEmpty())
                spellcast["caster"] = GObject(caster);
            if (item.isSet())
                spellcast["item"] = GObject(item);
            projectile["type"] = "Magic";
            projectile["userData"] = spellcast;

            mGlobalScripts.onProjectileHit(projectile, hitResult);
        });
    }

    void LuaManager::useItem(const MWWorld::Ptr& object, const MWWorld::Ptr& actor, bool force)
    {
        MWBase::Environment::get().getWorldModel()->registerPtr(object);
        mEngineEvents.addToQueue(EngineEvents::OnUseItem{ getId(actor), getId(object), force });
    }

    void LuaManager::objectDropped(
        const MWWorld::Ptr& object, const MWWorld::Ptr& actor, const osg::Vec3f& position, const osg::Quat& rotation)
    {
        MWBase::Environment::get().getWorldModel()->registerPtr(object);
        mEngineEvents.addToQueue(
            EngineEvents::OnDropped{ getId(object), getId(actor), position, LuaUtil::asTransform(rotation) });
    }

    void LuaManager::objectPlaced(
        const MWWorld::Ptr& object, const MWWorld::Ptr& actor, const osg::Vec3f& position, const osg::Quat& rotation)
    {
        MWBase::Environment::get().getWorldModel()->registerPtr(object);
        mEngineEvents.addToQueue(
            EngineEvents::OnPlaced{ getId(object), getId(actor), position, LuaUtil::asTransform(rotation) });
    }

    void LuaManager::animationTextKey(const MWWorld::Ptr& actor, const std::string& key)
    {
        auto pos = key.find(": ");
        if (pos != std::string::npos)
            mEngineEvents.addToQueue(
                EngineEvents::OnAnimationTextKey{ getId(actor), key.substr(0, pos), key.substr(pos + 2) });
    }

    void LuaManager::playAnimation(const MWWorld::Ptr& actor, const std::string& groupname,
        const MWRender::AnimPriority& priority, int blendMask, bool autodisable, float speedmult,
        std::string_view start, std::string_view stop, float startpoint, uint32_t loops, bool loopfallback)
    {
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table options = view.newTable();
            options["blendMask"] = blendMask;
            options["autoDisable"] = autodisable;
            options["speed"] = speedmult;
            options["startKey"] = start;
            options["stopKey"] = stop;
            options["startPoint"] = startpoint;
            options["loops"] = loops;
            options["forceLoop"] = loopfallback;

            bool priorityAsTable = false;
            for (uint32_t i = 1; i < MWRender::sNumBlendMasks; i++)
                if (priority[static_cast<MWRender::BoneGroup>(i)] != priority[static_cast<MWRender::BoneGroup>(0)])
                    priorityAsTable = true;
            if (priorityAsTable)
            {
                sol::table priorityTable = view.newTable();
                for (uint32_t i = 0; i < MWRender::sNumBlendMasks; i++)
                    priorityTable[static_cast<MWRender::BoneGroup>(i)] = priority[static_cast<MWRender::BoneGroup>(i)];
                options["priority"] = priorityTable;
            }
            else
                options["priority"] = priority[MWRender::BoneGroup_LowerBody];

            // mEngineEvents.addToQueue(event);
            //  Has to be called immediately, otherwise engine details that depend on animations playing immediately
            //  break.
            if (auto* scripts = actor.getRefData().getLuaScripts())
                scripts->onPlayAnimation(groupname, options);
        });
    }

    void LuaManager::animationEnded(const MWWorld::Ptr& actor, std::string_view groupname, float time, float completion,
        std::string_view startKey, std::string_view stopKey)
    {
        mEngineEvents.addToQueue(EngineEvents::OnAnimationEnded{
            getId(actor), std::string(groupname), std::string(startKey), std::string(stopKey), time, completion });
    }

    void LuaManager::skillUse(const MWWorld::Ptr& actor, ESM::RefId skillId, int useType, float scale)
    {
        mEngineEvents.addToQueue(EngineEvents::OnSkillUse{ getId(actor), skillId.serializeText(), useType, scale });
    }

    void LuaManager::skillLevelUp(const MWWorld::Ptr& actor, ESM::RefId skillId, std::string_view source)
    {
        mEngineEvents.addToQueue(
            EngineEvents::OnSkillLevelUp{ getId(actor), skillId.serializeText(), std::string(source) });
    }

    void LuaManager::jailTimeServed(const MWWorld::Ptr& actor, int days)
    {
        mEngineEvents.addToQueue(EngineEvents::OnJailTimeServed{ getId(actor), days });
    }

    void LuaManager::onHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, const MWWorld::Ptr& weapon,
        const MWWorld::Ptr& ammo, int attackType, float attackStrength, float attackWindUp, float damage, bool isHealth,
        const osg::Vec3f& hitPos, bool successful, MWMechanics::DamageSourceType sourceType, uint64_t brutalAttackId,
        bool brutalPowered, bool brutalBlocked, int contactPart, bool brutalGroundFinisher,
        const osg::Vec3f* contactNormal, bool brutalCharged, bool brutalOnStrikeMagic, bool brutalNativeImpactSound,
        const MWMechanics::WeaponGuardContact* guard, const osg::Vec3f* flightDirection, bool brutalPoweredResisted,
        const MWMechanics::MeleeSweepHitInfo* sweepInfo)
    {
        const bool redBloodVictim = !victim.isEmpty()
            && ((victim.getClass().isNpc() && victim.get<ESM::NPC>()->mBase->mBloodType == 0)
                || (victim.getType() == ESM::Creature::sRecordId && victim.get<ESM::Creature>()->mBase->mBloodType == 0));
        const bool rangedContact
            = sourceType == MWMechanics::DamageSourceType::Ranged && contactNormal && redBloodVictim;
        if (rangedContact && Settings::game().mBrutalEnabled && Settings::game().mNpcBloodDecals
            && successful && !brutalBlocked)
        {
            // Anchor to the pose that was hit, before damage or the next animation step moves the surface.
            if (auto* anim
                = dynamic_cast<MWRender::ActorAnimation*>(MWBase::Environment::get().getWorld()->getAnimation(victim)))
                if (anim->addBloodDecal(hitPos, *contactNormal, "projectile", false, contactPart))
                    storeNpcBloodDecals(victim, anim->getBloodDecalData());
        }
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table damageTable = view.newTable();
            if (isHealth)
                damageTable["health"] = damage;
            else
                damageTable["fatigue"] = damage;

            sol::table data = view.newTable();
            if (!attacker.isEmpty())
                data["attacker"] = LObject(attacker);
            if (!weapon.isEmpty())
                data["weapon"] = LObject(weapon);
            if (!ammo.isEmpty())
                data["ammo"] = ammo.getCellRef().getRefId().serializeText();
            data["type"] = attackType;
            data["strength"] = attackStrength;
            data["windUp"] = attackWindUp;
            data["damage"] = damageTable;
            data["hitPos"] = hitPos;
            data["successful"] = successful;
            const auto& game = Settings::game();
            if (game.mBrutalEnabled)
            {
                data["brutalAttackId"] = brutalAttackId;
                data["brutalPowered"] = brutalPowered;
                data["brutalPoweredResisted"] = brutalPoweredResisted;
                data["brutalGroundFinisher"] = brutalGroundFinisher;
                data["brutalCharged"] = brutalCharged;
                data["brutalOnStrikeMagic"] = brutalOnStrikeMagic;
                data["brutalWeak"] = sourceType == MWMechanics::DamageSourceType::Melee
                    && !attacker.isEmpty() && MWMechanics::isBrutalWeakMeleeStrike(attacker);
                if (successful && isHealth && damage > 0.f && !brutalBlocked && !brutalPowered && !brutalGroundFinisher
                    && !attacker.isEmpty() && attacker == MWMechanics::getPlayer())
                {
                    ESM::RefId skill;
                    if (sourceType == MWMechanics::DamageSourceType::Melee && game.mMeleeContactAlwaysHits
                        && !weapon.isEmpty() && weapon.getType() == ESM::Weapon::sRecordId)
                        skill = weapon.getClass().getEquipmentSkill(weapon);
                    else if (sourceType == MWMechanics::DamageSourceType::Ranged && MWMechanics::physicalProjectiles()
                        && MWMechanics::isMissileItem(ammo))
                        skill = ESM::Skill::Marksman;
                    if (!skill.empty())
                        data["brutalWeaponDamageSkill"] = attacker.getClass().getSkill(attacker, skill);
                }
                data["brutalFast"] = !attacker.isEmpty() && attacker.getClass().isActor()
                    && attacker.getClass().getCreatureStats(attacker).mBrutalFastStrike;
                data["brutalShieldRush"] = !attacker.isEmpty() && attacker.getClass().isActor()
                    && attacker.getClass().getCreatureStats(attacker).mBrutalShieldRush;
                data["brutalRushStrike"] = !attacker.isEmpty() && attacker.getClass().isActor()
                    && attacker.getClass().getCreatureStats(attacker).mBrutalRushStrike;
                data["brutalFallStrike"] = !attacker.isEmpty() && attacker.getClass().isActor()
                    && attacker.getClass().getCreatureStats(attacker).mBrutalFallStrike;
                data["brutalSlashRight"] = !attacker.isEmpty() && attacker.getClass().isActor()
                    && attacker.getClass().getCreatureStats(attacker).mBrutalSlashRight;
                data["brutalSlideAttack"] = sourceType == MWMechanics::DamageSourceType::Melee
                    && attackType == ESM::Weapon::AT_Slash && !attacker.isEmpty()
                    && attacker == MWMechanics::getPlayer()
                    && attacker.getClass().getCreatureStats(attacker).mBrutalSlideAttack;
                if (sourceType == MWMechanics::DamageSourceType::Melee && !attacker.isEmpty()
                    && attacker.getClass().isActor())
                    data["brutalStrokeId"] = attacker.getClass().getCreatureStats(attacker).mBrutalMeleeStrokeId;
                data["brutalNativeImpactSound"] = brutalNativeImpactSound;
                data["brutalBlocked"] = brutalBlocked;
                if (brutalBlocked && guard && !guard->mWeapon.empty())
                {
                    data["brutalGuardWeapon"] = guard->mWeapon.serializeText();
                    data["brutalGuardPoint"] = guard->mPoint;
                    data["brutalGuardTexture"] = guard->mTexture;
                }
                data["brutalPerfectBlock"] = brutalBlocked && !victim.isEmpty() && victim.getClass().isActor()
                    && victim.getClass().getCreatureStats(victim).mBrutalPerfectShieldBlock;
                data["brutalAttackType"] = sourceType != MWMechanics::DamageSourceType::Melee ? ""
                    : attackType == ESM::Weapon::AT_Slash ? "slash"
                    : attackType == ESM::Weapon::AT_Chop ? "chop"
                    : attackType == ESM::Weapon::AT_Thrust ? "thrust" : "";
                // Anatomical classifiers inspect current geometry. Their metadata
                // is consumed by dismemberment; disabled gore does none of this work.
                const bool classifyAnatomy = sourceType == MWMechanics::DamageSourceType::Melee
                    && game.mBrutalDismemberment && game.mBrutalRagdoll;
                MeleeHeadContact headContact;
                MeleeWaistContact waistContact;
                MeleeLimbContact limbContact;
                if (classifyAnatomy && attacker == MWMechanics::getPlayer() && !victim.isEmpty()
                    && victim.getClass().isActor() && victim != attacker)
                {
                    const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(victim);
                    const auto caps = MWPhysics::classifyDismemberment(victim, animation);
                    data["brutalWaistAllowed"] = caps.canBisect;
                    if (caps.animal)
                    {
                        const unsigned zone = caps.animal->mAnimalCuts.contact(
                            *caps.animal, *animation, hitPos, contactPart) & caps.mask();
                        if (zone == 16)
                            headContact.point = hitPos;
                        waistContact.hit = zone == 32;
                        limbContact.legsAllowed = caps.canSeverLegs;
                        limbContact.legHit = zone & 3u;
                        limbContact.armHit = zone & 12u;
                        limbContact.closestArm = zone & 12u;
                        data["brutalAnimalContact"] = zone;
                    }
                    else if (caps.allowed)
                    {
                        if (caps.canDecapitate)
                            headContact = classifyMeleeHeadContact(attacker, *animation, caps.torsoScale, hitPos, contactPart, sweepInfo);
                        if (caps.canBisect)
                            waistContact = classifyMeleeWaistContact(attacker, *animation, hitPos, contactPart);
                        limbContact = classifyMeleeLimbContact(attacker, *animation, caps, hitPos, contactPart, sweepInfo);
                        // Resolve head vs waist before competing wrist checks: decapitation wins on a
                        // direct/swept head-neck hit or whenever aiming at the head/neck and landing in
                        // the upper torso/shoulders. Waist bisection only outranks the aim-line fallback
                        // when the actual contact landed low in the true waist/abdomen band.
                        if (waistContact.hit && headContact.point)
                        {
                            const bool lowWaistHit = waistContact.anatomical
                                && ((hitPos - waistContact.center) * waistContact.axis <= waistContact.upper * 0.40f);
                            if (!headContact.direct && lowWaistHit)
                                headContact.point.reset();
                            else
                                waistContact.hit = false;
                        }
                        // A raised grip can project over the shoulder. Keep an
                        // overhead strike on the upper arm in the whole-arm zone.
                        const bool upperArmChop = attackType == ESM::Weapon::AT_Chop && limbContact.armHit
                            && (contactPart == ESM::PRT_LUpperarm || contactPart == ESM::PRT_RUpperarm
                                || contactPart == ESM::PRT_LPauldron || contactPart == ESM::PRT_RPauldron);
                        const bool fromSweep = sweepInfo && sweepInfo->mFromWeaponSweep;
                        const bool headPart = contactPart == ESM::PRT_Head || contactPart == ESM::PRT_Hair
                            || contactPart == ESM::PRT_Neck;
                        bool aimedAtHead = false;
                        if (fromSweep && headPart && headContact.anatomical)
                        {
                            const osg::Vec3f toHead = headContact.head - headContact.origin;
                            const float along = std::max(0.f, toHead * headContact.direction);
                            const float headErr = (headContact.origin + headContact.direction * along - headContact.head).length();
                            const osg::Vec3f toNeck = headContact.neck - headContact.origin;
                            const float neckAlong = std::max(0.f, toNeck * headContact.direction);
                            const float neckErr = (headContact.origin + headContact.direction * neckAlong - headContact.neck).length();
                            aimedAtHead = std::min(headErr, neckErr) <= 18.f * caps.torsoScale;
                        }
                        const bool incidentalHeadGraze = fromSweep && headPart && !aimedAtHead;
                        const bool protectedPart = upperArmChop || contactPart == ESM::PRT_Shield
                            || (headPart && !incidentalHeadGraze)
                            || (contactPart >= ESM::PRT_RFoot && contactPart <= ESM::PRT_LLeg);
                        if (!protectedPart && successful && !brutalBlocked && !brutalGroundFinisher && isHealth && damage > 0
                            && brutalAttackId && !weapon.isEmpty() && weapon.getType() == ESM::Weapon::sRecordId)
                        {
                            const auto skill = weapon.getClass().getEquipmentSkill(weapon);
                            if (skill == ESM::Skill::ShortBlade || skill == ESM::Skill::LongBlade || skill == ESM::Skill::Axe)
                            {
                                const auto [eye, aim] = MWMechanics::getMeleeAim(attacker);
                                const float reach = MWMechanics::getMeleeWeaponReach(attacker, weapon)
                                    + MWBase::Environment::get().getWorld()->getHalfExtents(attacker).y();
                                const bool canBisect = attackType == ESM::Weapon::AT_Slash
                                    && waistContact.hit && !limbContact.legHit;
                                const bool competingCut = contactPart != ESM::PRT_Weapon && !canBisect
                                    && (limbContact.legHit || (headContact.point && !incidentalHeadGraze)
                                        || (attackType == ESM::Weapon::AT_Chop && limbContact.armHit));
                                const unsigned wristMask = MWMechanics::wristContact(victim, eye, aim, attackType,
                                    &hitPos, reach, competingCut, canBisect ? &waistContact.center : nullptr, sweepInfo);
                                data["brutalWristContact"] = wristMask != 0u;
                                data["brutalWristMask"] = wristMask;
                                if (incidentalHeadGraze && wristMask)
                                    headContact.point.reset();
                                // Keep the anatomical hit for observers, but never roll
                                // a second cut on the torso after a failed wrist roll.
                                if (canBisect && wristMask)
                                    data["brutalWaistAllowed"] = false;
                            }
                        }
                    }
                }
                data["brutalContactPart"] = contactPart;
                if (flightDirection)
                    data["brutalFlightDirection"] = *flightDirection;
                if (rangedContact)
                {
                    data["brutalContactNormal"] = *contactNormal;
                    data["brutalRangedZone"] = rangedHitZone(contactPart);
                }
                // Attack receipts also exist for original bounds-based targeting;
                // those random blood points are not rendered surface contacts.
                data["brutalContactExact"] = rangedContact
                    || (sourceType == MWMechanics::DamageSourceType::Melee && brutalAttackId != 0
                        && game.mBrutalMeleeGeometry);
                // All legs count, not just the knee plane. Keep lower hits from the
                // generous waist/head-aim fallbacks, including covered skirt legs.
                if (limbContact.legHit)
                {
                    waistContact.hit = false;
                    headContact.point.reset();
                }
                data["brutalLegHit"] = limbContact.legHit;
                data["brutalLegsAllowed"] = limbContact.legsAllowed;
                data["brutalArmHit"] = limbContact.armHit;
                data["brutalClosestArm"] = limbContact.closestArm;
                data["brutalHeadHit"] = headContact.point.has_value();
                data["brutalWaistHit"] = waistContact.hit;
                data["brutalWaistAimAssisted"] = waistContact.aimAssisted;
                if (waistContact.anatomical)
                {
                    data["brutalWaistPosition"] = waistContact.center;
                    data["brutalWaistAxis"] = waistContact.axis;
                    data["brutalWaistHalfWidth"] = waistContact.halfWidth;
                    data["brutalWaistLowerOffset"] = waistContact.lower;
                    data["brutalWaistUpperOffset"] = waistContact.upper;
                    data["brutalWaistRadius"] = waistContact.radius;
                }
                if (headContact.anatomical)
                {
                    data["brutalAimOrigin"] = headContact.origin;
                    data["brutalAimDirection"] = headContact.direction;
                    data["brutalHeadPosition"] = headContact.head;
                    data["brutalNeckPosition"] = headContact.neck;
                    data["brutalHeadBoundary"] = headContact.boundary;
                    data["brutalHeadAxis"] = headContact.axis;
                }
                if (headContact.point)
                    data["brutalHeadHitPos"] = *headContact.point;
                if (sourceType == MWMechanics::DamageSourceType::Melee
                    && attacker == MWMechanics::getPlayer() && !weapon.isEmpty()
                    && weapon.getType() == ESM::REC_WEAP && attackType == ESM::Weapon::AT_Slash)
                {
                    const auto type = weapon.get<ESM::Weapon>()->mBase->mData.mType;
                    if (MWMechanics::getWeaponType(type)->mWeaponClass == ESM::WeaponType::Melee)
                    {
                        // The imported slash is DM bigslash_*_L. Its authored impactdir
                        // is (0,-1,0): actor-yaw RIGHT, independent of aim pitch.
                        // Keep the aimed contact ray separate from the force direction.
                        const float yaw = attacker.getRefData().getPosition().rot[2];
                        // Only the staff's ordinary heavy _L section has its own
                        // fixed right-to-left arc. Fast/rush strikes and the adapted
                        // spear sections already snapshot their authored hit side.
                        const auto& stats = attacker.getClass().getCreatureStats(attacker);
                        const bool staffHeavy = type == ESM::WeaponType::BluntTwoWide && MWMechanics::brutalDmFirstPerson()
                            && !stats.mBrutalFastStrike && !stats.mBrutalRushStrike;
                        const bool leftward = stats.mBrutalSlashRight || staffHeavy;
                        const float sign = leftward ? -1.f : 1.f;
                        data["brutalImpactDirection"] = osg::Vec3f(std::cos(yaw), -std::sin(yaw), 0.f) * sign;
                    }
                }
            }
            switch (sourceType)
            {
                case MWMechanics::DamageSourceType::Unspecified:
                    data["sourceType"] = "unspecified";
                    break;
                case MWMechanics::DamageSourceType::Melee:
                    data["sourceType"] = "melee";
                    break;
                case MWMechanics::DamageSourceType::Ranged:
                    data["sourceType"] = "ranged";
                    break;
                case MWMechanics::DamageSourceType::Magical:
                    data["sourceType"] = "magic";
                    break;
            }

            sendLocalEvent(victim, "Hit", data);
        });
    }

    void LuaManager::storeNpcBloodDecals(const MWWorld::Ptr& actor, const std::string& data)
    {
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table receipt = view.newTable();
            receipt["data"] = data;
            receipt["restored"] = true;
            sendLocalEvent(actor, "BrutalBloodDecalsStored", receipt);
        });
    }

    void LuaManager::swordClinchResolved(const MWWorld::Ptr& player, const MWWorld::Ptr& opponent,
        uint64_t id, std::string_view result, std::string_view reason, int clicks, int requiredClicks)
    {
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            data["id"] = id;
            data["result"] = std::string(result);
            data["reason"] = std::string(reason);
            data["clicks"] = clicks;
            data["requiredClicks"] = requiredClicks;
            if (!opponent.isEmpty()) data["opponent"] = LObject(opponent);
            sendLocalEvent(player, "BrutalClinchResolved", data);
        });
    }

    void LuaManager::meleeResolved(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, const MWWorld::Ptr& weapon,
        uint64_t attackId, const std::string& token, bool powered, bool successful, bool blocked,
        float damage, float strength, const osg::Vec3f& hitPos)
    {
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            data["attackId"] = attackId;
            data["token"] = token;
            data["powered"] = powered;
            data["successful"] = successful;
            data["blocked"] = blocked;
            data["damage"] = damage; // Before Lua armor/difficulty mitigation, never final health loss.
            data["strength"] = strength;
            data["hitPos"] = hitPos;
            if (!victim.isEmpty()) data["target"] = LObject(victim);
            if (!weapon.isEmpty()) data["weapon"] = LObject(weapon);
            sendLocalEvent(attacker, "BrutalMeleeResolved", data);
        });
    }

    void LuaManager::actorExternalImpact(const MWWorld::Ptr& actor, const MWWorld::Ptr& hitObject,
        const osg::Vec3f& position, const osg::Vec3f& normal, float speed)
    {
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            if (!hitObject.isEmpty())
                data["hitObject"] = LObject(hitObject);
            data["hitPos"] = position;
            data["normal"] = normal;
            data["speed"] = speed;
            sendLocalEvent(actor, "BrutalNativeImpact", data);
        });
    }

    void LuaManager::npcKickRagdoll(const MWWorld::Ptr& attacker, const MWWorld::Ptr& target)
    {
        if (attacker.isEmpty() || target.isEmpty())
            return;
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            data["target"] = LObject(target);
            sendLocalEvent(attacker, "BrutalKickRagdoll", data);
        });
    }

    void LuaManager::playerKickActorHit(const MWWorld::Ptr& player, const MWWorld::Ptr& target,
        const osg::Vec3f& hitPos, const osg::Vec3f& velocity, float healthDamage, float fatigueDamage,
        bool superKick, bool alreadyRagdolled)
    {
        if (player.isEmpty() || target.isEmpty())
            return;
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table hit = view.newTable();
            hit["attacker"] = LObject(player);
            hit["successful"] = true;
            hit["sourceType"] = "melee";
            hit["strength"] = 1.f;
            hit["brutalKick"] = true;
            hit["brutalSlide"] = false;
            hit["brutalSuperKick"] = superKick;
            if (!superKick && !alreadyRagdolled)
                hit["brutalRagdollVelocity"] = velocity;
            sol::table dmg = view.newTable();
            dmg["health"] = healthDamage;
            dmg["fatigue"] = fatigueDamage;
            hit["damage"] = dmg;
            hit["hitPos"] = hitPos;
            sendLocalEvent(target, "Hit", hit);

            if (!superKick && !alreadyRagdolled)
            {
                sol::table track = view.newTable();
                track["attacker"] = LObject(player);
                track["speed"] = std::max(1.f, osg::Vec2f(velocity.x(), velocity.y()).length());
                sendLocalEvent(target, "BrutalKickImpactTrack", track);
            }
        });
    }

    void LuaManager::playerKickRagdollHit(const MWWorld::Ptr& corpse, bool head, const osg::Vec3f& hitPos,
        const osg::Vec3f& direction, std::size_t part)
    {
        if (corpse.isEmpty())
            return;
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            data["head"] = head;
            data["position"] = hitPos;
            data["direction"] = direction;
            data["part"] = part;
            sendLocalEvent(corpse, "BrutalRagdollKicked", data);
        });
    }

    void LuaManager::playerKickResolved(const MWWorld::Ptr& player, std::string_view result,
        const MWWorld::Ptr& target, const osg::Vec3f& hitPos, const osg::Vec3f& direction,
        std::uint64_t superKickId, bool superKickAccepted, bool head, bool secondary)
    {
        if (player.isEmpty())
            return;
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            data["result"] = std::string(result);
            if (!target.isEmpty())
                data["target"] = LObject(target);
            data["hitPos"] = hitPos;
            data["direction"] = direction;
            if (superKickId != 0)
            {
                data["superKickId"] = static_cast<double>(superKickId);
                data["superKickAccepted"] = superKickAccepted;
            }
            data["head"] = head;
            data["secondary"] = secondary;
            sendLocalEvent(player, result.starts_with("bash-") ? "BrutalPlayerBashResolved" : "BrutalPlayerKickResolved", data);
        });
    }

    void LuaManager::corpseMeleeHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& corpse,
        const MWWorld::Ptr& weapon, std::string_view attackType, bool charged, bool weak,
        std::string_view zone, bool legsAllowed, const osg::Vec3f& hitPos, const osg::Vec3f& direction)
    {
        if (corpse.isEmpty())
            return;
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            if (!attacker.isEmpty())
                data["attacker"] = LObject(attacker);
            if (!weapon.isEmpty())
                data["weapon"] = LObject(weapon);
            data["attackType"] = std::string(attackType);
            data["charged"] = charged;
            data["weak"] = weak;
            data["zone"] = std::string(zone);
            data["legsAllowed"] = legsAllowed;
            data["hitPos"] = hitPos;
            data["direction"] = direction;
            sendLocalEvent(corpse, "BrutalCorpseMeleeHit", data);
        });
    }

    void LuaManager::playerAdrenalineKill(const MWWorld::Ptr& target, bool groundFinisher)
    {
        if (mPlayer.isEmpty() || target.isEmpty())
            return;
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            data["target"] = LObject(target);
            data["groundFinisher"] = groundFinisher;
            sendLocalEvent(mPlayer, "BrutalAdrenalineKill", data);
        });
    }

    void LuaManager::thrownObjectHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& item,
        const MWWorld::Ptr& victim, const osg::Vec3f& hitPos, const osg::Vec3f& normal,
        const osg::Vec3f& velocity, float mass, bool adrenaline, bool headHit, bool knockedDown,
        std::string_view reaction, float damage)
    {
        if (attacker.isEmpty())
            return;
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            if (!item.isEmpty())
                data["item"] = LObject(item);
            if (!victim.isEmpty())
                data["target"] = LObject(victim);
            data["hitPos"] = hitPos;
            data["normal"] = normal;
            data["velocity"] = velocity;
            data["mass"] = mass;
            data["adrenaline"] = adrenaline;
            data["headHit"] = headHit;
            data["knockedDown"] = knockedDown;
            data["reaction"] = std::string(reaction);
            data["damage"] = damage;
            sendLocalEvent(attacker, "BrutalThrownObjectHit", data);
        });
    }

    void LuaManager::missileLanded(const MWWorld::Ptr& caster, const MWWorld::Ptr& target, const MWWorld::Ptr& item,
        const ESM::RefId& missile, std::string_view outcome, std::string_view material, const osg::Vec3f& position)
    {
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            if (!caster.isEmpty())
                data["attacker"] = LObject(caster);
            if (!target.isEmpty())
                data["target"] = LObject(target);
            if (!item.isEmpty())
                data["item"] = LObject(item);
            data["recordId"] = missile.serializeText();
            data["outcome"] = std::string(outcome);
            data["material"] = std::string(material);
            data["position"] = position;
            data["timeScale"] = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTimeScale();
            if (!caster.isEmpty() && caster.getClass().isActor())
                sendLocalEvent(caster, "BrutalMissileLanded", data);
            if (!target.isEmpty() && target != caster && target.getClass().isActor())
                sendLocalEvent(target, "BrutalMissileLanded", data);
        });
    }

    void LuaManager::projectileFinisher(const MWWorld::Ptr& player, const MWWorld::Ptr& target, std::uint64_t attackId,
        std::string_view phase, std::string_view token)
    {
        if (player.isEmpty() || target.isEmpty())
            return;
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            data["target"] = LObject(target);
            data["attackId"] = attackId;
            data["phase"] = std::string(phase);
            if (!token.empty())
                data["token"] = std::string(token);
            sendLocalEvent(player, "BrutalProjectileFinisher", data);
        });
    }

    void LuaManager::objectGripLost(const MWWorld::Ptr& player, const MWWorld::Ptr& item)
    {
        if (player.isEmpty())
            return;
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            if (!item.isEmpty())
                data["object"] = GObject(item);
            sendLocalEvent(player, "BrutalObjectGripLost", data);
        });
    }

    void LuaManager::bookTakeApproved(const MWWorld::Ptr& player, const MWWorld::Ptr& book)
    {
        if (player.isEmpty() || book.isEmpty())
            return;
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            data["object"] = GObject(book);
            sendLocalEvent(player, "BrutalBookTakeApproved", data);
        });
    }

    void LuaManager::perfectShieldBlock(
        const MWWorld::Ptr& defender, const MWWorld::Ptr& attacker, std::uint64_t attackId)
    {
        if (defender.isEmpty())
            return;
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            data["attackId"] = attackId;
            if (!attacker.isEmpty())
                data["attacker"] = LObject(attacker);
            sendLocalEvent(defender, "BrutalPerfectShieldBlock", data);
        });
    }

    void LuaManager::objectThrowResolved(const MWWorld::Ptr& player, std::uint64_t throwId, bool released)
    {
        if (player.isEmpty() || throwId == 0)
            return;
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            data["throwId"] = throwId;
            data["released"] = released;
            sendLocalEvent(player, "BrutalObjectThrowResolved", data);
        });
    }

    void LuaManager::dynamicObjectImpact(const MWWorld::Ptr& player, const MWWorld::Ptr& item,
        const osg::Vec3f& position, const osg::Vec3f& normal, float speed)
    {
        if (player.isEmpty() || item.isEmpty())
            return;
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            sol::table data = view.newTable();
            data["item"] = LObject(item);
            data["position"] = position;
            data["normal"] = normal;
            data["speed"] = speed;
            sendLocalEvent(player, "BrutalDynamicObjectImpact", data);
        });
    }

    void LuaManager::objectAddedToScene(const MWWorld::Ptr& ptr)
    {
        mObjectLists.objectAddedToScene(ptr); // assigns generated RefNum if it is not set yet.
        mEngineEvents.addToQueue(EngineEvents::OnActive{ getId(ptr) });

        LocalScripts* localScripts = ptr.getRefData().getLuaScripts();
        if (!localScripts)
        {
            LuaUtil::ScriptIdsWithInitializationData autoStartConf
                = mConfiguration.getLocalConf(getLiveCellRefType(ptr.mRef), ptr.getCellRef().getRefId(), getId(ptr));
            if (!autoStartConf.empty())
            {
                localScripts = createLocalScripts(ptr, std::move(autoStartConf));
                mQueuedAutoStartedScripts.push_back(localScripts->getWeakPointer());
            }
        }
        if (localScripts)
            insertActive(mActiveLocalScripts, localScripts->getWeakPointer());
    }

    void LuaManager::objectRemovedFromScene(const MWWorld::Ptr& ptr)
    {
        mObjectLists.objectRemovedFromScene(ptr);
        LocalScripts* localScripts = ptr.getRefData().getLuaScripts();
        if (localScripts)
        {
            const auto it = findActive(mActiveLocalScripts, localScripts);
            if (it != mActiveLocalScripts.end() && *(*it) == localScripts)
                mActiveLocalScripts.erase(it);
            if (!MWBase::Environment::get().getWorldModel()->getPtr(getId(ptr)).isEmpty())
                mEngineEvents.addToQueue(EngineEvents::OnInactive{ getId(ptr) });
        }
    }

    void LuaManager::inputEvent(const InputEvent& event)
    {
        if (!MyGUI::InputManager::getInstance().isModalAny()
            && !MWBase::Environment::get().getWindowManager()->isConsoleMode())
        {
            mInputEvents.push_back(event);
        }
        mMenuInputEvents.push_back(event);
    }

    MWBase::LuaManager::ActorControls* LuaManager::getActorControls(const MWWorld::Ptr& ptr) const
    {
        LocalScripts* localScripts = ptr.getRefData().getLuaScripts();
        if (!localScripts)
            return nullptr;
        return localScripts->getActorControls();
    }

    void LuaManager::addCustomLocalScript(const MWWorld::Ptr& ptr, int scriptId, std::string_view initData)
    {
        LocalScripts* localScripts = ptr.getRefData().getLuaScripts();
        if (!localScripts)
        {
            localScripts = createLocalScripts(ptr);
            localScripts->addAutoStartedScripts();
            if (ptr.isInCell() && MWBase::Environment::get().getWorldScene()->isCellActive(*ptr.getCell()))
            {
                localScripts->setActive(true, false);
                insertActive(mActiveLocalScripts, localScripts->getWeakPointer());
            }
        }
        localScripts->addCustomScript(scriptId, initData);
    }

    LocalScripts* LuaManager::createLocalScripts(
        const MWWorld::Ptr& ptr, std::optional<LuaUtil::ScriptIdsWithInitializationData> autoStartConf)
    {
        assert(mInitialized);
        std::shared_ptr<LocalScripts> scripts;
        const uint32_t type = getLiveCellRefType(ptr.mRef);
        if (type == ESM::REC_STAT)
            throw std::runtime_error("Lua scripts on static objects are not allowed");
        else if (type == ESM::REC_INTERNAL_PLAYER)
        {
            scripts = std::make_shared<PlayerScripts>(&mLua, LObject(getId(ptr)));
            scripts->setAutoStartConf(mConfiguration.getPlayerConf());
            for (const auto& [name, package] : mPlayerPackages)
                scripts->addPackage(name, package);
        }
        else
        {
            scripts = std::make_shared<LocalScripts>(&mLua, LObject(getId(ptr)), &mScriptTracker);
            if (!autoStartConf.has_value())
                autoStartConf = mConfiguration.getLocalConf(type, ptr.getCellRef().getRefId(), getId(ptr));
            scripts->setAutoStartConf(std::move(*autoStartConf));
            for (const auto& [name, package] : mLocalPackages)
                scripts->addPackage(name, package);
        }
        scripts->setSerializer(mLocalSerializer.get());

        MWWorld::RefData& refData = ptr.getRefData();
        refData.setLuaScripts(std::move(scripts));
        return refData.getLuaScripts();
    }

    void LuaManager::write(ESM::ESMWriter& writer, Loading::Listener& progress)
    {
        writer.startRecord(ESM::REC_LUAM);

        writer.writeHNT<double>("LUAW", MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime());
        writer.writeFormId(MWBase::Environment::get().getWorldModel()->getLastGeneratedRefNum(), true);
        mConfiguration.write(writer);
        ESM::LuaScripts globalScripts;
        mGlobalScripts.save(globalScripts);
        globalScripts.save(writer);
        mLuaEvents.save(writer);
        if (const auto lastAttackId = MWMechanics::getLastCombatAttackId(); lastAttackId != 0)
            writer.writeHNT("BAID", lastAttackId);

        writer.endRecord(ESM::REC_LUAM);
    }

    void LuaManager::readRecord(ESM::ESMReader& reader, uint32_t type)
    {
        if (type != ESM::REC_LUAM)
            throw std::runtime_error("ESM::REC_LUAM is expected");

        double simulationTime;
        reader.getHNT(simulationTime, "LUAW");
        MWBase::Environment::get().getWorld()->getTimeManager()->setSimulationTime(simulationTime);
        ESM::FormId lastGenerated = reader.getFormId(true);
        if (lastGenerated.hasContentFile())
            throw std::runtime_error("Last generated RefNum is invalid");
        MWBase::Environment::get().getWorldModel()->setLastGeneratedRefNum(lastGenerated);

        mConfiguration.read(reader);

        // TODO: don't execute scripts right away, it will be necessary in multiplayer where global storage requires
        // initialization. For now just set global storage as active slightly before it would be set by gameLoaded()
        mGlobalStorage.setActive(true);

        ESM::LuaScripts globalScripts;
        globalScripts.load(reader);
        mLua.protectedCall([&](LuaUtil::LuaView& view) {
            mLuaEvents.load(view.sol(), reader, mContentFileMapping, mGlobalLoader.get());
        });
        std::uint64_t lastAttackId = 0;
        reader.getHNOT(lastAttackId, "BAID");
        MWMechanics::restoreCombatAttackId(lastAttackId);

        mGlobalScripts.setSavedDataDeserializer(mGlobalLoader.get());
        mGlobalScripts.load(globalScripts);
        mGlobalScriptsStarted = true;
    }

    void LuaManager::saveLocalScripts(const MWWorld::Ptr& ptr, ESM::LuaScripts& data)
    {
        if (ptr.getRefData().getLuaScripts())
            ptr.getRefData().getLuaScripts()->save(data);
        else
            data.mScripts.clear();
    }

    void LuaManager::loadLocalScripts(const MWWorld::Ptr& ptr, const ESM::LuaScripts& data)
    {
        if (data.mScripts.empty())
        {
            if (ptr.getRefData().getLuaScripts())
                ptr.getRefData().setLuaScripts(nullptr);
            return;
        }

        MWBase::Environment::get().getWorldModel()->registerPtr(ptr);
        LocalScripts* scripts = createLocalScripts(ptr);

        scripts->setSerializer(mLocalSerializer.get());
        scripts->setSavedDataDeserializer(mLocalLoader.get());
        scripts->load(data);
    }

    void LuaManager::reloadAllScriptsImpl()
    {
        Log(Debug::Info) << "Reload Lua";

        LuaUi::clearGameInterface();
        LuaUi::clearMenuInterface();
        LuaUi::clearSettings();
        MWBase::Environment::get().getWindowManager()->setConsoleMode("");
        MWBase::Environment::get().getL10nManager()->dropCache();
        for (const std::string& name : mUiResourceManager.cursorNames())
            MWBase::Environment::get().getWindowManager()->removeLuaCursor(name);
        mUiResourceManager.clear();
        mLua.dropScriptCache();
        mInputActions.clear(true);
        mInputTriggers.clear(true);

        ESM::LuaScripts globalData;

        if (mGlobalScriptsStarted)
        {
            mGlobalScripts.setSavedDataDeserializer(mGlobalSerializer.get());
            mGlobalScripts.save(globalData);
            mGlobalStorage.clearTemporaryAndRemoveCallbacks();
        }

        std::unordered_map<ESM::RefNum, ESM::LuaScripts> localData;

        for (const auto& [id, ptr] : MWBase::Environment::get().getWorldModel()->getPtrRegistryView())
        {
            LocalScripts* scripts = ptr.getRefData().getLuaScripts();
            if (scripts == nullptr)
                continue;
            scripts->setSavedDataDeserializer(mLocalSerializer.get());
            ESM::LuaScripts data;
            scripts->save(data);
            localData[id] = std::move(data);
        }

        if (!mPlayer.isEmpty())
            MWBase::Environment::get().getWorld()->releaseHeldObject(mPlayer, {}, {}, 0.f, false);
        initConfiguration(true);

        mMenuScripts.removeAllScripts();

        mPlayerStorage.clearTemporaryAndRemoveCallbacks();

        mMenuScripts.addAutoStartedScripts();

        for (const auto& [id, ptr] : MWBase::Environment::get().getWorldModel()->getPtrRegistryView())
        {
            LocalScripts* scripts = ptr.getRefData().getLuaScripts();
            if (scripts == nullptr)
                continue;
            scripts->load(localData[id]);
        }

        for (const LuaUtil::ScriptsContainerWeakPtr& ptr : mActiveLocalScripts)
        {
            if (LocalScripts* scripts = asLocal(ptr))
                scripts->setActive(true);
        }

        if (mGlobalScriptsStarted)
        {
            mGlobalScripts.load(globalData);
        }
    }

    void LuaManager::handleConsoleCommand(
        const std::string& consoleMode, const std::string& command, const MWWorld::Ptr& selectedPtr)
    {
        PlayerScripts* playerScripts = nullptr;
        if (!mPlayer.isEmpty())
            playerScripts = dynamic_cast<PlayerScripts*>(mPlayer.getRefData().getLuaScripts());
        bool processed = mMenuScripts.consoleCommand(consoleMode, command);
        if (playerScripts)
        {
            sol::object selected = sol::nil;
            if (!selectedPtr.isEmpty())
                mLua.protectedCall([&](LuaUtil::LuaView& view) {
                    selected = sol::make_object(view.sol(), LObject(getId(selectedPtr)));
                });
            if (playerScripts->consoleCommand(consoleMode, command, selected))
                processed = true;
        }
        if (!processed)
            MWBase::Environment::get().getWindowManager()->printToConsole(
                "No Lua handlers for console\n", MWBase::WindowManager::sConsoleColor_Error);
    }

    LuaManager::DelayedAction::DelayedAction(LuaUtil::LuaState* state, std::function<void()> fn, std::string_view name)
        : mFn(std::move(fn))
        , mName(name)
    {
        if (Settings::lua().mLuaDebug)
            mCallerTraceback = state->debugTraceback();
    }

    void LuaManager::DelayedAction::apply() const
    {
        try
        {
            mFn();
        }
        catch (const std::exception& e)
        {
            Log(Debug::Error) << "Error in DelayedAction " << mName << ": " << e.what();

            if (mCallerTraceback.empty())
                Log(Debug::Error) << "Set 'lua debug=true' in settings.cfg to enable action tracebacks";
            else
                Log(Debug::Error) << "Caller " << mCallerTraceback;
        }
    }

    void LuaManager::addAction(std::function<void()> action, std::string_view name)
    {
        if (mApplyingDelayedActions)
            throw std::runtime_error("DelayedAction is not allowed to create another DelayedAction");
        mActionQueue.emplace_back(&mLua, std::move(action), name);
    }

    void LuaManager::addTeleportPlayerAction(std::function<void()> action)
    {
        mTeleportPlayerAction = DelayedAction(&mLua, std::move(action), "TeleportPlayer");
    }

    void LuaManager::reportStats(unsigned int frameNumber, Misc::FrameStats& stats) const
    {
        stats.setAttribute(frameNumber, "Lua UsedMemory", static_cast<double>(mLua.getTotalMemoryUsage()));
    }

    std::string LuaManager::formatResourceUsageStats() const
    {
        if (!LuaUtil::LuaState::isProfilerEnabled())
            return "Lua profiler is disabled";

        std::stringstream out;

        constexpr unsigned nameW = 50;
        constexpr int valueW = 12;

        auto outMemSize = [&](size_t bytes) {
            constexpr size_t limit = 10000;
            out << std::right << std::setw(valueW - 3);
            if (bytes < limit)
                out << bytes << " B ";
            else if (bytes < limit * 1024)
                out << (bytes / 1024) << " KB";
            else if (bytes < limit * 1024 * 1024)
                out << (bytes / (1024 * 1024)) << " MB";
            else
                out << (bytes / (1024 * 1024 * 1024)) << " GB";
        };

        const uint64_t smallAllocSize = Settings::lua().mSmallAllocMaxSize;
        out << "Total memory usage:";
        outMemSize(mLua.getTotalMemoryUsage());
        out << "\n";
        out << "LuaUtil::ScriptsContainer count: " << LuaUtil::ScriptsContainer::getInstanceCount() << "\n";
        out << "\n";
        out << "small alloc max size = " << smallAllocSize << " (section [Lua] in settings.cfg)\n";
        out << "Smaller values give more information for the profiler, but increase performance overhead.\n";
        out << "  Memory allocations <= " << smallAllocSize << " bytes:";
        outMemSize(mLua.getSmallAllocMemoryUsage());
        out << " (not tracked)\n";
        out << "  Memory allocations >  " << smallAllocSize << " bytes:";
        outMemSize(mLua.getTotalMemoryUsage() - mLua.getSmallAllocMemoryUsage());
        out << " (see the table below)\n\n";

        using Stats = LuaUtil::ScriptsContainer::ScriptStats;

        std::vector<Stats> activeStats;
        mGlobalScripts.collectStats(activeStats);
        for (const LuaUtil::ScriptsContainerWeakPtr& ptr : mActiveLocalScripts)
        {
            if (LocalScripts* scripts = asLocal(ptr))
                scripts->collectStats(activeStats);
        }

        std::vector<Stats> selectedStats;
        MWWorld::Ptr selectedPtr = MWBase::Environment::get().getWindowManager()->getConsoleSelectedObject();
        LocalScripts* selectedScripts = nullptr;
        if (!selectedPtr.isEmpty())
        {
            selectedScripts = selectedPtr.getRefData().getLuaScripts();
            if (selectedScripts)
                selectedScripts->collectStats(selectedStats);
            out << "Profiled object (selected in the in-game console): " << selectedPtr.toString() << "\n";
        }
        else
            out << "No selected object. Use the in-game console to select an object for detailed profile.\n";
        out << "\n";

        out << "Legend\n";
        out << "  ops:        Averaged number of Lua instruction per frame;\n";
        out << "  memory:     Aggregated size of Lua allocations > " << smallAllocSize << " bytes;\n";
        out << "  [all]:      Sum over all instances of each script;\n";
        out << "  [active]:   Sum over all active (i.e. currently in scene) instances of each script;\n";
        out << "  [inactive]: Sum over all inactive instances of each script;\n";
        out << "  [for selected object]: Only for the object that is selected in the console;\n";
        out << "\n";

        out << std::left;
        out << " " << std::setw(nameW + 2) << "*** Resource usage per script";
        out << std::right;
        out << std::setw(valueW) << "ops";
        out << std::setw(valueW) << "memory";
        out << std::setw(valueW) << "memory";
        out << std::setw(valueW) << "ops";
        out << std::setw(valueW) << "memory";
        out << "\n";
        out << std::left << " " << std::setw(nameW + 2) << "[name]" << std::right;
        out << std::setw(valueW) << "[all]";
        out << std::setw(valueW) << "[active]";
        out << std::setw(valueW) << "[inactive]";
        out << std::setw(valueW * 2) << "[for selected object]";
        out << "\n";

        for (size_t i = 0; i < mConfiguration.size(); ++i)
        {
            bool isGlobal = mConfiguration[i].mFlags & ESM::LuaScriptCfg::sGlobal;
            bool isMenu = mConfiguration[i].mFlags & ESM::LuaScriptCfg::sMenu;

            out << std::left;
            out << " " << std::setw(nameW) << mConfiguration[i].mScriptPath.value();
            if (mConfiguration[i].mScriptPath.value().size() > nameW)
                out << "\n " << std::setw(nameW) << ""; // if path is too long, break line
            out << std::right;
            out << std::setw(valueW) << static_cast<int64_t>(activeStats[i].mAvgInstructionCount);
            outMemSize(static_cast<size_t>(activeStats[i].mMemoryUsage));
            outMemSize(mLua.getMemoryUsageByScriptIndex(static_cast<unsigned>(i))
                - static_cast<uint64_t>(activeStats[i].mMemoryUsage));

            if (isGlobal)
                out << std::setw(valueW * 2) << "NA (global script)";
            else if (isMenu && (!selectedScripts || !selectedScripts->hasScript(static_cast<int>(i))))
                out << std::setw(valueW * 2) << "NA (menu script)";
            else if (selectedPtr.isEmpty())
                out << std::setw(valueW * 2) << "NA (not selected) ";
            else if (!selectedScripts || !selectedScripts->hasScript(static_cast<int>(i)))
                out << std::setw(valueW * 2) << "NA";
            else
            {
                out << std::setw(valueW) << static_cast<int64_t>(selectedStats[i].mAvgInstructionCount);
                outMemSize(static_cast<size_t>(selectedStats[i].mMemoryUsage));
            }
            out << "\n";
        }

        return out.str();
    }
}
