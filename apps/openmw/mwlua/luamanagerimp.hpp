#ifndef MWLUA_LUAMANAGERIMP_H
#define MWLUA_LUAMANAGERIMP_H

#include <filesystem>
#include <map>
#include <set>

#include <components/lua/inputactions.hpp>
#include <components/lua/luastate.hpp>
#include <components/lua/scripttracker.hpp>
#include <components/lua/storage.hpp>
#include <components/lua_ui/resources.hpp>
#include <components/misc/color.hpp>

#include "../mwbase/luamanager.hpp"
#include "../mwbase/windowmanager.hpp"

#include "engineevents.hpp"
#include "globalscripts.hpp"
#include "loadscripts.hpp"
#include "localscripts.hpp"
#include "luaevents.hpp"
#include "menuscripts.hpp"
#include "object.hpp"
#include "objectlists.hpp"

namespace Misc
{
    class FrameStats;
}

namespace MWLua
{
    // \brief LuaManager is the central interface through which the engine invokes lua scripts.
    //
    // This class implements the interface defined in MWBase::LuaManager.
    // In addition to the interface, this class exposes lower level interaction between the engine
    // and the lua world.
    class LuaManager : public MWBase::LuaManager
    {
    public:
        LuaManager(const VFS::Manager* vfs, const std::filesystem::path& libsDir);
        LuaManager(const LuaManager&) = delete;
        LuaManager(LuaManager&&) = delete;
        ~LuaManager();

        // Called by engine.cpp as part of content file loading
        void initPreLoad();
        void contentFilesLoaded() override;
        void initPostLoad();

        void loadPermanentStorage(const std::filesystem::path& userConfigPath);
        void savePermanentStorage(const std::filesystem::path& userConfigPath) override;

        // \brief Executes lua handlers. Defaults to running in parallel with OSG Cull.
        //
        // The OSG Cull is expensive enough that we have "free" time to
        // execute Lua by running it in parallel. The Cull also does
        // not modify the game state, meaning we can safely read state from Lua
        // despite the concurrency. Only modifying the parts of the game state
        // that affect the scene graph is forbidden. Such modifications must
        // be queued for execution in synchronizedUpdate().
        // The parallelism can be turned off in the settings.
        void update();

        // \brief Performs one incremental garbage collection step.
        //
        // Returns true if the step finished a collection cycle. Touches the Lua state:
        // never run concurrently with anything else that does.
        bool gcStep(int steps);

        // \brief Executes latency-critical and scene graph related Lua logic.
        //
        // Called by engine.cpp from the main thread between InputManager and MechanicsManager updates.
        // Can use the scene graph and applies the actions queued during update()
        void synchronizedUpdate();

        // Normally it is called by `synchronizedUpdate` every frame.
        // Additionally must be called before making a save to ensure that there are no pending delayed
        // actions and the world is in a consistent state.
        void applyDelayedActions() override;
        void beginPostLoadRecovery();
        void clearPostLoadRecovery();

        // Available everywhere through the MWBase::LuaManager interface.
        // LuaManager queues these events and propagates to scripts on the next `update` call.
        void newGameStarted() override;
        void gameLoaded() override;
        void gameEnded() override;
        void noGame() override;
        void objectAddedToScene(const MWWorld::Ptr& ptr) override;
        void objectRemovedFromScene(const MWWorld::Ptr& ptr) override;
        void inputEvent(const InputEvent& event) override;
        void itemConsumed(const MWWorld::Ptr& consumable, const MWWorld::Ptr& actor) override
        {
            mEngineEvents.addToQueue(EngineEvents::OnConsume{ getId(actor), getId(consumable) });
        }
        void objectActivated(const MWWorld::Ptr& object, const MWWorld::Ptr& actor) override
        {
            mEngineEvents.addToQueue(EngineEvents::OnActivate{ getId(actor), getId(object) });
        }
        void useItem(const MWWorld::Ptr& object, const MWWorld::Ptr& actor, bool force) override;
        void objectDropped(const MWWorld::Ptr& object, const MWWorld::Ptr& actor, const osg::Vec3f& position,
            const osg::Quat& rotation) override;
        void objectPlaced(const MWWorld::Ptr& object, const MWWorld::Ptr& actor, const osg::Vec3f& position,
            const osg::Quat& rotation) override;
        void animationTextKey(const MWWorld::Ptr& actor, const std::string& key) override;
        void playAnimation(const MWWorld::Ptr& actor, const std::string& groupname,
            const MWRender::AnimPriority& priority, int blendMask, bool autodisable, float speedmult,
            std::string_view start, std::string_view stop, float startpoint, uint32_t loops,
            bool loopfallback) override;
        void animationEnded(const MWWorld::Ptr& actor, std::string_view groupname, float time, float completion,
            std::string_view startKey, std::string_view stopKey) override;
        void skillUse(const MWWorld::Ptr& actor, ESM::RefId skillId, int useType, float scale) override;
        void skillLevelUp(const MWWorld::Ptr& actor, ESM::RefId skillId, std::string_view source) override;
        void jailTimeServed(const MWWorld::Ptr& actor, int days) override;
        void onHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, const MWWorld::Ptr& weapon,
            const MWWorld::Ptr& ammo, int attackType, float attackStrength, float attackWindUp, float damage, bool isHealth,
            const osg::Vec3f& hitPos, bool successful, MWMechanics::DamageSourceType sourceType,
            uint64_t brutalAttackId = 0, bool brutalPowered = false, bool brutalBlocked = false, int contactPart = -1,
            bool brutalGroundFinisher = false, const osg::Vec3f* contactNormal = nullptr, bool brutalCharged = false,
            bool brutalOnStrikeMagic = false, bool brutalNativeImpactSound = false,
            const MWMechanics::WeaponGuardContact* guard = nullptr, const osg::Vec3f* flightDirection = nullptr,
            bool brutalPoweredResisted = false, const MWMechanics::MeleeSweepHitInfo* sweepInfo = nullptr) override;
        void storeNpcBloodDecals(const MWWorld::Ptr& actor, const std::string& data) override;
        void meleeResolved(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, const MWWorld::Ptr& weapon,
            uint64_t attackId, const std::string& token, bool powered, bool successful, bool blocked,
            float damage, float strength, const osg::Vec3f& hitPos, bool disarmed = false) override;
        void adrenalineInterrupted(
            const MWWorld::Ptr& player, const MWWorld::Ptr& defender, float penalty) override;
        void adrenalineClashStart(const MWWorld::Ptr& player, const MWWorld::Ptr& target, uint64_t clashId,
            float factor = 0.10f, float duration = 3.2f) override;
        void adrenalineClashEnd(const MWWorld::Ptr& player, uint64_t clashId, std::string_view reason) override;
        void swordClinchResolved(const MWWorld::Ptr& player, const MWWorld::Ptr& opponent,
            uint64_t id, std::string_view result, std::string_view reason, int clicks, int requiredClicks) override;
        void actorExternalImpact(const MWWorld::Ptr& actor, const MWWorld::Ptr& hitObject,
            const osg::Vec3f& position, const osg::Vec3f& normal, float speed) override;
        void npcKickRagdoll(const MWWorld::Ptr& attacker, const MWWorld::Ptr& target) override;
        void playerKickActorHit(const MWWorld::Ptr& player, const MWWorld::Ptr& target,
            const osg::Vec3f& hitPos, const osg::Vec3f& velocity, float healthDamage, float fatigueDamage,
            bool superKick, bool alreadyRagdolled) override;
        void playerKickRagdollHit(const MWWorld::Ptr& corpse, bool head, const osg::Vec3f& hitPos,
            const osg::Vec3f& direction, std::size_t part) override;
        void playerKickResolved(const MWWorld::Ptr& player, std::string_view result,
            const MWWorld::Ptr& target, const osg::Vec3f& hitPos, const osg::Vec3f& direction,
            std::uint64_t superKickId, bool superKickAccepted, bool head, bool secondary = false) override;
        void corpseMeleeHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& corpse,
            const MWWorld::Ptr& weapon, std::string_view attackType, bool charged, bool weak,
            const osg::Vec3f& hitPos, const osg::Vec3f& direction, int contactPart,
            const MWMechanics::MeleeSweepHitInfo* sweepInfo, unsigned allowedZoneMask, unsigned fallbackZone) override;
        void playerAdrenalineKill(const MWWorld::Ptr& target, bool groundFinisher) override;
        void missileLanded(const MWWorld::Ptr& caster, const MWWorld::Ptr& target, const MWWorld::Ptr& item,
            const ESM::RefId& missile, std::string_view outcome, std::string_view material,
            const osg::Vec3f& position) override;
        void projectileFinisher(const MWWorld::Ptr& player, const MWWorld::Ptr& target, std::uint64_t attackId,
            std::string_view phase, std::string_view token) override;
        void adrenalineFinisherConfirmed(const MWWorld::Ptr& player, const MWWorld::Ptr& target,
            const MWWorld::Ptr& weapon, std::uint64_t attackId, float healthDamage) override;
        void objectThrowResolved(const MWWorld::Ptr& player, std::uint64_t throwId, bool released) override;
        void objectGripLost(const MWWorld::Ptr& player, const MWWorld::Ptr& item) override;
        void bookTakeApproved(const MWWorld::Ptr& player, const MWWorld::Ptr& book) override;
        void perfectShieldBlock(
            const MWWorld::Ptr& defender, const MWWorld::Ptr& attacker, std::uint64_t attackId) override;
        void thrownObjectHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& item,
            const MWWorld::Ptr& victim, const osg::Vec3f& hitPos, const osg::Vec3f& normal,
            const osg::Vec3f& velocity, float mass, bool adrenaline, bool headHit, bool knockedDown,
            std::string_view reaction, float damage, bool thrown = true) override;
        void dynamicObjectImpact(const MWWorld::Ptr& player, const MWWorld::Ptr& item,
            const osg::Vec3f& position, const osg::Vec3f& normal, float speed) override;
        void exteriorCreated(MWWorld::CellStore& cell) override
        {
            mEngineEvents.addToQueue(EngineEvents::OnNewExterior{ cell });
        }
        void objectTeleported(const MWWorld::Ptr& ptr) override;
        void questUpdated(const ESM::RefId& questId, int stage) override;
        void uiModeChanged(const MWWorld::Ptr& arg) override;
        void viewportResized(int width, int height) override;
        void actorDied(const MWWorld::Ptr& actor) override;
        void onDialogueResponse(
            const MWWorld::Ptr& actor, const ESM::DialInfo& info, const ESM::Dialogue& record) override;
        void applyMagicEffects(ESM::RefId id, const MWWorld::Ptr& caster, ESM::RefNum item, const MWWorld::Ptr& target,
            const std::vector<ESM::IndexedENAMstruct>& effects, bool ignoreReflect, bool ignoreSpellAbsorption,
            bool stackable, bool isReflect) override;
        void magicProjectileHit(ESM::RefId spellId, const MWWorld::Ptr& caster, ESM::RefNum item,
            const MWWorld::Ptr& victim, const osg::Vec3f& position, const osg::Vec3f& normal) override;

        MWBase::LuaManager::ActorControls* getActorControls(const MWWorld::Ptr&) const override;

        void clear() override; // should be called before loading game or starting a new game to reset internal state.
        void setupPlayer(const MWWorld::Ptr& ptr) override; // Should be called once after each "clear".

        // Used only in Lua bindings
        void addCustomLocalScript(const MWWorld::Ptr&, int scriptId, std::string_view initData);
        void addUIMessage(
            std::string_view message, MWGui::ShowInDialogueMode mode = MWGui::ShowInDialogueMode_IfPossible)
        {
            mUIMessages.emplace_back(message, mode);
        }
        void addInGameConsoleMessage(const std::string& msg, const Misc::Color& color)
        {
            mInGameConsoleMessages.push_back({ msg, color });
        }

        // Some changes to the game world can not be done from the scripting thread (because it runs in parallel with
        // OSG Cull), so we need to queue it and apply from the main thread.
        void addAction(std::function<void()> action, std::string_view name = {});
        void addTeleportPlayerAction(std::function<void()> action);

        // Saving
        void write(ESM::ESMWriter& writer, Loading::Listener& progress) override;
        void saveLocalScripts(const MWWorld::Ptr& ptr, ESM::LuaScripts& data) override;

        // Loading from a save
        void readRecord(ESM::ESMReader& reader, uint32_t type) override;
        void loadLocalScripts(const MWWorld::Ptr& ptr, const ESM::LuaScripts& data) override;
        void setContentFileMapping(const std::map<int, int>& mapping) override { mContentFileMapping = mapping; }

        // A Lua-only script reload reads freshly serialized data in the current plugin order.
        const std::map<int, int>* getGlobalSaveFileMapping() const
        {
            return mGlobalScripts.getSavedDataDeserializer() == mGlobalLoader.get() ? &mContentFileMapping : nullptr;
        }

        // At the end of the next `synchronizedUpdate` drops script cache and reloads all scripts.
        // Calls `onSave` and `onLoad` for every script.
        void reloadAllScripts() override { mReloadAllScriptsRequested = true; }

        void handleConsoleCommand(
            const std::string& consoleMode, const std::string& command, const MWWorld::Ptr& selectedPtr) override;

        // Used to call Lua callbacks from C++
        void queueCallback(LuaUtil::Callback callback, sol::main_object arg)
        {
            mQueuedCallbacks.push_back({ std::move(callback), std::move(arg) });
        }

        // Wraps Lua callback into an std::function.
        // NOTE: Resulted function is not thread safe. Can not be used while LuaManager::update() or
        //       any other Lua-related function is running.
        template <class Arg>
        std::function<void(Arg)> wrapLuaCallback(const LuaUtil::Callback& c)
        {
            return [this, c](Arg arg) {
                this->queueCallback(c, sol::main_object(this->mLua.unsafeState(), sol::in_place, arg));
            };
        }

        LuaUi::ResourceManager* uiResourceManager() { return &mUiResourceManager; }

        bool isProcessingInputEvents() const { return mProcessingInputEvents; }
        bool isRunningUpdate() const { return mRunningUpdate; }

        void reportStats(unsigned int frameNumber, Misc::FrameStats& stats) const;
        std::string formatResourceUsageStats() const override;

        LuaUtil::InputAction::Registry& inputActions() { return mInputActions; }
        LuaUtil::InputTrigger::Registry& inputTriggers() { return mInputTriggers; }

        void sendLocalEvent(
            const MWWorld::Ptr& target, const std::string& name, const std::optional<sol::table>& data = std::nullopt);

        bool isSynchronizedUpdateRunning() const { return mRunningSynchronizedUpdates; }

    private:
        void initConfiguration(bool reload);
        LocalScripts* createLocalScripts(const MWWorld::Ptr& ptr,
            std::optional<LuaUtil::ScriptIdsWithInitializationData> autoStartConf = std::nullopt);
        void reloadAllScriptsImpl();
        void synchronizedUpdateUnsafe();

        bool mInitialized = false;
        bool mGlobalScriptsStarted = false;
        bool mProcessingInputEvents = false;
        bool mRunningUpdate = false;
        bool mApplyingDelayedActions = false;
        bool mNewGameStarted = false;
        bool mReloadAllScriptsRequested = false;
        bool mRunningSynchronizedUpdates = false;
        bool mPostLoadRecoveryActive = false;
        unsigned mPostLoadDiscarded = 0;
        unsigned mPostLoadScriptErrors = 0;
        LuaUtil::ScriptsConfiguration mConfiguration;
        LuaUtil::LuaState mLua;
        LuaUi::ResourceManager mUiResourceManager;
        std::map<std::string, sol::object> mLocalPackages;
        std::map<std::string, sol::object> mPlayerPackages;

        LoadScripts mLoadScripts{ &mLua };
        MenuScripts mMenuScripts{ &mLua };
        GlobalScripts mGlobalScripts{ &mLua };
        // Walked four times a frame, inserted into rarely, so a sorted vector beats a set here.
        // Sorted by container address; a duplicate would dispatch its handlers twice.
        std::vector<LuaUtil::ScriptsContainerWeakPtr> mActiveLocalScripts;
        std::vector<LuaUtil::ScriptsContainerWeakPtr> mQueuedAutoStartedScripts;
        ObjectLists mObjectLists;

        MWWorld::Ptr mPlayer;

        LuaEvents mLuaEvents{ mGlobalScripts, mMenuScripts };
        EngineEvents mEngineEvents{ mGlobalScripts };
        std::vector<MWBase::LuaManager::InputEvent> mInputEvents;
        std::vector<MWBase::LuaManager::InputEvent> mMenuInputEvents;

        std::unique_ptr<LuaUtil::UserdataSerializer> mGlobalSerializer;
        std::unique_ptr<LuaUtil::UserdataSerializer> mLocalSerializer;

        std::map<int, int> mContentFileMapping;
        std::unique_ptr<LuaUtil::UserdataSerializer> mGlobalLoader;
        std::unique_ptr<LuaUtil::UserdataSerializer> mLocalLoader;

        struct CallbackWithData
        {
            LuaUtil::Callback mCallback;
            sol::main_object mArg;
        };
        std::vector<CallbackWithData> mQueuedCallbacks;

        // Queued actions that should be done in main thread. Processed by applyQueuedChanges().
        class DelayedAction
        {
        public:
            DelayedAction(LuaUtil::LuaState* state, std::function<void()> fn, std::string_view name);
            void apply() const;

        private:
            std::string mCallerTraceback;
            std::function<void()> mFn;
            std::string mName;
        };
        std::vector<DelayedAction> mActionQueue;
        std::optional<DelayedAction> mTeleportPlayerAction;
        std::vector<std::pair<std::string, MWGui::ShowInDialogueMode>> mUIMessages;
        std::vector<std::pair<std::string, Misc::Color>> mInGameConsoleMessages;
        std::optional<ObjectId> mDelayedUiModeChangedArg;

        LuaUtil::LuaStorage mGlobalStorage;
        LuaUtil::LuaStorage mPlayerStorage;

        LuaUtil::InputAction::Registry mInputActions;
        LuaUtil::InputTrigger::Registry mInputTriggers;

        LuaUtil::ScriptTracker mScriptTracker;
    };

}

#endif // MWLUA_LUAMANAGERIMP_H
