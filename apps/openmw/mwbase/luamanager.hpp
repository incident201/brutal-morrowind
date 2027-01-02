#ifndef GAME_MWBASE_LUAMANAGER_H
#define GAME_MWBASE_LUAMANAGER_H

#include <cstdint>
#include <filesystem>
#include <map>
#include <string>
#include <variant>
#include <vector>

#include <SDL_events.h>
#include <osg/Quat>
#include <osg/Vec3f>

#include <components/esm3/refnum.hpp>
#include <components/sdlutil/events.hpp>

#include "../mwmechanics/attacktype.hpp"
#include "../mwmechanics/damagesourcetype.hpp"
#include "../mwrender/animationpriority.hpp"

namespace MWMechanics
{
    struct WeaponGuardContact;
    struct MeleeSweepHitInfo;
}

namespace MWWorld
{
    class CellStore;
    class Ptr;
}

namespace Loading
{
    class Listener;
}

namespace ESM
{
    class ESMReader;
    class ESMWriter;
    class RefId;
    struct LuaScripts;
    struct DialInfo;
    struct Dialogue;
    struct IndexedENAMstruct;
}

namespace LuaUtil
{
    namespace InputAction
    {
        class Registry;
    }
}

namespace osg
{
    class Vec3f;
}

namespace MWBase
{
    // \brief LuaManager is the central interface through which the engine invokes lua scripts.
    //
    // The native side invokes functions on this interface, which queues events to be handled by the
    // scripts in the lua thread. Synchronous calls are not possible.
    //
    // The main implementation is in apps/openmw/mwlua/luamanagerimp.cpp.
    // Lua logic in general lives under apps/openmw/mwlua and this interface is
    // the main way for the rest of the engine to interact with the logic there.
    class LuaManager
    {
    public:
        virtual ~LuaManager() = default;

        virtual void contentFilesLoaded() = 0;
        virtual void newGameStarted() = 0;
        virtual void gameLoaded() = 0;
        virtual void gameEnded() = 0;
        virtual void noGame() = 0;
        virtual void objectAddedToScene(const MWWorld::Ptr& ptr) = 0;
        virtual void objectRemovedFromScene(const MWWorld::Ptr& ptr) = 0;
        virtual void objectTeleported(const MWWorld::Ptr& ptr) = 0;
        virtual void itemConsumed(const MWWorld::Ptr& consumable, const MWWorld::Ptr& actor) = 0;
        virtual void objectDropped(const MWWorld::Ptr& object, const MWWorld::Ptr& actor, const osg::Vec3f& position,
            const osg::Quat& rotation)
            = 0;
        virtual void objectPlaced(const MWWorld::Ptr& object, const MWWorld::Ptr& actor, const osg::Vec3f& position,
            const osg::Quat& rotation)
            = 0;
        virtual void objectActivated(const MWWorld::Ptr& object, const MWWorld::Ptr& actor) = 0;
        virtual void useItem(const MWWorld::Ptr& object, const MWWorld::Ptr& actor, bool force) = 0;
        virtual void animationTextKey(const MWWorld::Ptr& actor, const std::string& key) = 0;
        virtual void playAnimation(const MWWorld::Ptr& object, const std::string& groupname,
            const MWRender::AnimPriority& priority, int blendMask, bool autodisable, float speedmult,
            std::string_view start, std::string_view stop, float startpoint, uint32_t loops, bool loopfallback)
            = 0;
        virtual void animationEnded(const MWWorld::Ptr& actor, std::string_view groupname, float time, float completion,
            std::string_view startKey, std::string_view stopKey)
            = 0;
        virtual void jailTimeServed(const MWWorld::Ptr& actor, int days) = 0;
        virtual void skillLevelUp(const MWWorld::Ptr& actor, ESM::RefId skillId, std::string_view source) = 0;
        virtual void skillUse(const MWWorld::Ptr& actor, ESM::RefId skillId, int useType, float scale) = 0;
        virtual void onHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, const MWWorld::Ptr& weapon,
            const MWWorld::Ptr& ammo, int attackType, float attackStrength, float attackWindUp, float damage, bool isHealth,
            const osg::Vec3f& hitPos, bool successful, MWMechanics::DamageSourceType, uint64_t brutalAttackId = 0,
            bool brutalPowered = false, bool brutalBlocked = false, int contactPart = -1,
            bool brutalGroundFinisher = false, const osg::Vec3f* contactNormal = nullptr, bool brutalCharged = false,
            bool brutalOnStrikeMagic = false, bool brutalNativeImpactSound = false,
            const MWMechanics::WeaponGuardContact* guard = nullptr, const osg::Vec3f* flightDirection = nullptr,
            bool brutalPoweredResisted = false, const MWMechanics::MeleeSweepHitInfo* sweepInfo = nullptr) = 0;
        virtual void meleeResolved(const MWWorld::Ptr& attacker, const MWWorld::Ptr& victim, const MWWorld::Ptr& weapon,
            uint64_t attackId, const std::string& token, bool powered, bool successful, bool blocked,
            float damage, float strength, const osg::Vec3f& hitPos, bool disarmed = false) = 0;
        virtual void adrenalineInterrupted(
            const MWWorld::Ptr& player, const MWWorld::Ptr& defender, float penalty) {}
        virtual void adrenalineClashStart(const MWWorld::Ptr& player, const MWWorld::Ptr& target, uint64_t clashId,
            float factor = 0.10f, float duration = 3.2f) {}
        virtual void adrenalineClashEnd(const MWWorld::Ptr& player, uint64_t clashId, std::string_view reason) {}
        virtual void storeNpcBloodDecals(const MWWorld::Ptr& actor, const std::string& data) = 0;

        virtual void swordClinchResolved(const MWWorld::Ptr& player, const MWWorld::Ptr& opponent,
            uint64_t id, std::string_view result, std::string_view reason, int clicks, int requiredClicks) = 0;
        virtual void actorExternalImpact(const MWWorld::Ptr& actor, const MWWorld::Ptr& hitObject,
            const osg::Vec3f& position, const osg::Vec3f& normal, float speed) = 0;
        // A kick sent a living NPC over a ledge into a ragdoll; the kicker receives BrutalKickRagdoll.
        virtual void npcKickRagdoll(const MWWorld::Ptr& attacker, const MWWorld::Ptr& target) = 0;
        virtual void playerKickActorHit(const MWWorld::Ptr& player, const MWWorld::Ptr& target,
            const osg::Vec3f& hitPos, const osg::Vec3f& velocity, float healthDamage, float fatigueDamage,
            bool superKick, bool alreadyRagdolled) {}
        virtual void playerKickRagdollHit(const MWWorld::Ptr& corpse, bool head, const osg::Vec3f& hitPos,
            const osg::Vec3f& direction, std::size_t part) {}
        virtual void playerKickResolved(const MWWorld::Ptr& player, std::string_view result,
            const MWWorld::Ptr& target, const osg::Vec3f& hitPos, const osg::Vec3f& direction,
            std::uint64_t superKickId, bool superKickAccepted, bool head, bool secondary = false) {}
        virtual void corpseMeleeHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& corpse,
            const MWWorld::Ptr& weapon, std::string_view attackType, bool charged, bool weak,
            const osg::Vec3f& hitPos, const osg::Vec3f& direction, int contactPart,
            const MWMechanics::MeleeSweepHitInfo* sweepInfo, unsigned allowedZoneMask, unsigned fallbackZone) = 0;
        virtual void playerAdrenalineKill(const MWWorld::Ptr& target, bool groundFinisher) = 0;
        virtual void missileLanded(const MWWorld::Ptr& caster, const MWWorld::Ptr& target, const MWWorld::Ptr& item,
            const ESM::RefId& missile, std::string_view outcome, std::string_view material, const osg::Vec3f& position)
            = 0;
        virtual void projectileFinisher(const MWWorld::Ptr& player, const MWWorld::Ptr& target, std::uint64_t attackId,
            std::string_view phase, std::string_view token = {}) = 0;
        virtual void adrenalineFinisherConfirmed(const MWWorld::Ptr& player, const MWWorld::Ptr& target,
            const MWWorld::Ptr& weapon, std::uint64_t attackId, float healthDamage) {}
        virtual void objectThrowResolved(const MWWorld::Ptr& player, std::uint64_t throwId, bool released) = 0;
        virtual void objectGripLost(const MWWorld::Ptr& player, const MWWorld::Ptr& item) = 0;
        virtual void bookTakeApproved(const MWWorld::Ptr& player, const MWWorld::Ptr& book) {}
        virtual void perfectShieldBlock(
            const MWWorld::Ptr& defender, const MWWorld::Ptr& attacker, std::uint64_t attackId) = 0;
        virtual void thrownObjectHit(const MWWorld::Ptr& attacker, const MWWorld::Ptr& item,
            const MWWorld::Ptr& victim, const osg::Vec3f& hitPos, const osg::Vec3f& normal,
            const osg::Vec3f& velocity, float mass, bool adrenaline, bool headHit, bool knockedDown,
            std::string_view reaction, float damage, bool thrown = true) = 0;
        virtual void dynamicObjectImpact(const MWWorld::Ptr& player, const MWWorld::Ptr& item,
            const osg::Vec3f& position, const osg::Vec3f& normal, float speed) = 0;
        virtual void exteriorCreated(MWWorld::CellStore& cell) = 0;
        virtual void actorDied(const MWWorld::Ptr& actor) = 0;
        virtual void onDialogueResponse(
            const MWWorld::Ptr& actor, const ESM::DialInfo& info, const ESM::Dialogue& record)
            = 0;
        virtual void questUpdated(const ESM::RefId& questId, int stage) = 0;
        // `arg` is either forwarded from MWGui::pushGuiMode or empty
        virtual void uiModeChanged(const MWWorld::Ptr& arg) = 0;
        virtual void viewportResized(int width, int height) = 0;
        virtual void savePermanentStorage(const std::filesystem::path& userConfigPath) = 0;
        virtual void applyMagicEffects(ESM::RefId id, const MWWorld::Ptr& caster, ESM::RefNum item,
            const MWWorld::Ptr& target, const std::vector<ESM::IndexedENAMstruct>& effects, bool ignoreReflect,
            bool ignoreSpellAbsorption, bool stackable, bool isReflect)
            = 0;
        virtual void magicProjectileHit(ESM::RefId spellId, const MWWorld::Ptr& caster, ESM::RefNum item,
            const MWWorld::Ptr& victim, const osg::Vec3f& position, const osg::Vec3f& normal)
            = 0;
        // TODO: notify LuaManager about other events
        // virtual void objectOnHit(const MWWorld::Ptr &ptr, float damage, bool ishealth, const MWWorld::Ptr &object,
        //                          const MWWorld::Ptr &attacker, const osg::Vec3f &hitPosition, bool successful,
        //                          DamageSourceType sourceType) = 0;

        struct InputEvent
        {
            struct WheelChange
            {
                int x;
                int y;
            };

            enum
            {
                KeyPressed,
                KeyReleased,
                ControllerPressed,
                ControllerReleased,
                Action,
                TouchPressed,
                TouchReleased,
                TouchMoved,
                MouseButtonPressed,
                MouseButtonReleased,
                MouseWheel,
            } mType;
            std::variant<SDL_Keysym, int, SDLUtil::TouchEvent, WheelChange> mValue;
        };
        virtual void inputEvent(const InputEvent& event) = 0;

        struct ActorControls
        {
            bool mDisableAI = false;
            bool mChanged = false;
            // Set by external-AI compatibility bridges (e.g. Mercy: CAO) during non-fighting
            // routines (warning, surrender, retreat, hiding, custom spellcasting) so Brutal's
            // tactical overlay stays dormant and does not interrupt them.
            bool mBrutalExternalAiSuppress = false;
            // Set while an external Lua AI (e.g. Mercy: CAO) owns retreat/surrender decisions,
            // preventing native mBrutalNpcFlee from firing during brief vanilla fallback windows.
            bool mBrutalExternalAiManaged = false;
            // Set during external AI pick-only windows (e.g. Mercy's 0.4s Magic Window) so native
            // AiCombat does not launch dodges, pickups or special attacks while picking a spell.
            bool mBrutalExternalAiBlockNative = false;
            // Set by the compatibility bridge when an external AI/tactics mod (e.g. Take Cover,
            // Fair Care) is active on this actor so _onBrutalExternalAiUpdated runs after mod scripts.
            bool mBrutalExternalAiObserve = false;
            bool mBrutalTakeCover = false;
            bool mBrutalExternalRanged = false;

            bool mJump = false;
            bool mRun = false;
            bool mSneak = false;
            float mMovement = 0;
            float mSideMovement = 0;
            float mPitchChange = 0;
            float mYawChange = 0;
            MWMechanics::AttackType mUse = MWMechanics::AttackType::NoAttack;
        };

        virtual ActorControls* getActorControls(const MWWorld::Ptr&) const = 0;

        virtual void clear() = 0;
        virtual void setupPlayer(const MWWorld::Ptr&) = 0;

        // Saving
        size_t countSavedGameRecords() const { return 1; }
        virtual void write(ESM::ESMWriter& writer, Loading::Listener& progress) = 0;
        virtual void saveLocalScripts(const MWWorld::Ptr& ptr, ESM::LuaScripts& data) = 0;

        // Must be called before save, otherwise the world can be saved in an inconsistent state.
        virtual void applyDelayedActions() = 0;

        // Loading from a save
        virtual void readRecord(ESM::ESMReader& reader, uint32_t type) = 0;
        virtual void loadLocalScripts(const MWWorld::Ptr& ptr, const ESM::LuaScripts& data) = 0;

        // Should be called before loading. The map is used to fix refnums if the order of content files was changed.
        virtual void setContentFileMapping(const std::map<int, int>&) = 0;

        // Drops script cache and reloads all scripts. Calls `onSave` and `onLoad` for every script.
        virtual void reloadAllScripts() = 0;

        virtual void handleConsoleCommand(
            const std::string& consoleMode, const std::string& command, const MWWorld::Ptr& selectedPtr)
            = 0;

        virtual std::string formatResourceUsageStats() const = 0;
    };

}

#endif // GAME_MWBASE_LUAMANAGER_H
