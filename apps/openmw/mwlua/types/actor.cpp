#include "../../mwphysics/creaturerig.hpp"
#include "../../mwphysics/playerkinetics.hpp"
#include "../../mwphysics/ragdoll.hpp"
#include "types.hpp"
#include <limits>

#include <array>
#include <cmath>
#include <mutex>
#include <optional>
#include <string_view>
#include <unordered_map>
#include <variant>
#include <components/esm3/loadarmo.hpp>
#include <components/esm3/loadweap.hpp>

#include <components/detournavigator/agentbounds.hpp>
#include <components/lua/luastate.hpp>
#include <components/misc/finitevalues.hpp>
#include <components/misc/rng.hpp>
#include <components/sceneutil/positionattitudetransform.hpp>
#include <components/settings/values.hpp>

#include "apps/openmw/mwbase/dialoguemanager.hpp"
#include "apps/openmw/mwbase/environment.hpp"
#include "apps/openmw/mwbase/mechanicsmanager.hpp"
#include "apps/openmw/mwbase/windowmanager.hpp"
#include "apps/openmw/mwbase/world.hpp"
#include "apps/openmw/mwmechanics/actorutil.hpp"
#include "apps/openmw/mwmechanics/brutaloptions.hpp"
#include "apps/openmw/mwmechanics/combat.hpp"
#include "apps/openmw/mwmechanics/difficultyscaling.hpp"
#include "apps/openmw/mwmechanics/weapontype.hpp"
#include "apps/openmw/mwmechanics/creaturestats.hpp"
#include "apps/openmw/mwmechanics/drawstate.hpp"
#include "apps/openmw/mwmechanics/npcstats.hpp"
#include "apps/openmw/mwphysics/raycasting.hpp"
#include "apps/openmw/mwrender/animation.hpp"
#include "apps/openmw/mwrender/brutalblood.hpp"
#include "apps/openmw/mwrender/camera.hpp"
#include "apps/openmw/mwrender/npcanimation.hpp"
#include "apps/openmw/mwrender/npcblood.hpp"
#include "apps/openmw/mwrender/vismask.hpp"
#include "apps/openmw/mwworld/class.hpp"
#include "apps/openmw/mwworld/player.hpp"
#include "apps/openmw/mwworld/datetimemanager.hpp"
#include "apps/openmw/mwworld/inventorystore.hpp"
#include "apps/openmw/mwworld/worldmodel.hpp"

#include "../localscripts.hpp"
#include "../luamanagerimp.hpp"
#include "../magicbindings.hpp"
#include "../stats.hpp"

namespace MWLua
{
    using EquipmentItem = std::variant<std::string, ObjectId>;
    using Equipment = std::map<int, EquipmentItem>;
    static constexpr int sAnySlot = -1;

    namespace
    {
        enum class BrutalOption : std::size_t
        {
            Enabled,
            DualWield,
            AdrenalineHud,
            ClassicFirstPerson,
            ClassicNpcAnimations,
            FirstPersonBody,
            FirstPersonIdleHands,
            Dismemberment,
            NpcCombatTweaks,
            GuaranteedHits,
            Ragdoll,
            PlayerDeathScene,
            DamageFlash,
            LowHealthVignette,
            GroundFinisher,
            Backstab,
            RagdollEnhancements,
            NpcStandup,
            RagdollSoftStops,
            RagdollNeutralPose,
            RagdollLimbResponse,
            RagdollSelfCollision,
            DynamicProps,
            EquipmentPhysics,
            CompanionWeaponDrop,
            MeleeGeometry,
            MeleeSweepDebug,
            ImpactEffects,
            BloodDecals,
            WeaponBlood,
            WorldBlood,
            KineticMovement,
            ActiveBlocking,
            SwordParry,
            ComboAttacks,
            NpcStagger,
            HitPose,
            HitRecovery,
            WoundedNpcs,
            NpcFlee,
            NpcWeaponPickup,
            Stamina,
            StaminaRegen,
            StaminaCombat,
            StaminaSprint,
            StaminaVanillaMovement,
            WallBounce,
            ControlsEnabled,
            Slide,
            Clinch,
            FastAttacks,
            CombatSounds,
            HeroVoice,
            DeathVoiceInterrupt,
            BloodEffects,
            SparkEffects,
            KickAlwaysRagdoll,
            SwapSideAttacks,
            ObjectGrab,
            Count
        };

        struct BrutalOptionDescriptor
        {
            BrutalOption id;
            std::string_view name;
            bool (*readRaw)(const Settings::GameCategory&);
        };

        constexpr std::array<BrutalOptionDescriptor, static_cast<std::size_t>(BrutalOption::Count)>
            kBrutalOptionDescriptors = { {
                { BrutalOption::Enabled, "enabled", [](const Settings::GameCategory& g) -> bool { return g.mBrutalEnabled; } },
                { BrutalOption::DualWield, "dualWield", [](const Settings::GameCategory&) -> bool { return MWMechanics::sBrutalDualWield; } },
                { BrutalOption::AdrenalineHud, "adrenalineHud", [](const Settings::GameCategory& g) -> bool { return g.mBrutalAdrenalineHud; } },
                { BrutalOption::ClassicFirstPerson, "classicFirstPerson", [](const Settings::GameCategory& g) -> bool { return g.mBrutalClassicFirstPerson; } },
                { BrutalOption::ClassicNpcAnimations, "classicNpcAnimations", [](const Settings::GameCategory& g) -> bool { return g.mBrutalClassicNpcAnimations; } },
                { BrutalOption::FirstPersonBody, "firstPersonBody", [](const Settings::GameCategory& g) -> bool { return g.mBrutalFirstPersonBody; } },
                { BrutalOption::FirstPersonIdleHands, "firstPersonIdleHands", [](const Settings::GameCategory& g) -> bool { return g.mBrutalFirstPersonIdleHands; } },
                { BrutalOption::Dismemberment, "dismemberment", [](const Settings::GameCategory& g) -> bool { return g.mBrutalDismemberment; } },
                { BrutalOption::NpcCombatTweaks, "npcCombatTweaks", [](const Settings::GameCategory& g) -> bool { return g.mDarkMessiahNpcCombat; } },
                { BrutalOption::GuaranteedHits, "guaranteedHits", [](const Settings::GameCategory& g) -> bool { return g.mMeleeContactAlwaysHits; } },
                { BrutalOption::Ragdoll, "ragdoll", [](const Settings::GameCategory& g) -> bool { return g.mBrutalRagdoll; } },
                { BrutalOption::PlayerDeathScene, "playerDeathScene", [](const Settings::GameCategory& g) -> bool { return g.mBrutalPlayerDeathScene; } },
                { BrutalOption::DamageFlash, "damageFlash", [](const Settings::GameCategory& g) -> bool { return g.mBrutalDamageFlash; } },
                { BrutalOption::LowHealthVignette, "lowHealthVignette", [](const Settings::GameCategory& g) -> bool { return g.mBrutalLowHealthVignette; } },
                { BrutalOption::GroundFinisher, "groundFinisher", [](const Settings::GameCategory& g) -> bool { return g.mBrutalGroundFinisher; } },
                { BrutalOption::Backstab, "backstab", [](const Settings::GameCategory& g) -> bool { return g.mBrutalBackstab; } },
                { BrutalOption::RagdollEnhancements, "ragdollEnhancements", [](const Settings::GameCategory& g) -> bool { return g.mRagdollEnhancement; } },
                { BrutalOption::NpcStandup, "npcStandup", [](const Settings::GameCategory& g) -> bool { return g.mDarkMessiahStandUp; } },
                { BrutalOption::RagdollSoftStops, "ragdollSoftStops", [](const Settings::GameCategory& g) -> bool { return g.mRagdollSoftStops; } },
                { BrutalOption::RagdollNeutralPose, "ragdollNeutralPose", [](const Settings::GameCategory& g) -> bool { return g.mRagdollNeutralPose; } },
                { BrutalOption::RagdollLimbResponse, "ragdollLimbResponse", [](const Settings::GameCategory& g) -> bool { return g.mRagdollLimbResponse; } },
                { BrutalOption::RagdollSelfCollision, "ragdollSelfCollision", [](const Settings::GameCategory& g) -> bool { return g.mRagdollSelfCollision; } },
                { BrutalOption::DynamicProps, "dynamicProps", [](const Settings::GameCategory& g) -> bool { return g.mBrutalDynamicProps; } },
                { BrutalOption::EquipmentPhysics, "equipmentPhysics", [](const Settings::GameCategory& g) -> bool { return g.mBrutalEquipmentPhysics; } },
                { BrutalOption::CompanionWeaponDrop, "companionWeaponDrop", [](const Settings::GameCategory& g) -> bool { return g.mBrutalCompanionWeaponDrop; } },
                { BrutalOption::MeleeGeometry, "meleeGeometry", [](const Settings::GameCategory& g) -> bool { return g.mBrutalMeleeGeometry; } },
                { BrutalOption::MeleeSweepDebug, "meleeSweepDebug", [](const Settings::GameCategory& g) -> bool { return g.mBrutalMeleeSweepDebug; } },
                { BrutalOption::ImpactEffects, "impactEffects", [](const Settings::GameCategory& g) -> bool { return g.mBrutalImpactEffects; } },
                { BrutalOption::BloodDecals, "bloodDecals", [](const Settings::GameCategory& g) -> bool { return g.mNpcBloodDecals; } },
                { BrutalOption::WeaponBlood, "weaponBlood", [](const Settings::GameCategory& g) -> bool { return g.mBrutalWeaponBlood; } },
                { BrutalOption::WorldBlood, "worldBlood", [](const Settings::GameCategory& g) -> bool { return g.mBrutalWorldBlood; } },
                { BrutalOption::KineticMovement, "kineticMovement", [](const Settings::GameCategory& g) -> bool { return g.mKineticPlayerMovement; } },
                { BrutalOption::ActiveBlocking, "activeBlocking", [](const Settings::GameCategory& g) -> bool { return g.mPlayerActiveShieldBlock; } },
                { BrutalOption::SwordParry, "swordParry", [](const Settings::GameCategory& g) -> bool { return g.mDarkMessiahSwordParry; } },
                { BrutalOption::ComboAttacks, "comboAttacks", [](const Settings::GameCategory& g) -> bool { return g.mDarkMessiahComboAttacks; } },
                { BrutalOption::NpcStagger, "npcStagger", [](const Settings::GameCategory& g) -> bool { return g.mNpcHurtHealthFraction > 0.f; } },
                { BrutalOption::HitPose, "hitPose", [](const Settings::GameCategory& g) -> bool { return g.mBrutalHitPose; } },
                { BrutalOption::HitRecovery, "hitRecovery", [](const Settings::GameCategory& g) -> bool { return !g.mPlayerHitRecovery; } },
                { BrutalOption::WoundedNpcs, "woundedNpcs", [](const Settings::GameCategory& g) -> bool { return g.mBrutalWoundedNpcs; } },
                { BrutalOption::NpcFlee, "npcFlee", [](const Settings::GameCategory& g) -> bool { return g.mBrutalNpcFlee; } },
                { BrutalOption::NpcWeaponPickup, "npcWeaponPickup", [](const Settings::GameCategory& g) -> bool { return g.mBrutalNpcWeaponPickup; } },
                { BrutalOption::Stamina, "stamina", [](const Settings::GameCategory& g) -> bool { return g.mBrutalStamina; } },
                { BrutalOption::StaminaRegen, "staminaRegen", [](const Settings::GameCategory& g) -> bool { return g.mBrutalStaminaRegen; } },
                { BrutalOption::StaminaCombat, "staminaCombat", [](const Settings::GameCategory& g) -> bool { return g.mBrutalStaminaCombat; } },
                { BrutalOption::StaminaSprint, "staminaSprint", [](const Settings::GameCategory& g) -> bool { return g.mBrutalStaminaSprint; } },
                { BrutalOption::StaminaVanillaMovement, "staminaVanillaMovement", [](const Settings::GameCategory& g) -> bool { return g.mBrutalStaminaVanillaMovement; } },
                { BrutalOption::WallBounce, "wallBounce", [](const Settings::GameCategory& g) -> bool { return g.mBrutalWallBounce; } },
                { BrutalOption::ControlsEnabled, "controlsEnabled", [](const Settings::GameCategory& g) -> bool { return g.mBrutalControlsEnabled; } },
                { BrutalOption::Slide, "slide", [](const Settings::GameCategory& g) -> bool { return g.mBrutalSlide; } },
                { BrutalOption::Clinch, "clinch", [](const Settings::GameCategory& g) -> bool { return g.mBrutalClinch; } },
                { BrutalOption::FastAttacks, "fastAttacks", [](const Settings::GameCategory& g) -> bool { return g.mBrutalFastAttacks; } },
                { BrutalOption::CombatSounds, "combatSounds", [](const Settings::GameCategory& g) -> bool { return g.mBrutalCombatSounds; } },
                { BrutalOption::HeroVoice, "heroVoice", [](const Settings::GameCategory& g) -> bool { return g.mBrutalHeroVoice; } },
                { BrutalOption::DeathVoiceInterrupt, "deathVoiceInterrupt", [](const Settings::GameCategory& g) -> bool { return g.mBrutalDeathVoiceInterrupt; } },
                { BrutalOption::BloodEffects, "bloodEffects", [](const Settings::GameCategory& g) -> bool { return g.mBrutalBloodEffects; } },
                { BrutalOption::SparkEffects, "sparkEffects", [](const Settings::GameCategory& g) -> bool { return g.mBrutalSparkEffects; } },
                { BrutalOption::KickAlwaysRagdoll, "kickAlwaysRagdoll", [](const Settings::GameCategory& g) -> bool { return g.mBrutalKickAlwaysRagdoll; } },
                { BrutalOption::SwapSideAttacks, "swapSideAttacks", [](const Settings::GameCategory& g) -> bool { return g.mBrutalSwapSideAttacks; } },
                { BrutalOption::ObjectGrab, "objectGrab", [](const Settings::GameCategory& g) -> bool { return g.mBrutalObjectGrab; } },
            } };

        std::optional<BrutalOption> findBrutalOption(std::string_view name)
        {
            if (name == "physicalProjectiles")
                name = "dynamicProps";
            static const std::unordered_map<std::string_view, BrutalOption> lookup = [] {
                std::unordered_map<std::string_view, BrutalOption> map;
                map.reserve(kBrutalOptionDescriptors.size());
                for (const auto& desc : kBrutalOptionDescriptors)
                    map.emplace(desc.name, desc.id);
                return map;
            }();
            const auto it = lookup.find(name);
            return it == lookup.end() ? std::nullopt : std::optional<BrutalOption>(it->second);
        }

        bool readLiveBrutalOption(BrutalOption opt)
        {
            const auto& g = Settings::game();
            if (opt == BrutalOption::Enabled)
                return g.mBrutalEnabled;
            if (!g.mBrutalEnabled)
                return opt == BrutalOption::ClassicFirstPerson || opt == BrutalOption::ClassicNpcAnimations
                    || opt == BrutalOption::StaminaVanillaMovement;
            switch (opt)
            {
                case BrutalOption::DualWield:
                    return MWMechanics::brutalDualWield();
                case BrutalOption::FirstPersonIdleHands:
                    return g.mBrutalFirstPersonBody && g.mBrutalFirstPersonIdleHands;
                case BrutalOption::KickAlwaysRagdoll:
                    return g.mBrutalRagdoll && g.mBrutalKickAlwaysRagdoll;
                case BrutalOption::Dismemberment:
                    return g.mBrutalRagdoll && g.mBrutalDismemberment;
                case BrutalOption::RagdollEnhancements:
                    return g.mBrutalRagdoll && g.mRagdollEnhancement;
                case BrutalOption::NpcStandup:
                    return g.mBrutalRagdoll && !g.mBrutalClassicNpcAnimations && g.mDarkMessiahStandUp;
                case BrutalOption::StaminaRegen:
                    return g.mBrutalStamina && g.mBrutalStaminaRegen;
                case BrutalOption::StaminaCombat:
                    return g.mBrutalStamina && g.mBrutalStaminaCombat;
                case BrutalOption::StaminaSprint:
                    return g.mBrutalStamina && g.mBrutalStaminaSprint;
                case BrutalOption::StaminaVanillaMovement:
                    return !g.mBrutalStamina || g.mBrutalStaminaVanillaMovement;
                case BrutalOption::HeroVoice:
                    return g.mBrutalCombatSounds && g.mBrutalHeroVoice;
                default:
                    return kBrutalOptionDescriptors[static_cast<std::size_t>(opt)].readRaw(g);
            }
        }

        struct BrutalOptionsState
        {
            std::mutex mMutex;
            std::array<bool, static_cast<std::size_t>(BrutalOption::Count)> mRequested{};
            std::array<bool, static_cast<std::size_t>(BrutalOption::Count)> mHasRequested{};
        };

        struct HitReceiptAttack
        {
            std::optional<ObjectId> mAttacker;
            std::optional<ObjectId> mWeapon;
            std::optional<std::string> mSourceType;
            std::optional<bool> mSuccessful;
            std::optional<double> mStrength;
            std::optional<double> mBrutalAttackId;
            std::optional<double> mBrutalStrokeId;
            std::optional<bool> mBrutalGroundFinisher;
            std::optional<bool> mBrutalPowered;
            std::optional<bool> mBrutalPoweredResisted;
            std::optional<bool> mBrutalBlocked;
            std::optional<std::string> mBrutalAttackType;
            std::optional<bool> mBrutalWeak;
            std::optional<bool> mBrutalCharged;
            std::optional<bool> mBrutalFast;
            std::optional<bool> mBrutalRushStrike;
            std::optional<bool> mBrutalFallStrike;
            std::optional<std::string> mBrutalRangedZone;
            std::optional<double> mBrutalPreDifficultyDamage;
            std::optional<bool> mBrutalKick;
            std::variant<std::monostate, bool, std::string> mBrutalBash;
            std::optional<bool> mBrutalShieldRush;
            std::optional<bool> mBrutalHeadHit;
            std::optional<bool> mBrutalWaistHit;
            std::optional<bool> mBrutalWaistAllowed;
            std::optional<bool> mBrutalSlideAttack;
            std::optional<bool> mBrutalLegHit;
            std::optional<bool> mBrutalLegsAllowed;
            std::optional<bool> mBrutalArmHit;
            std::optional<double> mBrutalClosestArm;
            std::optional<double> mBrutalAnimalContact;
            std::optional<osg::Vec3f> mBrutalImpactDirection;
            std::optional<osg::Vec3f> mBrutalAimDirection;

            static HitReceiptAttack fromTable(const sol::table& options)
            {
                auto getBool = [&](const char* key) -> std::optional<bool> {
                    sol::object obj = options.get<sol::object>(key);
                    if (obj.get_type() == sol::type::boolean)
                        return obj.as<bool>();
                    return std::nullopt;
                };
                auto getNumber = [&](const char* key) -> std::optional<double> {
                    sol::object obj = options.get<sol::object>(key);
                    if (obj.get_type() == sol::type::number)
                        return obj.as<double>();
                    return std::nullopt;
                };
                auto getString = [&](const char* key) -> std::optional<std::string> {
                    sol::object obj = options.get<sol::object>(key);
                    if (obj.get_type() == sol::type::string)
                        return obj.as<std::string>();
                    return std::nullopt;
                };
                auto getObjectId = [&](const char* key) -> std::optional<ObjectId> {
                    if (auto obj = options.get<sol::optional<Object>>(key))
                        return obj->id();
                    return std::nullopt;
                };
                auto getVec3 = [&](const char* key) -> std::optional<osg::Vec3f> {
                    if (auto v = options.get<sol::optional<osg::Vec3f>>(key))
                        return *v;
                    return std::nullopt;
                };

                HitReceiptAttack res;
                res.mAttacker = getObjectId("attacker");
                res.mWeapon = getObjectId("weapon");
                res.mSourceType = getString("sourceType");
                res.mSuccessful = getBool("successful");
                res.mStrength = getNumber("strength");
                res.mBrutalAttackId = getNumber("brutalAttackId");
                res.mBrutalStrokeId = getNumber("brutalStrokeId");
                res.mBrutalGroundFinisher = getBool("brutalGroundFinisher");
                res.mBrutalPowered = getBool("brutalPowered");
                res.mBrutalPoweredResisted = getBool("brutalPoweredResisted");
                res.mBrutalBlocked = getBool("brutalBlocked");
                res.mBrutalAttackType = getString("brutalAttackType");
                res.mBrutalWeak = getBool("brutalWeak");
                res.mBrutalCharged = getBool("brutalCharged");
                res.mBrutalFast = getBool("brutalFast");
                res.mBrutalRushStrike = getBool("brutalRushStrike");
                res.mBrutalFallStrike = getBool("brutalFallStrike");
                res.mBrutalRangedZone = getString("brutalRangedZone");
                res.mBrutalPreDifficultyDamage = getNumber("brutalPreDifficultyDamage");
                res.mBrutalKick = getBool("brutalKick");
                {
                    sol::object bash = options.get<sol::object>("brutalBash");
                    if (bash.get_type() == sol::type::boolean)
                        res.mBrutalBash = bash.as<bool>();
                    else if (bash.get_type() == sol::type::string)
                        res.mBrutalBash = bash.as<std::string>();
                }
                res.mBrutalShieldRush = getBool("brutalShieldRush");
                res.mBrutalHeadHit = getBool("brutalHeadHit");
                res.mBrutalWaistHit = getBool("brutalWaistHit");
                res.mBrutalWaistAllowed = getBool("brutalWaistAllowed");
                res.mBrutalSlideAttack = getBool("brutalSlideAttack");
                res.mBrutalLegHit = getBool("brutalLegHit");
                res.mBrutalLegsAllowed = getBool("brutalLegsAllowed");
                res.mBrutalArmHit = getBool("brutalArmHit");
                res.mBrutalClosestArm = getNumber("brutalClosestArm");
                res.mBrutalAnimalContact = getNumber("brutalAnimalContact");
                res.mBrutalImpactDirection = getVec3("brutalImpactDirection");
                res.mBrutalAimDirection = getVec3("brutalAimDirection");
                return res;
            }

            sol::table toTable(LuaUtil::LuaView& view) const
            {
                sol::table attack = view.newTable();
                if (mAttacker)
                    attack["attacker"] = LObject(*mAttacker);
                if (mWeapon)
                    attack["weapon"] = LObject(*mWeapon);
                if (mSourceType)
                    attack["sourceType"] = *mSourceType;
                if (mSuccessful)
                    attack["successful"] = *mSuccessful;
                if (mStrength)
                    attack["strength"] = *mStrength;
                if (mBrutalAttackId)
                    attack["brutalAttackId"] = *mBrutalAttackId;
                if (mBrutalStrokeId)
                    attack["brutalStrokeId"] = *mBrutalStrokeId;
                if (mBrutalGroundFinisher)
                    attack["brutalGroundFinisher"] = *mBrutalGroundFinisher;
                if (mBrutalPowered)
                    attack["brutalPowered"] = *mBrutalPowered;
                if (mBrutalPoweredResisted)
                    attack["brutalPoweredResisted"] = *mBrutalPoweredResisted;
                if (mBrutalBlocked)
                    attack["brutalBlocked"] = *mBrutalBlocked;
                if (mBrutalAttackType)
                    attack["brutalAttackType"] = *mBrutalAttackType;
                if (mBrutalWeak)
                    attack["brutalWeak"] = *mBrutalWeak;
                if (mBrutalCharged)
                    attack["brutalCharged"] = *mBrutalCharged;
                if (mBrutalFast)
                    attack["brutalFast"] = *mBrutalFast;
                if (mBrutalRushStrike)
                    attack["brutalRushStrike"] = *mBrutalRushStrike;
                if (mBrutalFallStrike)
                    attack["brutalFallStrike"] = *mBrutalFallStrike;
                if (mBrutalRangedZone)
                    attack["brutalRangedZone"] = *mBrutalRangedZone;
                if (mBrutalPreDifficultyDamage)
                    attack["brutalPreDifficultyDamage"] = *mBrutalPreDifficultyDamage;
                if (mBrutalKick)
                    attack["brutalKick"] = *mBrutalKick;
                if (const auto* b = std::get_if<bool>(&mBrutalBash))
                    attack["brutalBash"] = *b;
                else if (const auto* s = std::get_if<std::string>(&mBrutalBash))
                    attack["brutalBash"] = *s;
                if (mBrutalShieldRush)
                    attack["brutalShieldRush"] = *mBrutalShieldRush;
                if (mBrutalHeadHit)
                    attack["brutalHeadHit"] = *mBrutalHeadHit;
                if (mBrutalWaistHit)
                    attack["brutalWaistHit"] = *mBrutalWaistHit;
                if (mBrutalWaistAllowed)
                    attack["brutalWaistAllowed"] = *mBrutalWaistAllowed;
                if (mBrutalSlideAttack)
                    attack["brutalSlideAttack"] = *mBrutalSlideAttack;
                if (mBrutalLegHit)
                    attack["brutalLegHit"] = *mBrutalLegHit;
                if (mBrutalLegsAllowed)
                    attack["brutalLegsAllowed"] = *mBrutalLegsAllowed;
                if (mBrutalArmHit)
                    attack["brutalArmHit"] = *mBrutalArmHit;
                if (mBrutalClosestArm)
                    attack["brutalClosestArm"] = *mBrutalClosestArm;
                if (mBrutalAnimalContact)
                    attack["brutalAnimalContact"] = *mBrutalAnimalContact;
                if (mBrutalImpactDirection)
                    attack["brutalImpactDirection"] = *mBrutalImpactDirection;
                if (mBrutalAimDirection)
                    attack["brutalAimDirection"] = *mBrutalAimDirection;
                return attack;
            }
        };
    }

    // Keep the aim ray distinct from the authored lateral travel of a blade.
    static osg::Vec3f strikeDirection(const MWWorld::Ptr& attacker, const osg::Vec3f& point,
        MWRender::BrutalBlood::Impact impact, osg::Vec3f direction, bool slashRight)
    {
        using Impact = MWRender::BrutalBlood::Impact;
        if (impact == Impact::Puncture && direction.normalize() > .001f)
            return direction;
        const auto [origin, aim] = MWMechanics::getMeleeAim(attacker);
        osg::Vec3f stroke = point - origin;
        if (stroke.normalize() < .001f)
            stroke = aim;
        if (impact == Impact::Slash)
        {
            if (direction.normalize() < .001f)
                direction = (aim ^ osg::Z_AXIS) * (slashRight ? -1.f : 1.f);
            return direction * .90f + stroke * .43f;
        }
        if (impact == Impact::Chop)
            return stroke * .72f - osg::Z_AXIS * .69f;
        return stroke;
    }

    static std::pair<MWWorld::ContainerStoreIterator, bool> findInInventory(
        MWWorld::ContainerStore& store, const EquipmentItem& item, int slot, bool isInventoryStore)
    {
        auto oldIt = slot != sAnySlot && isInventoryStore ? static_cast<MWWorld::InventoryStore&>(store).getSlot(slot)
                                                          : store.end();
        MWWorld::Ptr itemPtr;

        if (std::holds_alternative<ObjectId>(item))
        {
            itemPtr = MWBase::Environment::get().getWorldModel()->getPtr(std::get<ObjectId>(item));
            if (oldIt != store.end() && *oldIt == itemPtr)
                return { oldIt, true }; // already equipped
            if (itemPtr.isEmpty() || itemPtr.getCellRef().getCount() == 0 || itemPtr.getContainerStore() != &store)
            {
                Log(Debug::Warning) << "Object" << std::get<ObjectId>(item).toString() << " is not in inventory";
                return { store.end(), false };
            }
        }
        else
        {
            const auto& stringId = std::get<std::string>(item);
            ESM::RefId recordId = ESM::RefId::deserializeText(stringId);
            if (oldIt != store.end() && oldIt->getCellRef().getRefId() == recordId)
                return { oldIt, true }; // already equipped
            itemPtr = store.search(recordId);
            if (itemPtr.isEmpty() || itemPtr.getCellRef().getCount() == 0)
            {
                Log(Debug::Warning) << "There is no object with recordId='" << stringId << "' in inventory";
                return { store.end(), false };
            }
        }

        // TODO: Refactor InventoryStore to accept Ptr and get rid of this linear search.
        MWWorld::ContainerStoreIterator it = std::find(store.begin(), store.end(), itemPtr);
        if (it == store.end()) // should never happen
            throw std::logic_error("Item not found in container");

        return { it, false };
    }

    static void setEquipment(const MWWorld::Ptr& actor, const Equipment& equipment)
    {
        const auto& stats = actor.getClass().getCreatureStats(actor);
        if (Settings::game().mBrutalEnabled && stats.mWristWound.active() && !stats.isDead())
            return;
        bool isPlayer = actor == MWBase::Environment::get().getWorld()->getPlayerPtr();
        MWWorld::InventoryStore& store = actor.getClass().getInventoryStore(actor);
        std::array<bool, MWWorld::InventoryStore::Slots> usedSlots;
        std::fill(usedSlots.begin(), usedSlots.end(), false);

        auto tryEquipToSlot = [&store, &usedSlots, isPlayer](int slot, const EquipmentItem& item) -> bool {
            auto [it, alreadyEquipped] = findInInventory(store, item, slot, true);
            if (alreadyEquipped)
                return true;
            if (it == store.end())
                return false;
            MWWorld::Ptr itemPtr = *it;

            auto [allowedSlots, _] = itemPtr.getClass().getEquipmentSlots(itemPtr);
            bool requestedSlotIsAllowed
                = std::find(allowedSlots.begin(), allowedSlots.end(), slot) != allowedSlots.end();
            if (!requestedSlotIsAllowed)
            {
                auto firstAllowed
                    = std::find_if(allowedSlots.begin(), allowedSlots.end(), [&](int s) { return !usedSlots[s]; });
                if (firstAllowed == allowedSlots.end())
                {
                    Log(Debug::Warning) << "No suitable slot for " << itemPtr.toString();
                    return false;
                }
                slot = *firstAllowed;
            }

            bool skipEquip = false;

            if (isPlayer)
            {
                const ESM::RefId& script = itemPtr.getClass().getScript(itemPtr);
                if (!script.empty())
                {
                    MWScript::Locals& locals = itemPtr.getRefData().getLocals();
                    locals.setVarByInt(script, "onpcequip", 1);
                    skipEquip = locals.getIntVar(script, "pcskipequip") == 1;
                }
            }

            if (!skipEquip)
                store.equip(slot, it);

            return requestedSlotIsAllowed; // return true if equipped to requested slot and false if slot was changed
        };

        for (int slot = 0; slot < MWWorld::InventoryStore::Slots; ++slot)
        {
            auto oldIt = store.getSlot(slot);
            auto newIt = equipment.find(slot);
            if (newIt == equipment.end())
            {
                if (oldIt != store.end())
                    store.unequipSlot(slot);
                continue;
            }
            if (tryEquipToSlot(slot, newIt->second))
                usedSlots[slot] = true;
        }
        for (const auto& [slot, item] : equipment)
            if (slot >= MWWorld::InventoryStore::Slots)
                tryEquipToSlot(sAnySlot, item);
    }

    static void setSelectedEnchantedItem(const MWWorld::Ptr& actor, const EquipmentItem& item)
    {
        MWWorld::ContainerStore& contStore = actor.getClass().getContainerStore(actor);
        // We're not passing in a specific slot, so ignore the already equipped return value
        auto [it, _] = findInInventory(contStore, item, sAnySlot, actor.getClass().hasInventoryStore(actor));
        if (it == contStore.end())
            return;
        if (!actor.getClass().hasInventoryStore(actor))
        {
            contStore.setSelectedEnchantItem(it);
            return;
        }

        MWWorld::InventoryStore& store = actor.getClass().getInventoryStore(actor);
        MWWorld::Ptr itemPtr = *it;

        // Equip the item if applicable
        auto slots = itemPtr.getClass().getEquipmentSlots(itemPtr);
        if (!slots.first.empty())
        {
            bool alreadyEquipped = false;
            for (auto slot : slots.first)
            {
                if (store.getSlot(slot) == it)
                    alreadyEquipped = true;
            }

            if (!alreadyEquipped)
            {
                MWBase::Environment::get().getWindowManager()->useItem(itemPtr);
                // make sure that item was successfully equipped
                if (!store.isEquipped(itemPtr))
                    return;
            }
        }
        store.setSelectedEnchantItem(it);
        // to reset WindowManager::mSelectedSpell immediately
        MWBase::Environment::get().getWindowManager()->setSelectedEnchantItem(*it);
    }

    void addActorBindings(sol::table actor, const Context& context)
    {
        sol::state_view lua = context.sol();
        actor["STANCE"]
            = LuaUtil::makeStrictReadOnly(LuaUtil::tableFromPairs<std::string_view, MWMechanics::DrawState>(lua,
                {
                    { "Nothing", MWMechanics::DrawState::Nothing },
                    { "Weapon", MWMechanics::DrawState::Weapon },
                    { "Spell", MWMechanics::DrawState::Spell },
                }));
        actor["EQUIPMENT_SLOT"] = LuaUtil::makeStrictReadOnly(LuaUtil::tableFromPairs<std::string_view, int>(lua,
            { { "Helmet", MWWorld::InventoryStore::Slot_Helmet }, { "Cuirass", MWWorld::InventoryStore::Slot_Cuirass },
                { "Greaves", MWWorld::InventoryStore::Slot_Greaves },
                { "LeftPauldron", MWWorld::InventoryStore::Slot_LeftPauldron },
                { "RightPauldron", MWWorld::InventoryStore::Slot_RightPauldron },
                { "LeftGauntlet", MWWorld::InventoryStore::Slot_LeftGauntlet },
                { "RightGauntlet", MWWorld::InventoryStore::Slot_RightGauntlet },
                { "Boots", MWWorld::InventoryStore::Slot_Boots }, { "Shirt", MWWorld::InventoryStore::Slot_Shirt },
                { "Pants", MWWorld::InventoryStore::Slot_Pants }, { "Skirt", MWWorld::InventoryStore::Slot_Skirt },
                { "Robe", MWWorld::InventoryStore::Slot_Robe }, { "LeftRing", MWWorld::InventoryStore::Slot_LeftRing },
                { "RightRing", MWWorld::InventoryStore::Slot_RightRing },
                { "Amulet", MWWorld::InventoryStore::Slot_Amulet }, { "Belt", MWWorld::InventoryStore::Slot_Belt },
                { "CarriedRight", MWWorld::InventoryStore::Slot_CarriedRight },
                { "CarriedLeft", MWWorld::InventoryStore::Slot_CarriedLeft },
                { "Ammunition", MWWorld::InventoryStore::Slot_Ammunition } }));

        actor["getStance"] = [](const Object& o) {
            const MWWorld::Class& cls = o.ptr().getClass();
            if (cls.isActor())
                return cls.getCreatureStats(o.ptr()).getDrawState();
            else
                throw std::runtime_error("Actor expected");
        };
        actor["stance"] = actor["getStance"]; // for compatibility; should be removed later
        actor["setStance"] = [](const SelfObject& self, int stance) {
            const MWWorld::Class& cls = self.ptr().getClass();
            if (!cls.isActor())
                throw std::runtime_error("Actor expected");
            auto& stats = cls.getCreatureStats(self.ptr());
            if (stance != static_cast<int>(MWMechanics::DrawState::Nothing)
                && stance != static_cast<int>(MWMechanics::DrawState::Weapon)
                && stance != static_cast<int>(MWMechanics::DrawState::Spell))
            {
                throw std::runtime_error("Incorrect stance");
            }
            MWMechanics::DrawState newDrawState = static_cast<MWMechanics::DrawState>(stance);
            if (stats.getDrawState() == newDrawState)
                return;
            if (newDrawState == MWMechanics::DrawState::Spell)
            {
                bool hasSelectedSpell;
                if (self.ptr() == MWBase::Environment::get().getWorld()->getPlayerPtr())
                    // For the player selecting spell in UI doesn't change selected spell in CreatureStats (was
                    // implemented this way to prevent changing spell during casting, probably should be refactored), so
                    // we have to handle the player separately.
                    hasSelectedSpell = !MWBase::Environment::get().getWindowManager()->getSelectedSpell().empty();
                else
                    hasSelectedSpell = !stats.getSpells().getSelectedSpell().empty();
                if (!hasSelectedSpell)
                {
                    const MWWorld::ContainerStore& store = cls.getContainerStore(self.ptr());
                    if (store.getSelectedEnchantItem() == store.end())
                        return; // No selected spell and no selected enchanted item; can't use magic stance.
                }
            }
            MWBase::MechanicsManager* mechanics = MWBase::Environment::get().getMechanicsManager();
            if (Settings::game().mBrutalEnabled
                && (stats.mBrutalExternalControlLock >= 3 || stats.inPairedAnimation()
                    || stats.mBrutalGroundFinisherVictim || stats.mBrutalAdrenalineFinisherVictim))
                return; // Brutal full-body or paired action owns the actor; ignore setStance
            // We want to interrupt animation only if attack is preparing, but still is not triggered.
            // Otherwise we will get a "speedshooting" exploit, when player can skip reload animation by hitting "Toggle
            // Weapon" key twice.
            if (mechanics->isAttackPreparing(self.ptr()))
                stats.setAttackingOrSpell(false); // interrupt attack
            else if (mechanics->isAttackingOrSpell(self.ptr()))
                return; // can't be interrupted; ignore setStance
            stats.setDrawState(newDrawState);
        };

        actor["getSelectedEnchantedItem"] = [](sol::this_state thisState, const Object& o) -> sol::object {
            const MWWorld::Ptr& ptr = o.ptr();
            if (!ptr.getClass().isActor())
                return sol::nil;
            MWWorld::ContainerStore& store = ptr.getClass().getContainerStore(ptr);
            auto it = store.getSelectedEnchantItem();
            if (it == store.end())
                return sol::nil;
            MWBase::Environment::get().getWorldModel()->registerPtr(*it);
            if (o.isGObject())
                return sol::make_object(thisState, GObject(*it));
            else
                return sol::make_object(thisState, LObject(*it));
        };
        actor["setSelectedEnchantedItem"] = [context](const SelfObject& obj, const sol::object& item) {
            const MWWorld::Ptr& ptr = obj.ptr();
            if (!ptr.getClass().isActor())
                return;

            EquipmentItem ei;
            if (item.is<Object>())
            {
                ei = LuaUtil::cast<Object>(item).id();
            }
            else
            {
                ei = LuaUtil::cast<std::string>(item);
            }
            context.mLuaManager->addAction(
                [obj = Object(ptr), ei = std::move(ei)] { setSelectedEnchantedItem(obj.ptr(), ei); },
                "setSelectedEnchantedItemAction");
        };

        actor["canMove"] = [](const Object& o) {
            const MWWorld::Class& cls = o.ptr().getClass();
            return cls.getMaxSpeed(o.ptr()) > 0;
        };
        actor["getRunSpeed"] = [](const Object& o) {
            const MWWorld::Class& cls = o.ptr().getClass();
            return cls.getRunSpeed(o.ptr());
        };
        actor["getWalkSpeed"] = [](const Object& o) {
            const MWWorld::Class& cls = o.ptr().getClass();
            return cls.getWalkSpeed(o.ptr());
        };
        actor["getCurrentSpeed"] = [](const Object& o) {
            const MWWorld::Class& cls = o.ptr().getClass();
            return cls.getCurrentSpeed(o.ptr());
        };

        // for compatibility; should be removed later
        actor["runSpeed"] = actor["getRunSpeed"];
        actor["walkSpeed"] = actor["getWalkSpeed"];
        actor["currentSpeed"] = actor["getCurrentSpeed"];

        actor["isOnGround"]
            = [](const LObject& o) { return MWBase::Environment::get().getWorld()->isOnGround(o.ptr()); };
        actor["isSwimming"]
            = [](const LObject& o) { return MWBase::Environment::get().getWorld()->isSwimming(o.ptr()); };

        actor["inventory"] = sol::overload([](const LObject& o) { return Inventory<LObject>{ o }; },
            [](const GObject& o) { return Inventory<GObject>{ o }; });
        auto getAllEquipment = [](sol::this_state thisState, const Object& o) {
            const MWWorld::Ptr& ptr = o.ptr();
            sol::table equipment(thisState, sol::create);
            if (!ptr.getClass().hasInventoryStore(ptr))
                return equipment;

            MWWorld::InventoryStore& store = ptr.getClass().getInventoryStore(ptr);
            for (int slot = 0; slot < MWWorld::InventoryStore::Slots; ++slot)
            {
                auto it = store.getSlot(slot);
                if (it == store.end())
                    continue;
                MWBase::Environment::get().getWorldModel()->registerPtr(*it);
                if (o.isGObject())
                    equipment[slot] = sol::make_object(thisState, GObject(*it));
                else
                    equipment[slot] = sol::make_object(thisState, LObject(*it));
            }
            return equipment;
        };
        auto getEquipmentFromSlot = [](sol::this_state thisState, const Object& o, int slot) -> sol::object {
            const MWWorld::Ptr& ptr = o.ptr();
            if (!ptr.getClass().hasInventoryStore(ptr))
                return sol::nil;
            MWWorld::InventoryStore& store = ptr.getClass().getInventoryStore(ptr);
            auto it = store.getSlot(slot);
            if (it == store.end())
                return sol::nil;
            MWBase::Environment::get().getWorldModel()->registerPtr(*it);
            if (o.isGObject())
                return sol::make_object(thisState, GObject(*it));
            else
                return sol::make_object(thisState, LObject(*it));
        };
        actor["getEquipment"] = sol::overload(getAllEquipment, getEquipmentFromSlot);
        actor["equipment"] = actor["getEquipment"]; // for compatibility; should be removed later
        actor["hasEquipped"] = [](const Object& o, const Object& item) {
            const MWWorld::Ptr& ptr = o.ptr();
            if (!ptr.getClass().hasInventoryStore(ptr))
                return false;
            MWWorld::InventoryStore& store = ptr.getClass().getInventoryStore(ptr);
            return store.isEquipped(item.ptr());
        };
        actor["setEquipment"] = [context](const SelfObject& obj, const sol::table& equipment) {
            const MWWorld::Ptr& ptr = obj.ptr();
            if (!ptr.getClass().hasInventoryStore(ptr))
            {
                if (!equipment.empty())
                    throw std::runtime_error(obj.toString() + " has no equipment slots");
                return;
            }
            Equipment eqp;
            for (auto& [key, value] : equipment)
            {
                int slot = LuaUtil::cast<int>(key);
                if (value.is<Object>())
                    eqp[slot] = LuaUtil::cast<Object>(value).id();
                else
                    eqp[slot] = LuaUtil::cast<std::string>(value);
            }
            context.mLuaManager->addAction(
                [obj = Object(ptr), eqp = std::move(eqp)] { setEquipment(obj.ptr(), eqp); }, "SetEquipmentAction");
        };
        actor["getPathfindingAgentBounds"] = [](sol::this_state thisState, const LObject& o) {
            const DetourNavigator::AgentBounds agentBounds
                = MWBase::Environment::get().getWorld()->getPathfindingAgentBounds(o.ptr());
            sol::table result(thisState, sol::create);
            result["shapeType"] = agentBounds.mShapeType;
            result["halfExtents"] = agentBounds.mHalfExtents;
            return result;
        };
        actor["isInActorsProcessingRange"] = [](const Object& o) {
            const MWWorld::Ptr player = MWMechanics::getPlayer();
            const auto& target = o.ptr();
            if (target == player)
                return true;

            if (!target.getClass().isActor())
                throw std::runtime_error("Actor expected");

            if (!target.isInCell() || !player.isInCell()
                || target.getCell()->getCell()->getWorldSpace() != player.getCell()->getCell()->getWorldSpace())
                return false;

            const int actorsProcessingRange = Settings::game().mActorsProcessingRange;
            const osg::Vec3f playerPos = player.getRefData().getPosition().asVec3();

            const float dist = (playerPos - target.getRefData().getPosition().asVec3()).length2();
            return dist <= (actorsProcessingRange * actorsProcessingRange);
        };

        actor["isDead"] = [](const Object& o) {
            const auto& target = o.ptr();
            return target.getClass().getCreatureStats(target).isDead();
        };

        actor["isDeathFinished"] = [](const Object& o) {
            const auto& target = o.ptr();
            return target.getClass().getCreatureStats(target).isDeathAnimationFinished();
        };

        actor["getEncumbrance"] = [](const Object& object) -> float {
            const MWWorld::Ptr ptr = object.ptr();
            return ptr.getClass().getEncumbrance(ptr);
        };

        actor["getCapacity"] = [](const Object& object) -> float {
            const MWWorld::Ptr ptr = object.ptr();
            return ptr.getClass().getCapacity(ptr);
        };

        actor["getBarterGold"] = [](const Object& object) -> int {
            const MWWorld::Ptr ptr = object.ptr();
            return ptr.getClass().getCreatureStats(ptr).getGoldPool();
        };

        actor["setBarterGold"] = [context](const Object& object, int gold) {
            if (gold < 0)
                throw std::runtime_error("Barter gold must be positive");
            if (!object.isGObject() && !object.isSelfObject())
                throw std::runtime_error("Can only be used in global scripts or in local scripts on self.");
            context.mLuaManager->addAction(
                [obj = Object(object), gold] {
                    const MWWorld::Ptr ptr = obj.ptr();
                    ptr.getClass().getCreatureStats(ptr).setGoldPool(gold);
                },
                "SetBarterGoldAction");
        };

        actor["setAdrenalineEffectActive"] = [context](const SelfObject& self, bool active) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("Adrenaline effect state requires player SELF");
            context.mLuaManager->addAction([object = Object(self), active] {
                const auto ptr = object.ptrOrEmpty();
                if (ptr.isEmpty()) return;
                auto& stats = ptr.getClass().getCreatureStats(ptr);
                stats.mBrutalAdrenalineEffectActive = active && !stats.isDead();
            }, "AdrenalineEffectState");
        };
        actor["isAdrenalineEffectActive"] = [](const Object& object) {
            const auto ptr = object.ptr();
            return ptr.getClass().isActor() && ptr.getClass().getCreatureStats(ptr).mBrutalAdrenalineEffectActive;
        };
        actor["isPlayerInCombat"] = [](const Object& object) {
            const auto ptr = object.ptr();
            return ptr == MWMechanics::getPlayer() && MWMechanics::isPlayerInCombat();
        };
        actor["getBrutalActiveHealed"] = [](const Object& object) -> double {
            const auto ptr = object.ptr();
            return ptr.getClass().isActor() ? ptr.getClass().getCreatureStats(ptr).mBrutalActiveHealed : 0.0;
        };
        actor["isBrutalStrikeCommitted"] = [](const Object& object) -> bool {
            const auto ptr = object.ptr();
            return ptr.getClass().isActor() && ptr.getClass().getCreatureStats(ptr).mBrutalStrikeCommitted;
        };
        actor["isBrutalCombatAction"] = [](const Object& object) -> bool {
            const auto ptr = object.ptr();
            return ptr.getClass().isActor() && ptr.getClass().getCreatureStats(ptr).mBrutalCombatAction;
        };
        actor["getPlayerCombatEnemyCount"] = [](const Object& object) -> int {
            const auto ptr = object.ptr();
            if (ptr != MWMechanics::getPlayer())
                return 0;
            const auto enemies = MWBase::Environment::get().getMechanicsManager()->getActorsFighting(ptr);
            const osg::Vec3f pos = ptr.getRefData().getPosition().asVec3();
            int count = 0;
            for (const auto& enemy : enemies)
            {
                if (enemy.isEmpty() || !enemy.getClass().isActor()
                    || enemy.getClass().getCreatureStats(enemy).isDead())
                    continue;
                if ((enemy.getRefData().getPosition().asVec3() - pos).length2() <= 600.f * 600.f)
                    ++count;
            }
            return count;
        };

        // Keep requested values per Lua state so a master toggle does not erase component preferences,
        // while staying in sync with live Settings::game() across loads without a process-static cache.
        const auto brutalOptionsState = std::make_shared<BrutalOptionsState>();
        actor["setBrutalRagdollWeaponDrop"] = [context](const SelfObject& self, float chance) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("Brutal options require player SELF");
            const float clamped = std::isfinite(chance) ? std::clamp(chance, 0.f, 1.f) : 0.f;
            context.mLuaManager->addAction(
                [clamped] { Settings::game().mBrutalRagdollWeaponDrop.set(clamped); });
        };
        actor["getBrutalRagdollWeaponDrop"] = [] { return Settings::game().mBrutalRagdollWeaponDrop.get(); };
        actor["setBrutalGroundFinisherHealth"] = [context](const SelfObject& self, int percentage) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("Brutal options require player SELF");
            const int clamped = std::clamp(percentage, 0, 100);
            context.mLuaManager->addAction(
                [clamped] { Settings::game().mBrutalGroundFinisherHealth.set(clamped); });
        };
        actor["setBrutalTtkConfig"] = [context](const SelfObject& self, const sol::table& options) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("Brutal options require player SELF");
            MWMechanics::BrutalTtk::Config cfg;
            cfg.active = options.get_or("active", false);
            cfg.health = options.get_or("health", true);
            cfg.fatigue = options.get_or("fatigue", true);
            cfg.exemptFall = options.get_or("exemptFall", true);
            cfg.minDamage = options.get_or("minDamage", false);
            cfg.bossHandling = options.get_or("bossHandling", false);
            cfg.debug = options.get_or("debug", false);
            cfg.playerMult = options.get_or("playerMult", 3.f);
            cfg.npcMult = options.get_or("npcMult", 3.f);
            cfg.creatureMult = options.get_or("creatureMult", 3.f);
            cfg.bossMult = options.get_or("bossMult", 3.f);
            context.mLuaManager->addAction([cfg] { MWMechanics::BrutalTtk::setConfig(cfg); });
        };
        actor["setBrutalQuickLootHudOpen"] = [context](const SelfObject& self, bool open) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("Brutal options require player SELF");
            context.mLuaManager->addAction([open] {
                MWBase::Environment::get().getWorld()->setBrutalQuickLootHudOpen(open);
            });
        };
        actor["setBrutalStaminaJump"] = [context](const SelfObject& self, int mode) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("Brutal options require player SELF");
            context.mLuaManager->addAction(
                [mode] { Settings::game().mBrutalStaminaJump.set(std::clamp(mode, 0, 2)); });
        };
        actor["getBrutalStaminaJump"] = [] {
            const auto& g = Settings::game();
            return (g.mBrutalEnabled && g.mBrutalStamina) ? g.mBrutalStaminaJump.get() : 2;
        };
        actor["getBrutalOption"] = [](std::string name) -> bool {
            const auto opt = findBrutalOption(name);
            if (!opt)
                throw std::runtime_error("Unknown Brutal option: " + name);
            return readLiveBrutalOption(*opt);
        };
        actor["setBrutalOption"] = [context, brutalOptionsState](const SelfObject& self, std::string name, bool value) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("Brutal options require player SELF");
            const auto opt = findBrutalOption(name);
            if (!opt)
                throw std::runtime_error("Unknown Brutal option: " + name);
            context.mLuaManager->addAction([opt = *opt, value, brutalOptionsState] {
                auto& g = Settings::game();
                bool hadRequested = false;
                bool unchanged = false;
                std::array<bool, static_cast<std::size_t>(BrutalOption::Count)> req{};
                std::array<bool, static_cast<std::size_t>(BrutalOption::Count)> hasReq{};
                {
                    std::scoped_lock lock(brutalOptionsState->mMutex);
                    const auto idx = static_cast<std::size_t>(opt);
                    hadRequested = brutalOptionsState->mHasRequested[idx];
                    unchanged = hadRequested && (brutalOptionsState->mRequested[idx] == value);
                    const auto captureLive = [&](BrutalOption child) {
                        const auto cidx = static_cast<std::size_t>(child);
                        if (!brutalOptionsState->mHasRequested[cidx])
                        {
                            brutalOptionsState->mRequested[cidx] = kBrutalOptionDescriptors[cidx].readRaw(g);
                            brutalOptionsState->mHasRequested[cidx] = true;
                        }
                    };
                    if (opt == BrutalOption::Enabled && g.mBrutalEnabled && !value)
                    {
                        for (std::size_t i = 0; i < kBrutalOptionDescriptors.size(); ++i)
                            if (static_cast<BrutalOption>(i) != BrutalOption::Enabled)
                                captureLive(static_cast<BrutalOption>(i));
                    }
                    else if (g.mBrutalEnabled && !value)
                    {
                        if (opt == BrutalOption::FirstPersonBody && g.mBrutalFirstPersonBody)
                            captureLive(BrutalOption::FirstPersonIdleHands);
                        else if (opt == BrutalOption::Ragdoll && g.mBrutalRagdoll)
                        {
                            captureLive(BrutalOption::Dismemberment);
                            captureLive(BrutalOption::RagdollEnhancements);
                            captureLive(BrutalOption::KickAlwaysRagdoll);
                            captureLive(BrutalOption::NpcStandup);
                        }
                        else if (opt == BrutalOption::Stamina && g.mBrutalStamina)
                        {
                            captureLive(BrutalOption::StaminaRegen);
                            captureLive(BrutalOption::StaminaCombat);
                            captureLive(BrutalOption::StaminaSprint);
                            captureLive(BrutalOption::StaminaVanillaMovement);
                        }
                        else if (opt == BrutalOption::CombatSounds && g.mBrutalCombatSounds)
                            captureLive(BrutalOption::HeroVoice);
                    }
                    else if (g.mBrutalEnabled && opt == BrutalOption::ClassicNpcAnimations && value
                        && !g.mBrutalClassicNpcAnimations)
                    {
                        captureLive(BrutalOption::NpcStandup);
                    }
                    brutalOptionsState->mRequested[idx] = value;
                    brutalOptionsState->mHasRequested[idx] = true;
                    req = brutalOptionsState->mRequested;
                    hasReq = brutalOptionsState->mHasRequested;
                }
                const auto getReq = [&](BrutalOption id) -> bool {
                    const auto i = static_cast<std::size_t>(id);
                    return hasReq[i] ? req[i] : kBrutalOptionDescriptors[i].readRaw(g);
                };
                const bool enabled = (opt == BrutalOption::Enabled) ? value : static_cast<bool>(g.mBrutalEnabled);
                if (opt != BrutalOption::Enabled && !enabled)
                    return;
                const auto parentOn = [&](BrutalOption parent) -> bool {
                    if (!enabled)
                        return false;
                    if (opt == BrutalOption::Enabled || opt == parent)
                        return getReq(parent);
                    return kBrutalOptionDescriptors[static_cast<std::size_t>(parent)].readRaw(g);
                };
                const auto on = [enabled, &getReq](BrutalOption id) { return enabled && getReq(id); };
                const auto effectiveFor = [&](BrutalOption id) -> bool {
                    if (id == BrutalOption::Enabled)
                        return enabled;
                    if (!enabled)
                        return id == BrutalOption::ClassicFirstPerson || id == BrutalOption::ClassicNpcAnimations
                            || id == BrutalOption::StaminaVanillaMovement;
                    switch (id)
                    {
                        case BrutalOption::FirstPersonIdleHands:
                            return parentOn(BrutalOption::FirstPersonBody) && on(BrutalOption::FirstPersonIdleHands);
                        case BrutalOption::KickAlwaysRagdoll:
                            return parentOn(BrutalOption::Ragdoll) && on(BrutalOption::KickAlwaysRagdoll);
                        case BrutalOption::Dismemberment:
                            return parentOn(BrutalOption::Ragdoll) && on(BrutalOption::Dismemberment);
                        case BrutalOption::RagdollEnhancements:
                            return parentOn(BrutalOption::Ragdoll) && on(BrutalOption::RagdollEnhancements);
                        case BrutalOption::NpcStandup:
                            return on(BrutalOption::NpcStandup) && parentOn(BrutalOption::Ragdoll)
                                && !parentOn(BrutalOption::ClassicNpcAnimations);
                        case BrutalOption::StaminaRegen:
                            return parentOn(BrutalOption::Stamina) && on(BrutalOption::StaminaRegen);
                        case BrutalOption::StaminaCombat:
                            return parentOn(BrutalOption::Stamina) && on(BrutalOption::StaminaCombat);
                        case BrutalOption::StaminaSprint:
                            return parentOn(BrutalOption::Stamina) && on(BrutalOption::StaminaSprint);
                        case BrutalOption::StaminaVanillaMovement:
                            return !parentOn(BrutalOption::Stamina) || on(BrutalOption::StaminaVanillaMovement);
                        case BrutalOption::HeroVoice:
                            return on(BrutalOption::HeroVoice) && parentOn(BrutalOption::CombatSounds);
                        default:
                            return on(id);
                    }
                };
                const auto matchesEffective = [&](BrutalOption id) -> bool {
                    const bool target = effectiveFor(id);
                    return readLiveBrutalOption(id) == target
                        && kBrutalOptionDescriptors[static_cast<std::size_t>(id)].readRaw(g) == target;
                };
                const auto allAffectedMatch = [&]() -> bool {
                    if (!matchesEffective(opt))
                        return false;
                    switch (opt)
                    {
                        case BrutalOption::Enabled:
                            for (std::size_t i = 0; i < kBrutalOptionDescriptors.size(); ++i)
                            {
                                const auto id = static_cast<BrutalOption>(i);
                                if (id != BrutalOption::Enabled && !matchesEffective(id))
                                    return false;
                            }
                            return true;
                        case BrutalOption::FirstPersonBody:
                            return matchesEffective(BrutalOption::FirstPersonIdleHands);
                        case BrutalOption::Ragdoll:
                            return matchesEffective(BrutalOption::Dismemberment)
                                && matchesEffective(BrutalOption::RagdollEnhancements)
                                && matchesEffective(BrutalOption::KickAlwaysRagdoll)
                                && matchesEffective(BrutalOption::NpcStandup);
                        case BrutalOption::ClassicNpcAnimations:
                            return matchesEffective(BrutalOption::NpcStandup);
                        case BrutalOption::Stamina:
                            return matchesEffective(BrutalOption::StaminaRegen)
                                && matchesEffective(BrutalOption::StaminaCombat)
                                && matchesEffective(BrutalOption::StaminaSprint)
                                && matchesEffective(BrutalOption::StaminaVanillaMovement);
                        case BrutalOption::CombatSounds:
                            return matchesEffective(BrutalOption::HeroVoice);
                        default:
                            return true;
                    }
                };
                if (hadRequested && unchanged && allAffectedMatch())
                    return;

                const bool oldDual = MWMechanics::brutalDualWield();
                const bool oldClassic = g.mBrutalClassicFirstPerson;
                const bool oldBody = g.mBrutalFirstPersonBody;
                const bool oldNpc = g.mBrutalClassicNpcAnimations;
                const bool oldBlock = g.mPlayerActiveShieldBlock;
                const bool oldCombo = g.mDarkMessiahComboAttacks;
                const bool oldFast = g.mBrutalFastAttacks;
                const bool oldBlood = g.mNpcBloodDecals;
                const bool oldMovement = g.mKineticPlayerMovement;
                const bool oldSlide = g.mBrutalSlide;

                const auto applySingle = [&](BrutalOption id) {
                    switch (id)
                    {
                        case BrutalOption::Enabled:
                            g.mBrutalEnabled.set(enabled);
                            break;
                        case BrutalOption::DualWield:
                            MWMechanics::sBrutalDualWield = on(BrutalOption::DualWield);
                            break;
                        case BrutalOption::AdrenalineHud:
                            g.mBrutalAdrenalineHud.set(on(BrutalOption::AdrenalineHud));
                            break;
                        case BrutalOption::ClassicFirstPerson:
                            g.mBrutalClassicFirstPerson.set(!enabled || getReq(BrutalOption::ClassicFirstPerson));
                            break;
                        case BrutalOption::ClassicNpcAnimations:
                            g.mBrutalClassicNpcAnimations.set(!enabled || getReq(BrutalOption::ClassicNpcAnimations));
                            break;
                        case BrutalOption::FirstPersonBody:
                            g.mBrutalFirstPersonBody.set(on(BrutalOption::FirstPersonBody));
                            break;
                        case BrutalOption::FirstPersonIdleHands:
                            g.mBrutalFirstPersonIdleHands.set(effectiveFor(BrutalOption::FirstPersonIdleHands));
                            break;
                        case BrutalOption::Dismemberment:
                            g.mBrutalDismemberment.set(effectiveFor(BrutalOption::Dismemberment));
                            break;
                        case BrutalOption::NpcCombatTweaks:
                            g.mDarkMessiahNpcCombat.set(on(BrutalOption::NpcCombatTweaks));
                            break;
                        case BrutalOption::GuaranteedHits:
                            g.mMeleeContactAlwaysHits.set(on(BrutalOption::GuaranteedHits));
                            break;
                        case BrutalOption::Ragdoll:
                            g.mBrutalRagdoll.set(on(BrutalOption::Ragdoll));
                            break;
                        case BrutalOption::PlayerDeathScene:
                            g.mBrutalPlayerDeathScene.set(on(BrutalOption::PlayerDeathScene));
                            break;
                        case BrutalOption::DamageFlash:
                            g.mBrutalDamageFlash.set(on(BrutalOption::DamageFlash));
                            break;
                        case BrutalOption::LowHealthVignette:
                            g.mBrutalLowHealthVignette.set(on(BrutalOption::LowHealthVignette));
                            break;
                        case BrutalOption::GroundFinisher:
                            g.mBrutalGroundFinisher.set(on(BrutalOption::GroundFinisher));
                            break;
                        case BrutalOption::Backstab:
                            g.mBrutalBackstab.set(on(BrutalOption::Backstab));
                            break;
                        case BrutalOption::RagdollEnhancements:
                            g.mRagdollEnhancement.set(effectiveFor(BrutalOption::RagdollEnhancements));
                            break;
                        case BrutalOption::KickAlwaysRagdoll:
                            g.mBrutalKickAlwaysRagdoll.set(effectiveFor(BrutalOption::KickAlwaysRagdoll));
                            break;
                        case BrutalOption::NpcStandup:
                            g.mDarkMessiahStandUp.set(effectiveFor(BrutalOption::NpcStandup));
                            break;
                        case BrutalOption::RagdollSoftStops:
                            g.mRagdollSoftStops.set(on(BrutalOption::RagdollSoftStops));
                            break;
                        case BrutalOption::RagdollNeutralPose:
                            g.mRagdollNeutralPose.set(on(BrutalOption::RagdollNeutralPose));
                            break;
                        case BrutalOption::RagdollLimbResponse:
                            g.mRagdollLimbResponse.set(on(BrutalOption::RagdollLimbResponse));
                            break;
                        case BrutalOption::RagdollSelfCollision:
                            g.mRagdollSelfCollision.set(on(BrutalOption::RagdollSelfCollision));
                            break;
                        case BrutalOption::DynamicProps:
                            g.mBrutalDynamicProps.set(on(BrutalOption::DynamicProps));
                            break;
                        case BrutalOption::ObjectGrab:
                            g.mBrutalObjectGrab.set(on(BrutalOption::ObjectGrab));
                            break;
                        case BrutalOption::EquipmentPhysics:
                            g.mBrutalEquipmentPhysics.set(on(BrutalOption::EquipmentPhysics));
                            break;
                        case BrutalOption::CompanionWeaponDrop:
                            g.mBrutalCompanionWeaponDrop.set(on(BrutalOption::CompanionWeaponDrop));
                            break;
                        case BrutalOption::MeleeGeometry:
                            g.mBrutalMeleeGeometry.set(on(BrutalOption::MeleeGeometry));
                            break;
                        case BrutalOption::MeleeSweepDebug:
                            g.mBrutalMeleeSweepDebug.set(on(BrutalOption::MeleeSweepDebug));
                            break;
                        case BrutalOption::ImpactEffects:
                            g.mBrutalImpactEffects.set(on(BrutalOption::ImpactEffects));
                            break;
                        case BrutalOption::BloodEffects:
                            g.mBrutalBloodEffects.set(on(BrutalOption::BloodEffects));
                            break;
                        case BrutalOption::SparkEffects:
                            g.mBrutalSparkEffects.set(on(BrutalOption::SparkEffects));
                            break;
                        case BrutalOption::BloodDecals:
                            g.mNpcBloodDecals.set(on(BrutalOption::BloodDecals));
                            break;
                        case BrutalOption::WeaponBlood:
                            g.mBrutalWeaponBlood.set(on(BrutalOption::WeaponBlood));
                            break;
                        case BrutalOption::WorldBlood:
                            g.mBrutalWorldBlood.set(on(BrutalOption::WorldBlood));
                            break;
                        case BrutalOption::KineticMovement:
                            g.mKineticPlayerMovement.set(on(BrutalOption::KineticMovement));
                            break;
                        case BrutalOption::ActiveBlocking:
                            g.mPlayerActiveShieldBlock.set(on(BrutalOption::ActiveBlocking));
                            break;
                        case BrutalOption::SwordParry:
                            g.mDarkMessiahSwordParry.set(on(BrutalOption::SwordParry));
                            break;
                        case BrutalOption::ComboAttacks:
                            g.mDarkMessiahComboAttacks.set(on(BrutalOption::ComboAttacks));
                            break;
                        case BrutalOption::NpcStagger:
                            g.mNpcHurtHealthFraction.set(on(BrutalOption::NpcStagger) ? .001f : 0.f);
                            break;
                        case BrutalOption::HitPose:
                            g.mBrutalHitPose.set(on(BrutalOption::HitPose));
                            break;
                        case BrutalOption::HitRecovery:
                            g.mPlayerHitRecovery.set(!on(BrutalOption::HitRecovery));
                            break;
                        case BrutalOption::WoundedNpcs:
                            g.mBrutalWoundedNpcs.set(on(BrutalOption::WoundedNpcs));
                            break;
                        case BrutalOption::NpcFlee:
                            g.mBrutalNpcFlee.set(on(BrutalOption::NpcFlee));
                            break;
                        case BrutalOption::NpcWeaponPickup:
                            g.mBrutalNpcWeaponPickup.set(on(BrutalOption::NpcWeaponPickup));
                            break;
                        case BrutalOption::Stamina:
                            g.mBrutalStamina.set(on(BrutalOption::Stamina));
                            break;
                        case BrutalOption::StaminaRegen:
                        {
                            const bool regenOn = effectiveFor(BrutalOption::StaminaRegen);
                            g.mBrutalStaminaRegen.set(regenOn);
                            g.mPlayerFatigueRegenFraction.set(
                                regenOn ? MWMechanics::BrutalStamina::PlayerRegenFraction : 0.f);
                            break;
                        }
                        case BrutalOption::StaminaCombat:
                            g.mBrutalStaminaCombat.set(effectiveFor(BrutalOption::StaminaCombat));
                            break;
                        case BrutalOption::StaminaSprint:
                            g.mBrutalStaminaSprint.set(effectiveFor(BrutalOption::StaminaSprint));
                            break;
                        case BrutalOption::StaminaVanillaMovement:
                            g.mBrutalStaminaVanillaMovement.set(effectiveFor(BrutalOption::StaminaVanillaMovement));
                            break;
                        case BrutalOption::WallBounce:
                            g.mBrutalWallBounce.set(on(BrutalOption::WallBounce));
                            break;
                        case BrutalOption::ControlsEnabled:
                            g.mBrutalControlsEnabled.set(on(BrutalOption::ControlsEnabled));
                            break;
                        case BrutalOption::Slide:
                            g.mBrutalSlide.set(on(BrutalOption::Slide));
                            break;
                        case BrutalOption::Clinch:
                            g.mBrutalClinch.set(on(BrutalOption::Clinch));
                            break;
                        case BrutalOption::FastAttacks:
                            g.mBrutalFastAttacks.set(on(BrutalOption::FastAttacks));
                            break;
                        case BrutalOption::SwapSideAttacks:
                            g.mBrutalSwapSideAttacks.set(on(BrutalOption::SwapSideAttacks));
                            break;
                        case BrutalOption::CombatSounds:
                            g.mBrutalCombatSounds.set(on(BrutalOption::CombatSounds));
                            break;
                        case BrutalOption::HeroVoice:
                            g.mBrutalHeroVoice.set(effectiveFor(BrutalOption::HeroVoice));
                            break;
                        case BrutalOption::DeathVoiceInterrupt:
                            g.mBrutalDeathVoiceInterrupt.set(on(BrutalOption::DeathVoiceInterrupt));
                            break;
                        case BrutalOption::Count:
                            break;
                    }
                };

                if (opt == BrutalOption::Enabled)
                {
                    applySingle(BrutalOption::Enabled);
                    for (std::size_t i = 0; i < kBrutalOptionDescriptors.size(); ++i)
                    {
                        const auto id = static_cast<BrutalOption>(i);
                        if (id != BrutalOption::Enabled)
                            applySingle(id);
                    }
                }
                else
                {
                    applySingle(opt);
                    switch (opt)
                    {
                        case BrutalOption::FirstPersonBody:
                            applySingle(BrutalOption::FirstPersonIdleHands);
                            break;
                        case BrutalOption::Ragdoll:
                            applySingle(BrutalOption::Dismemberment);
                            applySingle(BrutalOption::RagdollEnhancements);
                            applySingle(BrutalOption::KickAlwaysRagdoll);
                            applySingle(BrutalOption::NpcStandup);
                            break;
                        case BrutalOption::ClassicNpcAnimations:
                            applySingle(BrutalOption::NpcStandup);
                            break;
                        case BrutalOption::Stamina:
                            applySingle(BrutalOption::StaminaRegen);
                            applySingle(BrutalOption::StaminaCombat);
                            applySingle(BrutalOption::StaminaSprint);
                            applySingle(BrutalOption::StaminaVanillaMovement);
                            break;
                        case BrutalOption::CombatSounds:
                            applySingle(BrutalOption::HeroVoice);
                            break;
                        default:
                            break;
                    }
                }
                if (MWMechanics::brutalDmFirstPerson())
                    g.mFirstPersonFullBody.set(false); // Body awareness and arms have independent owners.
                MWBase::World* world = MWBase::Environment::get().getWorld();
                const auto player = MWMechanics::getPlayer();
                if (player.isEmpty())
                    return;
                const auto mechanics = MWBase::Environment::get().getMechanicsManager();
                auto& stats = player.getClass().getCreatureStats(player);
                if (!g.mBrutalClinch || g.mBrutalClassicFirstPerson || !g.mDarkMessiahSwordParry)
                    mechanics->cancelSwordClinch(player, "settings");
                if (!enabled || oldDual != MWMechanics::brutalDualWield() || oldClassic != g.mBrutalClassicFirstPerson || oldCombo != g.mDarkMessiahComboAttacks || oldFast != g.mBrutalFastAttacks)
                {
                    stats.mPowerStrike = {};
                    stats.mBrutalComboMultiplier = 1.f;
                    stats.mBrutalFastStrike = false;
                    stats.mBrutalOffhandStrike = false;
                }
                if (!enabled || (oldMovement && !g.mKineticPlayerMovement) || (oldSlide && !g.mBrutalSlide))
                    world->clearActorExternalVelocity(player);
                if (!enabled || (!g.mPlayerActiveShieldBlock && !g.mDarkMessiahSwordParry))
                {
                    stats.mBrutalBlockRequested = stats.mBrutalBlockRaised = stats.mBrutalParry = false;
                }
                const auto reload = [world](const MWWorld::Ptr& ptr) {
                    if (auto* animation = dynamic_cast<MWRender::WeaponActorAnimation*>(world->getAnimation(ptr)))
                        animation->reloadBrutalAnimations();
                };
                if (!MWMechanics::brutalDualWield())
                {
                    auto& inventory = player.getClass().getInventoryStore(player);
                    const auto left = inventory.getSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                    if (left != inventory.end() && left->getType() == ESM::Weapon::sRecordId)
                        inventory.unequipSlot(MWWorld::InventoryStore::Slot_CarriedLeft);
                }
                // The master switch also changes which external first-person KFs are bound in classic mode.
                if (opt == BrutalOption::Enabled || oldDual != MWMechanics::brutalDualWield()
                    || oldClassic != g.mBrutalClassicFirstPerson || oldBody != g.mBrutalFirstPersonBody)
                    reload(player);
                else if (oldBlock != g.mPlayerActiveShieldBlock || oldCombo != g.mDarkMessiahComboAttacks || oldFast != g.mBrutalFastAttacks)
                    mechanics->forceStateUpdate(player);
                if (MWMechanics::brutalDmFirstPerson())
                    if (auto* camera = world->getCamera())
                        camera->setMode(MWRender::Camera::Mode::FirstPerson, true);
                if (oldNpc != g.mBrutalClassicNpcAnimations || oldBlood != g.mNpcBloodDecals)
                {
                    std::vector<MWWorld::Ptr> actors;
                    mechanics->getActorsInRange(player.getRefData().getPosition().asVec3(), 1e7f, actors);
                    for (const auto& ptr : actors)
                    {
                        if (ptr == player)
                            continue;
                        const bool changePack = oldNpc != g.mBrutalClassicNpcAnimations;
                        if (changePack && (ptr.getClass().isNpc()
                                || (ptr.getClass().isBipedal(ptr) && ptr.getClass().hasInventoryStore(ptr))))
                            reload(ptr);
                        if (oldBlood != g.mNpcBloodDecals && !(changePack && ptr.getClass().isNpc()))
                        {
                            // A skeleton reload stops an existing ragdoll.
                            // Decals only need the current skin and its cuts.
                            if (auto* animation = dynamic_cast<MWRender::ActorAnimation*>(world->getAnimation(ptr)))
                                animation->refreshBloodDecals();
                        }
                    }
                }
            }, "SetBrutalOption");
        };
        actor["getKickFootPosition"] = [](const SelfObject& self) -> sol::optional<osg::Vec3f> {
            if (self.ptr() != MWMechanics::getPlayer())
                return sol::nullopt;
            const auto* actorAnim = dynamic_cast<const MWRender::NpcAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(self.ptr()));
            if (!actorAnim)
                return sol::nullopt;
            if (const auto bootWorld = actorAnim->getCachedProceduralKickBoot())
                return *bootWorld;
            const auto* body = MWBase::Environment::get().getWorld()->isFirstPerson()
                ? actorAnim->getBodyAwarenessAnimation() : actorAnim;
            if (!body)
                return sol::nullopt;
            const auto group = body->getActiveGroup(MWRender::BoneGroup_LowerBody);
            const bool impaleLeftKick = group == "brutal_impale_kick";
            if (group != "brutal_kick1h" && group != "brutal_kick1h_low" && group != "brutal_kick" && !impaleLeftKick)
                return sol::nullopt;
            // Ordinary kicks use the right boot; the sword impale kick uses the left boot.
            // Sample the boot on the displayed skeleton, including race and equipment scaling.
            const auto foot = body->tryGetBoneWorldMatrixReadOnly(impaleLeftKick ? "Bip01 L Foot" : "Bip01 R Foot");
            if (!foot)
                return sol::nullopt;
            if (const auto toe = body->tryGetBoneWorldMatrixReadOnly(impaleLeftKick ? "Bip01 L Toe0" : "Bip01 R Toe0"))
                return osg::Vec3f((foot->getTrans() + toe->getTrans()) * .5f);
            return osg::Vec3f(foot->getTrans());
        };
        actor["getKickElevation"] = [](const SelfObject& self) -> sol::optional<float> {
            if (self.ptr() != MWMechanics::getPlayer())
                return sol::nullopt;
            const auto* actorAnim = dynamic_cast<const MWRender::NpcAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(self.ptr()));
            if (!actorAnim)
                return sol::nullopt;
            return actorAnim->getProceduralKickElevation();
        };
        actor["armBrutalShieldBash"] = [context](const SelfObject& self, const Object& shield, float speed,
                                           bool props, bool ragdolls) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("armBrutalShieldBash requires player SELF");
            const MWWorld::Ptr shieldPtr = shield.ptrOrEmpty();
            if (shieldPtr.isEmpty())
                return;
            MWWorld::Player::ShieldBash bash;
            bash.mShield = shieldPtr.getCellRef().getRefId();
            bash.mPushSpeed = std::isfinite(speed) ? std::clamp(speed, 1.f, 1000.f) : 300.f;
            bash.mDynamicProps = props;
            bash.mRagdolls = ragdolls;
            context.mLuaManager->addAction([bash] {
                MWBase::Environment::get().getWorld()->getPlayer().mShieldBash = bash;
            }, "ArmBrutalShieldBash");
        };
        actor["cancelBrutalShieldBash"] = [context](const SelfObject& self) {
            if (self.ptr() == MWMechanics::getPlayer())
                context.mLuaManager->addAction([] {
                    MWBase::Environment::get().getWorld()->getPlayer().mShieldBash.reset();
                }, "CancelBrutalShieldBash");
        };
        actor["armBrutalPlayerKick"] = [context](const SelfObject& self, sol::table opts) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("armBrutalPlayerKick requires player SELF");
            const auto finiteOr = [](float v, float fallback) { return std::isfinite(v) ? v : fallback; };
            MWBase::MechanicsManager::BrutalPlayerKickConfig cfg;
            cfg.mPushSpeed = std::clamp(finiteOr(opts.get_or("pushSpeed", 460.f), 460.f), 1.f, 1000.f);
            cfg.mSuperKickSpeed = std::clamp(finiteOr(opts.get_or("superKickSpeed", 460.f), 460.f), 1.f, 1000.f);
            cfg.mRagdollKickSpeed = std::clamp(finiteOr(opts.get_or("ragdollKickSpeed", 420.f), 420.f), 1.f, 1500.f);
            cfg.mHealthDamage = std::max(0.f, finiteOr(opts.get_or("healthDamage", 6.f), 6.f));
            cfg.mSuperKickHealthDamage = std::max(0.f, finiteOr(opts.get_or("superKickHealthDamage", 12.f), 12.f));
            cfg.mFatigueDamage = std::max(0.f, finiteOr(opts.get_or("fatigueDamage", 35.f), 35.f));
            const double kickId = opts.get_or("superKickId", 0.0);
            if (std::isfinite(kickId) && kickId >= 1.0 && kickId <= 9007199254740991.0 && std::floor(kickId) == kickId)
                cfg.mSuperKickId = static_cast<std::uint64_t>(kickId);
            cfg.mRagdollEnabled = opts.get_or("ragdollEnabled", true);
            cfg.mDynamicProps = opts.get_or("dynamicProps", true);
            cfg.mCombatSounds = opts.get_or("combatSounds", true);
            cfg.mKickAlwaysRagdoll = opts.get_or("kickAlwaysRagdoll", false);
            context.mLuaManager->addAction([cfg] {
                MWBase::Environment::get().getMechanicsManager()->armBrutalPlayerKick(cfg);
            }, "ArmBrutalPlayerKick");
        };
        actor["cancelBrutalPlayerKick"] = [context](const SelfObject& self) {
            if (self.ptr() != MWMechanics::getPlayer())
                return;
            context.mLuaManager->addAction([] {
                MWBase::Environment::get().getMechanicsManager()->cancelBrutalPlayerKick();
            }, "CancelBrutalPlayerKick");
        };
        actor["getSceneryMass"] = [](const Object& object) {
            const auto ptr = object.ptrOrEmpty();
            return ptr.isEmpty() ? 0.f : MWBase::Environment::get().getWorld()->getSceneryMass(ptr);
        };
        actor["canHoldObject"] = [](const Object& object) {
            const auto ptr = object.ptrOrEmpty();
            return !ptr.isEmpty() && MWBase::Environment::get().getWorld()->canHoldObject(ptr);
        };
        actor["findDetachedGrabFragment"] = [](const SelfObject& self, Misc::FiniteVec3f from, Misc::FiniteVec3f to)
            -> std::tuple<sol::optional<LObject>, unsigned> {
            const auto [corpse, fragment]
                = MWBase::Environment::get().getWorld()->findDetachedGrabFragment(self.ptr(), from, to);
            if (corpse.isEmpty())
                return { sol::nullopt, 0 };
            return { LObject(corpse), fragment };
        };
        actor["setBrutalCarryingObject"] = [context](const SelfObject& self, bool carrying,
            sol::optional<bool> windingUp) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("setBrutalCarryingObject requires player SELF");
            const bool throwWindup = carrying && windingUp.value_or(false);
            context.mLuaManager->addAction([object = Object(self), carrying, throwWindup] {
                const auto ptr = object.ptrOrEmpty();
                if (ptr.isEmpty() || !ptr.getClass().isActor())
                    return;
                auto& stats = ptr.getClass().getCreatureStats(ptr);
                stats.mBrutalCarryingObject = carrying;
                stats.mBrutalThrowWindup = throwWindup;
                if (carrying)
                {
                    stats.setDrawState(MWMechanics::DrawState::Nothing);
                    stats.mBrutalBlockRequested = stats.mBrutalBlockRaised
                        = stats.mBrutalParry = false;
                }
                MWBase::Environment::get().getMechanicsManager()->forceStateUpdate(ptr);
            }, "SetBrutalCarryingObject");
        };
        actor["armPowerStrike"] = [context](const SelfObject& self, std::string token,
            sol::optional<Misc::FiniteFloat> multiplier, sol::optional<Misc::FiniteFloat> minimumStrength) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("Power strike requires player SELF");
            const float mult = multiplier ? float(*multiplier) : 4.f;
            const float minimum = minimumStrength ? float(*minimumStrength) : 0.8f;
            if (token.empty() || token.size() > 64 || mult < 1.f || mult > 8.f || minimum < 0.f || minimum > 1.f)
                throw std::runtime_error("Invalid power strike token, multiplier [1,8], or minimum strength [0,1]");
            context.mLuaManager->addAction([object=Object(self), token=std::move(token), mult, minimum] {
                const auto ptr = object.ptrOrEmpty();
                if (ptr.isEmpty() || ptr.getClass().getCreatureStats(ptr).isDead()) return;
                auto& inv = ptr.getClass().getInventoryStore(ptr);
                const auto it = inv.getSlot(MWWorld::InventoryStore::Slot_CarriedRight);
                if (it == inv.end() || it->getType() != ESM::Weapon::sRecordId) return;
                const auto type = it->get<ESM::Weapon>()->mBase->mData.mType;
                if (MWMechanics::getWeaponType(type)->mWeaponClass != ESM::WeaponType::Melee
                    && !(MWMechanics::physicalProjectiles() && MWMechanics::supportsRangedFinisher(type)))
                    return;
                auto& armed = ptr.getClass().getCreatureStats(ptr).mPowerStrike;
                if (ptr.getClass().getCreatureStats(ptr).mLastConsumedPowerStrikeToken != token
                    && (armed.token.empty() || armed.token == token))
                    armed = { token, MWWorld::SafePtr(*it), mult, minimum };
            }, "ArmPowerStrike");
        };
        actor["cancelPowerStrike"] = [context](const SelfObject& self, std::string token) {
            if (self.ptr() != MWMechanics::getPlayer()) throw std::runtime_error("Power strike requires player SELF");
            context.mLuaManager->addAction([object=Object(self), token=std::move(token)] {
                const auto ptr = object.ptrOrEmpty();
                if (ptr.isEmpty()) return;
                auto& armed = ptr.getClass().getCreatureStats(ptr).mPowerStrike;
                if (armed.token == token)
                {
                    armed = {};
                    ptr.getClass().getCreatureStats(ptr).mBrutalPowerCounter = {};
                }
            }, "CancelPowerStrike");
        };
        actor["getPowerStrikeToken"] = [](const SelfObject& self, sol::optional<bool> consumed) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("Power strike requires player SELF");
            const auto& stats = self.ptr().getClass().getCreatureStats(self.ptr());
            return consumed.value_or(false) ? stats.mLastConsumedPowerStrikeToken : stats.mPowerStrike.token;
        };

        actor["isAttackExhausted"] = [](const SelfObject& self) {
            return MWMechanics::isBrutalMeleeExhausted(self.ptr());
        };

        actor["stagger"] = [context](const SelfObject& self, sol::optional<bool> light, sol::optional<bool> charged) {
            const auto initial = self.ptr();
            if (!initial.getClass().isActor() || initial == MWMechanics::getPlayer())
                throw std::runtime_error("Stagger requires a non-player actor SELF");
            if (!initial.isInCell() || !initial.getRefData().isEnabled()
                || initial.getClass().getCreatureStats(initial).isDead())
                return false;
            context.mLuaManager->addAction([object = Object(self), light = light.value_or(false),
                charged = charged.value_or(false)] {
                const auto ptr = object.ptrOrEmpty();
                if (ptr.isEmpty() || !ptr.isInCell() || !ptr.getRefData().isEnabled()) return;
                auto& stats = ptr.getClass().getCreatureStats(ptr);
                auto& reaction = stats.mBrutalHitReaction;
                const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
                if (light && (now < reaction.mProtectedUntil || now < reaction.mReplyUntil
                        || now < reaction.mCounterUntil)) return;
                if (charged && now < reaction.mHeavyProtectedUntil) return;
                if (MWBase::Environment::get().getMechanicsManager()->staggerActor(ptr))
                {
                    if (light) reaction.mLightReaction = true;
                    if (charged && stats.mBrutalHeavyPressure >= 2 && now - stats.mBrutalLastHeavyPressureAt <= 6.)
                        reaction.mHeavyReaction = true;
                }
            }, "StaggerNpc");
            return true; // Accepted for the main-thread controller; death/unload is rechecked there.
        };

        actor["configureSwordClinch"] = [context](const SelfObject& self, sol::table options) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("configureSwordClinch requires player SELF");
            const bool enabled = options["enabled"].get_or(false);
            const int required = options["requiredClicks"].get_or(3);
            const float duration = options["duration"].get_or(1.4333333f);
            const float distance = options["distance"].get_or(81.07684f);
            const float cooldownPerTarget = options["cooldownPerTarget"].get_or(0.f);
            const float globalCooldown = options["globalCooldown"].get_or(0.f);
            const float entryGrace = options["entryGrace"].get_or(0.f);
            const float minStamina = options["minStamina"].get_or(0.f);
            const float staminaCost = options["staminaCost"].get_or(0.f);
            const bool scaleClicks = options["scaleClicks"].get_or(false);
            const bool scaleLossDamage = options["scaleLossDamage"].get_or(false);
            if (required < 1 || required > 30 || !std::isfinite(duration) || duration < .5f || duration > 5.f
                || !std::isfinite(distance) || distance < 55.f || distance > 125.f
                || !std::isfinite(cooldownPerTarget) || cooldownPerTarget < 0.f || cooldownPerTarget > 120.f
                || !std::isfinite(globalCooldown) || globalCooldown < 0.f || globalCooldown > 60.f
                || !std::isfinite(entryGrace) || entryGrace < 0.f || entryGrace > 0.8f
                || !std::isfinite(minStamina) || minStamina < 0.f || minStamina > 0.8f
                || !std::isfinite(staminaCost) || staminaCost < 0.f || staminaCost > 0.5f)
                throw std::runtime_error("Invalid clinch configuration");
            context.mLuaManager->addAction(
                [object = Object(self), enabled, required, duration, distance, cooldownPerTarget, globalCooldown,
                    entryGrace, minStamina, staminaCost, scaleClicks, scaleLossDamage] {
                    const auto ptr = object.ptrOrEmpty();
                    if (ptr.isEmpty()) return;
                    auto& stats = ptr.getClass().getCreatureStats(ptr);
                    stats.mBrutalClinchEnabled = enabled;
                    stats.mBrutalClinchRequiredClicks = required;
                    stats.mBrutalClinchDuration = duration;
                    stats.mBrutalClinchDistance = distance;
                    stats.mBrutalClinchCooldownPerTarget = cooldownPerTarget;
                    stats.mBrutalClinchGlobalCooldown = globalCooldown;
                    stats.mBrutalClinchEntryGrace = entryGrace;
                    stats.mBrutalClinchMinStamina = minStamina;
                    stats.mBrutalClinchStaminaCost = staminaCost;
                    stats.mBrutalClinchScaleClicks = scaleClicks;
                    stats.mBrutalClinchScaleLossDamage = scaleLossDamage;
                    if (!enabled)
                        MWBase::Environment::get().getMechanicsManager()->cancelSwordClinch(ptr, "disabled");
                },
                "ConfigureSwordClinch");
        };
        actor["_isSwordClinchActive"] = [](const SelfObject& object) {
            const MWWorld::Ptr ptr = object.ptrOrEmpty();
            return !ptr.isEmpty() && ptr.getClass().isActor()
                && ptr.getClass().getCreatureStats(ptr).mBrutalClinchActive;
        };
        actor["_isSwordClinchLosing"] = [](const SelfObject& object) {
            const MWWorld::Ptr ptr = object.ptrOrEmpty();
            return !ptr.isEmpty() && ptr.getClass().isActor()
                && ptr.getClass().getCreatureStats(ptr).mBrutalClinchPhase == 4;
        };
        actor["getSwordClinchState"] = [lua = context.mLua](const Object& object) {
            const auto& ptr = object.ptr();
            if (!ptr.getClass().isActor())
                throw std::runtime_error("getSwordClinchState requires an actor");
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            sol::table result(lua->unsafeState(), sol::create);
            result["active"] = stats.mBrutalClinchActive;
            result["pending"] = !stats.mBrutalClinchActive && !stats.mBrutalClinchOpponent.ptrOrEmpty().isEmpty();
            result["id"] = stats.mBrutalClinchId;
            static constexpr std::array<std::string_view, 5> phases{ "idle", "align", "contest", "win", "lose" };
            result["phase"] = phases.at(stats.mBrutalClinchPhase);
            result["clicks"] = stats.mBrutalClinchClicks;
            result["requiredClicks"] = stats.mBrutalClinchTarget;
            result["progress"] = stats.mBrutalClinchTarget > 0
                ? std::clamp(float(stats.mBrutalClinchClicks) / stats.mBrutalClinchTarget, 0.f, 1.f) : 0.f;
            result["remaining"] = stats.mBrutalClinchRemaining;
            result["elapsed"] = stats.mBrutalClinchElapsed;
            result["group"] = stats.mBrutalClinchPhase == 3 ? "brutal_clinch_win"
                : stats.mBrutalClinchPhase == 4 ? "brutal_clinch_lose"
                : stats.mBrutalClinchActive ? "brutal_clinch" : "";
            if (const auto opp = stats.mBrutalClinchOpponent.ptrOrEmpty(); !opp.isEmpty())
                result["opponent"] = object.isGObject()
                    ? sol::make_object(lua->unsafeState(), GObject(opp))
                    : sol::make_object(lua->unsafeState(), LObject(opp));
            result["lastResultId"] = stats.mBrutalClinchLastResultId;
            result["lastResult"] = stats.mBrutalClinchLastResult;
            result["lastReason"] = stats.mBrutalClinchLastReason;
            const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
            result["cooldownRemaining"] = std::max(0.0, stats.mBrutalClinchCooldownUntil - now);
            return result;
        };
        // Where the two rendered blades cross now, or nil while they are apart.
        actor["_getSwordClinchContact"] = [](const SelfObject& self, std::uint64_t id) -> sol::optional<osg::Vec3f> {
            const MWWorld::Ptr ptr = self.ptrOrEmpty();
            if (ptr.isEmpty() || ptr != MWMechanics::getPlayer())
                return sol::nullopt;
            const auto* animation = dynamic_cast<const MWRender::NpcAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(ptr));
            if (animation)
            {
                if (const auto point = animation->getSwordClinchContact(id))
                    return *point;
            }
            return sol::nullopt;
        };
        actor["_getSwordClinchGeometryForAudit"] = [lua = context.mLua](const SelfObject& self) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("_getSwordClinchGeometryForAudit requires player SELF");
            sol::table result(lua->unsafeState(), sol::create);
            const auto* animation = dynamic_cast<const MWRender::NpcAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(self.ptr()));
            if (!animation)
                return result;
            const auto& a = animation->getSwordClinchGeometryForAudit();
            result["active"] = a.active;
            result["fitted"] = a.fitted;
            result["clamped"] = a.clamped;
            result["frame"] = a.frame;
            result["phase"] = a.phase;
            result["elapsed"] = a.elapsed;
            result["sourceElapsed"] = a.sourceElapsed;
            result["weight"] = a.weight;
            result["rawGap"] = a.rawGap;
            result["finalGap"] = a.finalGap;
            result["cameraError"] = a.cameraError;
            result["exposureScale"] = a.exposureScale;
            result["correction"] = a.correction;
            result["requestedCorrection"] = a.requestedCorrection;
            result["playerHilt"] = a.playerHilt;
            result["playerAxis"] = a.playerAxis;
            result["opponentHilt"] = a.opponentHilt;
            result["opponentAxis"] = a.opponentAxis;
            result["playerRange"] = a.playerRange;
            result["opponentRange"] = a.opponentRange;
            result["playerContact"] = a.playerContact;
            result["opponentContact"] = a.opponentContact;
            result["playerParameter"] = a.playerParameter;
            result["opponentParameter"] = a.opponentParameter;
            return result;
        };
        actor["cancelSwordClinch"] = [context](const SelfObject& self) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("cancelSwordClinch requires player SELF");
            context.mLuaManager->addAction([object = Object(self)] {
                const auto ptr = object.ptrOrEmpty();
                if (!ptr.isEmpty())
                    MWBase::Environment::get().getMechanicsManager()->cancelSwordClinch(ptr, "requested");
            }, "CancelSwordClinch");
        };

        actor["setShieldBlock"] = [context](const SelfObject& self, bool held) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("setShieldBlock requires player SELF");
            context.mLuaManager->addAction([object = Object(self), held] {
                const auto ptr = object.ptrOrEmpty();
                if (!ptr.isEmpty())
                    ptr.getClass().getCreatureStats(ptr).mBrutalBlockRequested = held;
            }, "ShieldBlockRequest");
        };
        actor["_setNpcGuardHoldForAudit"] = [context](const SelfObject& self, bool held) {
            context.mLuaManager->addAction([object = Object(self), held] {
                const auto ptr = object.ptrOrEmpty();
                if (!ptr.isEmpty() && ptr != MWMechanics::getPlayer())
                {
                    auto& stats = ptr.getClass().getCreatureStats(ptr);
                    stats.mBrutalAuditGuardHold = held;
                    if (!held)
                    {
                        stats.mBrutalNpcGuardRequested = false;
                        stats.mBrutalGuardUntil = 0.0;
                    }
                }
            }, "NpcGuardHoldAudit");
        };
        // Dark Messiah gait for the kinetic player: 1 walk, 2 run (default), 3 sprint;
        // 0 restores Morrowind's run stance. Stamina rules stay in the mod.
        actor["setKineticGait"] = [context](const SelfObject& self, int gait) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("setKineticGait requires player SELF");
            if (gait < 0 || gait > 3)
                throw std::runtime_error("setKineticGait: gait must be 0..3");
            context.mLuaManager->addAction([object = Object(self), gait] {
                const auto ptr = object.ptrOrEmpty();
                if (!ptr.isEmpty())
                    ptr.getClass().getCreatureStats(ptr).mBrutalGait = gait;
            }, "KineticGait");
        };
        actor["getKineticGait"] = [](const Object& object) {
            const auto& ptr = object.ptr();
            return ptr.getClass().isActor() ? ptr.getClass().getCreatureStats(ptr).mBrutalGait : 0;
        };
        actor["getKineticCadence"] = [](const SelfObject& self) {
            const auto* animation = dynamic_cast<const MWRender::NpcAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(self.ptr()));
            return animation ? animation->getLocomotionCadence() : 1.f;
        };
        actor["requestKineticSlide"] = [context](const SelfObject& self) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("requestKineticSlide requires player SELF");
            context.mLuaManager->addAction([object = Object(self)] {
                const auto ptr = object.ptrOrEmpty();
                if (!ptr.isEmpty() && (!ptr.getClass().isNpc() || !ptr.getClass().getNpcStats(ptr).isWerewolf()))
                    ptr.getClass().getCreatureStats(ptr).mBrutalSlideRequested = true;
            }, "KineticSlide");
        };
        actor["tripKineticSlideNpc"] = [context](const SelfObject& self, const Object& target,
                                               Misc::FiniteVec3f value, sol::optional<bool> brake) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("tripKineticSlideNpc requires player SELF");
            const osg::Vec3f kick = value;
            if (kick.length2() < 1.f || kick.length2() > 1000.f * 1000.f)
                throw std::runtime_error("Slide trip velocity must be 1..1000 units/s");
            const bool stopOnImpact = brake.value_or(false);
            // Queue directly from SELF: an additional global-script relay can
            // leave the standing hull in the way for another low-FPS frame.
            context.mLuaManager->addAction([sourceObject = Object(self), target, kick, stopOnImpact] {
                const auto source = sourceObject.ptrOrEmpty(), victim = target.ptrOrEmpty();
                const auto world = MWBase::Environment::get().getWorld();
                if (source.isEmpty() || victim.isEmpty() || source != world->getPlayerPtr()
                    || !source.isInCell() || !victim.isInCell() || source.getCell() != victim.getCell()
                    || source == victim || !victim.getClass().isActor()
                    || !victim.getRefData().isEnabled() || !victim.getRefData().getBaseNode())
                    return;
                auto& stats = source.getClass().getCreatureStats(source);
                if (stats.isDead() || stats.isParalyzed()
                    || (source.getClass().isNpc() && source.getClass().getNpcStats(source).isWerewolf())
                    || stats.mBrutalSlidePhase == 0 || stats.mBrutalSlidePhase == 3
                    || !stats.mBrutalSliding || !stats.mBrutalSlideLow
                    || victim.getClass().getCreatureStats(victim).isDead())
                    return;
                const auto sourcePosition = source.getRefData().getPosition().asVec3();
                const auto targetPosition = victim.getRefData().getPosition().asVec3();
                if ((targetPosition - sourcePosition).length2() > 170.f * 170.f)
                    return;
                const auto from = sourcePosition + osg::Vec3f(0, 0, 20);
                const auto to = targetPosition + osg::Vec3f(0, 0, 20);
                constexpr int coverMask = MWPhysics::Layers::WORLD | MWPhysics::Layers::DOOR
                    | MWPhysics::Layers::HEIGHTMAP | MWPhysics::Layers::DYNAMIC_WORLD;
                const auto cover = world->getRayCasting()->castRay(from, to, {source, victim}, {}, coverMask);
                if (cover.mHit && (cover.mHitPos - from).length() + .05f < (to - from).length())
                    return;
                // This handoff neither deals damage nor consumes a sword/kick
                // charge. The existing knockdown owns physics and equipment.
                world->applyNpcKick(victim, kick, source, true, true);
                if (stopOnImpact)
                {
                    stats.mBrutalSlideImpactStop = true;
                    stats.mBrutalSlideBrakeScale = std::min(stats.mBrutalSlideBrakeScale, .30f);
                }
            }, "KineticSlideTrip");
            return true; // Request queued; the action revalidates current contact conditions.
        };
        actor["getKineticSlide"] = [context](const Object& object) {
            const auto& ptr = object.ptr();
            if (!ptr.getClass().isActor())
                throw std::runtime_error("getKineticSlide requires an actor");
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            sol::table result(context.mLua->unsafeState(), sol::create);
            if (ptr == MWMechanics::getPlayer() && Settings::game().mBrutalEnabled
                && Settings::game().mKineticPlayerMovement)
            {
                const float speed = stats.getAttribute(ESM::Attribute::Speed).getModified();
                result["sprintSpeed"] = MWPhysics::PlayerKinetics::sprintMotion(speed).mSpeed;
            }
            result["phase"] = stats.mBrutalSlidePhase;
            result["moving"] = stats.mBrutalSliding;
            result["low"] = stats.mBrutalSlideLow || stats.mBrutalSlideBlocked;
            result["blocked"] = stats.mBrutalSlideBlocked;
            result["blend"] = stats.mBrutalSlideBlend;
            result["attacking"] = stats.mBrutalSlideAttack;
            result["downhill"] = stats.mBrutalSlideDownhill;
            result["groundNormal"] = stats.mBrutalSlideGroundNormal;
            result["groundPoint"] = stats.mBrutalSlideGroundPoint;
            return result;
        };
        const auto cutMask = [context](const Object& object) -> unsigned {
            const MWWorld::Ptr ptr = object.ptrOrEmpty();
            if (ptr.isEmpty() || !ptr.getClass().isActor())
                return 0;
            if (ptr.getType() == ESM::REC_CREA
                && MWPhysics::tryFindCachedCreatureRig(ptr).mStatus == MWPhysics::CachedCreatureRigStatus::Uncached)
            {
                context.mLuaManager->addAction(
                    [object] {
                        const auto p = object.ptrOrEmpty();
                        if (!p.isEmpty() && p.getType() == ESM::REC_CREA)
                            MWPhysics::findCreatureRig(p);
                    },
                    "WarmCreatureRigForDismember");
                return 0;
            }
            const auto* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr);
            return MWPhysics::classifyDismemberment(ptr, animation, MWPhysics::CutUse::New, false, true).mask();
        };
        actor["getBrutalCutMask"] = cutMask;
        actor["canBrutalDismember"] = [cutMask](const Object& object) { return cutMask(object) != 0; };
        actor["isHeadSevered"] = [](const Object& object) {
            const MWWorld::Ptr ptr = object.ptrOrEmpty();
            if (ptr.isEmpty() || !ptr.getClass().isActor())
                return false;
            const auto* animation = dynamic_cast<const MWRender::ActorAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(ptr));
            return animation && animation->isHeadSevered();
        };
        actor["getCutState"] = [](const Object& object) {
            const MWWorld::Ptr ptr = object.ptrOrEmpty();
            if (ptr.isEmpty() || !ptr.getClass().isActor())
                return std::string();
            return MWBase::Environment::get().getWorld()->getNpcCutState(ptr);
        };
        actor["getHeadCutPoseData"] = [](const Object& object) {
            const MWWorld::Ptr ptr = object.ptrOrEmpty();
            if (ptr.isEmpty() || !ptr.getClass().isActor())
                return std::string();
            const auto* animation = dynamic_cast<const MWRender::ActorAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(ptr));
            return animation ? animation->getHeadCutPoseData() : std::string();
        };
        actor["getTorsoSeveredPoseData"] = [](const Object& object) {
            const MWWorld::Ptr ptr = object.ptrOrEmpty();
            if (ptr.isEmpty() || !ptr.getClass().isActor())
                return std::string();
            return MWBase::Environment::get().getWorld()->getNpcBisectionPoseData(ptr);
        };
        actor["getSeveredLimbsMask"] = [](const Object& object) {
            const MWWorld::Ptr ptr = object.ptrOrEmpty();
            if (ptr.isEmpty() || !ptr.getClass().isActor())
                return 0u;
            return MWBase::Environment::get().getWorld()->getNpcRagdollStatus(ptr).mLimbsMask;
        };
        actor["getLimbSeveringPoseData"] = [](const Object& object) {
            const MWWorld::Ptr ptr = object.ptrOrEmpty();
            if (ptr.isEmpty() || !ptr.getClass().isActor())
                return std::pair<std::string, std::string>{};
            return MWBase::Environment::get().getWorld()->getNpcLimbSeveringPoseData(ptr);
        };
        actor["MAX_RAGDOLL_POSE_BYTES"] = MWPhysics::Ragdoll::MaxPoseBytes;
        actor["getRagdollPoseData"] = [](const Object& object) {
            const MWWorld::Ptr ptr = object.ptrOrEmpty();
            if (ptr.isEmpty() || !ptr.getClass().isActor())
                return std::string();
            return MWBase::Environment::get().getWorld()->getNpcRagdollPoseData(ptr);
        };
        actor["getWallPinData"] = [lua = context.mLua](const Object& object) -> sol::object {
            const MWWorld::Ptr ptr = object.ptrOrEmpty();
            if (ptr.isEmpty() || !ptr.getClass().isActor())
                return sol::nil;
            MWWorld::Ptr weapon, surface;
            const std::string data
                = MWBase::Environment::get().getWorld()->getNpcWallPinData(ptr, weapon, surface);
            if (data.empty() || weapon.isEmpty())
                return sol::nil;
            sol::table result(lua->unsafeState(), sol::create);
            result["data"] = data;
            result["weapon"] = object.isGObject()
                ? sol::make_object(lua->unsafeState(), GObject(weapon))
                : sol::make_object(lua->unsafeState(), LObject(weapon));
            if (!surface.isEmpty())
                result["surface"] = object.isGObject()
                    ? sol::make_object(lua->unsafeState(), GObject(surface))
                    : sol::make_object(lua->unsafeState(), LObject(surface));
            return result;
        };
        actor["isTorsoSevered"] = [](const Object& object) {
            const MWWorld::Ptr ptr = object.ptrOrEmpty();
            if (ptr.isEmpty() || !ptr.getClass().isActor())
                return false;
            const auto* animation = dynamic_cast<const MWRender::ActorAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(ptr));
            return animation && animation->isTorsoSevered();
        };
        actor["_getDeathCameraClearanceForAudit"] = [lua = context.mLua](const SelfObject& self, const osg::Vec3f& eye,
                                                     const osg::Vec3f& forward, const osg::Vec3f& right) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("_getDeathCameraClearanceForAudit requires player SELF");
            const auto* animation = dynamic_cast<const MWRender::NpcAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(self.ptr()));
            sol::table state(lua->unsafeState(), sol::create);
            if (animation)
            {
                for (const auto& [name, value] : animation->getDeathCameraClearanceForAudit(eye))
                    state[name] = value;
                if (const auto head = animation->tryGetBoneWorldMatrixReadOnly("Bip01 Head"))
                {
                    osg::Vec3f position, scale;
                    osg::Quat orientation, stretch;
                    head->decompose(position, orientation, scale, stretch);
                    state["forwardInHead"] = orientation.inverse() * forward;
                    state["rightInHead"] = orientation.inverse() * right;
                }
                if (const auto neck = animation->tryGetBoneWorldMatrixReadOnly("Bip01 Neck"))
                {
                    osg::Vec3f towardNeck = osg::Vec3f(neck->getTrans()) - eye;
                    if (towardNeck.normalize() > .001f)
                        state["neckAngle"] = osg::RadiansToDegrees(std::acos(std::clamp(towardNeck * forward, -1.f, 1.f)));
                }
            }
            return state;
        };
        actor["_getHeightStateForAudit"] = [lua = context.mLua](const Object& object) {
            const auto& ptr = object.ptr();
            if (!ptr.getClass().isActor())
                throw std::runtime_error("_getHeightStateForAudit requires an actor");
            auto world = MWBase::Environment::get().getWorld();
            sol::table state(lua->unsafeState(), sol::create);
            state["position"] = ptr.getRefData().getPosition().asVec3();
            state["referenceScale"] = ptr.getCellRef().getScale();
            osg::Vec3f scale(ptr.getCellRef().getScale(), ptr.getCellRef().getScale(), ptr.getCellRef().getScale());
            ptr.getClass().adjustScale(ptr, scale, true);
            state["renderScale"] = scale;
            state["collisionHalfExtents"] = world->getHalfExtents(ptr);
            state["visualHalfExtents"] = world->getHalfExtents(ptr, true);
            state["onGround"] = world->isOnGround(ptr);
            const auto* animation = world->getAnimation(ptr);
            state["hasAnimation"] = animation != nullptr;
            if (!animation)
                return state;
            state["legsYawRadians"] = animation->getLegsYawRadians();
            state["upperBodyYawRadians"] = animation->getUpperBodyYawRadians();
            state["hasRootRotationController"] = animation->hasRootRotationControllerForAudit();
            if (const auto root = animation->tryGetBoneWorldMatrixReadOnly("Bip01"))
                state["rootForward"] = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), *root);
            for (const auto& [field, bone] : std::array<std::pair<const char*, const char*>, 18>{ {
                { "head", "Bip01 Head" }, { "neck", "Bip01 Neck" }, { "pelvis", "Bip01 Pelvis" },
                { "waist", "Bip01 Spine1" },
                { "leftFoot", "Bip01 L Foot" }, { "rightFoot", "Bip01 R Foot" },
                { "leftToe", "Bip01 L Toe0" }, { "rightToe", "Bip01 R Toe0" },
                { "leftKnee", "Bip01 L Calf" }, { "rightKnee", "Bip01 R Calf" },
                { "leftHip", "Bip01 L Thigh" }, { "rightHip", "Bip01 R Thigh" },
                { "leftShoulder", "Bip01 L UpperArm" }, { "rightShoulder", "Bip01 R UpperArm" },
                { "leftElbow", "Bip01 L Forearm" }, { "rightElbow", "Bip01 R Forearm" },
                { "leftHand", "Bip01 L Hand" }, { "rightHand", "Bip01 R Hand" } } })
                if (const auto matrix = animation->tryGetBoneWorldMatrixReadOnly(bone))
                    state[field] = osg::Vec3f(matrix->getTrans());
            if (const auto weapon = animation->tryGetBoneWorldMatrixReadOnly("Weapon Bone"))
            {
                state["weaponOrigin"] = osg::Vec3f(weapon->getTrans());
                state["weaponAxis"] = osg::Matrixf::transform3x3(osg::Y_AXIS, *weapon);
            }
            if (const auto head = animation->tryGetBoneWorldMatrixReadOnly("Bip01 Head"))
            {
                // Read actual rendered bone orientation, not the latest physics target.
                state["headRight"] = osg::Matrixf::transform3x3(osg::Vec3f(1,0,0), *head);
                state["headForward"] = osg::Matrixf::transform3x3(osg::Vec3f(0,1,0), *head);
                state["headUp"] = osg::Matrixf::transform3x3(osg::Vec3f(0,0,1), *head);
            }
            if (const auto* armed = dynamic_cast<const MWRender::WeaponActorAnimation*>(animation))
            {
                // A fitted projectile can face either way on the same weapon bone.
                if (const auto* item = armed->getPartNode(ESM::PRT_Weapon))
                {
                    const auto paths = item->getParentalNodePaths();
                    if (!paths.empty())
                        state["weaponModelAxis"]
                            = osg::Matrixf::transform3x3(osg::Y_AXIS, osg::computeLocalToWorld(paths.front()));
                }
                sol::table shield(lua->unsafeState(), sol::create);
                for (const auto& [name, value] : armed->getShieldGeometryForAudit())
                    shield[name] = value;
                state["shieldGeometry"] = std::move(shield);
            }
            if (const auto* npc = dynamic_cast<const MWRender::NpcAnimation*>(animation))
                if (const auto* body = npc->getBodyAwarenessAnimation())
                    if (const auto matrix = body->tryGetBoneWorldMatrixReadOnly("Bip01 Head"))
                        state["bodyHead"] = osg::Vec3f(matrix->getTrans());
            return state;
        };

        // Explicit, one-shot surface audit. Large triangle payloads are kept
        // separate from ordinary per-frame controller observations.
        actor["_getWeaponGripGeometryForAudit"] = [lua = context.mLua](const SelfObject& self) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("_getWeaponGripGeometryForAudit requires player SELF");
            auto* animation = dynamic_cast<MWRender::NpcAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(self.ptr()));
            sol::table result(lua->unsafeState(), sol::create);
            if (!animation)
                return result;
            const auto snapshot = animation->getWeaponGripGeometryForAudit();
            sol::table models(lua->unsafeState(), sol::create), roots(lua->unsafeState(), sol::create),
                triangles(lua->unsafeState(), sol::create);
            for (const auto& [name, model] : snapshot.models)
                models[name] = model;
            for (const auto& [name, matrix] : snapshot.roots)
            {
                sol::table pose(lua->unsafeState(), sol::create);
                pose["position"] = osg::Vec3f(matrix.getTrans());
                pose["x"] = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), matrix);
                pose["y"] = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), matrix);
                pose["z"] = osg::Matrixf::transform3x3(osg::Vec3f(0, 0, 1), matrix);
                roots[name] = std::move(pose);
            }
            for (const auto& [name, points] : snapshot.triangles)
            {
                sol::table vertices(lua->unsafeState(), sol::create);
                std::size_t index = 1;
                for (const auto& point : points)
                    vertices[index++] = point;
                triangles[name] = std::move(vertices);
            }
            result["models"] = std::move(models);
            result["roots"] = std::move(roots);
            result["triangles"] = std::move(triangles);
            result["leftItemVisible"] = snapshot.leftItemVisible;
            return result;
        };

        // Audit-only: observe the rendered body, weapon bones and controller state.
        actor["_getFirstPersonBodyStateForAudit"] = [lua = context.mLua](const SelfObject& self) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("_getFirstPersonBodyStateForAudit requires player SELF");
            sol::table state(lua->unsafeState(), sol::create);
            auto* animation = dynamic_cast<MWRender::NpcAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(self.ptr()));
            const auto* body = animation ? animation->getBodyAwarenessAnimation() : nullptr;
            state["present"] = body != nullptr;
            if (!animation)
                return state;
            state["armsMask"] = animation->getObjectRoot() ? animation->getObjectRoot()->getNodeMask() : 0u;
            state["idleHandsHidden"] = animation->isFirstPersonIdleHandsHidden();
            state["heldGripHidden"] = animation->isHeldGripHidden();
            state["heldGripOpacity"] = animation->getHeldGripOpacity();
            {
                const auto& fit = animation->getHeldGripPoseForAudit();
                sol::table pose(lua->unsafeState(), sol::create);
                pose["frame"] = fit.frame;
                pose["time"] = fit.time;
                pose["picking"] = fit.picking;
                pose["offset"] = fit.offset;
                pose["retreat"] = fit.retreat;
                pose["rightHand"] = fit.rightHand;
                pose["leftHand"] = fit.leftHand;
                pose["item"] = fit.item;
                // The ref's transform follows a completed physics step.
                // Compare the hands with the item drawn in the same frame.
                const auto item = MWBase::Environment::get().getWorld()->getHeldObject();
                if (!item.isEmpty() && !item.getClass().isActor())
                {
                    if (const auto* node = item.getRefData().getBaseNode())
                    {
                        pose["firstPerson"] = node->getNodeMask() == MWRender::Mask_Player && node->getCullCallback();
                        pose["renderPosition"] = osg::Vec3f(node->getPosition());
                        pose["renderRotation"] = LuaUtil::asTransform(node->getAttitude());
                    }
                }
                state["heldGripPose"] = std::move(pose);
            }
            {
                sol::table bones(lua->unsafeState(), sol::create);
                for (const auto& [name, bone] : { std::pair{ "rightHand", "Bip01 R Hand" },
                         std::pair{ "leftHand", "Bip01 L Hand" }, std::pair{ "weapon", "Weapon Bone" },
                         std::pair{ "leftWeapon", "Brutal Left Weapon" },
                         std::pair{ "rightDaggerFrame", "Brutal Right Dagger Frame" },
                         std::pair{ "leftDaggerFrame", "Brutal Left Dagger Frame" },
                         std::pair{ "rightForearm", "Bip01 R Forearm" },
                         std::pair{ "leftForearm", "Bip01 L Forearm" },
                         std::pair{ "rightUpperArm", "Bip01 R UpperArm" },
                         std::pair{ "leftUpperArm", "Bip01 L UpperArm" } })
                    if (const auto matrix = animation->tryGetBoneWorldMatrixReadOnly(bone))
                    {
                        sol::table pose(lua->unsafeState(), sol::create);
                        pose["position"] = osg::Vec3f(matrix->getTrans());
                        pose["x"] = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), *matrix);
                        pose["y"] = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), *matrix);
                        pose["z"] = osg::Matrixf::transform3x3(osg::Vec3f(0, 0, 1), *matrix);
                        bones[name] = std::move(pose);
                    }
                for (const auto& [side, prefix] : { std::pair{ "left", "Bip01 L Finger" },
                         std::pair{ "right", "Bip01 R Finger" } })
                    for (int finger = 0; finger < 5; ++finger)
                        for (int joint = 0; joint < 3; ++joint)
                        {
                            const std::string suffix = std::to_string(finger)
                                + (joint ? std::to_string(joint) : "");
                            if (const auto matrix = animation->tryGetBoneWorldMatrixReadOnly(prefix + suffix))
                            {
                                sol::table pose(lua->unsafeState(), sol::create);
                                pose["position"] = osg::Vec3f(matrix->getTrans());
                                pose["x"] = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), *matrix);
                                pose["y"] = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), *matrix);
                                pose["z"] = osg::Matrixf::transform3x3(osg::Vec3f(0, 0, 1), *matrix);
                                bones[std::string(side) + "Finger" + suffix] = std::move(pose);
                            }
                        }
                state["weaponCycleBones"] = std::move(bones);
                const auto& audit = animation->getWeaponCycleForAudit();
                sol::table cycle(lua->unsafeState(), sol::create);
                cycle["phase"] = std::string(audit.phase);
                cycle["index"] = audit.index;
                cycle["upperBody"] = audit.upperBody;
                cycle["queued"] = audit.queued;
                cycle["button"] = audit.button;
                cycle["readyToHit"] = audit.readyToHit;
                cycle["held"] = audit.held;
                cycle["chargedHold"] = audit.chargedHold;
                cycle["guardCharge"] = audit.guardCharge;
                cycle["useHeld"] = audit.useHeld;
                cycle["acceptedStrikes"] = audit.acceptedStrikes;
                state["weaponCycleState"] = std::move(cycle);
            }
            {
                const auto& a = animation->getSwordWallContactForAudit();
                sol::table wall(lua->unsafeState(), sol::create);
                wall["count"] = a.count;
                wall["material"] = a.material;
                wall["soundPlayed"] = a.soundPlayed;
                wall["sounds"] = a.sounds;
                wall["armed"] = a.armed;
                wall["samples"] = a.samples;
                wall["frame"] = a.frame;
                wall["sourceTime"] = a.sourceTime;
                wall["sweepSegments"] = a.sweepSegments;
                wall["mount"] = a.mount;
                wall["sweepCandidates"] = a.sweepCandidates;
                wall["sweepConfirmed"] = a.sweepConfirmed;
                wall["sweepMilliseconds"] = a.sweepMilliseconds;
                wall["key"] = a.key;
                wall["kind"] = a.kind;
                wall["position"] = a.position;
                wall["normal"] = a.normal;
                wall["previousBase"] = a.previousBase;
                wall["previousTip"] = a.previousTip;
                wall["bladeBase"] = a.bladeBase;
                wall["bladeTip"] = a.bladeTip;
                wall["sweepFrom"] = a.sweepFrom;
                wall["sweepTo"] = a.sweepTo;
                wall["sweepFraction"] = a.sweepFraction;
                wall["radius"] = 0.f;
                wall["currentBase"] = a.currentBase;
                wall["currentTip"] = a.currentTip;
                wall["currentContactPoint"] = a.currentContactPoint;
                state["wallBounce"] = std::move(wall);
            }
            state["bodyMask"] = animation->getBodyAwarenessVisibilityMask();
            state["bodyHiddenForClinch"] = animation->isBodyAwarenessHiddenForClinch();
            state["swimBodyLegsActive"] = animation->isSwimBodyLegsActive();
            state["swimBodyTrailBlend"] = animation->getSwimBodyTrailBlend();
            state["primaryCarriedLeftShown"] = animation->getCarriedLeftShown();
            if (const auto matrix = animation->tryGetBoneWorldMatrixReadOnly("Camera"))
                state["primaryCameraPosition"] = osg::Vec3f(matrix->getTrans());
            if (const auto matrix = animation->tryGetBoneWorldMatrixReadOnly("Brutal Camera Pivot"))
                state["primaryPivotPosition"] = osg::Vec3f(matrix->getTrans());
            if (const auto matrix = animation->tryGetBoneWorldMatrixReadOnly("Brutal Camera Carrier"))
                state["primaryCarrierPosition"] = osg::Vec3f(matrix->getTrans());
            if (const auto matrix = animation->tryGetBoneWorldMatrixReadOnly("Shield Bone"))
            {
                state["primaryShieldPosition"] = osg::Vec3f(matrix->getTrans());
                state["primaryShieldX"] = osg::Vec3f((*matrix)(0, 0), (*matrix)(0, 1), (*matrix)(0, 2));
                state["primaryShieldY"] = osg::Vec3f((*matrix)(1, 0), (*matrix)(1, 1), (*matrix)(1, 2));
                state["primaryShieldZ"] = osg::Vec3f((*matrix)(2, 0), (*matrix)(2, 1), (*matrix)(2, 2));
                state["primaryShieldScale"] = osg::Vec3f(matrix->getScale());
            }
            if (const auto matrix = animation->tryGetBoneWorldMatrixReadOnly("Weapon Bone"))
                state["primaryWeaponPosition"] = osg::Vec3f(matrix->getTrans());
            const auto primaryGroup = animation->getActiveGroup(MWRender::BoneGroup_LowerBody);
            state["primaryLowerGroup"] = std::string(primaryGroup);
            state["primaryTime"] = animation->getCurrentTime(primaryGroup);
            float completion = 0.f;
            animation->getInfo(primaryGroup, &completion);
            state["primaryCompletion"] = completion;
            if (body)
            {
                state["bodyGroundUp"] = animation->getBodyGroundUp();
                state["bodyGroundAnchor"] = animation->getBodyGroundAnchor();
                state["bodyGroundBlend"] = animation->getBodyGroundBlend();
                state["bodyGroundLift"] = animation->getBodyGroundLift();
                const auto bodyGroup = body->getActiveGroup(MWRender::BoneGroup_LowerBody);
                state["bodyLowerGroup"] = std::string(bodyGroup);
                state["bodyTime"] = body->getCurrentTime(bodyGroup);
                completion = 0.f;
                body->getInfo(bodyGroup, &completion);
                state["bodyCompletion"] = completion;
                if (const auto foot = body->tryGetBoneWorldMatrixReadOnly("Bip01 L Foot"))
                    state["leftFoot"] = osg::Vec3f(foot->getTrans());
                if (const auto foot = body->tryGetBoneWorldMatrixReadOnly("Bip01 R Foot"))
                    state["rightFoot"] = osg::Vec3f(foot->getTrans());
                if (const auto knee = body->tryGetBoneWorldMatrixReadOnly("Bip01 L Calf"))
                    state["leftKnee"] = osg::Vec3f(knee->getTrans());
                if (const auto knee = body->tryGetBoneWorldMatrixReadOnly("Bip01 R Calf"))
                    state["rightKnee"] = osg::Vec3f(knee->getTrans());
                if (const auto pelvis = body->tryGetBoneWorldMatrixReadOnly("Bip01 Pelvis"))
                    state["bodyPelvisPosition"] = osg::Vec3f(pelvis->getTrans());
                if (const auto spine = body->tryGetBoneWorldMatrixReadOnly("Bip01 Spine2"))
                    state["bodySpinePosition"] = osg::Vec3f(spine->getTrans());
                if (const auto neck = animation->getBodyNeckPositionForAudit())
                    state["bodyNeckPosition"] = *neck;
                state["bodyEyeFollowActive"] = animation->hasBodyEyeFollow();
                state["bodyEyeFollow"] = animation->getBodyEyeFollow();
                for (const auto& [key, bone] : { std::pair{ "leftHip", "Bip01 L Thigh" },
                         std::pair{ "rightHip", "Bip01 R Thigh" }, std::pair{ "leftKnee", "Bip01 L Calf" },
                         std::pair{ "rightKnee", "Bip01 R Calf" } })
                    if (const auto matrix = body->tryGetBoneWorldMatrixReadOnly(bone))
                        state[key] = osg::Vec3f(matrix->getTrans());
                osg::Vec3f normal = self.ptr().getClass().getCreatureStats(self.ptr()).mBrutalSlideGroundNormal;
                if (normal.length2() < .9f)
                    normal = animation->getBodyGroundUp();
                for (const auto& [key, value] : body->getFootGeometryForAudit(normal))
                    state[key] = value;
                if (const auto pelvis = body->tryGetBoneWorldMatrixReadOnly("Bip01 Pelvis"))
                {
                    state["bodyPelvisX"] = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), *pelvis);
                    state["bodyPelvisY"] = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), *pelvis);
                }
                if (const auto spine = body->tryGetBoneWorldMatrixReadOnly("Bip01 Spine2"))
                {
                    state["bodySpineX"] = osg::Matrixf::transform3x3(osg::Vec3f(1, 0, 0), *spine);
                    state["bodySpineY"] = osg::Matrixf::transform3x3(osg::Vec3f(0, 1, 0), *spine);
                }
            }
            {
                const auto dm = animation->getDmBodyAudit();
                sol::table dmTable(lua->unsafeState(), sol::create);
                dmTable["active"] = dm.active;
                dmTable["moving"] = dm.moving;
                dmTable["halfStepTail"] = dm.halfStepTail;
                dmTable["turningInPlace"] = dm.turningInPlace;
                dmTable["turnRight"] = dm.turnRight;
                dmTable["gait"] = dm.gait;
                dmTable["sector"] = dm.sector;
                dmTable["idleFoot"] = dm.idleFoot;
                dmTable["cycle"] = dm.cycle;
                dmTable["savedCycle"] = dm.savedCycle;
                dmTable["stopTargetCycle"] = dm.stopTargetCycle;
                dmTable["moveYawDeg"] = dm.moveYawDeg;
                dmTable["legsYawDeg"] = dm.legsYawDeg;
                dmTable["bodyYawDeg"] = dm.bodyYawDeg;
                dmTable["armYawDeg"] = dm.armYawDeg;
                dmTable["turnCycle"] = dm.turnCycle;
                dmTable["chosenGroup"] = dm.chosenGroup;
                state["dmBody"] = std::move(dmTable);
            }
            return state;
        };
        actor["_setBodyVisibleForAudit"] = [context](const SelfObject& self, bool visible) {
            if (self.ptr() != MWMechanics::getPlayer())
                throw std::runtime_error("_setBodyVisibleForAudit requires player SELF");
            context.mLuaManager->addAction([object = Object(self), visible] {
                const auto ptr = object.ptrOrEmpty();
                if (ptr.isEmpty()) return;
                if (auto* animation = dynamic_cast<MWRender::NpcAnimation*>(
                        MWBase::Environment::get().getWorld()->getAnimation(ptr)))
                    animation->setFirstPersonGeometryVisibleForAudit(visible);
            }, "AuditBodyVisibility");
        };
        actor["isShieldBlockRaised"] = [](const Object& object) {
            const auto& ptr = object.ptr();
            return ptr.getClass().isActor() && ptr.getClass().getCreatureStats(ptr).mBrutalBlockRaised;
        };
        actor["_getBrutalCombatStateForAudit"] = [lua = context.mLua](const Object& object) {
            const auto& ptr = object.ptr();
            if (!ptr.getClass().isActor())
                throw std::runtime_error("_getBrutalCombatStateForAudit requires an actor");
            const auto& stats = ptr.getClass().getCreatureStats(ptr);
            sol::table result(lua->unsafeState(), sol::create);
            result["blockRequested"] = stats.mBrutalBlockRequested;
            result["blockRaised"] = stats.mBrutalBlockRaised;
            result["parry"] = stats.mBrutalParry;
            result["blockRaisedAt"] = stats.mBrutalBlockRaisedAt;
            result["blockLoweredAt"] = stats.mBrutalBlockLoweredAt;
            result["fastStrike"] = stats.mBrutalFastStrike;
            result["attacking"] = stats.getAttackingOrSpell();
            result["hitRecovery"] = stats.getHitRecovery();
            result["inCombat"] = stats.getAiSequence().isInCombat();
            result["knockedDown"] = stats.getKnockedDown();
            result["groundFinisherVictim"] = stats.mBrutalGroundFinisherVictim;
            result["rushing"] = stats.mBrutalRushing;
            result["kineticGait"] = stats.mBrutalGait;
            result["runStance"] = stats.getStance(MWMechanics::CreatureStats::Stance_Run);
            result["fatigue"] = stats.getFatigue().getCurrent();
            result["maximumFatigue"] = stats.getFatigue().getModified();
            result["fastPressure"] = stats.mBrutalFastPressure;
            result["persistentPressure"] = stats.mBrutalNpcCombat.mLightPressure;
            result["recoveringReserve"] = stats.mBrutalNpcCombat.mRecovering;
            result["freeIdle"] = stats.mBrutalNpcCombat.mFreeIdle;
            result["woundedEscapeUsed"] = stats.mBrutalNpcCombat.mWoundedEscapeUsed;
            result["lowReserveCounterUsed"] = stats.mBrutalNpcCombat.mLowReserveCounterUsed;
            result["kicksObserved"] = stats.mBrutalKicksTaken;
            result["kickAttempt"] = stats.mBrutalKickAttempt;
            result["counterPoiseUntil"] = stats.mBrutalHitReaction.mCounterUntil;
            result["heavyProtectedUntil"] = stats.mBrutalHitReaction.mHeavyProtectedUntil;
            result["guardRequested"] = stats.mBrutalNpcGuardRequested;
            result["missileAimed"] = stats.mBrutalMissileAimed;
            result["missileGuard"] = stats.mBrutalMissileGuard;
            result["missileReadyAt"] = stats.mBrutalMissileReadyAt;
            result["guardUntil"] = stats.mBrutalGuardUntil;
            result["guardCooldownUntil"] = stats.mBrutalGuardCooldownUntil;
            result["guardBrokenUntil"] = stats.mBrutalGuardBrokenUntil;
            result["guardBreakingAttack"] = stats.mBrutalGuardBreakingAttack;
            result["guardBlocks"] = stats.mBrutalGuardBlocks;
            result["blockAttackBracing"] = stats.mBrutalBlockAttackBracing;
            result["blockedFastSeries"] = stats.mBrutalStamina.mBlockedFastSeries;
            result["fastSwingSeries"] = stats.mBrutalStamina.mFastSeries;
            result["ordinarySwingCost"] = stats.mBrutalStamina.mSwingCost;
            result["lastBlockedFastAt"] = stats.mBrutalStamina.mLastBlockedFastAt;
            result["attackRecoveryUntil"] = stats.mBrutalStamina.mRecoveryUntil;
            result["attackExhausted"] = stats.mBrutalStamina.mExhausted;
            result["grabPhase"] = static_cast<int>(stats.mBrutalGrab);
            result["grabAttempted"] = stats.mBrutalStamina.mGrabAttempted;
            result["weakMeleeStrike"] = stats.mBrutalStamina.mExhaustedStrike;
            result["lightHitProtectedUntil"] = stats.mBrutalHitReaction.mProtectedUntil;
            result["lightReplyProtectedUntil"] = stats.mBrutalHitReaction.mReplyUntil;
            result["counterPhase"] = stats.mBrutalCounterPhase;
            result["counterRequests"] = stats.mBrutalCounterRequests;
            result["counterStarts"] = stats.mBrutalCounterStarts;
            result["counterCancellations"] = stats.mBrutalCounterCancellations;
            result["targetPassive"] = stats.mBrutalTargetPassive;
            result["pickupPhase"] = stats.mBrutalPickupPhase;
            result["pickupTarget"] = stats.mBrutalPickupTarget.serializeText();
            result["pickups"] = stats.mBrutalPickups;
            result["pickupTable"] = stats.mBrutalPickupTable;
            result["backstabPhase"] = stats.mBrutalBackstabPhase;
            result["backstabVictim"] = stats.mBrutalBackstabVictim;
            result["silentBackstab"] = stats.mBrutalSilentBackstab;
            result["backstabLastDamage"] = stats.mBrutalBackstabLastDamage;
            result["backstabKills"] = stats.mBrutalBackstabKills;
            result["blindCombatActive"] = stats.mBrutalBlindCombatActive;
            if (ptr == MWMechanics::getPlayer())
                result["sneakIconVisible"] = MWBase::Environment::get().getWindowManager()->getSneakVisibility();
            result["adrenalineFinisherKind"] = stats.mBrutalAdrenalineFinisherKind;
            result["adrenalineFinisherVictim"] = stats.mBrutalAdrenalineFinisherVictim;
            result["adrenalineFinisherVictimKind"] = stats.mBrutalAdrenalineFinisherVictimKind;
            result["adrenalineFinisherKills"] = stats.mBrutalAdrenalineFinisherKills;
            result["attackKind"] = stats.mBrutalAttackKind;
            result["wounded"] = MWMechanics::isBrutalWoundedNpc(ptr);
            const MWRender::Animation* animation = MWBase::Environment::get().getWorld()->getAnimation(ptr);
            result["creatureMelee"] = animation && animation->usesCreatureMelee();
            result["stuckProjectiles"] = animation ? animation->getStuckProjectileCount() : 0;
            result["weaponsShown"] = animation && animation->getWeaponsShown();
            result["carriedLeftShown"] = animation && animation->getCarriedLeftShown();
            if (const auto* npc = dynamic_cast<const MWRender::WeaponActorAnimation*>(animation))
                result["weaponAttached"] = npc->getPartNode(ESM::PRT_Weapon) != nullptr;
            result["woundedClips"] = animation && animation->isBrutalWounded();
            if (animation)
            {
                // Inspect the clips actually driving each layer, not just
                // the inventory or the list of available group names.
                result["pairedRight"] = animation->getNpcPairedSource(MWRender::BoneGroup_RightArm);
                result["pairedLeft"] = animation->getNpcPairedSource(MWRender::BoneGroup_LeftArm);
                result["pairedTorso"] = animation->getNpcPairedSource(MWRender::BoneGroup_Torso);
                result["pairedLegs"] = animation->getNpcPairedSource(MWRender::BoneGroup_LowerBody);
            }
            result["fleeing"] = stats.getAiSequence().isFleeing();
            result["brutalFleeing"] = stats.getAiSequence().isBrutalFleeing();
            result["externalControlLock"] = stats.mBrutalExternalControlLock;
            result["wristsSevered"] = stats.mWristWound.active();
            result["wristMask"] = stats.mWristWound.resolvedMask();
            result["wristDeadline"] = stats.mWristWound.mDeadline;
            result["fullBodyRecovery"] = stats.mBrutalFullBodyRecovery;
            if (const auto* controls = MWBase::Environment::get().getLuaManager()->getActorControls(ptr))
            {
                result["aiDisabled"] = controls->mDisableAI;
                result["externalAiSuppressed"] = controls->mBrutalExternalAiSuppress;
            }
            return result;
        };
        actor["_getNpcGuardGeometryForAudit"] = [lua = context.mLua](const Object& object) {
            sol::table result(lua->unsafeState(), sol::create);
            const auto* npc = dynamic_cast<const MWRender::WeaponActorAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(object.ptr()));
            if (!npc)
                return result;
            const auto& a = npc->getNpcGuardGeometryForAudit();
            result["enabled"] = a.enabled;
            result["active"] = a.active;
            result["shield"] = a.shield;
            result["fitted"] = a.fitted;
            result["clamped"] = a.clamped;
            result["jointLimited"] = a.jointLimited;
            result["releasing"] = a.releasing;
            result["recovering"] = a.recovering;
            result["cacheUsed"] = a.cacheUsed;
            result["cacheNegative"] = a.cacheNegative;
            result["fullSearch"] = a.fullSearch;
            result["meshAvailable"] = a.meshAvailable;
            result["sourceGroupMatches"] = a.sourceGroupMatches;
            result["sourceBlendActive"] = a.sourceBlendActive;
            result["sourceHoldReached"] = a.sourceHoldReached;
            result["referenceReady"] = a.referenceReady;
            result["sourceTime"] = a.sourceTime;
            result["sourceHoldTime"] = a.sourceHoldTime;
            result["impactWeight"] = a.impactWeight;
            result["searchCandidates"] = a.searchCandidates;
            result["frame"] = a.frame;
            result["weight"] = a.weight;
            result["contactError"] = a.contactError;
            result["reachClamp"] = a.reachClamp;
            result["shoulderError"] = a.shoulderError;
            result["gripError"] = a.gripError;
            result["wristSwingDegrees"] = a.wristSwingDegrees;
            result["wristTwistDegrees"] = a.wristTwistDegrees;
            result["palmFlexDegrees"] = a.palmFlexDegrees;
            result["palmSideDegrees"] = a.palmSideDegrees;
            result["forearmTwistDegrees"] = a.forearmTwistDegrees;
            result["upperSwingDegrees"] = a.upperSwingDegrees;
            result["upperTwistDegrees"] = a.upperTwistDegrees;
            result["signedElbowFlexDegrees"] = a.signedElbowFlexDegrees;
            result["elbowHingeErrorDegrees"] = a.elbowHingeErrorDegrees;
            result["totalPronationDegrees"] = a.totalPronationDegrees;
            result["releaseTimeLeft"] = a.releaseTimeLeft;
            result["overlayCorrectionDegrees"] = a.overlayCorrectionDegrees;
            result["goalNatural"] = a.goalNatural;
            result["goalWorking"] = a.goalWorking;
            result["goalFromSafe"] = a.goalFromSafe;
            result["pathAccepted"] = a.pathAccepted;
            result["goalContactError"] = a.goalContactError;
            result["goalTargetError"] = a.goalTargetError;
            result["goalReachClamp"] = a.goalReachClamp;
            result["pathFraction"] = a.pathFraction;
            result["goalWristSwingDegrees"] = a.goalWristSwingDegrees;
            result["goalWristTwistDegrees"] = a.goalWristTwistDegrees;
            result["goalPalmFlexDegrees"] = a.goalPalmFlexDegrees;
            result["goalPalmSideDegrees"] = a.goalPalmSideDegrees;
            result["goalForearmTwistDegrees"] = a.goalForearmTwistDegrees;
            result["goalUpperSwingDegrees"] = a.goalUpperSwingDegrees;
            result["goalUpperTwistDegrees"] = a.goalUpperTwistDegrees;
            result["goalSignedElbowFlexDegrees"] = a.goalSignedElbowFlexDegrees;
            result["goalElbowHingeErrorDegrees"] = a.goalElbowHingeErrorDegrees;
            result["goalBodyClearance"] = a.goalBodyClearance;
            result["goalInwardError"] = a.goalInwardError;
            result["goalStanceMargin"] = a.goalStanceMargin;
            result["goalWrist"] = a.goalWrist;
            result["goalContact"] = a.goalContact;
            result["elbowFlexDegrees"] = a.elbowFlexDegrees;
            result["upperLocalOrthoError"] = a.upperLocalOrthoError;
            result["foreLocalOrthoError"] = a.foreLocalOrthoError;
            result["handLocalOrthoError"] = a.handLocalOrthoError;
            result["shieldCenterAbovePelvis"] = a.shieldCenterAbovePelvis;
            result["shieldForwardDistance"] = a.shieldForwardDistance;
            result["shieldTiltDegrees"] = a.shieldTiltDegrees;
            result["sourceUpperLengthUnscaled"] = a.sourceUpperLengthUnscaled;
            result["sourceForeLengthUnscaled"] = a.sourceForeLengthUnscaled;
            result["finalUpperLengthUnscaled"] = a.finalUpperLengthUnscaled;
            result["finalForeLengthUnscaled"] = a.finalForeLengthUnscaled;
            result["maxLocalOrthoError"] = a.maxLocalOrthoError;
            result["maxLocalTranslationError"] = a.maxLocalTranslationError;
            result["bodyClearance"] = a.bodyClearance;
            result["sourceUpperLength"] = a.sourceUpperLength;
            result["sourceForeLength"] = a.sourceForeLength;
            result["finalUpperLength"] = a.finalUpperLength;
            result["finalForeLength"] = a.finalForeLength;
            result["requestedTarget"] = a.requestedTarget;
            result["interceptPoint"] = a.interceptPoint;
            result["sourceContact"] = a.sourceContact;
            result["itemContact"] = a.itemContact;
            result["itemAxis"] = a.itemAxis;
            result["requestedAxis"] = a.requestedAxis;
            result["materialPoint"] = a.materialPoint;
            result["palmForward"] = a.palmForward;
            result["palmLateral"] = a.palmLateral;
            result["palmNormal"] = a.palmNormal;
            result["skeletonShoulder"] = a.skeletonShoulder;
            result["skeletonElbow"] = a.skeletonElbow;
            result["skeletonWrist"] = a.skeletonWrist;
            result["shieldCenter"] = a.shieldCenter;
            result["guardPelvis"] = a.guardPelvis;
            result["guardTorso"] = a.guardTorso;
            result["shieldBottom"] = a.shieldBottom;
            result["shieldTop"] = a.shieldTop;
            result["shieldBackPoint"] = a.shieldBackPoint;
            result["shieldFrontPoint"] = a.shieldFrontPoint;
            result["handTarget"] = a.handTarget;
            result["sourceWrist"] = a.sourceWrist;
            result["wrist"] = a.wrist;
            result["shoulder"] = a.shoulder;
            result["elbow"] = a.elbow;
            result["renderActorOrigin"] = a.renderActorOrigin;
            result["renderActorRight"] = a.renderActorRight;
            result["renderActorForward"] = a.renderActorForward;
            result["renderActorUp"] = a.renderActorUp;
            result["twoHanded"] = a.twoHanded;
            result["leftNatural"] = a.leftNatural;
            result["leftGripError"] = a.leftGripError;
            result["leftShoulderError"] = a.leftShoulderError;
            result["leftSourceUpperLengthUnscaled"] = a.leftSourceUpperLengthUnscaled;
            result["leftSourceForeLengthUnscaled"] = a.leftSourceForeLengthUnscaled;
            result["leftFinalUpperLengthUnscaled"] = a.leftFinalUpperLengthUnscaled;
            result["leftFinalForeLengthUnscaled"] = a.leftFinalForeLengthUnscaled;
            result["leftMaxLocalOrthoError"] = a.leftMaxLocalOrthoError;
            result["leftMaxLocalTranslationError"] = a.leftMaxLocalTranslationError;
            result["leftWristSwingDegrees"] = a.leftWristSwingDegrees;
            result["leftWristTwistDegrees"] = a.leftWristTwistDegrees;
            result["leftPalmFlexDegrees"] = a.leftPalmFlexDegrees;
            result["leftPalmSideDegrees"] = a.leftPalmSideDegrees;
            result["leftForearmTwistDegrees"] = a.leftForearmTwistDegrees;
            result["leftUpperSwingDegrees"] = a.leftUpperSwingDegrees;
            result["leftUpperTwistDegrees"] = a.leftUpperTwistDegrees;
            result["leftSignedElbowFlexDegrees"] = a.leftSignedElbowFlexDegrees;
            result["leftElbowHingeErrorDegrees"] = a.leftElbowHingeErrorDegrees;
            result["leftBodyClearance"] = a.leftBodyClearance;
            result["leftSourceWrist"] = a.leftSourceWrist;
            result["leftShoulder"] = a.leftShoulder;
            result["leftElbow"] = a.leftElbow;
            result["leftWrist"] = a.leftWrist;
            return result;
        };
        actor["_requestNpcGuardRigForAudit"] = [context](const Object& object) {
            const auto* npc = dynamic_cast<const MWRender::WeaponActorAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(object.ptr()));
            if (!npc)
                return false;
            context.mLuaManager->addAction([object = Object(object)] {
                const auto ptr = object.ptrOrEmpty();
                if (ptr.isEmpty())
                    return;
                if (auto* anim = dynamic_cast<MWRender::WeaponActorAnimation*>(
                        MWBase::Environment::get().getWorld()->getAnimation(ptr)))
                    anim->requestNpcGuardRigAudit();
            }, "RequestNpcGuardRigAudit");
            return true;
        };
        actor["_getNpcGuardRigForAudit"] = [lua = context.mLua](const Object& object) {
            sol::table result(lua->unsafeState(), sol::create);
            result["valid"] = false;
            const auto* npc = dynamic_cast<const MWRender::WeaponActorAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(object.ptr()));
            if (!npc)
                return result;
            const auto snapshot = npc->getNpcGuardRigForAudit();
            if (!snapshot)
                return result;
            sol::table matrices(lua->unsafeState(), sol::create);
            for (const auto& [name, matrix] : snapshot->matrices)
            {
                sol::table values(lua->unsafeState(), sol::create);
                for (unsigned i = 0; i < 16; ++i)
                    values[i + 1] = matrix.ptr()[i];
                matrices[name] = values;
            }
            sol::table vectors(lua->unsafeState(), sol::create);
            for (const auto& [name, value] : snapshot->vectors)
                vectors[name] = value;
            sol::table scalars(lua->unsafeState(), sol::create);
            for (const auto& [name, value] : snapshot->scalars)
                scalars[name] = value;
            result["valid"] = true;
            result["frame"] = snapshot->frame;
            result["matrixLayout"] = "row-major";
            result["vectorConvention"] = "row-vector";
            result["matrices"] = matrices;
            result["vectors"] = vectors;
            result["scalars"] = scalars;
            return result;
        };
        actor["_traceNpcGuardMeshForAudit"] = [lua = context.mLua](
                                                  const Object& object, Misc::FiniteVec3f origin, Misc::FiniteVec3f end) {
            sol::table result(lua->unsafeState(), sol::create);
            result["valid"] = false;
            const auto* npc = dynamic_cast<const MWRender::WeaponActorAnimation*>(
                MWBase::Environment::get().getWorld()->getAnimation(object.ptr()));
            if (npc)
                if (const auto trace = npc->traceNpcGuardMeshForAudit(origin, end))
                {
                    result["valid"] = true;
                    result["frame"] = trace->frame;
                    result["hit"] = trace->hit;
                    result["gap"] = trace->gap;
                    result["point"] = trace->point;
                }
            return result;
        };
        actor["_getMeleeAimForAudit"] = [lua = context.mLua](const Object& object) {
            const auto& ptr = object.ptr();
            if (!ptr.getClass().isActor())
                throw std::runtime_error("_getMeleeAimForAudit requires an actor");
            const auto [origin, direction] = MWMechanics::getMeleeAim(ptr);
            sol::table result(lua->unsafeState(), sol::create);
            result["origin"] = origin;
            result["direction"] = direction;
            return result;
        };

        actor["addExternalVelocity"] = [context](const SelfObject& self, Misc::FiniteVec3f value) {
            const osg::Vec3f delta = value;
            if (!self.ptr().getClass().isActor())
                throw std::runtime_error("Actor expected");
            if (delta.length2() > 2000.f * 2000.f)
                throw std::runtime_error("External velocity delta exceeds 2000 game units/s");
            context.mLuaManager->addAction([object = Object(self), delta] {
                const MWWorld::Ptr ptr = object.ptrOrEmpty();
                if (ptr.isEmpty() || !ptr.isInCell() || ptr.getClass().getCreatureStats(ptr).isDead())
                    return;
                MWBase::Environment::get().getWorld()->addActorExternalVelocity(ptr, delta);
            }, "AddExternalVelocity");
        };

        actor["_mergeBloodDecalData"] = &MWRender::mergeNpcBloodDecalData;

        actor["_onHit"] = [context](const SelfObject& self, const sol::table& options) {
            std::optional<osg::Vec3f> lethalVelocity;
            if (const auto value = options.get<sol::optional<Misc::FiniteVec3f>>("brutalRagdollVelocity"))
            {
                const osg::Vec3f velocity = *value;
                if (velocity.length2() > 2000.f * 2000.f)
                    throw std::runtime_error("Lethal ragdoll velocity exceeds 2000 game units/s");
                lethalVelocity = velocity;
            }
            std::optional<osg::Vec3f> lethalPoint;
            if (const auto value = options.get<sol::optional<Misc::FiniteVec3f>>("hitPos"))
                lethalPoint = osg::Vec3f(*value);
            sol::optional<sol::table> damageLua = options.get<sol::optional<sol::table>>("damage");
            std::map<std::string, float> damageCpp;
            if (damageLua)
            {
                for (auto& [key, value] : damageLua.value())
                {
                    damageCpp[key.as<std::string>()] = value.as<Misc::FiniteFloat>();
                }
            }
            std::string sourceTypeStr = options.get_or<std::string>("sourceType", "unspecified");
            MWMechanics::DamageSourceType sourceType = MWMechanics::DamageSourceType::Unspecified;
            if (sourceTypeStr == "melee")
                sourceType = MWMechanics::DamageSourceType::Melee;
            else if (sourceTypeStr == "ranged")
                sourceType = MWMechanics::DamageSourceType::Ranged;
            else if (sourceTypeStr == "magic")
                sourceType = MWMechanics::DamageSourceType::Magical;
            const bool physical = sourceType == MWMechanics::DamageSourceType::Melee
                || sourceType == MWMechanics::DamageSourceType::Ranged;
            const auto kind = options.get_or<std::string_view>("brutalAttackType", {});
            using Impact = MWRender::BrutalBlood::Impact;
            const Impact impact = sourceType == MWMechanics::DamageSourceType::Ranged || kind == "thrust"
                ? Impact::Puncture : kind == "slash" ? Impact::Slash : Impact::Chop;
            osg::Vec3f impactDirection, stroke;
            if (const auto flight = options.get<sol::optional<Misc::FiniteVec3f>>("brutalFlightDirection"))
                stroke = *flight;
            if (const auto value = options.get<sol::optional<Misc::FiniteVec3f>>("brutalImpactDirection"))
            {
                impactDirection = *value;
                if (impact == Impact::Slash)
                    stroke = impactDirection;
            }
            else if (const auto aim = options.get<sol::optional<Misc::FiniteVec3f>>("brutalAimDirection"))
                impactDirection = *aim;
            std::string_view ammoId = options.get_or<std::string_view>("ammo", {});
            ESM::RefId weaponId = ESM::RefId::deserializeText(ammoId);
            if (weaponId.empty())
            {
                if (sol::optional<Object> weapon = options.get<sol::optional<Object>>("weapon"))
                {
                    MWWorld::Ptr weaponPtr = weapon->ptrOrEmpty();
                    if (!weaponPtr.isEmpty())
                        weaponId = weaponPtr.getCellRef().getRefId();
                }
            }

            const auto attackId = options.get_or<uint64_t>("brutalAttackId", 0);
            const auto strokeId = options.get_or<std::uint64_t>("brutalStrokeId", 0);
            const bool headHit = options.get_or("brutalHeadHit", false);
            const bool waistHit = options.get_or("brutalWaistHit", false);
            const bool legHit = options.get_or("brutalLegHit", false);
            const bool legsAllowed = options.get_or("brutalLegsAllowed", false);
            const bool armHit = options.get_or("brutalArmHit", false);
            const bool slideAttack = options.get_or("brutalSlideAttack", false);
            const int closestArm = options.get_or("brutalClosestArm", 0);
            const bool werewolfAttacker = [&] {
                if (sol::optional<Object> att = options.get<sol::optional<Object>>("attacker"))
                {
                    const MWWorld::Ptr p = att->ptrOrEmpty();
                    return !p.isEmpty() && p.getClass().isNpc() && p.getClass().getNpcStats(p).isWerewolf();
                }
                return false;
            }();
            const bool cutCandidate = (kind == "slash"
                    && (headHit || waistHit || (slideAttack && !legHit) || (legHit && legsAllowed)))
                || (kind == "chop" && armHit && (closestArm == 4 || closestArm == 8))
                || (werewolfAttacker && (headHit || waistHit || (legHit && legsAllowed)
                        || (armHit && (closestArm == 4 || closestArm == 8))));
            std::optional<HitReceiptAttack> receiptAttack;
            if (attackId != 0 && physical)
                receiptAttack = HitReceiptAttack::fromTable(options);
            context.mLuaManager->addAction(
                [self = Object(self), damages = std::move(damageCpp),
                    attacker = options.get<sol::optional<Object>>("attacker"), weaponId,
                    successful = options.get<bool>("successful"), sourceType = sourceType, lethalVelocity, lethalPoint,
                    worldBlood = physical && !options.get_or("brutalBlocked", false), impact, impactDirection,
                    part = options.get_or("brutalContactPart", -1),
                    strength = [](float v) { return std::isfinite(v) ? v : 0.f; }(options.get_or("strength", 0.f)),
                    stroke, slashRight = options.get_or("brutalSlashRight", false),
                    powered = options.get_or("brutalPowered", false),
                    resisted = options.get_or("brutalPoweredResisted", false),
                    blocked = options.get_or("brutalBlocked", false),
                    wristChance = [](float v) { return std::isfinite(v) ? std::clamp(v, 0.f, 100.f) : 0.f; }(
                        options.get_or("brutalWristChance", 0.f)),
                    wristMask = options.get_or("brutalWristMask", 0u),
                    onStrikeMagic = options.get_or("brutalOnStrikeMagic", false),
                    brutalSlide = options.get_or("brutalSlide", false),
                    brutalSuperKick = options.get_or("brutalSuperKick", false),
                    groundFinisher = options.get_or("brutalGroundFinisher", false),
                    ordinaryKick = options.get_or("brutalKick", false) && !options.get_or("brutalSuperKick", false)
                        && !options.get_or("brutalSlide", false),
                    attackId, strokeId, charged = options.get_or("brutalCharged", false), weak = options.get_or("brutalWeak", false),
                    ignoreStagger = options.get_or("ignoreStagger", false),
                    cutCandidate,
                    specialMelee = options.get_or("brutalKick", false)
                        || options.get<sol::optional<std::string>>("brutalBash").has_value(),
                    physical,
                    receiptAttack = std::move(receiptAttack),
                    lua = context.mLua, manager = context.mLuaManager] {
                    MWWorld::Ptr attackerPtr;
                    if (attacker)
                        attackerPtr = attacker->ptrOrEmpty();
                    const auto target = self.ptrOrEmpty();
                    if (target.isEmpty() || !target.isInCell() || !target.getClass().isActor()
                        || !target.getRefData().isEnabled() || target.getRefData().isDeletedByContentFile()
                        || (target.mRef->isDeleted() && !target.getRefData().getBaseNode()))
                        return;
                    auto& stats = target.getClass().getCreatureStats(target);
                    const bool aliveBefore = !stats.isDead();
                    if ((ordinaryKick || brutalSuperKick) && aliveBefore && target.getClass().isNpc()
                        && target != MWMechanics::getPlayer() && attackerPtr == MWMechanics::getPlayer())
                    {
                        const double now = MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime();
                        const auto attempt = attackerPtr.getClass().getCreatureStats(attackerPtr).mBrutalKickAttempt;
                        if (brutalSuperKick || attempt == 0 || stats.mBrutalNpcCombat.observeKick(attempt))
                        {
                            stats.mBrutalKicksTaken = (now - stats.mBrutalLastKickTakenAt <= 20.0)
                                ? std::min(8, stats.mBrutalKicksTaken + 1) : 1;
                            stats.mBrutalLastKickTakenAt = now;
                        }
                    }
                    const MWWorld::Ptr pendingAttacker = stats.mBrutalDeferredOnStrikeAttacker.ptrOrEmpty();
                    const bool deferredOnStrikeKill = stats.mBrutalDeferredOnStrikeKill
                        && physical && successful && onStrikeMagic && !pendingAttacker.isEmpty()
                        && attackerPtr == pendingAttacker;
                    const bool foreignPendingKill = stats.mBrutalDeferredOnStrikeKill && !deferredOnStrikeKill;
                    float deferredOnStrikeHealth = 0.f;
                    MWWorld::Ptr deferredAttacker;
                    if (deferredOnStrikeKill)
                    {
                        stats.mBrutalDeferredOnStrikeKill = false;
                        stats.mBrutalDeferredOnStrikeTicks = 0;
                        deferredOnStrikeHealth = std::exchange(stats.mBrutalDeferredOnStrikeHealth, 0.f);
                        deferredAttacker = std::exchange(stats.mBrutalDeferredOnStrikeAttacker, {}).ptrOrEmpty();
                    }
                    const float healthNowBeforeOnHit = stats.getHealth().getCurrent();
                    const float healthBefore = deferredOnStrikeKill
                        ? std::max(healthNowBeforeOnHit, deferredOnStrikeHealth)
                        : healthNowBeforeOnHit;
                    const float fatigueBefore = stats.getFatigue().getCurrent();
                    const float maximumHealth = stats.getHealth().getModified();
                    const bool npcMelee = target != MWMechanics::getPlayer() && MWMechanics::usesNpcMelee(target);
                    const bool light = npcMelee
                        && Settings::game().mBrutalEnabled && attackerPtr == MWMechanics::getPlayer()
                        && sourceType == MWMechanics::DamageSourceType::Melee && !charged && !specialMelee;
                    const auto hpDamage = damages.find("health");
                    const bool cutWrists = wristChance > 0 && aliveBefore && !foreignPendingKill && successful
                        && !blocked && !groundFinisher && !weak && !specialMelee && attackerPtr == MWMechanics::getPlayer()
                        && sourceType == MWMechanics::DamageSourceType::Melee && hpDamage != damages.end()
                        && hpDamage->second > 0.f && (deferredOnStrikeKill || healthNowBeforeOnHit - hpDamage->second < 1.f)
                        && (wristChance >= 100 || Misc::Rng::rollProbability(
                            MWBase::Environment::get().getWorld()->getPrng()) * 100.f < wristChance)
                        && MWMechanics::startWristWound(target, powered, wristMask);
                    // This gate authenticates physical ledge pushes, not repeat-stagger poise.
                    const bool allowReaction = !cutWrists && !ignoreStagger && !weak && (!light || stats.mBrutalHitReaction.allows(weak, true,
                        MWBase::Environment::get().getWorld()->getTimeManager()->getSimulationTime()));
                    struct KillAttributionGuard
                    {
                        MWMechanics::CreatureStats& stats;
                        bool prevPowered;
                        bool prevGround;
                        ~KillAttributionGuard()
                        {
                            stats.mBrutalKillFromPowered = prevPowered;
                            stats.mBrutalKillFromGroundFinisher = prevGround;
                        }
                    } killGuard{ stats, stats.mBrutalKillFromPowered, stats.mBrutalKillFromGroundFinisher };
                    stats.mBrutalKillFromPowered = powered || brutalSuperKick;
                    stats.mBrutalKillFromGroundFinisher = groundFinisher;
                    {
                        struct PendingKillGuard
                        {
                            MWMechanics::CreatureStats& stats;
                            bool previous;
                            ~PendingKillGuard() { stats.mBrutalDeferOnStrikeLethal = previous; }
                        } guard{ stats, stats.mBrutalDeferOnStrikeLethal };
                        // An older queued hit must not steal the 1-HP holder
                        // from another attacker's native enchantment receipt.
                        if (foreignPendingKill)
                            stats.mBrutalDeferOnStrikeLethal = true;
                        auto appliedDamage = damages;
                        if (cutWrists)
                            appliedDamage["health"] = std::max(0.f, healthNowBeforeOnHit - 1.f);
                        if (ordinaryKick && npcMelee
                            && Settings::game().mDarkMessiahNpcCombat && Settings::game().mBrutalStamina
                            && Settings::game().mBrutalStaminaCombat)
                        {
                            if (auto fatigue = appliedDamage.find("fatigue"); fatigue != appliedDamage.end())
                                fatigue->second = std::min(fatigue->second, std::max(0.f, stats.getFatigue().getCurrent()));
                        }
                        target.getClass().onHit(target, appliedDamage, weaponId, attackerPtr,
                            successful, sourceType, charged, weak, specialMelee, ignoreStagger || !Settings::game().mBrutalEnabled);
                    }
                    if (aliveBefore && attackerPtr == MWMechanics::getPlayer() && target != attackerPtr
                        && target.getClass().isActor() && (specialMelee || brutalSlide || brutalSuperKick))
                    {
                        MWBase::Environment::get().getWindowManager()->setEnemy(target);
                    }
                    const float physicalHealthDamage
                        = std::max(0.f, healthNowBeforeOnHit - stats.getHealth().getCurrent());
                    if (aliveBefore && !stats.isDead() && !foreignPendingKill && !cutWrists)
                    {
                        if (deferredOnStrikeKill)
                        {
                            auto health = stats.getHealth();
                            health.setCurrent(0.f);
                            stats.setHealth(health);
                            MWMechanics::attributeLethalMagicKill(
                                target, !deferredAttacker.isEmpty() ? deferredAttacker : attackerPtr, true);
                        }
                        else if (physical && successful && (!blocked || onStrikeMagic)
                            && !specialMelee && !brutalSlide && !brutalSuperKick
                            && (physicalHealthDamage > 0.f || onStrikeMagic))
                        {
                            MWMechanics::compressLethalMagicDamage(
                                target, MWMechanics::sBrutalLethalMagicWindow, attackerPtr);
                        }
                    }
                    const float healthDamage = std::max(0.f, healthBefore - stats.getHealth().getCurrent());
                    if (Settings::game().mBrutalEnabled && aliveBefore && !stats.isDead() && allowReaction
                        && physicalHealthDamage > 0.f && successful && !blocked && charged && !weak
                        && !powered && !groundFinisher && !specialMelee && !brutalSlide && !brutalSuperKick
                        && sourceType == MWMechanics::DamageSourceType::Melee && lethalVelocity
                        && !attackerPtr.isEmpty() && target.getClass().isNpc() && target != MWMechanics::getPlayer())
                    {
                        // The same authored impulse as a lethal charged hit: slash side,
                        // diagonal chop or forward thrust. Only a clear drop in that
                        // direction can hand a surviving NPC to the kick's physical fall.
                        MWBase::Environment::get().getWorld()->applyNpcMeleeLedgePush(
                            target, *lethalVelocity, attackerPtr);
                    }
                    // This is a render impulse, independent of the interrupt/poise gate above.
                    // Use the loss actually applied, including unarmed blows to fatigue.
                    const float loss = physicalHealthDamage
                        + .35f * std::max(0.f, fatigueBefore - stats.getFatigue().getCurrent());
                    if (physical && successful && !blocked && aliveBefore && !stats.isDead() && loss > 0.f
                        && Settings::game().mBrutalEnabled && Settings::game().mBrutalHitPose && !specialMelee && !brutalSlide && !brutalSuperKick
                        && !groundFinisher && !cutWrists && target != MWMechanics::getPlayer() && lethalPoint
                        && !attackerPtr.isEmpty() && attackerPtr != target && attackerPtr.getClass().isActor())
                    {
                        const auto world = MWBase::Environment::get().getWorld();
                        if (auto* animation = dynamic_cast<MWRender::ActorAnimation*>(world->getAnimation(target)))
                        {
                            const auto direction = strikeDirection(attackerPtr, *lethalPoint, impact, stroke, slashRight);
                            const float power = .34f + .27f * std::clamp(strength, 0.f, 1.f)
                                + .42f * std::min(loss / 36.f, 1.f) + (powered ? .35f : charged ? .20f : 0.f);
                            const bool melee = sourceType == MWMechanics::DamageSourceType::Melee && !weak;
                            std::optional<osg::Vec3f> heavySource;
                            if (melee && (charged || powered))
                                heavySource = attackerPtr.getRefData().getPosition().asVec3();
                            // Keep the lateral recoil visible through the stock backward flinch.
                            const float scale = melee ? 1.45f : stats.getHitRecovery() ? .75f : 1.f;
                            animation->addHitImpulse(
                                *lethalPoint, direction, part, power * scale * (weak ? .50f : 1.f), heavySource);
                        }
                    }
                    if (worldBlood && successful && aliveBefore && physicalHealthDamage > 0.f)
                    {
                        if (auto* blood = MWRender::BrutalBlood::get())
                        {
                            const auto point = lethalPoint.value_or(
                                target.getRefData().getPosition().asVec3() + osg::Vec3f(0.f, 0.f, 50.f));
                            blood->hit(target, attackerPtr, point, impactDirection, impact, powered, stats.isDead(),
                                healthDamage);
                        }
                    }
                    if (lethalVelocity && aliveBefore && stats.isDead() && healthDamage > 0.f
                        && (target.getType() == ESM::REC_NPC_ || MWPhysics::findCreatureRig(target))
                        && target != MWMechanics::getPlayer())
                    {
                        // Capture the last rendered lethal-hit pose before Mechanics can
                        // select/evaluate any canned death animation. A living
                        // knockdown retains its body and receives this hit once too.
                        try
                        {
                            auto world = MWBase::Environment::get().getWorld();
                            // Lethal kicks, ordinary charged melee strikes, and non-severing
                            // adrenaline melee finishers enter the mass-scaled contact profile so
                            // heavy directional swings deliver full body momentum without joint tear.
                            // Cut-eligible adrenaline finishers retain their single-point pre-cut
                            // impulse before decapitation/bisection/limb-severing launches fragments.
                            const bool poweredNonCutMelee = sourceType == MWMechanics::DamageSourceType::Melee
                                && powered && !specialMelee && !brutalSlide && !groundFinisher
                                && !(Settings::game().mBrutalDismemberment && cutCandidate);
                            const bool chargedMelee = sourceType == MWMechanics::DamageSourceType::Melee
                                && !groundFinisher
                                && ((charged && !powered && !weak && !specialMelee && !brutalSlide)
                                    || poweredNonCutMelee);
                            bool skipFreshPushRagdoll = false;
                            if (chargedMelee && lethalPoint)
                            {
                                const auto dynamics = world->getNpcRagdollDynamics(target);
                                // brutalComboHit's synchronous applyNpcKick can already start a
                                // ledge/knockdown ragdoll on this same frame; avoid stacking twice.
                                if (dynamics.size() > 7 && dynamics[7].x() != 0.f && dynamics[7].y() < 0.05f)
                                    skipFreshPushRagdoll = true;
                            }
                            osg::Vec3f launchVelocity = *lethalVelocity;
                            if (poweredNonCutMelee)
                            {
                                osg::Vec3f horiz(launchVelocity.x(), launchVelocity.y(), 0.f);
                                const float hlen = horiz.length();
                                if (hlen > 395.f)
                                    horiz *= 395.f / hlen;
                                launchVelocity = horiz + osg::Vec3f(0.f, 0.f, std::max(launchVelocity.z(), 105.f));
                            }
                            const bool ranged = sourceType == MWMechanics::DamageSourceType::Ranged
                                && successful && !blocked && stroke.length2() > 1e-6f;
                            const bool rangedFinisher = ranged && powered && !resisted && attackerPtr == MWMechanics::getPlayer();
                            const bool pinned = rangedFinisher && lethalPoint && world->tryPinRangedKill(
                                target, weaponId, attackId, *lethalPoint, stroke, part == ESM::PRT_Head);
                            const bool kickApplied = pinned || ((ordinaryKick || rangedFinisher
                                || (chargedMelee && !skipFreshPushRagdoll)) && lethalPoint
                                && world->startNpcRagdoll(target, launchVelocity, lethalPoint));
                            if (groundFinisher)
                            {
                                // Keep a prone victim pinned beneath the finisher blade instead of pushing it away,
                                // while jolting the head and limbs in place so the body reacts to the impale.
                                if (!world->getNpcRagdollStatus(target).mExists)
                                    world->startNpcRagdoll(target, osg::Vec3f());
                                const osg::Vec3f point = lethalPoint.value_or(
                                    target.getRefData().getPosition().asVec3() + osg::Vec3f(0.f, 0.f, 12.f));
                                float finisherStrength = 1.f;
                                if (!weaponId.empty())
                                    if (const auto* w = world->getStore().get<ESM::Weapon>().search(weaponId))
                                        if (w->mData.mType == ESM::WeaponType::BluntTwoWide
                                            || w->mData.mType == ESM::WeaponType::SpearTwoWide)
                                            finisherStrength = 1.25f;
                                world->applyNpcRagdollGroundFinisherImpulse(target, point, finisherStrength, false);
                            }
                            else if (!kickApplied && !skipFreshPushRagdoll && Settings::game().mRagdollEnhancement && lethalPoint)
                            {
                                // The hit owns one primary point impulse. Starting
                                // with zero kick avoids stacking the old launch.
                                const bool started = world->startNpcRagdoll(target, osg::Vec3f());
                                // A native attack ID deduplicates the impulse on an
                                // existing living ragdoll without restarting it.
                                if (started || (attackId != 0 && world->getNpcRagdollStatus(target).mExists))
                                {
                                    // Ranged velocity is authored for the 64 kg NPC
                                    // body. Keep one point impulse for local rotation.
                                    const float mass = ranged ? 64.f : 15.f;
                                    world->applyNpcRagdollImpact(target, std::numeric_limits<std::size_t>::max(),
                                        *lethalPoint, *lethalVelocity * mass, attackId);
                                }
                            }
                            else if (!kickApplied && !skipFreshPushRagdoll) world->startNpcRagdoll(target, *lethalVelocity);
                        }
                        catch (const std::exception& error)
                        {
                            Log(Debug::Warning) << "Immediate lethal ragdoll unavailable: " << error.what();
                        }
                    }
                    else if (!lethalVelocity && onStrikeMagic && aliveBefore && stats.isDead() && healthDamage > 0.f)
                    {
                        // Rigged creatures and actors without the Brutal local
                        // ragdoll handler still need a native weapon-sized launch.
                        // On-strike magic must not acquire a spell/AoE explosion.
                        osg::Vec3f forward;
                        if (!attackerPtr.isEmpty())
                            forward = target.getRefData().getPosition().asVec3()
                                - attackerPtr.getRefData().getPosition().asVec3();
                        forward.z() = 0.f;
                        if (forward.normalize() < 1e-3f)
                            forward = osg::Vec3f(0.f, 1.f, 0.f);
                        MWMechanics::startMagicLethalRagdoll(target,
                            forward * (charged ? 265.f : 180.f) + osg::Vec3f(0.f, 0.f, charged ? 85.f : 60.f),
                            lethalPoint.value_or(MWMechanics::getMeleeTorsoPosition(target)));
                    }
                    else if (ordinaryKick && lethalVelocity && successful && aliveBefore && !stats.isDead()
                        && Settings::game().mBrutalEnabled && Settings::game().mBrutalRagdoll
                        && target.getType() == ESM::REC_NPC_ && target != MWMechanics::getPlayer() && fatigueBefore >= 0.f
                        && stats.getFatigue().getCurrent() < 0.f)
                    {
                        // Own the fatigue knockout in the hit action. Mechanics'
                        // generic exhaustion slump would otherwise create a body
                        // before the delayed kick event and discard the boot's impulse.
                        // The living ragdoll keeps the usual fatigue recovery lease;
                        // the later kick cannot apply its impulse a second time.
                        auto world = MWBase::Environment::get().getWorld();
                        auto* animation = world->getAnimation(target);
                        bool complete = animation && !animation->isRagdollPose() && !world->isSwimming(target);
                        if (complete)
                            for (const auto& bone : MWPhysics::Ragdoll::getRequiredBones())
                                if (!animation->getBoneWorldMatrix(bone)) { complete = false; break; }
                        // A missing rig must retain the delayed recoil, rather than
                        // adding that ordinary push here and again in its event.
                        if (complete) world->applyNpcKick(target, *lethalVelocity, attackerPtr, true);
                    }
                    if (attackId != 0)
                    {
                        // Warm the creature rig on the main thread before BrutalHitApplied so
                        // read-only Lua dismemberment checks (types.Actor.canBrutalDismember)
                        // succeed even on first-encounter kills or with mRagdollEnhancement off.
                        if (target.getType() == ESM::REC_CREA && (stats.isDead() || cutWrists || healthDamage > 0.f))
                            MWPhysics::findCreatureRig(target);
                        lua->protectedCall([&](LuaUtil::LuaView& view) {
                            sol::table receipt = view.newTable();
                            receipt["attackId"] = attackId;
                            const std::uint64_t effectiveStrokeId = strokeId != 0 ? strokeId
                                : (sourceType == MWMechanics::DamageSourceType::Melee && !attackerPtr.isEmpty()
                                        && attackerPtr.getClass().isActor()
                                    ? attackerPtr.getClass().getCreatureStats(attackerPtr).mBrutalMeleeStrokeId
                                    : 0u);
                            if (effectiveStrokeId != 0)
                                receipt["strokeId"] = effectiveStrokeId;
                            receipt["allowHitReaction"] = allowReaction;
                            receipt["lightMeleeReaction"] = light;
                            receipt["aliveBefore"] = aliveBefore;
                            receipt["deadAfter"] = stats.isDead();
                            receipt["wristsSevered"] = cutWrists;
                            receipt["actualHealthDamage"] = healthDamage;
                            receipt["healthBefore"] = healthBefore;
                            receipt["maximumHealth"] = maximumHealth;
                            if (receiptAttack)
                                receipt["attack"] = receiptAttack->toTable(view);
                            manager->sendLocalEvent(target, "BrutalHitApplied", receipt);
                        });
                    }
                },
                "HitAction");
        };

        actor["_voiceHit"] = [context](const SelfObject& self) {
            context.mLuaManager->addAction(
                [self = Object(self)] {
                    const MWWorld::Ptr ptr = self.ptrOrEmpty();
                    if (ptr.isEmpty())
                        return;
                    MWBase::Environment::get().getDialogueManager()->say(ptr, ESM::RefId::stringRefId("hit"));
                },
                "VoiceHitAction");
        };

        actor["setKnockedDown"] = [context](const Object& object, bool value) {
            if (!object.isGObject() && !object.isSelfObject())
                throw std::runtime_error("Can only be used in global scripts or in local scripts on self.");
            context.mLuaManager->addAction(
                [obj = Object(object), value] {
                    const MWWorld::Ptr ptr = obj.ptrOrEmpty();
                    if (ptr.isEmpty() || !ptr.getClass().isActor())
                        return;
                    ptr.getClass().getCreatureStats(ptr).setKnockedDown(value);
                },
                "SetKnockedDownAction");
        };

        actor["isHeldByNpc"] = [](const Object& object) {
            const MWWorld::Ptr ptr = object.ptrOrEmpty();
            if (ptr.isEmpty() || !ptr.getClass().isActor())
                return false;
            return ptr.getClass().getCreatureStats(ptr).isHeldByNpc();
        };
        actor["getKnockedDown"] = [](const Object& object) {
            const MWWorld::Ptr ptr = object.ptr();
            return ptr.getClass().getCreatureStats(ptr).getKnockedDown();
        };

        actor["setHitRecovery"] = [context](const Object& object, bool value) {
            if (!object.isGObject() && !object.isSelfObject())
                throw std::runtime_error("Can only be used in global scripts or in local scripts on self.");
            context.mLuaManager->addAction(
                [obj = Object(object), value] {
                    const MWWorld::Ptr ptr = obj.ptrOrEmpty();
                    if (ptr.isEmpty() || !ptr.getClass().isActor())
                        return;
                    ptr.getClass().getCreatureStats(ptr).setHitRecovery(value);
                },
                "SetHitRecoveryAction");
        };

        actor["getHitRecovery"] = [](const Object& object) {
            const MWWorld::Ptr ptr = object.ptr();
            return ptr.getClass().getCreatureStats(ptr).getHitRecovery();
        };

        addActorStatsBindings(actor, context);
        addActorMagicBindings(actor, context);
    }
}
