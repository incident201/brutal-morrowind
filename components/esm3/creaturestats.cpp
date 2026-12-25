#include "creaturestats.hpp"
#include "esmreader.hpp"
#include "esmwriter.hpp"
#include "saverecovery.hpp"

#include <components/esm3/loadmgef.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace ESM
{
    namespace
    {
        // Keep shared read/write bounds in sync with MWWorld::InventoryStore::Slots (19).
        constexpr int32_t sMaxInventorySlots = 19;
        constexpr double sMaxSavedSimTime = 1e12;
        constexpr float sMaxFortifyFatigueBonus = 1e7f;

        bool validFleeUntil(double value)
        {
            return std::isfinite(value) && value >= 0.0 && value <= sMaxSavedSimTime;
        }

        bool validFortifyFatigueBonus(float value)
        {
            return std::isfinite(value) && value >= 0.f && value <= sMaxFortifyFatigueBonus;
        }

        bool validDroppedGear(const CreatureStats::DroppedGear& entry)
        {
            return entry.mItem.isSet() && entry.mSlot >= 0 && entry.mSlot < sMaxInventorySlots
                && std::isfinite(entry.mDroppedAt) && entry.mDroppedAt >= 0.0 && entry.mDroppedAt <= sMaxSavedSimTime;
        }
    }

    void CreatureStats::load(ESMReader& esm)
    {
        if (esm.getFormatVersion() <= MaxFixedStatsFormatVersion)
        {
            const bool intFallback = esm.getFormatVersion() <= MaxIntFallbackFormatVersion;
            for (int i = 0; i < ESM::Attribute::Length; ++i)
            {
                StatState<float> stat;
                stat.load(esm, intFallback);
                mAttributes.emplace(ESM::Attribute::indexToRefId(i), std::move(stat));
            }
        }
        else
        {
            while (esm.isNextSub("ATTR"))
            {
                ESM::RefId attribute = esm.getRefId();
                mAttributes[attribute].load(esm);
            }
        }

        for (auto& dynamic : mDynamic)
            dynamic.load(esm);

        mGoldPool = 0;
        esm.getHNOT(mGoldPool, "GOLD");

        mTradeTime.mDay = 0;
        mTradeTime.mHour = 0;
        if (esm.peekNextSub("TIME"))
            mTradeTime.load(esm);

        int32_t flags = 0;
        mDead = false;
        mDeathAnimationFinished = false;
        mDied = false;
        mMurdered = false;
        mTalkedTo = false;
        mAlarmed = false;
        mAdrenalineArrestCombat = false;
        mAdrenalineEffectActive = false;
        mAttacked = false;
        mKnockdown = false;
        mKnockdownOneFrame = false;
        mKnockdownOverOneFrame = false;
        mHitRecovery = false;
        mBlock = false;
        mRecalcDynamicStats = false;
        if (esm.getFormatVersion() <= MaxUnoptimizedCharacterDataFormatVersion)
        {
            esm.getHNOT(mDead, "DEAD");
            esm.getHNOT(mDeathAnimationFinished, "DFNT");
            esm.getHNOT(mDied, "DIED");
            esm.getHNOT(mMurdered, "MURD");
            esm.getHNOT(mTalkedTo, "TALK");
            esm.getHNOT(mAlarmed, "ALRM");
            esm.getHNOT(mAttacked, "ATKD");
            esm.getHNOT(mKnockdown, "KNCK");
            esm.getHNOT(mKnockdownOneFrame, "KNC1");
            esm.getHNOT(mKnockdownOverOneFrame, "KNCO");
            esm.getHNOT(mHitRecovery, "HITR");
            esm.getHNOT(mBlock, "BLCK");
        }
        else
        {
            esm.getHNOT(flags, "AFLG");
            mDead = flags & Dead;
            mDeathAnimationFinished = flags & DeathAnimationFinished;
            mDied = flags & Died;
            mMurdered = flags & Murdered;
            mTalkedTo = flags & TalkedTo;
            mAlarmed = flags & Alarmed;
            mAdrenalineArrestCombat = flags & AdrenalineArrestCombat;
            mAdrenalineEffectActive = flags & AdrenalineEffectActive;
            mAttacked = flags & Attacked;
            mKnockdown = flags & Knockdown;
            mKnockdownOneFrame = flags & KnockdownOneFrame;
            mKnockdownOverOneFrame = flags & KnockdownOverOneFrame;
            mHitRecovery = flags & HitRecovery;
            mBlock = flags & Block;
            mRecalcDynamicStats = flags & RecalcDynamicStats;
        }

        mMovementFlags = 0;
        esm.getHNOT(mMovementFlags, "MOVE");

        mFallHeight = 0;
        esm.getHNOT(mFallHeight, "FALL");

        mLastHitObject = esm.getHNORefId("LHIT");

        mLastHitAttemptObject = esm.getHNORefId("LHAT");

        if (esm.getFormatVersion() <= MaxUnoptimizedCharacterDataFormatVersion)
            esm.getHNOT(mRecalcDynamicStats, "CALC");

        mDrawState = 0;
        esm.getHNOT(mDrawState, "DRAW");

        mLevel = 1;
        esm.getHNOT(mLevel, "LEVL");

        mActorId = -1;
        esm.getHNOT(mActorId, "ACID");

        mDeathAnimation = -1;
        esm.getHNOT(mDeathAnimation, "DANM");

        mTimeOfDeath.mDay = 0;
        mTimeOfDeath.mHour = 0;
        if (esm.peekNextSub("DTIM"))
            mTimeOfDeath.load(esm, "DTIM");

        mSpells.load(esm);
        mActiveSpells.load(esm);
        mAiSequence.load(esm);
        mMagicEffects.load(esm);

        if (esm.getFormatVersion() <= MaxClearModifiersFormatVersion)
        {
            while (esm.isNextSub("SUMM"))
            {
                int32_t magicEffect;
                esm.getHT(magicEffect);
                ESM::RefId source = esm.getHNORefId("SOUR");
                int32_t effectIndex = -1;
                esm.getHNOT(effectIndex, "EIND");
                int32_t actorId;
                esm.getHNT(actorId, "ACID");
                mSummonedCreatureMap[SummonKey(ESM::MagicEffect::indexToRefId(magicEffect), source, effectIndex)]
                    = actorId;
                mSummonedCreatures.emplace(ESM::MagicEffect::indexToRefId(magicEffect),
                    RefNum{ .mIndex = static_cast<uint32_t>(actorId), .mContentFile = -1 });
            }
        }
        else
        {
            while (esm.isNextSub("SUMM"))
            {
                RefId effectId;
                if (esm.getFormatVersion() <= MaxSerializeEffectRefIdFormatVersion)
                {
                    int32_t magicEffect;
                    esm.getHT(magicEffect);
                    effectId = ESM::MagicEffect::indexToRefId(magicEffect);
                }
                else
                    effectId = esm.getRefId();
                RefNum actor;
                if (esm.getFormatVersion() <= MaxActorIdSaveGameFormatVersion)
                    esm.getHNT(actor.mIndex, "ACID");
                else
                    actor = esm.getFormId(true, "ACID");
                mSummonedCreatures.emplace(effectId, actor);
            }
        }

        while (esm.isNextSub("GRAV"))
        {
            int32_t actorId;
            esm.getHT(actorId);
            mSummonGraveyard.push_back(actorId);
        }

        mHasAiSettings = false;
        esm.getHNOT(mHasAiSettings, "AISE");

        if (mHasAiSettings)
        {
            for (auto& setting : mAiSettings)
                setting.load(esm);
        }

        while (esm.isNextSub("CORP"))
        {
            ESM::RefId id = esm.getRefId();

            CorprusStats stats;
            esm.getHNT(stats.mWorsenings, "WORS");
            stats.mNextWorsening.load(esm);

            mCorprusSpells[id] = stats;
        }
        if (esm.getFormatVersion() <= MaxOldSkillsAndAttributesFormatVersion)
            mMissingACDT = mGoldPool == std::numeric_limits<int>::min();
        else
        {
            mMissingACDT = false;
            esm.getHNOT(mMissingACDT, "NOAC");
        }
        mBrutalFleeUntil = 0.0;
        {
            double fleeUntil = 0.0;
            if (SaveRecovery::readOptional(esm, "BFLE", [&] { esm.getHNT(fleeUntil, "BFLE"); }))
            {
                if (validFleeUntil(fleeUntil))
                    mBrutalFleeUntil = fleeUntil;
                else
                    SaveRecovery::discard("Invalid brutal flee timer");
            }
        }
        mHasSavedCorpsePosition = false;
        {
            bool hasSavedCorpsePosition = false;
            if (SaveRecovery::readOptional(esm, "BCPS", [&] { esm.getHNT(hasSavedCorpsePosition, "BCPS"); }))
                mHasSavedCorpsePosition = hasSavedCorpsePosition;
        }
        mWristWound = {};
        {
            WristWound wound;
            if (SaveRecovery::readOptional(esm, "BWST", [&] {
                    esm.getHNT(wound.mStart, "BWST");
                    esm.getHNT(wound.mDeadline, "BWDL");
                    esm.getHNT(wound.mPowered, "BWPO");
                    esm.getHNT(wound.mHands, "BWHN");
                    // Zero is the normal pre-physics pose. Keep the wound and its deadline.
                    if (std::any_of(wound.mHands.begin(), wound.mHands.end(),
                            [](float value) { return !std::isfinite(value); }))
                        wound.mHands = {};
                    wound.mMask = 3;
                    esm.getHNOT(wound.mMask, "BWMK");
                    if ((wound.mMask & 3u) == 0)
                        wound.mMask = 3;
                }))
            {
                const double duration = wound.mDeadline - wound.mStart;
                if (std::isfinite(wound.mStart) && std::isfinite(wound.mDeadline) && duration > 0 && duration <= 11
                    && wound.active())
                    mWristWound = wound;
                else
                    SaveRecovery::discard("Invalid wrist wound timer");
            }
        }
        mBrutalFortifyFatigueBonus = 0.f;
        {
            float bonus = 0.f;
            if (SaveRecovery::readOptional(esm, "BFFB", [&] { esm.getHNT(bonus, "BFFB"); }))
            {
                if (validFortifyFatigueBonus(bonus))
                    mBrutalFortifyFatigueBonus = bonus;
                else
                    SaveRecovery::discard("Invalid brutal fortify fatigue bonus");
            }
        }

        mBrutalStaminaExhausted = false;
        {
            bool exhausted = false;
            if (SaveRecovery::readOptional(esm, "BSXE", [&] { esm.getHNT(exhausted, "BSXE"); }))
                mBrutalStaminaExhausted = exhausted;
        }

        mBrutalInstantRestores.clear();
        // A single pair also reads the original one-window format.
        while (esm.peekNextSub("BSBM"))
            SaveRecovery::readOptional(esm, "BSBM", [&] {
                InstantRestore restore;
                esm.getHNT("BSBM", restore.mMagnitude);
                esm.getHNT(restore.mTimeLeft, "BSBT");
                if (std::isfinite(restore.mMagnitude) && restore.mMagnitude > 0.f
                    && std::isfinite(restore.mTimeLeft) && restore.mTimeLeft > 0.f && restore.mTimeLeft <= 1.f
                    && mBrutalInstantRestores.size() < 64)
                    mBrutalInstantRestores.push_back(restore);
                else
                    SaveRecovery::discard("Invalid or excessive instant restore timer");
            });
        std::sort(mBrutalInstantRestores.begin(), mBrutalInstantRestores.end(),
            [](const auto& a, const auto& b) { return a.mTimeLeft < b.mTimeLeft; });

        mBrutalDroppedGear.clear();
        while (esm.peekNextSub("BDRP"))
            SaveRecovery::readOptional(esm, "BDRP", [&] {
                DroppedGear entry;
                esm.getHNT("BDRP", entry.mItem.mIndex, entry.mItem.mContentFile);
                esm.getHNT(entry.mSlot, "BDSL");
                esm.getHNT(entry.mDroppedAt, "BDTM");
                if (!esm.applyContentFileMapping(entry.mItem))
                    return;
                if (validDroppedGear(entry) && mBrutalDroppedGear.size() < 8)
                {
                    mBrutalDroppedGear.push_back(entry);
                }
                else
                    SaveRecovery::discard("Invalid or excessive dropped gear entry");
            });
    }

    void CreatureStats::save(ESMWriter& esm) const
    {
        if (esm.getFormatVersion() <= MaxFixedStatsFormatVersion)
        {
            // This branch is only used in tests. It probably shouldn't exist.
            for (int i = 0; i < ESM::Attribute::Length; ++i)
            {
                const auto it = mAttributes.find(ESM::Attribute::indexToRefId(i));
                if (it != mAttributes.end())
                    it->second.save(esm);
                else
                    StatState<float>{}.save(esm);
            }
        }
        else
        {
            for (const auto& [attribute, value] : mAttributes)
            {
                esm.writeHNRefId("ATTR", attribute);
                value.save(esm);
            }
        }

        for (const auto& dynamic : mDynamic)
            dynamic.save(esm);

        if (mGoldPool)
            esm.writeHNT("GOLD", mGoldPool);

        if (mTradeTime.mDay != 0 || mTradeTime.mHour != 0)
            esm.writeHNT("TIME", mTradeTime);

        int32_t flags = 0;
        if (mDead)
            flags |= Dead;
        if (mDeathAnimationFinished)
            flags |= DeathAnimationFinished;
        if (mDied)
            flags |= Died;
        if (mMurdered)
            flags |= Murdered;
        if (mTalkedTo)
            flags |= TalkedTo;
        if (mAlarmed)
            flags |= Alarmed;
        if (mAdrenalineArrestCombat)
            flags |= AdrenalineArrestCombat;
        if (mAdrenalineEffectActive)
            flags |= AdrenalineEffectActive;
        if (mAttacked)
            flags |= Attacked;
        if (mKnockdown)
            flags |= Knockdown;
        if (mKnockdownOneFrame)
            flags |= KnockdownOneFrame;
        if (mKnockdownOverOneFrame)
            flags |= KnockdownOverOneFrame;
        if (mHitRecovery)
            flags |= HitRecovery;
        if (mBlock)
            flags |= Block;
        if (mRecalcDynamicStats)
            flags |= RecalcDynamicStats;

        if (flags)
            esm.writeHNT("AFLG", flags);

        if (mMovementFlags)
            esm.writeHNT("MOVE", mMovementFlags);

        if (mFallHeight)
            esm.writeHNT("FALL", mFallHeight);

        if (!mLastHitObject.empty())
            esm.writeHNRefId("LHIT", mLastHitObject);

        if (!mLastHitAttemptObject.empty())
            esm.writeHNRefId("LHAT", mLastHitAttemptObject);

        if (mDrawState)
            esm.writeHNT("DRAW", mDrawState);

        if (mLevel != 1)
            esm.writeHNT("LEVL", mLevel);

        if (mDeathAnimation != -1)
            esm.writeHNT("DANM", mDeathAnimation);

        if (mTimeOfDeath.mHour != 0 || mTimeOfDeath.mDay != 0)
            esm.writeHNT("DTIM", mTimeOfDeath);

        mSpells.save(esm);
        mActiveSpells.save(esm);
        mAiSequence.save(esm);
        mMagicEffects.save(esm);

        for (const auto& [effectId, actor] : mSummonedCreatures)
        {
            esm.writeHNRefId("SUMM", effectId);
            esm.writeFormId(actor, true, "ACID");
        }

        esm.writeHNT("AISE", mHasAiSettings);
        if (mHasAiSettings)
        {
            for (const auto& setting : mAiSettings)
                setting.save(esm);
        }
        if (mMissingACDT)
            esm.writeHNT("NOAC", mMissingACDT);
        if (validFleeUntil(mBrutalFleeUntil) && mBrutalFleeUntil > 0.0)
            esm.writeHNT("BFLE", mBrutalFleeUntil);
        // Pre-fix saves may contain an erroneous masked-root ragdoll displacement.
        if (mDead)
            esm.writeHNT("BCPS", true);
        if (mWristWound.active())
        {
            esm.writeHNT("BWST", mWristWound.mStart);
            esm.writeHNT("BWDL", mWristWound.mDeadline);
            esm.writeHNT("BWPO", mWristWound.mPowered);
            esm.writeHNT("BWHN", mWristWound.mHands);
            esm.writeHNT("BWMK", static_cast<std::uint8_t>(mWristWound.resolvedMask()));
        }
        if (validFortifyFatigueBonus(mBrutalFortifyFatigueBonus) && mBrutalFortifyFatigueBonus > 0.f)
            esm.writeHNT("BFFB", mBrutalFortifyFatigueBonus);
        if (mBrutalStaminaExhausted)
            esm.writeHNT("BSXE", mBrutalStaminaExhausted);
        for (const auto& restore : mBrutalInstantRestores)
        {
            if (!std::isfinite(restore.mMagnitude) || !(restore.mMagnitude > 0.f)
                || !std::isfinite(restore.mTimeLeft) || !(restore.mTimeLeft > 0.f))
                continue;
            esm.writeHNT("BSBM", restore.mMagnitude);
            esm.writeHNT("BSBT", restore.mTimeLeft);
        }
        for (const auto& entry : mBrutalDroppedGear)
        {
            if (!validDroppedGear(entry))
                continue;
            esm.writeFormId(entry.mItem, true, "BDRP");
            esm.writeHNT("BDSL", entry.mSlot);
            esm.writeHNT("BDTM", entry.mDroppedAt);
        }
    }

    void CreatureStats::blank()
    {
        mWristWound = {};
        mBrutalFortifyFatigueBonus = 0.f;
        mBrutalStaminaExhausted = false;
        mBrutalInstantRestores.clear();
        mHasSavedCorpsePosition = false;
        mBrutalDroppedGear.clear();
        mTradeTime.mHour = 0;
        mTradeTime.mDay = 0;
        mGoldPool = 0;
        mActorId = -1;
        mHasAiSettings = false;
        mDead = false;
        mDeathAnimationFinished = false;
        mDied = false;
        mMurdered = false;
        mTalkedTo = false;
        mAlarmed = false;
        mAdrenalineArrestCombat = false;
        mAdrenalineEffectActive = false;
        mBrutalFleeUntil = 0.0;
        mAttacked = false;
        mKnockdown = false;
        mKnockdownOneFrame = false;
        mKnockdownOverOneFrame = false;
        mHitRecovery = false;
        mBlock = false;
        mMovementFlags = 0;
        mFallHeight = 0.f;
        mRecalcDynamicStats = false;
        mDrawState = 0;
        mDeathAnimation = -1;
        mLevel = 1;
        mCorprusSpells.clear();
        mMissingACDT = false;
    }

}
