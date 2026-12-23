#include "animationstate.hpp"

#include <algorithm>
#include <cmath>

#include "esmreader.hpp"
#include "esmwriter.hpp"
#include "saverecovery.hpp"

namespace ESM
{
    namespace
    {
        bool valid(const auto& projectile)
        {
            if constexpr (requires { projectile.mBone; })
                if (projectile.mBone.empty())
                    return false;
            if constexpr (requires { projectile.mReference; })
            {
                if (!projectile.mReference.isSet())
                    return false;
            }
            else if (projectile.mItem.empty())
                return false;
            return std::ranges::all_of(projectile.mTransform,
                [](float value) { return std::isfinite(value) && std::abs(value) < 1e8f; });
        }
    }

    bool AnimationState::empty() const
    {
        return mScriptedAnims.empty() && mBodyProjectiles.empty() && mEquippedShieldProjectiles.empty()
            && mShieldProjectiles.empty();
    }

    void AnimationState::load(ESMReader& esm)
    {
        mScriptedAnims.clear();

        while (esm.isNextSub("ANIS"))
        {
            ScriptedAnimation anim;

            anim.mGroup = esm.getHString();
            esm.getHNOT(anim.mTime, "TIME");
            esm.getHNOT(anim.mAbsolute, "ABST");
            esm.getHNT(anim.mLoopCount, "COUN");

            mScriptedAnims.push_back(std::move(anim));
        }

        auto readList = [&](auto& out, NAME tag, const auto& read) {
            out.clear();
            while (esm.peekNextSub(tag))
            {
                typename std::decay_t<decltype(out)>::value_type entry;
                if (!SaveRecovery::readOptional(esm, tag, [&] { read(entry); }))
                    continue;
                if (out.size() >= MaxStuckProjectiles || !valid(entry))
                {
                    SaveRecovery::discard("invalid or excess embedded projectile");
                    continue;
                }
                if constexpr (requires { entry.mReference; })
                    if (!esm.applyContentFileMapping(entry.mReference))
                        continue;
                out.push_back(std::move(entry));
            }
        };
        readList(mBodyProjectiles, "BPRJ", [&](auto& p) {
            p.mBone = esm.getHNString("BPRJ");
            p.mItem = esm.getHNRefId("BPID");
            esm.getHNT("BPMT", p.mTransform);
        });
        readList(mEquippedShieldProjectiles, "ESPI", [&](auto& p) {
            p.mItem = esm.getHNRefId("ESPI");
            esm.getHNT("ESPM", p.mTransform);
        });
        readList(mShieldProjectiles, "SPRF", [&](auto& p) {
            p.mReference = esm.getFormId(true, "SPRF");
            esm.getHNT("SPTM", p.mTransform);
        });
    }

    void AnimationState::save(ESMWriter& esm) const
    {
        for (ScriptedAnimations::const_iterator iter = mScriptedAnims.begin(); iter != mScriptedAnims.end(); ++iter)
        {
            esm.writeHNString("ANIS", iter->mGroup);
            if (iter->mTime > 0)
                esm.writeHNT("TIME", iter->mTime);
            if (iter->mAbsolute)
                esm.writeHNT("ABST", iter->mAbsolute);
            esm.writeHNT("COUN", iter->mLoopCount);
        }
        const auto writeList = [&](const auto& entries, const auto& write) {
            std::size_t written = 0;
            for (const auto& projectile : entries)
            {
                if (written >= MaxStuckProjectiles || !valid(projectile))
                {
                    SaveRecovery::discard("omitted invalid or excess projectile");
                    continue;
                }
                write(projectile);
                ++written;
            }
        };
        writeList(mBodyProjectiles, [&](const auto& p) {
            esm.writeHNString("BPRJ", p.mBone);
            esm.writeHNRefId("BPID", p.mItem);
            esm.writeHNT("BPMT", p.mTransform);
        });
        writeList(mEquippedShieldProjectiles, [&](const auto& p) {
            esm.writeHNRefId("ESPI", p.mItem);
            esm.writeHNT("ESPM", p.mTransform);
        });
        writeList(mShieldProjectiles, [&](const auto& p) {
            esm.writeFormId(p.mReference, true, "SPRF");
            esm.writeHNT("SPTM", p.mTransform);
        });
    }
}
