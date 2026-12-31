#include "soundmanagerimp.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <set>
#include <sstream>
#include <unordered_map>

#include <osg/Matrixf>

#include <components/debug/debuglog.hpp>
#include <components/esm3/loadcrea.hpp>
#include <components/esm3/loaddial.hpp>
#include <components/esm3/loadinfo.hpp>
#include <components/esm3/loadregn.hpp>
#include <components/esm3/loadsndg.hpp>
#include <components/esm3/loadsoun.hpp>
#include <components/misc/resourcehelpers.hpp>
#include <components/misc/rng.hpp>
#include <components/sceneutil/textkeymap.hpp>
#include <components/settings/values.hpp>
#include <components/vfs/manager.hpp>
#include <components/vfs/pathutil.hpp>
#include <components/vfs/recursivedirectoryiterator.hpp>

#include "../mwbase/environment.hpp"
#include "../mwbase/statemanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwworld/cellstore.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/esmstore.hpp"

#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/combat.hpp"
#include "../mwmechanics/creaturestats.hpp"

#include "../mwrender/animation.hpp"

#include "constants.hpp"
#include "ffmpegdecoder.hpp"
#include "headcache.hpp"
#include "openaloutput.hpp"
#include "sound.hpp"
#include "soundbuffer.hpp"
#include "sounddecoder.hpp"
#include "soundoutput.hpp"
#include "warmqueue.hpp"

namespace MWSound
{
    namespace
    {
        constexpr float sMinUpdateInterval = 1.0f / 30.0f;
        constexpr float sSfxFadeInDuration = 1.0f;
        constexpr float sSfxFadeOutDuration = 1.0f;
        constexpr float sSoundCullDistance = 2000.f;

        WaterSoundUpdaterSettings makeWaterSoundUpdaterSettings()
        {
            WaterSoundUpdaterSettings settings;

            settings.mNearWaterRadius = Fallback::Map::getInt("Water_NearWaterRadius");
            settings.mNearWaterPoints = Fallback::Map::getInt("Water_NearWaterPoints");
            settings.mNearWaterIndoorTolerance = Fallback::Map::getFloat("Water_NearWaterIndoorTolerance");
            settings.mNearWaterOutdoorTolerance = Fallback::Map::getFloat("Water_NearWaterOutdoorTolerance");
            settings.mNearWaterIndoorID = ESM::RefId::stringRefId(Fallback::Map::getString("Water_NearWaterIndoorID"));
            settings.mNearWaterOutdoorID
                = ESM::RefId::stringRefId(Fallback::Map::getString("Water_NearWaterOutdoorID"));

            return settings;
        }

        float initialFadeVolume(float squaredDist, SoundBuffer* sfx, Type type, PlayMode mode)
        {
            // If a sound is farther away than its maximum distance, start playing it with a zero fade volume.
            // It can still become audible once the player moves closer.
            const float maxDist = sfx->getMaxDist();
            if (squaredDist > (maxDist * maxDist))
                return 0.0f;

            // This is a *heuristic* that causes environment sounds to fade in. The idea is the following:
            // - Only looped sounds playing through the effects channel are environment sounds
            // - Do not fade in sounds if the player is already so close that the sound plays at maximum volume
            const float minDist = sfx->getMinDist();
            if ((squaredDist > (minDist * minDist)) && (type == Type::Sfx) && (mode & PlayMode::Loop))
                return 0.0f;

            return 1.0;
        }

        // Gets the combined volume settings for the given sound type
        float volumeFromType(Type type)
        {
            float volume = Settings::sound().mMasterVolume;

            switch (type)
            {
                case Type::Sfx:
                    volume *= Settings::sound().mSfxVolume;
                    break;
                case Type::Voice:
                    volume *= Settings::sound().mVoiceVolume;
                    break;
                case Type::Foot:
                    volume *= Settings::sound().mFootstepsVolume;
                    break;
                case Type::Music:
                    volume *= Settings::sound().mMusicVolume;
                    break;
                case Type::Movie:
                case Type::Mask:
                    break;
            }

            return volume;
        }

        std::unique_ptr<HeadCache> makeHeadCache(const VFS::Manager& vfs)
        {
            const std::size_t sizeMb = Settings::sound().mHeadCacheSize;
            if (sizeMb == 0)
                return nullptr;
            return std::make_unique<HeadCache>(vfs, sizeMb * 1024 * 1024);
        }

        // Match the playback path's resolution.
        VFS::Path::Normalized resolveSoundPath(std::string_view sound, const VFS::Manager& vfs)
        {
            return Misc::ResourceHelpers::correctSoundPath(
                Misc::ResourceHelpers::correctSoundPath(VFS::Path::toNormalized(sound)), vfs);
        }

        // Both attached and positional sounds use these virtual IDs. They have no ESM
        // record: load the sample directly and borrow the named record's audible range.
        // Ordinary Morrowind replacements remain NPC-only at attached call sites.
        struct BrutalReplacement
        {
            const char* mSoundId;
            const char* mCategory;
            unsigned mVariants;
            float mVolume[2];
            float mPitch[2];
            const char* mRangeFrom;
        };

        const BrutalReplacement* findBrutalReplacement(const ESM::RefId& soundId)
        {
            static constexpr BrutalReplacement replacements[] = {
                { "Weapon Swish", "sword_swing", 4, { .35f, .45f }, { .95f, 1.05f }, nullptr },
                { "Swish", "kick_swing", 2, { .35f, .45f }, { .95f, 1.05f }, "Weapon Swish" },
                { "Critical Damage", "flesh_heavy", 3, { .5f, .6f }, { 1.f, 1.f }, nullptr },
                { "Brutal Dismember", "chop_head", 2, { .55f, .65f }, { 1.f, 1.f }, "Critical Damage" },
                { "Health Damage", "flesh_hit", 5, { .5f, .6f }, { 1.f, 1.f }, nullptr },
                { "Brutal Flesh Hit", "flesh_hit", 5, { .5f, .6f }, { 1.f, 1.f }, "Health Damage" },
                { "Light Armor Hit", "armor_light", 5, { .4f, .5f }, { 1.f, 1.f }, nullptr },
                { "Medium Armor Hit", "armor_medium", 4, { .3f, .4f }, { 1.f, 1.f }, nullptr },
                { "Heavy Armor Hit", "armor_heavy", 2, { .3f, .4f }, { 1.f, 1.f }, nullptr },
                { "Brutal Kick Hit", "kick_hit", 4, { .35f, .45f }, { .95f, 1.05f }, "Health Damage" },
                { "Brutal Shield Metal", "block_metal", 4, { .25f, .35f }, { .95f, 1.05f }, "Heavy Armor Hit" },
                { "Brutal Shield Wood", "block_wood", 3, { .3f, .4f }, { .95f, 1.05f }, "Light Armor Hit" },
                // Sword parry: Sword_on_Sword for a parried blow, Sword_Versus_Sword for a timed parry.
                { "Brutal Sword Contact", "blade_contact", 5, { .4f, .5f }, { .95f, 1.05f }, "Heavy Armor Hit" },
                { "Brutal Sword Parry", "parry", 3, { .5f, .7f }, { .95f, 1.05f }, "Heavy Armor Hit" },
                // Melee impacts on scenery and loose objects.
                { "Brutal Sword Stone", "stone_hit", 4, { .85f, .95f }, { .95f, 1.05f }, "Heavy Armor Hit" },
                { "Brutal Sword Wood", "wood_hit", 3, { .85f, .95f }, { .95f, 1.05f }, "Light Armor Hit" },
                { "Brutal Sword Metal", "metal_hit", 4, { .85f, .95f }, { .95f, 1.05f }, "Heavy Armor Hit" },
                // Physical arrows: into flesh, into wood, snapping or glancing off stone and metal.
                { "Brutal Arrow Flesh", "arrow_flesh", 3, { .55f, .7f }, { .95f, 1.05f }, "Health Damage" },
                { "Brutal Arrow Wood", "arrow_wood", 3, { .7f, .8f }, { .95f, 1.05f }, "Light Armor Hit" },
                { "Brutal Arrow Break", "arrow_break", 1, { .6f, .7f }, { .9f, 1.1f }, "Light Armor Hit" },
                { "Brutal Arrow Stone", "stone_hit", 4, { .25f, .35f }, { 1.15f, 1.3f }, "Light Armor Hit" },
                { "Brutal Arrow Metal", "metal_hit", 4, { .3f, .4f }, { 1.1f, 1.25f }, "Light Armor Hit" },
                { "Brutal Bow Draw", "bow_draw", 2, { .3f, .4f }, { 1.f, 1.f }, "Weapon Swish" },
                { "Brutal Bow Release", "bow_release", 1, { .35f, .45f }, { .9f, 1.1f }, "Weapon Swish" },
                { "Brutal Bow Take Arrow", "bow_take_arrow", 4, { .5f, .6f }, { 1.f, 1.f }, "Weapon Swish" },
                // Dual-dagger stealth backstab: blade impacts and muffled victim gasps.
                { "Brutal Backstab Stab", "backstab_stab", 2, { .85f, 1.f }, { .95f, 1.05f }, "Health Damage" },
                { "Brutal Backstab Voice Male", "backstab_voice_male", 2, { .85f, 1.f }, { .96f, 1.04f }, "Health Damage" },
                { "Brutal Backstab Voice Male B", "backstab_voice_male_b", 2, { .85f, 1.f }, { .96f, 1.04f }, "Health Damage" },
                { "Brutal Backstab Voice Female", "backstab_voice_female", 2, { .85f, 1.f }, { .96f, 1.04f }, "Health Damage" },
                { "Brutal Backstab Voice Orc", "backstab_voice_orc", 2, { .85f, 1.f }, { .96f, 1.04f }, "Health Damage" },
                // Adrenaline combat finishers: sword impale gasps and dual-dagger throw/impact.
                { "Brutal Dagger Throw Ready", "dagger_throw_ready", 1, { .85f, 1.f }, { .96f, 1.04f }, "Weapon Swish" },
                { "Brutal Dagger Throw", "dagger_throw", 3, { .85f, 1.f }, { .96f, 1.04f }, "Weapon Swish" },
                { "Brutal Dagger Throw Hit", "dagger_throw_hit", 3, { .9f, 1.f }, { .95f, 1.05f }, "Health Damage" },
                { "Brutal Impale Voice Male", "impale_voice_male", 2, { .9f, 1.f }, { .96f, 1.04f }, "Health Damage" },
                { "Brutal Impale Voice Male B", "impale_voice_male_b", 2, { .9f, 1.f }, { .96f, 1.04f }, "Health Damage" },
                { "Brutal Impale Voice Female", "impale_voice_female", 1, { .9f, 1.f }, { .96f, 1.04f }, "Health Damage" },
                { "Brutal Impale Voice Orc", "impale_voice_orc", 2, { .9f, 1.f }, { .96f, 1.04f }, "Health Damage" },
            };
            static const auto replacementById = [] {
                std::unordered_map<ESM::RefId, const BrutalReplacement*> result;
                for (const auto& candidate : replacements)
                    result.emplace(ESM::RefId::stringRefId(candidate.mSoundId), &candidate);
                return result;
            }();
            const auto found = replacementById.find(soundId);
            return found == replacementById.end() ? nullptr : found->second;
        }
    }

    // For combining PlayMode and Type flags
    inline int operator|(PlayMode a, Type b)
    {
        return static_cast<int>(a) | static_cast<int>(b);
    }

    SoundManager::SoundManager(const VFS::Manager* vfs, bool useSound)
        : mVFS(vfs)
        , mHeadCache(makeHeadCache(*vfs))
        , mOutput(std::make_unique<OpenALOutput>(*this))
        , mWaterSoundUpdater(makeWaterSoundUpdaterSettings())
        , mSoundBuffers(*mOutput)
        , mMusicType(MWSound::MusicType::Normal)
        , mListenerUnderwater(false)
        , mListenerPos(0, 0, 0)
        , mListenerDir(1, 0, 0)
        , mListenerUp(0, 0, 1)
        , mListenerVel(0, 0, 0)
        , mUnderwaterSound(nullptr)
        , mNearWaterSound(nullptr)
        , mPlaybackPaused(false)
        , mTimePassed(0.f)
        , mLastCell(nullptr)
        , mCurrentRegionSound(nullptr)
    {
        if (!useSound)
        {
            Log(Debug::Info) << "Sound disabled.";
            return;
        }

        if (!mOutput->init(Settings::sound().mDevice, Settings::sound().mHrtf, Settings::sound().mHrtfEnable))
        {
            Log(Debug::Error) << "Failed to initialize audio output, sound disabled";
            return;
        }

        std::vector<std::string> names = mOutput->enumerate();
        std::stringstream stream;

        stream << "Enumerated output devices:\n";
        for (const std::string& name : names)
            stream << "  " << name;

        Log(Debug::Info) << stream.str();
        stream.str("");

        names = mOutput->enumerateHrtf();
        if (!names.empty())
        {
            stream << "Enumerated HRTF names:\n";
            for (const std::string& name : names)
                stream << "  " << name;

            Log(Debug::Info) << stream.str();
        }

        if (mHeadCache != nullptr && Settings::sound().mWarmSounds)
        {
            mWarmQueue = std::make_unique<WarmQueue>(*vfs, *mHeadCache);
            // Music is independent of cell changes.
            constexpr VFS::Path::NormalizedView musicDir("music/");
            for (const VFS::Path::Normalized& name : vfs->getRecursiveDirectoryIterator(musicDir))
                if (hasAudioExtension(name))
                    mWarmQueue->enqueueStreamed(name);
        }
    }

    SoundManager::~SoundManager()
    {
        SoundManager::clear();
        mSoundBuffers.clear();
        mOutput.reset();
    }

    // Buffered decoders only read cached data.
    DecoderPtr SoundManager::getDecoder()
    {
        return std::make_shared<FFmpegDecoder>(mVFS, mHeadCache.get(), /*recordHead=*/false);
    }

    DecoderPtr SoundManager::getStreamDecoder()
    {
        return std::make_shared<FFmpegDecoder>(mVFS, mHeadCache.get(), /*recordHead=*/true);
    }

    DecoderPtr SoundManager::loadVoice(VFS::Path::NormalizedView voicefile)
    {
        try
        {
            DecoderPtr decoder = getStreamDecoder();
            decoder->open(Misc::ResourceHelpers::correctSoundPath(voicefile, *decoder->mResourceMgr));
            return decoder;
        }
        catch (std::exception& e)
        {
            Log(Debug::Error) << "Failed to load audio from " << voicefile << ": " << e.what();
        }

        return nullptr;
    }

    SoundPtr SoundManager::getSoundRef()
    {
        return mSounds.get();
    }

    StreamPtr SoundManager::getStreamRef()
    {
        return mStreams.get();
    }

    StreamPtr SoundManager::playVoice(DecoderPtr decoder, const osg::Vec3f& pos, bool playlocal)
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        static const float fAudioMinDistanceMult
            = world->getStore().get<ESM::GameSetting>().find("fAudioMinDistanceMult")->mValue.getFloat();
        static const float fAudioMaxDistanceMult
            = world->getStore().get<ESM::GameSetting>().find("fAudioMaxDistanceMult")->mValue.getFloat();
        static const float fAudioVoiceDefaultMinDistance
            = world->getStore().get<ESM::GameSetting>().find("fAudioVoiceDefaultMinDistance")->mValue.getFloat();
        static const float fAudioVoiceDefaultMaxDistance
            = world->getStore().get<ESM::GameSetting>().find("fAudioVoiceDefaultMaxDistance")->mValue.getFloat();
        static float minDistance = std::max(fAudioVoiceDefaultMinDistance * fAudioMinDistanceMult, 1.0f);
        static float maxDistance = std::max(fAudioVoiceDefaultMaxDistance * fAudioMaxDistanceMult, minDistance);

        bool played;
        float basevol = volumeFromType(Type::Voice);
        StreamPtr sound = getStreamRef();
        if (playlocal)
        {
            sound->init([&] {
                SoundParams params;
                params.mBaseVolume = basevol;
                params.mFlags = PlayMode::NoEnv | Type::Voice | Play_2D;
                return params;
            }());
            played = mOutput->streamSound(std::move(decoder), sound.get(), true);
        }
        else
        {
            sound->init([&] {
                SoundParams params;
                params.mPos = pos;
                params.mBaseVolume = basevol;
                params.mMinDistance = minDistance;
                params.mMaxDistance = maxDistance;
                params.mFlags = PlayMode::Normal | Type::Voice | Play_3D;
                return params;
            }());
            played = mOutput->streamSound3D(std::move(decoder), sound.get(), true);
        }
        if (!played)
            return nullptr;
        return sound;
    }

    void SoundManager::stopMusic()
    {
        if (mMusic)
        {
            mOutput->finishStream(mMusic.get());
            mMusic = nullptr;
        }
    }

    void SoundManager::streamMusicFull(VFS::Path::NormalizedView filename)
    {
        if (!mOutput->isInitialized())
            return;

        stopMusic();
        if (filename.value().empty())
            return;

        Log(Debug::Info) << "Playing \"" << filename << "\"";

        DecoderPtr decoder = getStreamDecoder();
        try
        {
            decoder->open(filename);
        }
        catch (const std::exception& e)
        {
            Log(Debug::Error) << "Failed to load audio from \"" << filename << "\": " << e.what();
            return;
        }

        mMusic = getStreamRef();
        mMusic->init([&] {
            SoundParams params;
            params.mBaseVolume = volumeFromType(Type::Music);
            params.mFlags = PlayMode::NoEnvNoScaling | Type::Music | Play_2D;
            return params;
        }());
        mOutput->streamSound(std::move(decoder), mMusic.get());
    }

    void SoundManager::advanceMusic(VFS::Path::NormalizedView filename, float fadeOut)
    {
        if (!isMusicPlaying())
        {
            streamMusicFull(filename);
            return;
        }

        mNextMusic = filename;

        mMusic->setFadeout(fadeOut);
    }

    bool SoundManager::isMusicPlaying()
    {
        return mMusic && mOutput->isStreamPlaying(mMusic.get());
    }

    void SoundManager::streamMusic(VFS::Path::NormalizedView filename, MusicType type, float fade)
    {
        // Can not interrupt scripted music by built-in playlists
        if (mMusicType == MusicType::MWScript && type != MusicType::MWScript)
            return;

        mMusicType = type;
        advanceMusic(filename, fade);
    }

    void SoundManager::say(const MWWorld::ConstPtr& ptr, VFS::Path::NormalizedView filename)
    {
        if (!mOutput->isInitialized())
            return;

        DecoderPtr decoder = loadVoice(filename);
        if (!decoder)
            return;

        MWBase::World* world = MWBase::Environment::get().getWorld();
        const osg::Vec3f pos = world->getActorHeadTransform(ptr).getTrans();

        stopSay(ptr);
        StreamPtr sound = playVoice(std::move(decoder), pos, (ptr == MWMechanics::getPlayer()));
        if (!sound)
            return;

        mSaySoundsQueue.emplace(ptr.mRef, SaySound{ ptr.mCell, std::move(sound) });
    }

    float SoundManager::getSaySoundLoudness(const MWWorld::ConstPtr& ptr) const
    {
        SaySoundMap::const_iterator snditer = mActiveSaySounds.find(ptr.mRef);
        if (snditer != mActiveSaySounds.end())
        {
            Stream* sound = snditer->second.mStream.get();
            return mOutput->getStreamLoudness(sound);
        }

        return 0.0f;
    }

    void SoundManager::say(VFS::Path::NormalizedView filename)
    {
        if (!mOutput->isInitialized())
            return;

        DecoderPtr decoder = loadVoice(filename);
        if (!decoder)
            return;

        stopSay(MWWorld::ConstPtr());
        StreamPtr sound = playVoice(std::move(decoder), osg::Vec3f(), true);
        if (!sound)
            return;

        mActiveSaySounds.emplace(nullptr, SaySound{ nullptr, std::move(sound) });
    }

    bool SoundManager::sayDone(const MWWorld::ConstPtr& ptr) const
    {
        SaySoundMap::const_iterator snditer = mActiveSaySounds.find(ptr.mRef);
        if (snditer != mActiveSaySounds.end())
        {
            if (mOutput->isStreamPlaying(snditer->second.mStream.get()))
                return false;
            return true;
        }
        return true;
    }

    bool SoundManager::sayActive(const MWWorld::ConstPtr& ptr) const
    {
        SaySoundMap::const_iterator snditer = mSaySoundsQueue.find(ptr.mRef);
        if (snditer != mSaySoundsQueue.end())
        {
            if (mOutput->isStreamPlaying(snditer->second.mStream.get()))
                return true;
            return false;
        }

        snditer = mActiveSaySounds.find(ptr.mRef);
        if (snditer != mActiveSaySounds.end())
        {
            if (mOutput->isStreamPlaying(snditer->second.mStream.get()))
                return true;
            return false;
        }

        return false;
    }

    void SoundManager::stopSay(const MWWorld::ConstPtr& ptr)
    {
        SaySoundMap::iterator snditer = mSaySoundsQueue.find(ptr.mRef);
        if (snditer != mSaySoundsQueue.end())
        {
            mOutput->finishStream(snditer->second.mStream.get());
            mSaySoundsQueue.erase(snditer);
        }

        snditer = mActiveSaySounds.find(ptr.mRef);
        if (snditer != mActiveSaySounds.end())
        {
            mOutput->finishStream(snditer->second.mStream.get());
            mActiveSaySounds.erase(snditer);
        }
    }

    Stream* SoundManager::playTrack(const DecoderPtr& decoder, Type type)
    {
        if (!mOutput->isInitialized())
            return nullptr;

        StreamPtr track = getStreamRef();
        track->init([&] {
            SoundParams params;
            params.mBaseVolume = volumeFromType(type);
            params.mFlags = PlayMode::NoEnvNoScaling | type | Play_2D;
            return params;
        }());
        if (!mOutput->streamSound(decoder, track.get()))
            return nullptr;

        Stream* result = track.get();
        const auto it = std::lower_bound(mActiveTracks.begin(), mActiveTracks.end(), track);
        mActiveTracks.insert(it, std::move(track));
        return result;
    }

    void SoundManager::stopTrack(Stream* stream)
    {
        if (!stream)
            return;
        TrackList::iterator iter = std::lower_bound(mActiveTracks.begin(), mActiveTracks.end(), stream,
            [](const StreamPtr& lhs, Stream* rhs) { return lhs.get() < rhs; });
        if (iter != mActiveTracks.end() && iter->get() == stream)
        {
            mOutput->finishStream(stream);
            mActiveTracks.erase(iter);
        }
    }

    double SoundManager::getTrackTimeDelay(Stream* stream)
    {
        return mOutput->getStreamDelay(stream);
    }

    bool SoundManager::remove3DSoundAtDistance(PlayMode mode, const MWWorld::ConstPtr& ptr) const
    {
        if (!mOutput->isInitialized())
            return true;

        const osg::Vec3f objpos(ptr.getRefData().getPosition().asVec3());
        const float squaredDist = (mListenerPos - objpos).length2();
        if ((mode & PlayMode::RemoveAtDistance) && squaredDist > sSoundCullDistance * sSoundCullDistance)
            return true;

        return false;
    }

    Sound* SoundManager::playSound(SoundBuffer* sfx, float volume, float pitch, Type type, PlayMode mode, float offset,
        const ESM::RefId& soundId)
    {
        if (!mOutput->isInitialized())
            return nullptr;

        // Only one copy of given sound can be played at time, so stop previous copy
        stopSound(sfx, MWWorld::ConstPtr(), soundId);

        SoundPtr sound = getSoundRef();
        sound->init([&] {
            SoundParams params;
            params.mVolume = volume * sfx->getVolume();
            params.mBaseVolume = volumeFromType(type);
            params.mPitch = pitch;
            params.mFlags = mode | type | Play_2D;
            return params;
        }());
        if (!mOutput->playSound(sound.get(), sfx->getHandle(), offset))
            return nullptr;

        Sound* result = sound.get();
        mActiveSounds[nullptr].mList.push_back(ActiveSoundEntry{ std::move(sound), sfx, soundId });
        mSoundBuffers.use(*sfx);
        return result;
    }

    Sound* SoundManager::playSound(
        VFS::Path::NormalizedView fileName, float volume, float pitch, Type type, PlayMode mode, float offset)
    {
        if (!mOutput->isInitialized())
            return nullptr;

        if (!mVFS->exists(fileName))
            return nullptr;

        SoundBuffer* const sfx = mSoundBuffers.load(fileName);
        if (!sfx)
            return nullptr;

        return playSound(sfx, volume, pitch, type, mode, offset);
    }

    bool SoundManager::setSoundFileVolume(VFS::Path::NormalizedView fileName, float volume, std::optional<float> pitch)
    {
        if (!isEnabled() || !std::isfinite(volume) || volume < 0.f
            || (pitch && (!std::isfinite(*pitch) || *pitch <= 0.f)))
            return false;

        const auto active = mActiveSounds.find(nullptr);
        const SoundBuffer* buffer = mSoundBuffers.lookup(fileName);
        if (active == mActiveSounds.end() || !buffer)
            return false;

        // Positional impacts share this list, and a stopped instance can remain until updateSounds().
        for (const auto& entry : active->second.mList)
        {
            Sound* sound = entry.mSound.get();
            if (entry.mBuffer != buffer || sound->getIs3D() || !entry.mSoundId.empty() || !mOutput->isSoundPlaying(sound))
                continue;
            sound->setVolume(volume * buffer->getVolume());
            if (pitch)
                sound->setPitch(*pitch);
            mOutput->updateSound(sound);
            return true;
        }
        return false;
    }

    Sound* SoundManager::playSound(
        const ESM::RefId& soundId, float volume, float pitch, Type type, PlayMode mode, float offset)
    {
        if (!mOutput->isInitialized())
            return nullptr;

        SoundBuffer* sfx = mSoundBuffers.load(soundId);
        if (!sfx)
            return nullptr;

        return playSound(sfx, volume, pitch, type, mode, offset, soundId);
    }

    Sound* SoundManager::playSound3D(const MWWorld::ConstPtr& ptr, SoundBuffer* sfx, float volume, float pitch,
        Type type, PlayMode mode, float offset, SoundBuffer* parameters, const ESM::RefId& soundId)
    {
        if (!mOutput->isInitialized())
            return nullptr;

        if (!parameters) parameters = sfx;

        // Only one copy of given sound can be played at time on ptr, so stop previous copy
        stopSound(sfx, ptr, soundId);

        const osg::Vec3f objpos(ptr.getRefData().getPosition().asVec3());
        const float squaredDist = (mListenerPos - objpos).length2();

        bool played;
        SoundPtr sound = getSoundRef();
        if (!(mode & PlayMode::NoPlayerLocal) && ptr == MWMechanics::getPlayer())
        {
            sound->init([&] {
                SoundParams params;
                params.mVolume = volume * parameters->getVolume();
                params.mBaseVolume = volumeFromType(type);
                params.mPitch = pitch;
                params.mFlags = mode | type | Play_2D;
                return params;
            }());
            played = mOutput->playSound(sound.get(), sfx->getHandle(), offset);
        }
        else
        {
            sound->init([&] {
                SoundParams params;
                params.mPos = objpos;
                params.mVolume = volume * parameters->getVolume();
                params.mBaseVolume = volumeFromType(type);
                params.mFadeVolume = initialFadeVolume(squaredDist, parameters, type, mode);
                params.mPitch = pitch;
                params.mMinDistance = parameters->getMinDist();
                params.mMaxDistance = parameters->getMaxDist();
                params.mFlags = mode | type | Play_3D;
                return params;
            }());
            played = mOutput->playSound3D(sound.get(), sfx->getHandle(), offset);
        }
        if (!played)
            return nullptr;

        Sound* result = sound.get();
        auto it = mActiveSounds.find(ptr.mRef);
        if (it == mActiveSounds.end())
            it = mActiveSounds.emplace(ptr.mRef, ActiveSound{ ptr.mCell, {} }).first;
        it->second.mList.push_back(ActiveSoundEntry{ std::move(sound), sfx, soundId });
        mSoundBuffers.use(*sfx);
        return result;
    }

    SoundBuffer* SoundManager::loadBrutalSound(const ESM::RefId& soundId, bool allowOrdinaryReplacements,
        float& volume, float& pitch, SoundBuffer*& parameters)
    {
        if (!Settings::game().mBrutalEnabled || !Settings::game().mBrutalCombatSounds)
            return nullptr;
        const BrutalReplacement* replacement = findBrutalReplacement(soundId);
        if (!replacement || (!allowOrdinaryReplacements && !replacement->mRangeFrom))
            return nullptr;

        // Cosmetic randomness keeps its own generator and the established variant/pitch order.
        thread_local uint32_t state = 0x9e3779b9u;
        const auto random = [] {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            return float(state & 0x00ffffff) / float(0x01000000);
        };
        const auto range = [&](const float (&bounds)[2]) { return bounds[0] + (bounds[1] - bounds[0]) * random(); };
        const std::string path = std::string("sound/brutal_dm/") + replacement->mCategory + "_0"
            + std::to_string(1 + unsigned(random() * replacement->mVariants) % replacement->mVariants) + ".wav";
        const float replacementVolume = range(replacement->mVolume);
        const float replacementPitch = range(replacement->mPitch);
        const auto normalized = VFS::Path::toNormalized(path);
        if (!mVFS->exists(normalized))
            return nullptr;
        // Load range parameters first so an eviction pass inside load() cannot evict the
        // freshly loaded replacement buffer before the caller plays and pins it.
        parameters = mSoundBuffers.load(replacement->mRangeFrom
            ? ESM::RefId::stringRefId(replacement->mRangeFrom) : soundId);
        SoundBuffer* buffer = mSoundBuffers.load(normalized);
        if (!buffer || !parameters)
            return nullptr;
        volume *= replacementVolume;
        pitch *= replacementPitch;
        return buffer;
    }

    Sound* SoundManager::playSound3D(const MWWorld::ConstPtr& ptr, const ESM::RefId& soundId, float volume, float pitch,
        Type type, PlayMode mode, float offset)
    {
        if (remove3DSoundAtDistance(mode, ptr))
            return nullptr;
        SoundBuffer* parameters = nullptr;
        if (!ptr.isEmpty())
            if (SoundBuffer* replacement = loadBrutalSound(soundId, ptr.getClass().isNpc(), volume, pitch, parameters))
                return playSound3D(ptr, replacement, volume, pitch, type, mode, offset, parameters, soundId);

        SoundBuffer* sfx = mSoundBuffers.load(soundId);
        if (!sfx)
            return nullptr;
        return playSound3D(ptr, sfx, volume, pitch, type, mode, offset, nullptr, soundId);
    }

    Sound* SoundManager::playSound3D(const MWWorld::ConstPtr& ptr, VFS::Path::NormalizedView fileName, float volume,
        float pitch, Type type, PlayMode mode, float offset)
    {
        if (remove3DSoundAtDistance(mode, ptr))
            return nullptr;

        // Look up the sound
        if (!mVFS->exists(fileName))
            return nullptr;

        SoundBuffer* const sfx = mSoundBuffers.load(fileName);
        if (!sfx)
            return nullptr;

        return playSound3D(ptr, sfx, volume, pitch, type, mode, offset);
    }

    Sound* SoundManager::playSound3D(const osg::Vec3f& initialPos, const ESM::RefId& soundId, float volume, float pitch,
        Type type, PlayMode mode, float offset)
    {
        if (!mOutput->isInitialized())
            return nullptr;

        // Positional virtual IDs must pass through the same resolver as attached
        // impacts. Ordinary Morrowind IDs retain their original records here.
        SoundBuffer* parameters = nullptr;
        SoundBuffer* sfx = loadBrutalSound(soundId, false, volume, pitch, parameters);
        if (!sfx)
        {
            sfx = mSoundBuffers.load(soundId);
            parameters = sfx;
        }
        if (!sfx)
            return nullptr;

        const float squaredDist = (mListenerPos - initialPos).length2();

        SoundPtr sound = getSoundRef();
        sound->init([&] {
            SoundParams params;
            params.mPos = initialPos;
            params.mVolume = volume * parameters->getVolume();
            params.mBaseVolume = volumeFromType(type);
            params.mFadeVolume = initialFadeVolume(squaredDist, parameters, type, mode);
            params.mPitch = pitch;
            params.mMinDistance = parameters->getMinDist();
            params.mMaxDistance = parameters->getMaxDist();
            params.mFlags = mode | type | Play_3D;
            return params;
        }());
        if (!mOutput->playSound3D(sound.get(), sfx->getHandle(), offset))
            return nullptr;

        Sound* result = sound.get();
        mActiveSounds[nullptr].mList.push_back(ActiveSoundEntry{ std::move(sound), sfx, soundId });
        mSoundBuffers.use(*sfx);
        return result;
    }

    void SoundManager::stopSound(Sound* sound)
    {
        if (sound)
            mOutput->finishSound(sound);
    }

    void SoundManager::stopSound(SoundBuffer* sfx, const MWWorld::ConstPtr& ptr, const ESM::RefId& soundId)
    {
        SoundMap::iterator snditer = mActiveSounds.find(ptr.mRef);
        if (snditer != mActiveSounds.end())
        {
            for (ActiveSoundEntry& snd : snditer->second.mList)
            {
                const bool matches = !soundId.empty()
                    ? (!snd.mSoundId.empty() ? snd.mSoundId == soundId : (sfx != nullptr && snd.mBuffer == sfx))
                    : (sfx != nullptr && snd.mBuffer == sfx);
                if (matches)
                    mOutput->finishSound(snd.mSound.get());
            }
        }
    }

    void SoundManager::stopSound3D(const MWWorld::ConstPtr& ptr, const ESM::RefId& soundId)
    {
        if (!mOutput->isInitialized())
            return;

        SoundBuffer* const sfx = mSoundBuffers.lookup(soundId);
        stopSound(sfx, ptr, soundId);
    }

    void SoundManager::stopSound3D(const MWWorld::ConstPtr& ptr, VFS::Path::NormalizedView fileName)
    {
        if (!mOutput->isInitialized())
            return;

        SoundBuffer* const sfx = mSoundBuffers.lookup(fileName);
        if (!sfx)
            return;

        stopSound(sfx, ptr);
    }

    void SoundManager::stopSound3D(const MWWorld::ConstPtr& ptr)
    {
        SoundMap::iterator snditer = mActiveSounds.find(ptr.mRef);
        if (snditer != mActiveSounds.end())
        {
            for (ActiveSoundEntry& snd : snditer->second.mList)
                mOutput->finishSound(snd.mSound.get());
        }
        SaySoundMap::iterator sayiter = mSaySoundsQueue.find(ptr.mRef);
        if (sayiter != mSaySoundsQueue.end())
            mOutput->finishStream(sayiter->second.mStream.get());
        sayiter = mActiveSaySounds.find(ptr.mRef);
        if (sayiter != mActiveSaySounds.end())
            mOutput->finishStream(sayiter->second.mStream.get());
    }

    void SoundManager::stopSound(const MWWorld::CellStore* cell)
    {
        for (auto& [ref, sound] : mActiveSounds)
        {
            if (ref != nullptr && ref != MWMechanics::getPlayer().mRef && sound.mCell == cell)
            {
                for (ActiveSoundEntry& sndbuf : sound.mList)
                    mOutput->finishSound(sndbuf.mSound.get());
            }
        }

        for (const auto& [ref, sound] : mSaySoundsQueue)
        {
            if (ref != nullptr && ref != MWMechanics::getPlayer().mRef && sound.mCell == cell)
                mOutput->finishStream(sound.mStream.get());
        }

        for (const auto& [ref, sound] : mActiveSaySounds)
        {
            if (ref != nullptr && ref != MWMechanics::getPlayer().mRef && sound.mCell == cell)
                mOutput->finishStream(sound.mStream.get());
        }
    }

    void SoundManager::setSoundPaused3D(const MWWorld::ConstPtr& ptr, const ESM::RefId& soundId, bool paused)
    {
        const auto active = mActiveSounds.find(ptr.mRef);
        if (active == mActiveSounds.end() || soundId.empty())
            return;

        for (const auto& entry : active->second.mList)
        {
            Sound* sound = entry.mSound.get();
            if (entry.mSoundId != soundId || sound->isPaused() == paused)
                continue;
            sound->setPaused(paused);
            // A movie can still hold this channel when the individual pause ends.
            const auto blocks = [sound](int types) { return (types & sound->getPlayType()) != 0; };
            if (paused || !std::ranges::any_of(mPausedSoundTypes, blocks))
                mOutput->setSoundPaused(sound, paused);
        }
    }

    void SoundManager::fadeOutSound3D(const MWWorld::ConstPtr& ptr, const ESM::RefId& soundId, float duration)
    {
        SoundMap::iterator snditer = mActiveSounds.find(ptr.mRef);
        if (snditer != mActiveSounds.end())
        {
            SoundBuffer* const sfx = mSoundBuffers.lookup(soundId);
            for (ActiveSoundEntry& sndbuf : snditer->second.mList)
            {
                const bool matches = !sndbuf.mSoundId.empty()
                    ? sndbuf.mSoundId == soundId
                    : (sfx != nullptr && sndbuf.mBuffer == sfx);
                if (matches)
                    sndbuf.mSound->setFadeout(duration);
            }
        }
    }

    bool SoundManager::getSoundPlaying(const MWWorld::ConstPtr& ptr, VFS::Path::NormalizedView fileName) const
    {
        SoundMap::const_iterator snditer = mActiveSounds.find(ptr.mRef);
        if (snditer != mActiveSounds.end())
        {
            SoundBuffer* const sfx = mSoundBuffers.lookup(fileName);
            if (!sfx)
                return false;

            return std::find_if(snditer->second.mList.cbegin(), snditer->second.mList.cend(),
                       [this, sfx](const ActiveSoundEntry& snd) -> bool {
                           return snd.mBuffer == sfx && mOutput->isSoundPlaying(snd.mSound.get());
                       })
                != snditer->second.mList.cend();
        }
        return false;
    }

    bool SoundManager::getSoundPlaying(const MWWorld::ConstPtr& ptr, const ESM::RefId& soundId) const
    {
        SoundMap::const_iterator snditer = mActiveSounds.find(ptr.mRef);
        if (snditer != mActiveSounds.end())
        {
            SoundBuffer* const sfx = mSoundBuffers.lookup(soundId);
            return std::find_if(snditer->second.mList.cbegin(), snditer->second.mList.cend(),
                       [this, sfx, &soundId](const ActiveSoundEntry& snd) -> bool {
                           const bool matches = !snd.mSoundId.empty()
                               ? snd.mSoundId == soundId
                               : (sfx != nullptr && snd.mBuffer == sfx);
                           return matches && mOutput->isSoundPlaying(snd.mSound.get());
                       })
                != snditer->second.mList.cend();
        }
        return false;
    }

    void SoundManager::pauseSounds(BlockerType blocker, int types)
    {
        if (mOutput->isInitialized())
        {
            if (mPausedSoundTypes[blocker] != 0)
                resumeSounds(blocker);

            types = types & Type::Mask;
            mOutput->pauseSounds(types);
            mPausedSoundTypes[blocker] = types;
        }
    }

    void SoundManager::resumeSounds(BlockerType blocker)
    {
        if (mOutput->isInitialized())
        {
            mPausedSoundTypes[blocker] = 0;
            int types = int(Type::Mask);
            for (int currentBlocker = 0; currentBlocker < BlockerType::MaxCount; currentBlocker++)
            {
                if (currentBlocker != blocker)
                    types &= ~mPausedSoundTypes[currentBlocker];
            }

            mOutput->resumeSounds(types);
        }
    }

    void SoundManager::pausePlayback()
    {
        if (mPlaybackPaused)
            return;

        mPlaybackPaused = true;
        mOutput->pauseActiveDevice();
    }

    void SoundManager::resumePlayback()
    {
        if (!mPlaybackPaused)
            return;

        mPlaybackPaused = false;
        mOutput->resumeActiveDevice();
    }

    void SoundManager::warmStoreSounds()
    {
        if (mWarmQueue == nullptr)
            return;

        const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();

        // Cover non-cell and scripted sounds.
        for (const ESM::Sound& sound : store.get<ESM::Sound>())
            mWarmQueue->enqueue(resolveSoundPath(sound.mSound, *mVFS));

        // Voice topics can play during gameplay.
        for (const ESM::Dialogue& topic : store.get<ESM::Dialogue>())
        {
            if (topic.mType != ESM::Dialogue::Voice)
                continue;
            for (const ESM::DialInfo& info : topic.mInfo)
                if (!info.mSound.empty())
                    mWarmQueue->enqueueStreamed(resolveSoundPath(info.mSound, *mVFS));
        }
    }

    void SoundManager::warmCellSounds()
    {
        if (mWarmQueue == nullptr)
            return;
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::ConstPtr player = world->getPlayerPtr();
        if (player.isEmpty() || !player.isInCell())
            return;
        const MWWorld::Cell* cell = player.getCell()->getCell();
        if (cell == mLastWarmedCell)
            return;
        mLastWarmedCell = cell;

        const MWWorld::ESMStore& store = *MWBase::Environment::get().getESMStore();

        // Soundgen keys resolve through matching models.
        std::set<VFS::Path::NormalizedView> soundGenModels;
        std::unordered_map<const SceneUtil::TextKeyMap*, decltype(soundGenModels)::iterator> soundGenSources;
        std::vector<const SceneUtil::TextKeyMap*> keyMaps;
        for (MWWorld::CellStore* cellStore : world->getActiveCells())
        {
            if (const ESM::Region* region = store.get<ESM::Region>().search(cellStore->getCell()->getRegion()))
                for (const ESM::Region::SoundRef& sound : region->mSoundList)
                    enqueueWarmSound(sound.mSound);

            cellStore->forEachConst([&](const MWWorld::ConstPtr& ptr) {
                const ESM::RefId sound = ptr.getClass().getSound(ptr);
                if (!sound.empty())
                    enqueueWarmSound(sound);
                // Any animated object can dispatch keys.
                if (const MWRender::Animation* anim = world->getAnimation(ptr))
                {
                    constexpr std::string_view soundPrefix = "sound: ";
                    constexpr std::string_view soundGenPrefix = "soundgen: ";
                    keyMaps.clear();
                    anim->getTextKeyMaps(keyMaps);
                    for (const SceneUtil::TextKeyMap* keys : keyMaps)
                    {
                        const auto [it, inserted] = soundGenSources.try_emplace(keys, soundGenModels.end());
                        if (inserted)
                        {
                            bool hasSoundGen = false;
                            for (const auto& [time, key] : *keys)
                            {
                                if (key.starts_with(soundPrefix))
                                    enqueueWarmSound(
                                        ESM::RefId::stringRefId(std::string_view(key).substr(soundPrefix.size())));
                                else if (key.starts_with(soundGenPrefix))
                                    hasSoundGen = true;
                            }
                            if (hasSoundGen)
                                it->second = soundGenModels.insert(ptr.getClass().getModel(ptr)).first;
                        }
                        else if (it->second != soundGenModels.end())
                        {
                            const VFS::Path::NormalizedView model = ptr.getClass().getModel(ptr);
                            if (model != *it->second)
                                it->second = soundGenModels.insert(model).first;
                        }
                    }
                }
                return true;
            });
        }
        if (soundGenModels.empty())
            return;
        std::set<ESM::RefId> creatures;
        for (const ESM::Creature& creature : store.get<ESM::Creature>())
            if (soundGenModels.count(creature.mModel.getNormalized()) > 0)
                creatures.insert(creature.mOriginal.empty() ? creature.mId : creature.mOriginal);
        for (const ESM::SoundGenerator& soundGen : store.get<ESM::SoundGenerator>())
            if (soundGen.mCreature.empty() || creatures.count(soundGen.mCreature) > 0)
                enqueueWarmSound(soundGen.mSound);
    }

    void SoundManager::enqueueWarmSound(const ESM::RefId& soundId)
    {
        const ESM::Sound* sound = MWBase::Environment::get().getESMStore()->get<ESM::Sound>().search(soundId);
        if (sound != nullptr)
            mWarmQueue->enqueue(resolveSoundPath(sound->mSound, *mVFS), true);
    }

    void SoundManager::updateRegionSound(float duration)
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::ConstPtr player = world->getPlayerPtr();
        if (player.isEmpty() || !player.isInCell())
            return;
        auto cell = player.getCell()->getCell();

        if (!cell->isExterior() && !cell->isQuasiExterior())
            return;
        if (mCurrentRegionSound && mOutput->isSoundPlaying(mCurrentRegionSound))
            return;

        ESM::RefId next = mRegionSoundSelector.getNextRandom(duration, cell->getRegion());
        if (!next.empty())
            mCurrentRegionSound = playSound(next, 1.0f, 1.0f);
    }

    void SoundManager::updateWaterSound()
    {
        MWBase::World* world = MWBase::Environment::get().getWorld();
        const MWWorld::ConstPtr player = world->getPlayerPtr();
        if (player.isEmpty() || !player.isInCell())
            return;

        const MWWorld::Cell* curcell = player.getCell()->getCell();
        const auto update = mWaterSoundUpdater.update(player, *world);

        WaterSoundAction action;
        SoundBuffer* sfx;
        std::tie(action, sfx) = getWaterSoundAction(update, curcell);

        switch (action)
        {
            case WaterSoundAction::DoNothing:
                break;
            case WaterSoundAction::SetVolume:
                mNearWaterSound->setVolume(update.mVolume * sfx->getVolume());
                mNearWaterSound->setFade(sSfxFadeInDuration, 1.0f, Play_FadeExponential);
                break;
            case WaterSoundAction::FinishSound:
                mNearWaterSound->setFade(sSfxFadeOutDuration, 0.0f, Play_FadeExponential | Play_StopAtFadeEnd);
                break;
            case WaterSoundAction::PlaySound:
                if (mNearWaterSound)
                    mOutput->finishSound(mNearWaterSound);
                mNearWaterSound = playSound(update.mId, update.mVolume, 1.0f, Type::Sfx, PlayMode::Loop);
                break;
        }

        mLastCell = curcell;
    }

    std::pair<SoundManager::WaterSoundAction, SoundBuffer*> SoundManager::getWaterSoundAction(
        const WaterSoundUpdate& update, const MWWorld::Cell* cell) const
    {
        if (mNearWaterSound)
        {
            if (update.mVolume == 0.0f)
                return { WaterSoundAction::FinishSound, nullptr };

            bool soundIdChanged = false;

            SoundBuffer* sfx = mSoundBuffers.lookup(update.mId);
            if (mLastCell != cell)
            {
                const auto snditer = mActiveSounds.find(nullptr);
                if (snditer != mActiveSounds.end())
                {
                    const auto pairiter = std::find_if(snditer->second.mList.begin(), snditer->second.mList.end(),
                        [this](const ActiveSoundEntry& item) -> bool {
                            return mNearWaterSound == item.mSound.get();
                        });
                    if (pairiter != snditer->second.mList.end() && pairiter->mBuffer != sfx)
                        soundIdChanged = true;
                }
            }

            if (soundIdChanged)
                return { WaterSoundAction::PlaySound, nullptr };

            if (sfx)
                return { WaterSoundAction::SetVolume, sfx };
        }
        else if (update.mVolume > 0.0f)
            return { WaterSoundAction::PlaySound, nullptr };

        return { WaterSoundAction::DoNothing, nullptr };
    }

    void SoundManager::cull3DSound(SoundBase* sound)
    {
        // Hard-coded distance is from an original engine
        const float maxDist = sound->getDistanceCull() ? sSoundCullDistance : sound->getMaxDistance();
        const float squaredMaxDist = maxDist * maxDist;

        const osg::Vec3f pos = sound->getPosition();
        const float squaredDist = (mListenerPos - pos).length2();

        if (squaredDist > squaredMaxDist)
        {
            // If getDistanceCull() is set, delete the sound after it has faded out
            sound->setFade(
                sSfxFadeOutDuration, 0.0f, Play_FadeExponential | (sound->getDistanceCull() ? Play_StopAtFadeEnd : 0));
        }
        else
        {
            // Fade sounds back in once they are in range
            sound->setFade(sSfxFadeInDuration, 1.0f, Play_FadeExponential);
        }
    }

    void SoundManager::updateSounds(float duration)
    {
        // We update active say sounds map for specific actors here
        // because for vanilla compatibility we can't do it immediately.
        SaySoundMap::iterator queuesayiter = mSaySoundsQueue.begin();
        while (queuesayiter != mSaySoundsQueue.end())
        {
            const auto dst = mActiveSaySounds.find(queuesayiter->first);
            if (dst == mActiveSaySounds.end())
                mActiveSaySounds.emplace(queuesayiter->first, std::move(queuesayiter->second));
            else
                dst->second = std::move(queuesayiter->second);
            mSaySoundsQueue.erase(queuesayiter++);
        }

        mTimePassed += duration;
        if (mTimePassed < sMinUpdateInterval)
            return;
        duration = mTimePassed;
        mTimePassed = 0.0f;

        Environment env = Env_Normal;
        if (mListenerUnderwater)
            env = Env_Underwater;
        else if (mUnderwaterSound)
        {
            mOutput->finishSound(mUnderwaterSound);
            mUnderwaterSound = nullptr;
        }

        mOutput->startUpdate();
        mOutput->updateListener(mListenerPos, mListenerDir, mListenerUp, mListenerVel, env);

        {
            const auto& envRef = MWBase::Environment::get();
            const bool running = envRef.getStateManager()->getState() == MWBase::StateManager::State_Running;
            bool exhausted = false;
            if (running && !envRef.getWindowManager()->isGuiMode() && !envRef.getWorld()->getTimeManager()->isPaused())
            {
                const MWWorld::Ptr player = MWMechanics::getPlayer();
                if (!player.isEmpty() && !player.getClass().getCreatureStats(player).isDead())
                    exhausted = MWMechanics::isBrutalMeleeExhausted(player);
            }
            if (!running)
                mExhaustionMuffle = 0.0f;
            else
            {
                const float target = exhausted ? 1.0f : 0.0f;
                const float step = exhausted ? (duration / 0.22f) : (duration / 0.42f);
                if (mExhaustionMuffle < target)
                    mExhaustionMuffle = std::min(target, mExhaustionMuffle + step);
                else if (mExhaustionMuffle > target)
                    mExhaustionMuffle = std::max(target, mExhaustionMuffle - step);
            }
            mOutput->setExhaustionMuffle(mExhaustionMuffle);
        }

        updateMusic(duration);

        // Check if any sounds are finished playing, and trash them
        SoundMap::iterator snditer = mActiveSounds.begin();
        while (snditer != mActiveSounds.end())
        {
            MWWorld::ConstPtr ptr = snditer->first;
            ActiveSoundEntryList::iterator sndidx = snditer->second.mList.begin();
            while (sndidx != snditer->second.mList.end())
            {
                Sound* sound = sndidx->mSound.get();

                if (sound->getIs3D())
                {
                    if (!ptr.isEmpty())
                    {
                        sound->setLastPosition(sound->getPosition());
                        sound->setPosition(ptr.getRefData().getPosition().asVec3());
                        MWBase::World* world = MWBase::Environment::get().getWorld();
                        sound->setVelocity(
                            (sound->getPosition() - sound->getLastPosition()) / world->getPhysicsFrameRateDt());
                    }

                    cull3DSound(sound);
                }

                if (!sound->updateFade(duration) || !mOutput->isSoundPlaying(sound))
                {
                    mOutput->finishSound(sound);
                    if (sound == mUnderwaterSound)
                        mUnderwaterSound = nullptr;
                    if (sound == mNearWaterSound)
                        mNearWaterSound = nullptr;
                    mSoundBuffers.release(*sndidx->mBuffer);
                    sndidx = snditer->second.mList.erase(sndidx);
                }
                else
                {
                    mOutput->updateSound(sound);
                    ++sndidx;
                }
            }
            if (snditer->second.mList.empty())
                snditer = mActiveSounds.erase(snditer);
            else
                ++snditer;
        }

        SaySoundMap::iterator sayiter = mActiveSaySounds.begin();
        while (sayiter != mActiveSaySounds.end())
        {
            MWWorld::ConstPtr ptr = sayiter->first;
            Stream* sound = sayiter->second.mStream.get();
            if (sound->getIs3D())
            {
                if (!ptr.isEmpty())
                {
                    sound->setLastPosition(sound->getPosition());
                    MWBase::World* world = MWBase::Environment::get().getWorld();
                    sound->setPosition(world->getActorHeadTransform(ptr).getTrans());
                    sound->setVelocity(
                        (sound->getPosition() - sound->getLastPosition()) / world->getPhysicsFrameRateDt());
                }

                cull3DSound(sound);
            }

            if (!sound->updateFade(duration) || !mOutput->isStreamPlaying(sound))
            {
                mOutput->finishStream(sound);
                sayiter = mActiveSaySounds.erase(sayiter);
            }
            else
            {
                mOutput->updateStream(sound);
                ++sayiter;
            }
        }

        TrackList::iterator trkiter = mActiveTracks.begin();
        while (trkiter != mActiveTracks.end())
        {
            Stream* sound = trkiter->get();
            if (!mOutput->isStreamPlaying(sound))
            {
                mOutput->finishStream(sound);
                trkiter = mActiveTracks.erase(trkiter);
            }
            else
            {
                sound->updateFade(duration);

                mOutput->updateStream(sound);
                ++trkiter;
            }
        }

        if (mListenerUnderwater)
        {
            // Play underwater sound (after updating sounds)
            if (!mUnderwaterSound)
                mUnderwaterSound
                    = playSound(ESM::RefId::stringRefId("Underwater"), 1.0f, 1.0f, Type::Sfx, PlayMode::LoopNoEnv);
        }
        mOutput->finishUpdate();
    }

    void SoundManager::updateMusic(float duration)
    {
        if (!mMusic || !mMusic->updateFade(duration) || !mOutput->isStreamPlaying(mMusic.get()))
        {
            stopMusic();
            if (!mNextMusic.value().empty())
            {
                streamMusicFull(mNextMusic);
                mNextMusic = VFS::Path::Normalized();
            }
            else
                mMusicType = MusicType::Normal;
        }
        else
        {
            mOutput->updateStream(mMusic.get());
        }
    }

    void SoundManager::update(float duration)
    {
        if (!mOutput->isInitialized() || mPlaybackPaused)
            return;

        MWBase::StateManager::State state = MWBase::Environment::get().getStateManager()->getState();
        bool isMainMenu = MWBase::Environment::get().getWindowManager()->containsMode(MWGui::GM_MainMenu)
            && state == MWBase::StateManager::State_NoGame;

        if (isMainMenu && !isMusicPlaying())
        {
            if (mVFS->exists(MWSound::titleMusic))
                streamMusic(MWSound::titleMusic, MWSound::MusicType::Normal);
        }

        updateSounds(duration);
        if (state != MWBase::StateManager::State_NoGame)
        {
            warmCellSounds();
            updateRegionSound(duration);
            updateWaterSound();
        }
    }

    void SoundManager::processChangedSettings(const Settings::CategorySettingVector& settings)
    {
        if (!mOutput->isInitialized())
            return;
        mOutput->startUpdate();
        for (SoundMap::value_type& snd : mActiveSounds)
        {
            for (ActiveSoundEntry& sndbuf : snd.second.mList)
            {
                Sound* sound = sndbuf.mSound.get();
                sound->setBaseVolume(volumeFromType(sound->getPlayType()));
                mOutput->updateSound(sound);
            }
        }
        for (SaySoundMap::value_type& snd : mActiveSaySounds)
        {
            Stream* sound = snd.second.mStream.get();
            sound->setBaseVolume(volumeFromType(sound->getPlayType()));
            mOutput->updateStream(sound);
        }
        for (SaySoundMap::value_type& snd : mSaySoundsQueue)
        {
            Stream* sound = snd.second.mStream.get();
            sound->setBaseVolume(volumeFromType(sound->getPlayType()));
            mOutput->updateStream(sound);
        }
        for (const StreamPtr& sound : mActiveTracks)
        {
            sound->setBaseVolume(volumeFromType(sound->getPlayType()));
            mOutput->updateStream(sound.get());
        }
        if (mMusic)
        {
            mMusic->setBaseVolume(volumeFromType(mMusic->getPlayType()));
            mOutput->updateStream(mMusic.get());
        }
        mOutput->finishUpdate();
    }

    void SoundManager::setListenerPosDir(
        const osg::Vec3f& pos, const osg::Vec3f& dir, const osg::Vec3f& up, bool underwater)
    {
        mListenerPos = pos;
        mListenerDir = dir;
        mListenerUp = up;

        mListenerUnderwater = underwater;

        mWaterSoundUpdater.setUnderwater(underwater);
    }

    void SoundManager::setListenerVel(const osg::Vec3f& vel)
    {
        mListenerVel = vel;
    }

    void SoundManager::updatePtr(const MWWorld::ConstPtr& old, const MWWorld::ConstPtr& updated)
    {
        SoundMap::iterator snditer = mActiveSounds.find(old.mRef);
        if (snditer != mActiveSounds.end())
            snditer->second.mCell = updated.mCell;

        if (const auto it = mSaySoundsQueue.find(old.mRef); it != mSaySoundsQueue.end())
            it->second.mCell = updated.mCell;

        if (const auto it = mActiveSaySounds.find(old.mRef); it != mActiveSaySounds.end())
            it->second.mCell = updated.mCell;
    }

    // Default readAll implementation, for decoders that can't do anything
    // better
    void SoundDecoder::readAll(std::vector<char>& output)
    {
        size_t total = output.size();
        size_t got;

        output.resize(total + 32768);
        while ((got = read(&output[total], output.size() - total)) > 0)
        {
            total += got;
            output.resize(total * 2);
        }
        output.resize(total);
    }

    const char* getSampleTypeName(SampleType type)
    {
        switch (type)
        {
            case SampleType_UInt8:
                return "U8";
            case SampleType_Int16:
                return "S16";
            case SampleType_Float32:
                return "Float32";
        }
        return "(unknown sample type)";
    }

    const char* getChannelConfigName(ChannelConfig config)
    {
        switch (config)
        {
            case ChannelConfig_Mono:
                return "Mono";
            case ChannelConfig_Stereo:
                return "Stereo";
            case ChannelConfig_Quad:
                return "Quad";
            case ChannelConfig_5point1:
                return "5.1 Surround";
            case ChannelConfig_7point1:
                return "7.1 Surround";
        }
        return "(unknown channel config)";
    }

    size_t framesToBytes(size_t frames, ChannelConfig config, SampleType type)
    {
        switch (config)
        {
            case ChannelConfig_Mono:
                frames *= 1;
                break;
            case ChannelConfig_Stereo:
                frames *= 2;
                break;
            case ChannelConfig_Quad:
                frames *= 4;
                break;
            case ChannelConfig_5point1:
                frames *= 6;
                break;
            case ChannelConfig_7point1:
                frames *= 8;
                break;
        }
        switch (type)
        {
            case SampleType_UInt8:
                frames *= 1;
                break;
            case SampleType_Int16:
                frames *= 2;
                break;
            case SampleType_Float32:
                frames *= 4;
                break;
        }
        return frames;
    }

    size_t bytesToFrames(size_t bytes, ChannelConfig config, SampleType type)
    {
        return bytes / framesToBytes(1, config, type);
    }

    void SoundManager::clear()
    {
        stopMusic();
        mMusicType = MusicType::Normal;

        for (SoundMap::value_type& snd : mActiveSounds)
        {
            for (ActiveSoundEntry& sndbuf : snd.second.mList)
            {
                mOutput->finishSound(sndbuf.mSound.get());
                mSoundBuffers.release(*sndbuf.mBuffer);
            }
        }
        mActiveSounds.clear();
        mUnderwaterSound = nullptr;
        mNearWaterSound = nullptr;
        mCurrentRegionSound = nullptr;
        mLastCell = nullptr;

        for (SaySoundMap::value_type& snd : mSaySoundsQueue)
            mOutput->finishStream(snd.second.mStream.get());
        mSaySoundsQueue.clear();

        for (SaySoundMap::value_type& snd : mActiveSaySounds)
            mOutput->finishStream(snd.second.mStream.get());
        mActiveSaySounds.clear();

        for (StreamPtr& sound : mActiveTracks)
            mOutput->finishStream(sound.get());
        mActiveTracks.clear();
        mExhaustionMuffle = 0.f;
        mOutput->setExhaustionMuffle(0.f);
        mLastWarmedCell = nullptr;
        mPlaybackPaused = false;
        std::fill(std::begin(mPausedSoundTypes), std::end(mPausedSoundTypes), 0);
    }
}
