#include "statemanagerimp.hpp"

#include <atomic>
#include <cerrno>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <set>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <unistd.h>
#endif

#include <SDL_clipboard.h>

#include <components/debug/debuglog.hpp>

#include <components/esm3/actoridconverter.hpp>
#include <components/esm3/saverecovery.hpp>
#include <components/esm3/player.hpp>
#include <components/misc/timeconvert.hpp>
#include <components/esm3/esmreader.hpp>
#include <components/esm3/esmwriter.hpp>
#include <components/esm3/loadcell.hpp>
#include <components/esm3/loadclas.hpp>
#include <components/esm3/loadglob.hpp>

#include <components/l10n/manager.hpp>

#include <components/loadinglistener/loadinglistener.hpp>

#include <components/files/conversion.hpp>
#include <components/files/memorystream.hpp>
#include <components/misc/algorithm.hpp>
#include <components/settings/values.hpp>

#include "../mwbase/dialoguemanager.hpp"
#include "../mwbase/environment.hpp"
#include "../mwbase/inputmanager.hpp"
#include "../mwbase/journal.hpp"
#include "../mwbase/luamanager.hpp"
#include "../mwbase/mechanicsmanager.hpp"
#include "../mwbase/scriptmanager.hpp"
#include "../mwbase/soundmanager.hpp"
#include "../mwbase/windowmanager.hpp"
#include "../mwbase/world.hpp"

#include "../mwworld/cellstore.hpp"
#include "../mwworld/separatedcorpse.hpp"
#include "../mwworld/class.hpp"
#include "../mwworld/datetimemanager.hpp"
#include "../mwworld/esmstore.hpp"
#include "../mwworld/globals.hpp"
#include "../mwworld/scene.hpp"
#include "../mwworld/worldmodel.hpp"

#include "../mwmechanics/actorutil.hpp"
#include "../mwmechanics/npcstats.hpp"

#include "../mwlua/luamanagerimp.hpp"

#include "../mwscript/globalscripts.hpp"

#include "quicksavemanager.hpp"

void MWState::StateManager::cleanup(bool force)
{
    mAskLoadRecent = false;
    mSaveAsNew = false;
    mPendingPostLoadRecovery.reset();
    if (auto* lua = dynamic_cast<MWLua::LuaManager*>(&*MWBase::Environment::get().getLuaManager()))
        lua->clearPostLoadRecovery();
    if (mState != State_NoGame || force)
    {
        MWBase::Environment::get().getSoundManager()->clear();
        MWBase::Environment::get().getDialogueManager()->clear();
        MWBase::Environment::get().getJournal()->clear();
        MWBase::Environment::get().getScriptManager()->clear();
        MWBase::Environment::get().getWindowManager()->clear();
        MWBase::Environment::get().getWorld()->clear();
        MWBase::Environment::get().getInputManager()->clear();
        MWBase::Environment::get().getMechanicsManager()->clear();

        mCharacterManager.setCurrentCharacter(nullptr);
        mTimePlayed = 0;
        mLastSavegame.clear();

        mState = State_NoGame;
        MWBase::Environment::get().getLuaManager()->noGame();
    }
    else
    {
        // TODO: do we need this cleanup?
        MWBase::Environment::get().getLuaManager()->clear();
    }
}

std::map<int, int> MWState::StateManager::buildContentFileIndexMap(const ESM::ESMReader& reader) const
{
    const std::vector<std::string>& current = MWBase::Environment::get().getWorld()->getContentFiles();

    const std::vector<ESM::Header::MasterData>& prev = reader.getGameFiles();

    std::map<int, int> map;

    for (int iPrev = 0; iPrev < static_cast<int>(prev.size()); ++iPrev)
    {
        for (int iCurrent = 0; iCurrent < static_cast<int>(current.size()); ++iCurrent)
            if (Misc::StringUtils::ciEqual(prev[iPrev].name, current[iCurrent]))
            {
                map.insert(std::make_pair(iPrev, iCurrent));
                break;
            }
    }

    return map;
}

MWState::StateManager::StateManager(const std::filesystem::path& saves, const std::vector<std::string>& contentFiles)
    : mQuitRequest(false)
    , mAskLoadRecent(false)
    , mState(State_NoGame)
    , mCharacterManager(saves, contentFiles)
    , mTimePlayed(0)
{
}

void MWState::StateManager::requestQuit()
{
    mQuitRequest = true;
}

bool MWState::StateManager::hasQuitRequest() const
{
    return mQuitRequest;
}

void MWState::StateManager::askLoadRecent()
{
    if (MWBase::Environment::get().getWindowManager()->getMode() == MWGui::GM_MainMenu)
        return;

    if (!mAskLoadRecent)
    {
        if (mLastSavegame.empty()) // no saves
        {
            MWBase::Environment::get().getWindowManager()->pushGuiMode(MWGui::GM_MainMenu);
        }
        else
        {
            std::string saveName = Files::pathToUnicodeString(mLastSavegame.filename());
            // Assume the last saved game belongs to the current character's slot list.
            const Character* character = getCurrentCharacter();
            if (character)
            {
                for (const auto& slot : *character)
                {
                    if (slot.mPath == mLastSavegame)
                    {
                        saveName = slot.mProfile.mDescription;
                        break;
                    }
                }
            }

            std::vector<std::string> buttons;
            buttons.emplace_back("#{Interface:Yes}");
            buttons.emplace_back("#{Interface:No}");
            auto l10n = MWBase::Environment::get().getL10nManager()->getContext("OMWEngine");
            std::string message = l10n->formatMessage("AskLoadLastSave", { "save" }, { L10n::toUnicode(saveName) });
            MWBase::Environment::get().getWindowManager()->interactiveMessageBox(message, buttons);
            mAskLoadRecent = true;
        }
    }
}

MWState::StateManager::State MWState::StateManager::getState() const
{
    return mState;
}

void MWState::StateManager::newGame(bool bypass)
{
    cleanup();

    if (!bypass)
        MWBase::Environment::get().getWindowManager()->setNewGame(true);

    try
    {
        Log(Debug::Info) << "Starting a new game";
        MWBase::Environment::get().getScriptManager()->getGlobalScripts().addStartup();
        MWBase::Environment::get().getWorld()->startNewGame(bypass);

        mState = State_Running;
        MWBase::Environment::get().getLuaManager()->gameLoaded();

        MWBase::Environment::get().getWindowManager()->fadeScreenOut(0);
        MWBase::Environment::get().getWindowManager()->fadeScreenIn(1);
    }
    catch (std::exception& e)
    {
        std::stringstream error;
        error << "Failed to start new game: " << e.what();

        Log(Debug::Error) << error.str();
        cleanup(true);

        MWBase::Environment::get().getWindowManager()->pushGuiMode(MWGui::GM_MainMenu);

        std::vector<std::string> buttons;
        buttons.emplace_back("#{Interface:OK}");
        MWBase::Environment::get().getWindowManager()->interactiveMessageBox(error.str(), buttons);
    }
}

void MWState::StateManager::endGame()
{
    mState = State_Ended;
    MWBase::Environment::get().getLuaManager()->gameEnded();
}

void MWState::StateManager::resumeGame()
{
    mState = State_Running;
    MWBase::Environment::get().getLuaManager()->gameLoaded();
}

namespace MWState
{
    void writeFileAtomically(const std::filesystem::path& targetPath, std::string_view data)
    {
        static std::atomic<std::uint64_t> tempCounter{ 0 };
        const std::filesystem::path parentDir = targetPath.parent_path();
        if (!parentDir.empty())
            std::filesystem::create_directories(parentDir);

        std::filesystem::path tempPath;
        auto removeTemp = [&]() {
            if (!tempPath.empty())
            {
                std::error_code ec;
                std::filesystem::remove(tempPath, ec);
            }
        };

#ifdef _WIN32
        HANDLE handle = INVALID_HANDLE_VALUE;
        for (int attempt = 0; attempt < 1024; ++attempt)
        {
            const std::uint64_t seq = tempCounter.fetch_add(1, std::memory_order_relaxed);
            auto candidate = parentDir / (".omwsave.tmp." + std::to_string(GetCurrentProcessId()) + "." + std::to_string(seq));
            handle = CreateFileW(candidate.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
            if (handle != INVALID_HANDLE_VALUE)
            {
                tempPath = std::move(candidate);
                break;
            }
            if (GetLastError() != ERROR_FILE_EXISTS)
                throw std::runtime_error(
                    "Write operation failed (create temp file): Windows error " + std::to_string(GetLastError()));
        }
        if (handle == INVALID_HANDLE_VALUE)
            throw std::runtime_error("Write operation failed (could not allocate temp file)");

        try
        {
            std::size_t writtenTotal = 0;
            while (writtenTotal < data.size())
            {
                const std::size_t remaining = data.size() - writtenTotal;
                const DWORD chunk = static_cast<DWORD>(std::min<std::size_t>(remaining, 0x40000000u));
                DWORD written = 0;
                if (!WriteFile(handle, data.data() + writtenTotal, chunk, &written, nullptr) || written == 0)
                    throw std::runtime_error(
                        "Write operation failed (file write): Windows error " + std::to_string(GetLastError()));
                writtenTotal += written;
            }
            if (!FlushFileBuffers(handle))
                throw std::runtime_error(
                    "Write operation failed (file flush): Windows error " + std::to_string(GetLastError()));
            if (!CloseHandle(handle))
            {
                handle = INVALID_HANDLE_VALUE;
                throw std::runtime_error(
                    "Write operation failed (file close): Windows error " + std::to_string(GetLastError()));
            }
            handle = INVALID_HANDLE_VALUE;

            std::error_code sizeEc;
            const auto actualSize = std::filesystem::file_size(tempPath, sizeEc);
            if (sizeEc || actualSize != data.size())
                throw std::runtime_error("Write operation failed (truncated file)");

            if (!MoveFileExW(tempPath.c_str(), targetPath.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
                throw std::runtime_error(
                    "Write operation failed (atomic rename): Windows error " + std::to_string(GetLastError()));
            tempPath.clear();
        }
        catch (...)
        {
            if (handle != INVALID_HANDLE_VALUE)
                CloseHandle(handle);
            removeTemp();
            throw;
        }
#else
        int fd = -1;
        for (int attempt = 0; attempt < 1024; ++attempt)
        {
            const std::uint64_t seq = tempCounter.fetch_add(1, std::memory_order_relaxed);
            auto candidate = parentDir / (".omwsave.tmp." + std::to_string(getpid()) + "." + std::to_string(seq));
            fd = ::open(candidate.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0666);
            if (fd >= 0)
            {
                tempPath = std::move(candidate);
                break;
            }
            if (errno != EEXIST)
                throw std::runtime_error(
                    "Write operation failed (create temp file): " + std::generic_category().message(errno));
        }
        if (fd < 0)
            throw std::runtime_error("Write operation failed (could not allocate temp file)");

        try
        {
            std::size_t writtenTotal = 0;
            while (writtenTotal < data.size())
            {
                const ssize_t n = ::write(fd, data.data() + writtenTotal, data.size() - writtenTotal);
                if (n < 0)
                {
                    if (errno == EINTR)
                        continue;
                    throw std::runtime_error(
                        "Write operation failed (file write): " + std::generic_category().message(errno));
                }
                if (n == 0)
                    throw std::runtime_error("Write operation failed (short write)");
                writtenTotal += static_cast<std::size_t>(n);
            }
            while (::fsync(fd) < 0)
            {
                if (errno == EINTR)
                    continue;
                if (errno == EINVAL || errno == EROFS || errno == EOPNOTSUPP || errno == ENOTSUP || errno == ENOSYS)
                    break;
                throw std::runtime_error(
                    "Write operation failed (file sync): " + std::generic_category().message(errno));
            }
            if (::close(fd) < 0)
            {
                const int err = errno;
                fd = -1;
                throw std::runtime_error(
                    "Write operation failed (file close): " + std::generic_category().message(err));
            }
            fd = -1;

            std::error_code sizeEc;
            const auto actualSize = std::filesystem::file_size(tempPath, sizeEc);
            if (sizeEc || actualSize != data.size())
                throw std::runtime_error("Write operation failed (truncated file)");

            std::error_code renameEc;
            std::filesystem::rename(tempPath, targetPath, renameEc);
            if (renameEc)
                throw std::runtime_error("Write operation failed (atomic rename): " + renameEc.message());
            tempPath.clear();

            // Best-effort directory sync so the renamed entry survives power loss.
            const std::filesystem::path syncDir = parentDir.empty() ? std::filesystem::path(".") : parentDir;
            const int dirFd = ::open(syncDir.c_str(), O_RDONLY | O_DIRECTORY);
            if (dirFd >= 0)
            {
                while (::fsync(dirFd) < 0 && errno == EINTR)
                {
                }
                ::close(dirFd);
            }
        }
        catch (...)
        {
            if (fd >= 0)
                ::close(fd);
            removeTemp();
            throw;
        }
#endif
    }
}

struct SaveFormatVersionError : public std::exception
{
    using std::exception::exception;

    SaveFormatVersionError(ESM::FormatVersion savegameFormat, const std::string& message)
        : mSavegameFormat(savegameFormat)
        , mErrorMessage(message)
    {
    }

    const char* what() const noexcept override { return mErrorMessage.c_str(); }
    ESM::FormatVersion getFormatVersion() const { return mSavegameFormat; }

protected:
    ESM::FormatVersion mSavegameFormat = ESM::DefaultFormatVersion;
    std::string mErrorMessage;
};

struct SaveVersionTooOldError : SaveFormatVersionError
{
    SaveVersionTooOldError(ESM::FormatVersion savegameFormat)
        : SaveFormatVersionError(savegameFormat, "format version " + std::to_string(savegameFormat) + " is too old")
    {
    }
};

struct SaveVersionTooNewError : SaveFormatVersionError
{
    SaveVersionTooNewError(ESM::FormatVersion savegameFormat)
        : SaveFormatVersionError(savegameFormat, "format version " + std::to_string(savegameFormat) + " is too new")
    {
    }
};

namespace
{
    namespace Recovery = ESM::SaveRecovery;

    // Run before destroying the active world. The same bytes (including any locally
    // repaired extensions) are then consumed by the ordinary ESM loader.
    struct CheckedSave
    {
        std::string mBytes;
        ESM::SavedGame mProfile;
    };

    CheckedSave checkSave(std::string data, const std::filesystem::path& path, bool publishing = false)
    {
        const auto version = Recovery::format(data);
        if (version > ESM::CurrentSaveGameFormatVersion)
            throw SaveVersionTooNewError(version);
        if (version < ESM::MinSupportedSaveGameFormatVersion)
            throw SaveVersionTooOldError(version);
        Recovery::prepare(data);
        ESM::ESMReader reader;
        reader.open(std::make_unique<Files::IMemStream>(data.data(), data.size()), path);
        if (reader.getRecName() != ESM::REC_SAVE)
            reader.fail("Missing save profile");
        reader.getRecHeader();
        ESM::SavedGame profile;
        profile.load(reader);
        if (version > ESM::MaxLuaScriptPathFormatVersion)
        {
            int count = 1;
            ESM::RefId playerCell;
            std::set<ESM::RefId> cells, globals;
            while (reader.hasMoreRecs())
            {
                ++count;
                const auto type = reader.getRecName().toInt();
                reader.getRecHeader();
                if (type == ESM::REC_PLAY)
                {
                    ESM::Player player;
                    player.load(reader);
                    playerCell = player.mCellId;
                }
                else if (type == ESM::REC_GLOB)
                {
                    ESM::Global global;
                    bool deleted = false;
                    global.load(reader, deleted);
                    if (deleted || global.mId.empty() || !globals.insert(global.mId).second)
                        reader.fail("Invalid or duplicate global variable");
                }
                else
                {
                    if (type == ESM::REC_CSTA)
                        cells.insert(reader.getCellId());
                    reader.skipRecord();
                }
            }
            // Older headers contain estimates. Require corroborating evidence of
            // data loss, and never infer missing globals from a changed mod list.
            const bool shortLegacy = version < Recovery::IndexedVersion && count < reader.getRecordCount();
            if (shortLegacy && !cells.contains(playerCell))
                throw std::runtime_error("Missing player cell in incomplete save");
            auto& env = MWBase::Environment::get();
            if (publishing || (shortLegacy && profile.mContentFiles == env.getWorld()->getContentFiles()))
                for (const auto& global : env.getESMStore()->get<ESM::Global>())
                    if (!globals.contains(global.mId))
                        throw std::runtime_error("Missing global variable: " + global.mId.toString());
        }
        return { std::move(data), std::move(profile) };
    }

    void protectSlot(const MWState::Character* character, const std::filesystem::path& path)
    {
        if (character)
        {
            for (const auto& slot : *character)
                if (slot.mPath == path)
                {
                    slot.mProtected = true;
                    break;
                }
        }
        std::error_code ec;
        if (path.empty() || !std::filesystem::is_regular_file(path, ec))
            return;
        try
        {
            auto marker = Recovery::protectionPath(path);
            std::filesystem::create_directories(marker.parent_path());
            MWState::writeFileAtomically(marker, "Recovered save. Keep the original.\n");
        }
        catch (const std::exception& e)
        {
            Log(Debug::Warning) << "Could not persist save protection: " << e.what();
        }
    }

    bool backUpSlot(const MWState::Slot& slot)
    {
        const auto& path = slot.mPath;
        try
        {
            Recovery::Report previous;
            const auto original = Recovery::readFile(path);
            checkSave(original, path);
            if (previous.mDiscarded || previous.mScriptErrors)
                return false;
            const auto backup = Recovery::backupPath(path);
            const auto time = std::filesystem::last_write_time(path);
            std::filesystem::create_directories(backup.parent_path());
            MWState::writeFileAtomically(backup, original);
            std::filesystem::last_write_time(backup, time);
            return true;
        }
        catch (const std::exception& e)
        {
            Log(Debug::Warning) << "Keeping original slot " << path << ": " << e.what();
            return false;
        }
    }
}

void MWState::StateManager::saveGame(std::string_view description, const Slot* slot)
{
    MWBase::Environment::get().getLuaManager()->applyDelayedActions();

    MWState::Character* character = getCurrentCharacter();

    try
    {
        const auto start = std::chrono::steady_clock::now();

        MWBase::Environment::get().getWindowManager()->asyncPrepareSaveMap();

        if (!character)
        {
            MWWorld::ConstPtr player = MWMechanics::getPlayer();
            const std::string& name = player.get<ESM::NPC>()->mBase->mName;

            character = mCharacterManager.createCharacter(name);
            mCharacterManager.setCurrentCharacter(character);
        }

        ESM::SavedGame profile;

        MWBase::World& world = *MWBase::Environment::get().getWorld();

        MWWorld::Ptr player = world.getPlayerPtr();

        profile.mContentFiles = world.getContentFiles();

        profile.mPlayerName = player.get<ESM::NPC>()->mBase->mName;
        profile.mPlayerLevel = player.getClass().getNpcStats(player).getLevel();

        const ESM::RefId& classId = player.get<ESM::NPC>()->mBase->mClass;
        if (world.getStore().get<ESM::Class>().isDynamic(classId))
            profile.mPlayerClassName = world.getStore().get<ESM::Class>().find(classId)->mName;
        else
            profile.mPlayerClassId = classId;

        const MWMechanics::CreatureStats& stats = player.getClass().getCreatureStats(player);

        profile.mPlayerCellName = world.getCellName();
        profile.mInGameTime = world.getTimeManager()->getEpochTimeStamp();
        profile.mTimePlayed = mTimePlayed;
        profile.mDescription = description;
        profile.mCurrentDay = world.getTimeManager()->getTimeStamp().getDay();
        profile.mCurrentHealth = stats.getHealth().getCurrent();
        profile.mMaximumHealth = stats.getHealth().getModified();

        Log(Debug::Info) << "Making a screenshot for saved game '" << description << "'";
        writeScreenshot(profile.mScreenshot);

        Recovery::Report report;

        // Make sure the animation state held by references is up to date before saving the game.
        MWBase::Environment::get().getMechanicsManager()->persistAnimationStates();

        Log(Debug::Info) << "Writing saved game '" << description << "' for character '" << profile.mPlayerName << "'";

        // Write to a memory stream first. If there is an exception during the save process, we don't want to trash the
        // existing save file we are overwriting.
        std::stringstream stream;

        ESM::ESMWriter writer;

        for (const std::string& contentFile : MWBase::Environment::get().getWorld()->getContentFiles())
            writer.addMaster(contentFile, 0); // not using the size information anyway -> use value of 0

        writer.setFormatVersion(ESM::CurrentSaveGameFormatVersion);

        // all unused
        writer.setVersion(0);
        writer.setType(0);
        writer.setAuthor("");
        writer.setDescription("");

        size_t recordCount = 1 // saved game header
            + MWBase::Environment::get().getJournal()->countSavedGameRecords()
            + MWBase::Environment::get().getLuaManager()->countSavedGameRecords()
            + MWBase::Environment::get().getWorld()->countSavedGameRecords()
            + MWBase::Environment::get().getScriptManager()->getGlobalScripts().countSavedGameRecords()
            + MWBase::Environment::get().getDialogueManager()->countSavedGameRecords()
            + MWBase::Environment::get().getMechanicsManager()->countSavedGameRecords()
            + MWBase::Environment::get().getInputManager()->countSavedGameRecords()
            + MWBase::Environment::get().getWindowManager()->countSavedGameRecords();
        writer.setRecordCount(static_cast<int>(recordCount));

        writer.save(stream);

        Loading::Listener& listener = *MWBase::Environment::get().getWindowManager()->getLoadingScreen();
        // Using only Cells for progress information, since they typically have the largest records by far
        listener.setProgressRange(MWBase::Environment::get().getWorld()->countSavedGameCells());
        listener.setLabel("#{OMWEngine:SavingInProgress}", true);

        Loading::ScopedLoad load(&listener);

        writer.startRecord(ESM::REC_SAVE);
        profile.save(writer);
        writer.endRecord(ESM::REC_SAVE);

        MWBase::Environment::get().getJournal()->write(writer, listener);
        MWBase::Environment::get().getDialogueManager()->write(writer, listener);
        // LuaManager::write should be called before World::write because world also saves
        // local scripts that depend on LuaManager.
        MWBase::Environment::get().getLuaManager()->write(writer, listener);
        MWBase::Environment::get().getWorld()->write(writer, listener);
        MWBase::Environment::get().getScriptManager()->getGlobalScripts().write(writer, listener);
        MWBase::Environment::get().getMechanicsManager()->write(writer, listener);
        MWBase::Environment::get().getInputManager()->write(writer, listener);
        MWBase::Environment::get().getWindowManager()->write(writer, listener);

        // Ensure we have written the number of records that was estimated
        if (static_cast<size_t>(writer.getRecordCount()) != recordCount + 1) // 1 extra for TES3 record
            Log(Debug::Warning) << "Warning: number of written savegame records does not match. Estimated: "
                                << recordCount + 1 << ", written: " << writer.getRecordCount();

        writer.close();

        if (stream.fail())
            throw std::runtime_error(
                "Write operation failed (memory stream): " + std::generic_category().message(errno));

        // All good, atomically write to disk before publishing slot metadata.
        auto data = std::move(stream).str();
        Recovery::seal(data);
        checkSave(data, "save buffer", true);
        const bool degraded = report.mScriptErrors || report.mDiscarded;
        const bool existingBackupFailed
            = slot && !slot->mProtected && !mSaveAsNew && !degraded && !backUpSlot(*slot);
        const bool redirect = mSaveAsNew || degraded || (slot && slot->mProtected) || existingBackupFailed;
        const bool redirectedExisting = (slot != nullptr) && redirect;
        const std::filesystem::path damagedExistingPath
            = existingBackupFailed ? slot->mPath : std::filesystem::path{};
        if (redirect)
            slot = nullptr;
        const auto targetPath = slot ? slot->mPath : character->getNewSlotPath(profile);
        writeFileAtomically(targetPath, data);

        if (existingBackupFailed)
            protectSlot(character, damagedExistingPath);

        if (!slot)
            slot = character->createSlot(profile, targetPath);
        else
            slot = character->updateSlot(slot, profile);

        Settings::saves().mCharacter.set(Files::pathToUnicodeString(slot->mPath.parent_path().filename()));
        mLastSavegame = slot->mPath;
        mSaveAsNew = false;
        mPendingPostLoadRecovery.reset();
        if (auto* lua = dynamic_cast<MWLua::LuaManager*>(&*MWBase::Environment::get().getLuaManager()))
            lua->clearPostLoadRecovery();
        if (redirect)
        {
            if (degraded)
                protectSlot(character, targetPath);
            if (degraded || redirectedExisting)
                MWBase::Environment::get().getWindowManager()->messageBox(
                    report.mScriptErrors ? "#{OMWEngine:SaveLuaRecovery}" : "#{OMWEngine:SaveSeparateSlot}");
        }

        const auto finish = std::chrono::steady_clock::now();

        Log(Debug::Info) << '\'' << profile.mDescription << "' is saved in "
                         << std::chrono::duration_cast<std::chrono::duration<float, std::milli>>(finish - start).count()
                         << "ms";
    }
    catch (const std::exception& e)
    {
        std::stringstream error;
        error << "Failed to save game: " << e.what();

        Log(Debug::Error) << error.str();

        std::vector<std::string> buttons;
        buttons.emplace_back("#{Interface:OK}");
        MWBase::Environment::get().getWindowManager()->interactiveMessageBox(error.str(), buttons);

        // If a newly created character has no slots, remove its empty directory.
        if (character)
            character->cleanup();
    }
}

void MWState::StateManager::quickSave(std::string name)
{
    if (!(mState == State_Running
            && MWBase::Environment::get().getWorld()->getGlobalInt(MWWorld::Globals::sCharGenState) == -1 // char gen
            && MWBase::Environment::get().getWindowManager()->isSavingAllowed()))
    {
        // You can not save your game right now
        MWBase::Environment::get().getWindowManager()->messageBox("#{OMWEngine:SaveGameDenied}");
        return;
    }

    Character* currentCharacter = getCurrentCharacter(); // Get current character
    QuickSaveManager saveFinder(name, Settings::saves().mMaxQuicksaves);

    if (currentCharacter)
    {
        for (auto& save : *currentCharacter)
        {
            // Visiting slots allows the quicksave finder to find the oldest quicksave
            saveFinder.visitSave(&save);
        }
    }

    // Once all the saves have been visited, the save finder can tell us which
    // one to replace (or create)
    saveGame(name, saveFinder.getNextQuickSaveSlot());
}

void MWState::StateManager::loadGame(const std::filesystem::path& filepath)
{
    for (const auto& character : mCharacterManager)
    {
        for (const auto& slot : character)
        {
            std::error_code ec;
            if (slot.mPath == filepath || std::filesystem::equivalent(slot.mPath, filepath, ec))
            {
                loadGame(&character, slot.mPath);
                return;
            }
        }
    }

    MWState::Character* character = getCurrentCharacter();
    loadGame(character, filepath);
}

void MWState::StateManager::loadGame(const Character* character, const std::filesystem::path& filepath)
{
    loadSlot(character, filepath, false);
}

void MWState::StateManager::loadSlot(const Character* character, const std::filesystem::path& filepath, bool backup)
{
    mAskLoadRecent = false;
    bool cleared = false;
    auto window = MWBase::Environment::get().getWindowManager();
    const auto source = backup ? Recovery::backupPath(filepath) : filepath;
    try
    {
        Log(Debug::Info) << "Reading save file " << source.filename();
        Recovery::Report report;
        auto [data, profile] = checkSave(Recovery::readFile(source), source);
        const auto& selectedContentFiles = MWBase::Environment::get().getWorld()->getContentFiles();
        const auto missingFiles = profile.getMissingContentFiles(selectedContentFiles);
        if (!missingFiles.empty() && !confirmLoading(missingFiles))
        {
            if (mState == State_NoGame)
                window->pushGuiMode(MWGui::GM_MainMenu);
            return;
        }
        ESM::ESMReader reader;
        reader.open(std::make_unique<Files::IMemStream>(data.data(), data.size()), source);

        ESM::FormatVersion version = reader.getFormatVersion();
        cleared = true;
        cleanup();
        std::map<int, int> contentFileMap = buildContentFileIndexMap(reader);
        reader.setContentFileMapping(&contentFileMap);
        MWBase::Environment::get().getLuaManager()->setContentFileMapping(contentFileMap);

        ESM::ActorIdConverter actorIdConverter;
        if (version <= ESM::MaxActorIdSaveGameFormatVersion)
            reader.mActorIdConverter = &actorIdConverter;

        Loading::Listener& listener = *MWBase::Environment::get().getWindowManager()->getLoadingScreen();

        listener.setProgressRange(100);
        listener.setLabel("#{OMWEngine:LoadingInProgress}");

        Loading::ScopedLoad load(&listener);

        bool firstPersonCam = false;

        size_t total = reader.getFileSize();
        int currentPercent = 0;
        while (reader.hasMoreRecs())
        {
            ESM::NAME n = reader.getRecName();
            reader.getRecHeader();

            switch (n.toInt())
            {
                case ESM::REC_SAVE:
                {
                    reader.skipRecord(); // Already decoded and confirmed before cleanup.
                    mTimePlayed = profile.mTimePlayed;
                    Log(Debug::Info) << "Loading saved game '" << profile.mDescription << "' for character '"
                                     << profile.mPlayerName << "'";
                }
                break;

                case ESM::REC_JOUR:
                case ESM::REC_QUES:

                    MWBase::Environment::get().getJournal()->readRecord(reader, n.toInt());
                    break;

                case ESM::REC_DIAS:

                    MWBase::Environment::get().getDialogueManager()->readRecord(reader, n.toInt());
                    break;

                case ESM::REC_ALCH:
                case ESM::REC_MISC:
                case ESM::REC_ACTI:
                case ESM::REC_ARMO:
                case ESM::REC_BOOK:
                case ESM::REC_CLAS:
                case ESM::REC_CLOT:
                case ESM::REC_ENCH:
                case ESM::REC_NPC_:
                case ESM::REC_SPEL:
                case ESM::REC_WEAP:
                case ESM::REC_GLOB:
                case ESM::REC_PLAY:
                case ESM::REC_CSTA:
                case ESM::REC_WTHR:
                case ESM::REC_DYNA:
                case ESM::REC_ACTC:
                case ESM::REC_PROJ:
                case ESM::REC_MPRJ:
                case MWWorld::SeparatedCorpse::sRecord:
                case ESM::REC_ENAB:
                case ESM::REC_LEVC:
                case ESM::REC_LEVI:
                case ESM::REC_LIGH:
                case ESM::REC_CREA:
                case ESM::REC_CONT:
                case ESM::REC_RAND:
                case ESM::REC_STAT:
                case ESM::REC_DOOR:
                case ESM::REC_PROB:
                case ESM::REC_INGR:
                    MWBase::Environment::get().getWorld()->readRecord(reader, n.toInt());
                    break;

                case ESM::REC_CAM_:
                    reader.getHNT(firstPersonCam, "FIRS");
                    break;

                case ESM::REC_GSCR:

                    MWBase::Environment::get().getScriptManager()->getGlobalScripts().readRecord(reader, n.toInt());
                    break;

                case ESM::REC_GMAP:
                case ESM::REC_KEYS:
                case ESM::REC_ASPL:
                case ESM::REC_MARK:

                    MWBase::Environment::get().getWindowManager()->readRecord(reader, n.toInt());
                    break;

                case ESM::REC_DCOU:
                case ESM::REC_STLN:

                    MWBase::Environment::get().getMechanicsManager()->readRecord(reader, n.toInt());
                    break;

                case ESM::REC_INPU:
                    MWBase::Environment::get().getInputManager()->readRecord(reader, n.toInt());
                    break;

                case ESM::REC_LUAM:
                    MWBase::Environment::get().getLuaManager()->readRecord(reader, n.toInt());
                    break;

                default:

                    // ignore invalid records
                    Log(Debug::Warning) << "Warning: Ignoring unknown record: " << n.toStringView();
                    reader.skipRecord();
            }
            int progressPercent = static_cast<int>(float(reader.getFileOffset()) / total * 100);
            if (progressPercent > currentPercent)
            {
                listener.increaseProgress(progressPercent - currentPercent);
                currentPercent = progressPercent;
            }
        }
        mCharacterManager.setCurrentCharacter(character);

        mState = State_Running;

        if (character)
            Settings::saves().mCharacter.set(Files::pathToUnicodeString(character->getPath().filename()));
        mLastSavegame = filepath;

        MWBase::Environment::get().getWindowManager()->setNewGame(false);
        MWBase::Environment::get().getWorld()->saveLoaded(reader);
        actorIdConverter.apply();
        MWBase::Environment::get().getWorld()->setupPlayer();
        MWBase::Environment::get().getWorld()->renderPlayer();
        MWBase::Environment::get().getWindowManager()->updatePlayer();
        MWBase::Environment::get().getMechanicsManager()->playerLoaded();
        MWBase::Environment::get().getWorld()->toggleVanityMode(false);

        if (firstPersonCam != MWBase::Environment::get().getWorld()->isFirstPerson())
            MWBase::Environment::get().getWorld()->togglePOV();

        MWWorld::ConstPtr ptr = MWMechanics::getPlayer();

        if (ptr.isInCell())
        {
            const ESM::RefId cellId = ptr.getCell()->getCell()->getId();

            // Use detectWorldSpaceChange=false, otherwise some of the data we just loaded would be cleared again
            MWBase::Environment::get().getWorld()->changeToCell(cellId, ptr.getRefData().getPosition(), false, false);
        }
        else
        {
            // Cell no longer exists (i.e. changed game files), choose a default cell
            Log(Debug::Warning) << "Player character's cell no longer exists, changing to the default cell";
            ESM::ExteriorCellLocation cellIndex(0, 0, ESM::Cell::sDefaultWorldspaceId);
            MWWorld::CellStore& cell = MWBase::Environment::get().getWorldModel()->getExterior(cellIndex);
            const osg::Vec2f posFromIndex = ESM::indexToPosition(cellIndex, false);
            ESM::Position pos;
            pos.pos[0] = posFromIndex.x();
            pos.pos[1] = posFromIndex.y();
            pos.pos[2] = 0; // should be adjusted automatically (adjustPlayerPos=true)
            pos.rot[0] = 0;
            pos.rot[1] = 0;
            pos.rot[2] = 0;
            MWBase::Environment::get().getWorld()->changeToCell(cell.getCell()->getId(), pos, true, false);
        }

        MWBase::Environment::get().getWorld()->updateProjectilesCasters();

        // Vanilla MW will restart startup scripts when a save game is loaded. This is unintuitive,
        // but some mods may be using it as a reload detector.
        MWBase::Environment::get().getScriptManager()->getGlobalScripts().addStartup();

        // Since we passed "changeEvent=false" to changeCell, we shouldn't have triggered the cell change flag.
        // But make sure the flag is cleared anyway in case it was set from an earlier game.
        MWBase::Environment::get().getWorldScene()->markCellAsUnchanged();

        MWBase::Environment::get().getLuaManager()->gameLoaded();
        for (int actorId : actorIdConverter.mGraveyard)
        {
            auto mapped = actorIdConverter.mMappings.find(actorId);
            if (mapped != actorIdConverter.mMappings.end())
                MWBase::Environment::get().getMechanicsManager()->cleanupSummonedCreature(mapped->second);
        }
        if (backup || report.mDiscarded || report.mScriptErrors)
        {
            mSaveAsNew = true;
            mPendingPostLoadRecovery.reset();
            if (auto* lua = dynamic_cast<MWLua::LuaManager*>(&*MWBase::Environment::get().getLuaManager()))
                lua->clearPostLoadRecovery();
            protectSlot(character, filepath);
            window->messageBox(backup ? "#{OMWEngine:SaveBackupLoaded}" : "#{OMWEngine:SaveRecovered}");
        }
        else
        {
            mPendingPostLoadRecovery = PendingPostLoadRecovery{ character, filepath };
            if (auto* lua = dynamic_cast<MWLua::LuaManager*>(&*MWBase::Environment::get().getLuaManager()))
                lua->beginPostLoadRecovery();
        }
    }
    catch (const SaveVersionTooNewError& e)
    {
        std::string error = "#{OMWEngine:LoadingRequiresNewVersionError}";
        printSavegameFormatError(e.what(), error);
    }
    catch (const SaveVersionTooOldError& e)
    {
        const char* release;
        // Report the last version still capable of reading this save
        if (e.getFormatVersion() < ESM::OpenMW0_49MinSaveGameFormatVersion)
            release = "OpenMW 0.48.0";
        else
        {
            // Insert additional else if statements above to cover future releases
            static_assert(ESM::MinSupportedSaveGameFormatVersion <= ESM::OpenMW0_49MinSaveGameFormatVersion);
            release = "OpenMW 0.52.0";
        }
        auto l10n = MWBase::Environment::get().getL10nManager()->getContext("OMWEngine");
        std::string error = l10n->formatMessage("LoadingRequiresOldVersionError", { "version" }, { release });
        printSavegameFormatError(e.what(), error);
    }
    catch (const std::exception& e)
    {
        Log(Debug::Error) << "Failed to load saved game: " << e.what();
        if (cleared)
            cleanup(true);
        // Opening the main menu here would leave a successfully restored
        // backup paused behind it on startup.
        protectSlot(character, filepath);
        const auto copy = Recovery::backupPath(filepath);
        std::error_code ec;
        if (!backup && std::filesystem::is_regular_file(copy, ec))
        {
            bool verified = false;
            std::string stamp;
            try
            {
                Recovery::Report previous;
                checkSave(Recovery::readFile(copy), copy);
                verified = !previous.mDiscarded && !previous.mScriptErrors;
                stamp = Misc::fileTimeToString(std::filesystem::last_write_time(copy), "%Y-%m-%d %H:%M:%S");
            }
            catch (const std::exception& error)
            {
                Log(Debug::Warning) << "Backup failed verification: " << error.what();
            }
            if (verified && !stamp.empty())
            {
                Log(Debug::Info) << "Offering verified backup from " << stamp;
                window->interactiveMessageBox("#{OMWEngine:SaveOfferBackup}\n" + stamp + "\n" + e.what(),
                    { "#{Interface:Yes}", "#{Interface:No}" }, true);
                if (window->readPressedButton() == 0)
                    loadSlot(character, filepath, true);
                else if (mState == State_NoGame)
                    window->pushGuiMode(MWGui::GM_MainMenu);
                return;
            }
        }
        if (mState == State_NoGame)
            window->pushGuiMode(MWGui::GM_MainMenu);
        window->interactiveMessageBox("#{OMWEngine:SaveMissingCore}\n" + std::string(e.what()), { "#{Interface:OK}" });
    }
}

void MWState::StateManager::printSavegameFormatError(
    const std::string& exceptionText, const std::string& messageBoxText)
{
    Log(Debug::Error) << "Failed to load saved game: " << exceptionText;

    if (mState == State_NoGame)
        MWBase::Environment::get().getWindowManager()->pushGuiMode(MWGui::GM_MainMenu);

    std::vector<std::string> buttons;
    buttons.emplace_back("#{Interface:OK}");

    MWBase::Environment::get().getWindowManager()->interactiveMessageBox(messageBoxText, buttons);
}

void MWState::StateManager::quickLoad()
{
    if (Character* currentCharacter = getCurrentCharacter())
    {
        if (currentCharacter->begin() == currentCharacter->end())
            return;
        // use requestLoad, otherwise we can crash by loading during the wrong part of the frame
        requestLoad(currentCharacter, currentCharacter->begin()->mPath);
    }
}

void MWState::StateManager::deleteGame(const MWState::Character* character, const MWState::Slot* slot)
{
    const std::filesystem::path savePath = slot->mPath;
    if (mPendingPostLoadRecovery && mPendingPostLoadRecovery->mPath == savePath)
    {
        mPendingPostLoadRecovery.reset();
        if (auto* lua = dynamic_cast<MWLua::LuaManager*>(&*MWBase::Environment::get().getLuaManager()))
            lua->clearPostLoadRecovery();
    }
    mCharacterManager.deleteSlot(slot, character);
    if (mLastSavegame == savePath)
    {
        mLastSavegame.clear();
        if (character != nullptr)
        {
            for (auto it = mCharacterManager.begin(); it != mCharacterManager.end(); ++it)
            {
                if (&(*it) == character)
                {
                    if (it->begin() != it->end())
                        mLastSavegame = it->begin()->mPath;
                    break;
                }
            }
        }
    }
}

MWState::Character* MWState::StateManager::getCurrentCharacter()
{
    return mCharacterManager.getCurrentCharacter();
}

MWState::StateManager::CharacterIterator MWState::StateManager::characterBegin()
{
    return mCharacterManager.begin();
}

MWState::StateManager::CharacterIterator MWState::StateManager::characterEnd()
{
    return mCharacterManager.end();
}

void MWState::StateManager::update(float duration)
{
    mTimePlayed += duration;

    // Note: It would be nicer to trigger this from InputManager, i.e. the very beginning of the frame update.
    if (mAskLoadRecent)
    {
        int iButton = MWBase::Environment::get().getWindowManager()->readPressedButton();
        MWState::Character* curCharacter = getCurrentCharacter();
        if (iButton == 0)
        {
            mAskLoadRecent = false;
            if (curCharacter)
            {
                // Load last saved game for current character
                // loadGame resets the game state along with mLastSavegame so we want to preserve it
                const std::filesystem::path filePath = mLastSavegame;
                loadGame(curCharacter, filePath);
            }
        }
        else if (iButton == 1)
        {
            mAskLoadRecent = false;
            MWBase::Environment::get().getWindowManager()->pushGuiMode(MWGui::GM_MainMenu);
        }
    }

    if (mNewGameRequest.has_value())
    {
        MWBase::Environment::get().getWindowManager()->removeGuiMode(MWGui::GM_MainMenu);
        newGame(mNewGameRequest->mBypass);
        mNewGameRequest = std::nullopt;
    }

    if (mLoadRequest)
    {
        MWBase::Environment::get().getWindowManager()->removeGuiMode(MWGui::GM_MainMenu);
        const Character* character = mLoadRequest->first;
        // The character may have been deleted after the request was made
        const bool validCharacter = std::ranges::find_if(mCharacterManager, [=](const Character& c) {
            return &c == character;
        }) != mCharacterManager.end();
        if (!validCharacter)
            character = getCurrentCharacter();
        loadGame(character, mLoadRequest->second);
        mLoadRequest = std::nullopt;
    }
}

void MWState::StateManager::notifyPostLoadRecovery(unsigned discarded, unsigned scriptErrors)
{
    if (!mPendingPostLoadRecovery || (discarded == 0 && scriptErrors == 0))
        return;
    const auto pending = std::move(*mPendingPostLoadRecovery);
    mPendingPostLoadRecovery.reset();
    const Character* character = pending.mCharacter;
    const bool validCharacter = std::ranges::find_if(mCharacterManager, [=](const Character& c) {
        return &c == character;
    }) != mCharacterManager.end();
    if (!validCharacter)
        character = getCurrentCharacter();
    mSaveAsNew = true;
    protectSlot(character, pending.mPath);
    if (auto* lua = dynamic_cast<MWLua::LuaManager*>(&*MWBase::Environment::get().getLuaManager()))
        lua->clearPostLoadRecovery();
    MWBase::Environment::get().getWindowManager()->messageBox("#{OMWEngine:SaveRecovered}");
}

void MWState::StateManager::finishPostLoadRecovery()
{
    mPendingPostLoadRecovery.reset();
    if (auto* lua = dynamic_cast<MWLua::LuaManager*>(&*MWBase::Environment::get().getLuaManager()))
        lua->clearPostLoadRecovery();
}

bool MWState::StateManager::confirmLoading(const std::vector<std::string_view>& missingFiles) const
{
    std::ostringstream stream;
    for (auto& contentFile : missingFiles)
    {
        Log(Debug::Warning) << "Warning: Saved game dependency " << contentFile << " is missing.";
        stream << contentFile << "\n";
    }

    auto fullList = stream.str();
    if (!fullList.empty())
        fullList.pop_back();

    constexpr size_t missingPluginsDisplayLimit = 12;

    std::vector<std::string> buttons;
    buttons.emplace_back("#{Interface:Yes}");
    buttons.emplace_back("#{Interface:Copy}");
    buttons.emplace_back("#{Interface:No}");
    std::string message = "#{OMWEngine:MissingContentFilesConfirmation}";

    auto l10n = MWBase::Environment::get().getL10nManager()->getContext("OMWEngine");
    message += l10n->formatMessage("MissingContentFilesList", { "files" }, { static_cast<int>(missingFiles.size()) });
    auto cappedSize = std::min(missingFiles.size(), missingPluginsDisplayLimit);
    if (cappedSize == missingFiles.size())
    {
        message += fullList;
    }
    else
    {
        for (size_t i = 0; i < cappedSize - 1; ++i)
        {
            message += missingFiles[i];
            message += "\n";
        }

        message += "...";
    }

    message
        += l10n->formatMessage("MissingContentFilesListCopy", { "files" }, { static_cast<int>(missingFiles.size()) });

    int selectedButton = -1;
    while (true)
    {
        auto windowManager = MWBase::Environment::get().getWindowManager();
        windowManager->interactiveMessageBox(message, buttons, true, selectedButton);
        selectedButton = windowManager->readPressedButton();
        if (selectedButton == 0)
            break;

        if (selectedButton == 1)
        {
            SDL_SetClipboardText(fullList.c_str());
            continue;
        }

        return false;
    }

    return true;
}

void MWState::StateManager::writeScreenshot(std::vector<char>& imageData) const
{
    int screenshotW = 259 * 2, screenshotH = 133 * 2; // *2 to get some nice antialiasing

    imageData = MWBase::Environment::get().getWorld()->screenshot(screenshotW, screenshotH);
}
