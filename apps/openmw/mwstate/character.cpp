#include "character.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <sstream>
#include <string_view>
#include <tuple>
#include <utility>

#include <components/debug/debuglog.hpp>
#include <components/esm/defs.hpp>
#include <components/esm3/esmreader.hpp>
#include <components/esm3/saverecovery.hpp>
#include <components/misc/strings/algorithm.hpp>
#include <components/misc/utf8stream.hpp>

namespace
{
    // Match both the old <slot>.omwsave.tmp.<pid>.<seq> and the shorter temporary name.
    bool isTemporarySave(std::u8string_view name)
    {
        constexpr std::u8string_view marker = u8".omwsave.tmp.";
        const auto pos = name.rfind(marker);
        if (pos == name.npos)
            return false;
        name.remove_prefix(pos + marker.size());
        const auto dot = name.find_first_not_of(u8"0123456789");
        return dot != name.npos && dot > 0 && name[dot] == u8'.' && dot + 1 < name.size()
            && name.find_first_not_of(u8"0123456789", dot + 1) == name.npos;
    }

    void removeEmptyDir(const std::filesystem::path& dir)
    {
        std::error_code ec;
        if (std::filesystem::is_directory(dir, ec) && !ec && std::filesystem::is_empty(dir, ec) && !ec)
            std::filesystem::remove(dir, ec);
    }

    void removeEmptyRecoveryDirs(const std::filesystem::path& characterDir)
    {
        const auto recovery = characterDir / ".recovery";
        removeEmptyDir(recovery / "protected");
        removeEmptyDir(recovery);
    }
}

bool MWState::operator<(const Slot& left, const Slot& right)
{
    return left.mTimeStamp < right.mTimeStamp;
}

bool MWState::operator<(const Character& left, const Character& right)
{
    if (left.mSlots.empty() && right.mSlots.empty())
        return left.mPath < right.mPath;
    else if (left.mSlots.empty())
        return false;
    else if (right.mSlots.empty())
        return true;
    return right.mSlots.back() < left.mSlots.back();
}

std::string_view MWState::getFirstGameFile(const std::vector<std::string>& contentFiles)
{
    for (const std::string& c : contentFiles)
    {
        if (Misc::StringUtils::ciEndsWith(c, ".esm") || Misc::StringUtils::ciEndsWith(c, ".omwgame"))
            return c;
    }
    return {};
}

void MWState::Character::addSlot(const std::filesystem::path& path, const std::string& game)
{
    Slot slot;
    slot.mPath = path;
    slot.mProtected = std::filesystem::exists(ESM::SaveRecovery::protectionPath(path));
    slot.mTimeStamp = std::filesystem::last_write_time(path);

    ESM::ESMReader reader;
    reader.open(slot.mPath);

    if (reader.getRecName() != ESM::REC_SAVE)
        return; // invalid save file -> ignore

    reader.getRecHeader();

    slot.mProfile.load(reader);

    if (!Misc::StringUtils::ciEqual(getFirstGameFile(slot.mProfile.mContentFiles), game))
        return; // this file is for a different game -> ignore

    mSlots.push_back(std::move(slot));
}

std::filesystem::path MWState::Character::getNewSlotPath(const ESM::SavedGame& profile) const
{
    std::ostringstream stream;

    // The profile description is user-supplied, so we need to escape the path
    Utf8Stream description(profile.mDescription);
    while (!description.eof())
    {
        auto c = description.consume();
        if (c <= 0x7F && std::isalnum(c)) // Ignore multibyte characters and non alphanumeric characters
            stream << static_cast<char>(c);
        else
            stream << '_';
    }

    const std::string ext = ".omwsave";
    std::filesystem::path path = mPath / (stream.str() + ext);

    // Append an index if necessary to ensure a unique file
    int i = 0;
    while (std::filesystem::exists(path) || std::filesystem::exists(ESM::SaveRecovery::backupPath(path)))
    {
        const std::string test = stream.str() + " - " + std::to_string(++i);
        path = mPath / (test + ext);
    }

    return path;
}

void MWState::Character::addSlot(const ESM::SavedGame& profile)
{
    createSlot(profile, getNewSlotPath(profile));
}

MWState::Character::Character(const std::filesystem::path& saves, const std::string& game)
    : mPath(saves)
{
    if (!std::filesystem::is_directory(mPath))
    {
        std::filesystem::create_directories(mPath);
    }
    else
    {
        for (const auto& iter : std::filesystem::directory_iterator(mPath))
        {
            try
            {
                // An interrupted atomic write can leave a complete but uncommitted slot.
                if (!iter.is_regular_file() || isTemporarySave(iter.path().filename().u8string()))
                    continue;
                addSlot(iter, game);
            }
            catch (const std::exception& e)
            {
                Log(Debug::Warning) << "Failed to add slot for game \"" << game << "\" save " << iter << ": "
                                    << e.what();
            }
        }

        // A bad SAVE header must not make the last good copy unreachable from the menu.
        std::error_code ec;
        for (const auto& backup : std::filesystem::directory_iterator(mPath / ".recovery", ec))
        {
            const auto primary = mPath / backup.path().filename();
            if (!backup.is_regular_file(ec) || isTemporarySave(backup.path().filename().u8string())
                || std::ranges::any_of(mSlots, [&](const Slot& s) { return s.mPath == primary; }))
                continue;
            try
            {
                const auto size = mSlots.size();
                addSlot(backup.path(), game);
                if (size != mSlots.size())
                {
                    mSlots.back().mPath = primary;
                    mSlots.back().mProtected = true;
                }
            }
            catch (const std::exception& e)
            {
                Log(Debug::Warning) << "Cannot read backup profile " << backup.path() << ": " << e.what();
            }
        }
        std::sort(mSlots.begin(), mSlots.end());
    }
}

void MWState::Character::cleanup()
{
    if (mSlots.empty())
    {
        // All slots are gone, no need to keep the empty directory
        if (std::filesystem::is_directory(mPath))
        {
            removeEmptyRecoveryDirs(mPath);
            // Extra safety check to make sure the directory is empty (e.g. slots failed to parse header)
            std::filesystem::directory_iterator it(mPath);
            if (it == std::filesystem::directory_iterator())
                std::filesystem::remove_all(mPath);
        }
    }
}

const MWState::Slot* MWState::Character::createSlot(const ESM::SavedGame& profile)
{
    return createSlot(profile, getNewSlotPath(profile));
}

const MWState::Slot* MWState::Character::createSlot(const ESM::SavedGame& profile, std::filesystem::path path)
{
    Slot slot;
    slot.mPath = std::move(path);
    slot.mProfile = profile;
    slot.mTimeStamp = std::filesystem::file_time_type::clock::now();

    mSlots.push_back(std::move(slot));

    return &mSlots.back();
}

void MWState::Character::deleteSlot(const Slot* slot)
{
    std::ptrdiff_t index = slot - mSlots.data();

    if (index < 0 || static_cast<std::size_t>(index) >= mSlots.size())
    {
        // sanity check; not entirely reliable
        throw std::logic_error("slot not found");
    }

    std::error_code ec;
    std::filesystem::remove(slot->mPath, ec);
    if (ec)
        throw std::filesystem::filesystem_error("Failed to remove save slot", slot->mPath, ec);
    // Explicit deletion owns both generations of this slot. Never scan or erase other saves.
    std::filesystem::remove(ESM::SaveRecovery::backupPath(slot->mPath), ec);
    std::filesystem::remove(ESM::SaveRecovery::protectionPath(slot->mPath), ec);
    removeEmptyRecoveryDirs(mPath);

    mSlots.erase(mSlots.begin() + index);
}

const MWState::Slot* MWState::Character::updateSlot(const Slot* slot, const ESM::SavedGame& profile)
{
    std::ptrdiff_t index = slot - mSlots.data();

    if (index < 0 || static_cast<std::size_t>(index) >= mSlots.size())
    {
        // sanity check; not entirely reliable
        throw std::logic_error("slot not found");
    }

    Slot newSlot = *slot;
    newSlot.mProfile = profile;
    newSlot.mTimeStamp = std::filesystem::file_time_type::clock::now();

    mSlots.erase(mSlots.begin() + index);

    mSlots.push_back(std::move(newSlot));

    return &mSlots.back();
}

MWState::Character::SlotIterator MWState::Character::begin() const
{
    return mSlots.rbegin();
}

MWState::Character::SlotIterator MWState::Character::end() const
{
    return mSlots.rend();
}

const ESM::SavedGame& MWState::Character::getSignature() const
{
    if (mSlots.empty())
        throw std::logic_error("character signature not available");

    const auto tiePlayerLevelAndTimeStamp
        = [](const Slot& v) { return std::tie(v.mProfile.mPlayerLevel, v.mTimeStamp); };

    const auto lessByPlayerLevelAndTimeStamp
        = [&](const Slot& l, const Slot& r) { return tiePlayerLevelAndTimeStamp(l) < tiePlayerLevelAndTimeStamp(r); };

    return std::max_element(mSlots.begin(), mSlots.end(), lessByPlayerLevelAndTimeStamp)->mProfile;
}

const std::filesystem::path& MWState::Character::getPath() const
{
    return mPath;
}
