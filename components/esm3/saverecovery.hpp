#ifndef OPENMW_COMPONENTS_ESM3_SAVERECOVERY_H
#define OPENMW_COMPONENTS_ESM3_SAVERECOVERY_H

#include "esmreader.hpp"

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>

namespace ESM::SaveRecovery
{
    inline constexpr FormatVersion IndexedVersion = 43;

    // One synchronous save/load operation. Never retain a pointer to a world or slot here.
    class Report
    {
        Report* mPrevious;

    public:
        Report();
        ~Report();
        Report(const Report&) = delete;
        Report& operator=(const Report&) = delete;
        unsigned mDiscarded = 0;
        unsigned mScriptErrors = 0;
    };

    void discard(std::string_view reason);
    void scriptError(std::string_view reason);

    void skipExtension(ESMReader&, NAME);

    // A legacy extension can have several subrecords but no outer size.
    // Rewind only on a recognized start tag, then consume its own named fields.
    // Never eat the following object, inventory or the next extension.
    bool readOptional(ESMReader& reader, NAME first, const auto& decode)
    {
        if (!reader.peekNextSub(first))
            return false;
        const auto start = reader.getContext();
        try
        {
            decode();
            return true;
        }
        catch (const std::runtime_error& error)
        {
            discard(error.what());
            reader.restoreContext(start);
            skipExtension(reader, first);
            return false;
        }
    }

    // A standalone transient has a trustworthy outer boundary even if one
    // of its subrecord headers is damaged. Never use this for CSTA or PLAY.
    bool readTransient(ESMReader& reader, const auto& decode)
    {
        const auto start = reader.getContext();
        try
        {
            decode();
            return true;
        }
        catch (const std::runtime_error& error)
        {
            discard(error.what());
            reader.restoreContext(start);
            reader.skipRecord();
            return false;
        }
    }

    std::uint32_t checksum(std::string_view bytes);
    FormatVersion format(std::string_view data);
    void seal(std::string& data);
    // Verify the exact bytes that the game will consume. Remove only independently
    // delimited extensions whose checksums failed. Never resynchronize by searching for tags.
    void prepare(std::string& data);
    std::string readFile(const std::filesystem::path& path);
    std::filesystem::path backupPath(const std::filesystem::path& slot);
    std::filesystem::path protectionPath(const std::filesystem::path& slot);
}
#endif
