#include "saverecovery.hpp"

#include "formatversion.hpp"

#include <components/debug/debuglog.hpp>

#include <zlib.h>

#include <algorithm>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace ESM::SaveRecovery
{
    namespace
    {
        thread_local Report* sReport = nullptr;
        constexpr std::uint32_t sDirectoryVersion = 1;
        constexpr std::size_t sHeader = 16;

        std::uint32_t narrow(std::size_t n)
        {
            if (n > std::numeric_limits<std::uint32_t>::max())
                throw std::runtime_error("Save record too large");
            return static_cast<std::uint32_t>(n);
        }

        void append(std::string& out, std::uint32_t n)
        {
            out.append(reinterpret_cast<const char*>(&n), sizeof(n));
        }

        std::uint32_t read(std::string_view bytes, std::size_t at)
        {
            if (at > bytes.size() || bytes.size() - at < 4)
                throw std::runtime_error("Truncated save header");
            std::uint32_t result;
            std::memcpy(&result, bytes.data() + at, 4);
            return result;
        }

        std::uint32_t pop(std::string_view& bytes)
        {
            const auto v = read(bytes, 0);
            bytes.remove_prefix(4);
            return v;
        }

        void patch(std::string& bytes, std::size_t at, std::uint32_t n)
        {
            std::memcpy(bytes.data() + at, &n, 4);
        }

        std::string_view take(std::string_view& bytes, std::size_t header)
        {
            const auto n = read(bytes, 4);
            if (bytes.size() < header || n > bytes.size() - header)
                throw std::runtime_error("Truncated save record " + std::string(bytes.substr(0, 4)));
            auto result = bytes.substr(0, header + n);
            bytes.remove_prefix(result.size());
            return result;
        }

        struct File
        {
            std::vector<std::string_view> records;
            std::size_t countOffset = 0;
            FormatVersion version = 0;

            explicit File(std::string_view bytes)
            {
                const auto* start = bytes.data();
                unsigned saves = 0, players = 0, globals = 0, cells = 0, lua = 0, weather = 0, keys = 0;
                while (!bytes.empty())
                {
                    const auto record = take(bytes, sHeader);
                    const auto name = record.substr(0, 4);
                    if (name == "BEND")
                        throw std::runtime_error("Unexpected completion record");
                    if (records.empty())
                    {
                        if (name != "TES3")
                            throw std::runtime_error("Missing TES3 save header");
                        auto header = record.substr(sHeader);
                        while (!header.empty())
                        {
                            const auto sub = take(header, 8);
                            if (sub.starts_with("FORM"))
                                version = read(sub, 8);
                            if (sub.starts_with("HEDR") && sub.size() >= 12)
                                countOffset = sub.data() - start + sub.size() - 4;
                        }
                    }
                    else if (name == "TES3")
                        throw std::runtime_error("Duplicate TES3 header");
                    saves += name == "SAVE";
                    players += name == "PLAY";
                    globals += name == "GLOB";
                    cells += name == "CSTA";
                    lua += name == "LUAM";
                    weather += name == "WTHR";
                    keys += name == "KEYS";
                    records.push_back(record);
                }
                if (!countOffset || saves != 1 || players != 1 || !records[1].starts_with("SAVE"))
                    throw std::runtime_error("Missing or duplicate save profile/player");
                if (!globals
                    || (version > MaxLuaScriptPathFormatVersion && (!cells || lua != 1 || weather != 1 || keys != 1)))
                    throw std::runtime_error(
                        "Incomplete world state (cells, globals, scripts, weather or final UI records missing)");
            }
        };

        // A directory entry protects the non-optional spans of one ESM record. Each
        // extension has a separate version, offset, length and checksum. All offsets
        // are relative to the record, never to a particular in-memory object.
        enum Kind : std::uint32_t
        {
            Field = 1,
            Transient,
            VisualScript,
            Blood,
            Pose
        };

        struct Range
        {
            Kind kind;
            std::uint32_t offset;
            std::uint32_t size;
        };

        bool transient(std::string_view tag)
        {
            return tag == "BFRG" || tag == "PROJ" || tag == "MPRJ";
        }

        bool member(std::string_view tag, std::string_view names)
        {
            for (; names.size() >= 4; names.remove_prefix(4))
                if (names.substr(0, 4) == tag)
                    return true;
            return false;
        }

        // Register each group at the same granularity as the fallback. In
        // particular a broken arrow must never take its shield or owner with it.
        std::string_view continuation(std::string_view tag)
        {
            if (tag == "BPRJ")
                return "BPIDBPMT";
            if (tag == "ESPI")
                return "ESPM";
            if (tag == "SPRF")
                return "SPTM";
            if (tag == "RELS")
                return "RMDLRMS_RNUMRDGNRORDRRIDRVCTRTHSRWNDRXFMRVTXRNRMRTAN";
            if (tag == "RMOT")
                return "RVECRANGRBND";
            if (tag == "BWST")
                return "BWDLBWPOBWHNBWMK";
            if (tag == "BDRP")
                return "BDSLBDTM";
            if (tag == "BSBM")
                return "BSBT";
            return {};
        }

        std::vector<Range> ranges(std::string_view record, std::vector<bool>& visualScripts)
        {
            const auto name = record.substr(0, 4);
            if (transient(name))
                return { { Transient, 0, narrow(record.size()) } };
            std::vector<Range> result;
            if (name != "CSTA" && name != "PLAY" && name != "LUAM")
                return result;
            auto rest = record.substr(sHeader);
            bool visual = false;
            while (!rest.empty())
            {
                const auto offset = record.size() - rest.size();
                const auto sub = take(rest, 8);
                const auto tag = sub.substr(0, 4);
                if (name == "LUAM" && tag == "LUAP")
                {
                    const auto path = sub.substr(8);
                    visualScripts.push_back(path == "scripts/brutal_morrowind/effects_global.lua"
                        || path == "scripts/brutal_morrowind/combat_effects.lua"
                        || path == "scripts/brutal_morrowind/ragdoll_local.lua");
                }
                if (tag == "LUAS" && sub.size() == 12)
                {
                    auto id = read(sub, 8);
                    visual = id < visualScripts.size() && visualScripts[id];
                    continue;
                }
                const auto group = continuation(tag);
                const bool script = visual && tag == "LUAD";
                visual = false;
                if (!script && group.empty() && !member(tag, "BFLEBCPSBFFBBSXE"))
                    continue;
                while (!rest.empty() && member(rest.substr(0, 4), group))
                    take(rest, 8);
                result.push_back(
                    { script ? VisualScript : Field, narrow(offset), narrow(record.size() - rest.size() - offset) });
            }
            return result;
        }

        std::uint32_t update(std::uint32_t crc, std::string_view part)
        {
            return static_cast<std::uint32_t>(
                crc32(crc, reinterpret_cast<const Bytef*>(part.data()), narrow(part.size())));
        }

        bool skipLuaValue(std::string_view& fields, unsigned depth)
        {
            if (fields.empty() || depth > 32)
                return false;
            const auto type = static_cast<unsigned char>(fields.front());
            fields.remove_prefix(1);
            if (type & 0x80u)
            {
                const std::size_t total = static_cast<std::size_t>((type & 7u) + 1u)
                    + static_cast<std::size_t>((type >> 3u) & 15u);
                if (total > fields.size())
                    return false;
                fields.remove_prefix(total);
                return true;
            }
            if (type & 0x40u)
            {
                if (fields.size() < 4)
                    return false;
                const std::size_t typeNameSize = static_cast<std::size_t>((type & 63u) + 1u);
                const std::size_t dataSize = pop(fields);
                if (typeNameSize > fields.size() || dataSize > fields.size() - typeNameSize)
                    return false;
                fields.remove_prefix(typeNameSize + dataSize);
                return true;
            }
            if (type & 0x20u)
            {
                const std::size_t size = type & 0x1fu;
                if (size > fields.size())
                    return false;
                fields.remove_prefix(size);
                return true;
            }
            switch (type)
            {
                case 0x00: // NUMBER
                    if (fields.size() < 8)
                        return false;
                    fields.remove_prefix(8);
                    return true;
                case 0x01: // LONG_STRING
                {
                    if (fields.size() < 4)
                        return false;
                    const std::size_t size = pop(fields);
                    if (size > fields.size())
                        return false;
                    fields.remove_prefix(size);
                    return true;
                }
                case 0x02: // BOOLEAN
                    if (fields.size() < 1)
                        return false;
                    fields.remove_prefix(1);
                    return true;
                case 0x03: // TABLE_START
                    if (depth >= 32)
                        return false;
                    while (!fields.empty() && static_cast<unsigned char>(fields.front()) != 0x04u)
                    {
                        if (!skipLuaValue(fields, depth + 1) || !skipLuaValue(fields, depth + 1))
                            return false;
                    }
                    if (fields.empty())
                        return false;
                    fields.remove_prefix(1); // TABLE_END (0x04)
                    return true;
                case 0x10: // VEC2
                case 0x15: // COLOR
                    if (fields.size() < 16)
                        return false;
                    fields.remove_prefix(16);
                    return true;
                case 0x11: // VEC3
                    if (fields.size() < 24)
                        return false;
                    fields.remove_prefix(24);
                    return true;
                case 0x13: // TRANSFORM_Q
                case 0x14: // VEC4
                    if (fields.size() < 32)
                        return false;
                    fields.remove_prefix(32);
                    return true;
                case 0x12: // TRANSFORM_M
                    if (fields.size() < 128)
                        return false;
                    fields.remove_prefix(128);
                    return true;
                default:
                    return false;
            }
        }

        // Parse Lua serialization v0 tables emitted by our three visual scripts,
        // skipping nested tables and standard/custom values with bounded depth.
        // Never search a binary string for a key or a magic number.
        void indexVisual(std::string& dir, std::string_view sub)
        {
            auto fields = sub.substr(8);
            std::vector<Range> blobs;
            if (fields.starts_with(std::string_view("\0\3", 2)))
            {
                fields.remove_prefix(2);
                while (!fields.empty() && static_cast<unsigned char>(fields.front()) != 0x04u)
                {
                    std::string_view key;
                    const auto keyTag = static_cast<unsigned char>(fields.front());
                    if ((keyTag & 0xe0u) == 0x20u)
                    {
                        const std::size_t n = keyTag & 0x1fu;
                        if (fields.size() < n + 1)
                            break;
                        key = fields.substr(1, n);
                        fields.remove_prefix(n + 1);
                    }
                    else if (!skipLuaValue(fields, 1))
                        break;

                    if (fields.empty())
                        break;
                    const auto valueTag = static_cast<unsigned char>(fields.front());
                    if (valueTag == 0x01u && !key.empty())
                    {
                        fields.remove_prefix(1);
                        if (fields.size() < 4)
                            break;
                        const auto size = pop(fields);
                        if (size > fields.size())
                            break;
                        const bool blood = key == "blood" || key == "bloodDecals";
                        if (blood || key == "cutState" || key == "ragdollPose" || key == "headCutPoseData"
                            || key == "torsoPoseData" || key == "limbPoseData" || key == "limbAssembly")
                            blobs.push_back({ blood ? Blood : Pose, narrow(sub.size() - fields.size()), size });
                        fields.remove_prefix(size);
                    }
                    else if (!skipLuaValue(fields, 1))
                        break;
                }
            }
            append(dir, narrow(blobs.size()));
            std::size_t prev = 0;
            std::uint32_t crc = 0;
            for (const auto& blob : blobs)
            {
                crc = update(crc, sub.substr(prev, blob.offset - prev));
                append(dir, blob.kind);
                append(dir, blob.offset);
                append(dir, blob.size);
                append(dir, checksum(sub.substr(blob.offset, blob.size)));
                prev = blob.offset + blob.size;
            }
            append(dir, update(crc, sub.substr(prev)));
        }

        // If a script envelope is damaged we omit the optional LUAD. Otherwise
        // clear only rejected pose strings and let the blood decoder validate
        // individual marks. The enclosing Lua size, keys and flags are protected.
        std::string repairVisual(std::string_view& dir, std::string_view sub, bool damaged)
        {
            const auto count = pop(dir);
            if (dir.size() < 4 || count > (dir.size() - 4) / 16)
                throw std::runtime_error("Invalid visual save index");
            if (!damaged)
            {
                dir.remove_prefix(16 * count + 4);
                return {};
            }
            std::string result;
            std::size_t prev = 0;
            std::uint32_t crc = 0;
            for (std::uint32_t i = 0; i < count; ++i)
            {
                const auto kind = pop(dir);
                const auto offset = pop(dir);
                const auto length = pop(dir);
                const auto expected = pop(dir);
                if (offset < prev + 5 || offset > sub.size() || length > sub.size() - offset)
                    throw std::runtime_error("Invalid visual string boundaries");
                const auto envelope = sub.substr(prev, offset - prev);
                crc = update(crc, envelope);
                const auto blob = sub.substr(offset, length);
                if (checksum(blob) == expected
                    || (kind == Blood && (blob.starts_with("BWB4") || blob.starts_with("BMD2"))))
                {
                    result += envelope;
                    result += blob;
                }
                else
                {
                    result += envelope.substr(0, envelope.size() - 5);
                    result += char(0x20); // Lua empty short string
                }
                prev = offset + length;
            }
            if (pop(dir) != update(crc, sub.substr(prev)))
                return {};
            result += sub.substr(prev);
            patch(result, 4, narrow(result.size() - 8));
            return result;
        }

        void index(std::string& dir, std::string_view record, std::vector<bool>& visualScripts)
        {
            const auto optional = ranges(record, visualScripts);
            append(dir, narrow(record.size()));
            append(dir, narrow(optional.size()));
            std::uint32_t crc = 0;
            std::size_t prev = 0;
            for (const auto& range : optional)
            {
                crc = update(crc, record.substr(prev, range.offset - prev));
                append(dir, range.kind);
                append(dir, 1);
                append(dir, range.offset);
                append(dir, range.size);
                const auto part = record.substr(range.offset, range.size);
                append(dir, checksum(part));
                if (range.kind == VisualScript)
                    indexVisual(dir, part);
                prev = range.offset + range.size;
            }
            append(dir, update(crc, record.substr(prev)));
        }
    }

    void skipExtension(ESMReader& reader, NAME first)
    {
        const auto names = continuation(first.toStringView());
        reader.getSubNameIs(first);
        reader.skipHSub();
        while (reader.hasMoreSubs())
        {
            reader.getSubName();
            if (!member(reader.retSubName().toStringView(), names))
            {
                reader.cacheSubName();
                break;
            }
            reader.skipHSub();
        }
    }

    Report::Report()
        : mPrevious(sReport)
    {
        sReport = this;
    }
    Report::~Report()
    {
        sReport = mPrevious;
    }

    void discard(std::string_view reason)
    {
        if (!sReport || ++sReport->mDiscarded <= 20)
            Log(Debug::Warning) << "Save recovery: " << reason;
    }

    void scriptError(std::string_view reason)
    {
        if (sReport)
            ++sReport->mScriptErrors;
        Log(Debug::Warning) << "Save recovery: " << reason;
    }

    std::uint32_t checksum(std::string_view bytes)
    {
        return update(0, bytes);
    }

    FormatVersion format(std::string_view data)
    {
        const auto record = take(data, sHeader);
        if (!record.starts_with("TES3"))
            throw std::runtime_error("Missing TES3 save header");
        auto header = record.substr(sHeader);
        while (!header.empty())
        {
            const auto field = take(header, 8);
            if (field.starts_with("FORM"))
                return read(field, 8);
        }
        throw std::runtime_error("Save format missing");
    }

    void seal(std::string& data)
    {
        const File file(data);
        if (file.version != CurrentSaveGameFormatVersion)
            throw std::runtime_error("Unexpected format while finalizing save");
        // Header count excludes TES3 but includes BEND. The engine's estimate can
        // include transient objects that disappeared while taking the snapshot.
        patch(data, file.countOffset, narrow(file.records.size()));
        std::string dir;
        append(dir, sDirectoryVersion);
        append(dir, narrow(file.records.size()));
        std::vector<bool> visualScripts;
        for (auto record : file.records)
            index(dir, record, visualScripts);
        // Fixed-position trailer. A damaged projectile or BFRG size cannot
        // hide the directory or trick the reader into consuming the next record.
        append(dir, narrow(dir.size() + 8));
        append(dir, checksum(dir));
        data += "BEND";
        append(data, narrow(dir.size() + 8));
        data.append(8, '\0');
        data += "BSUM";
        append(data, narrow(dir.size()));
        data += dir;
    }

    void prepare(std::string& data)
    {
        if (format(data) < IndexedVersion)
        {
            const File file(data);
            if (read(data, file.countOffset) != file.records.size() - 1)
                Log(Debug::Warning) << "Legacy save record count differs from header estimate";
            return;
        }
        constexpr std::size_t completionHeader = sHeader + 8;
        const auto length = read(data, data.size() - 8);
        if (length < 16 || data.size() < completionHeader || length > data.size() - completionHeader)
            throw std::runtime_error("Missing or damaged save completion record");
        const auto end = data.size() - length - completionHeader;
        const auto footer = std::string_view(data).substr(end);
        auto dir = footer.substr(completionHeader);
        if (!footer.starts_with("BEND") || read(footer, 4) != length + 8 || !footer.substr(sHeader).starts_with("BSUM")
            || read(footer, sHeader + 4) != length || checksum(dir.substr(0, length - 4)) != read(dir, length - 4))
            throw std::runtime_error("Missing or damaged save completion record");
        dir.remove_suffix(8);
        if (pop(dir) != sDirectoryVersion)
            throw std::runtime_error("Unsupported save directory version");
        const auto count = pop(dir);
        std::string repaired;
        std::size_t copied = 0, cursor = 0, dropped = 0;
        for (std::uint32_t index = 0; index < count; ++index)
        {
            const auto recordSize = pop(dir);
            if (recordSize < sHeader || recordSize > end - cursor)
                throw std::runtime_error("Save record length mismatch");
            const auto start = cursor;
            const auto record = std::string_view(data).substr(cursor, recordSize);
            cursor += recordSize;
            const auto n = pop(dir);
            std::size_t prev = 0;
            std::uint32_t crc = 0;
            std::size_t removed = 0;
            for (std::uint32_t i = 0; i < n; ++i)
            {
                const auto kind = pop(dir);
                const auto version = pop(dir);
                const auto offset = pop(dir);
                const auto size = pop(dir);
                const auto expected = pop(dir);
                if (kind == Transient && (n != 1 || offset != 0 || size != record.size()))
                    throw std::runtime_error("Invalid transient save record");
                if ((kind != Transient && offset < sHeader) || offset < prev || offset > record.size()
                    || size > record.size() - offset)
                    throw std::runtime_error("Invalid optional save range");
                crc = update(crc, record.substr(prev, offset - prev));
                const auto part = record.substr(offset, size);
                prev = std::size_t(offset) + size;
                const bool damaged = version != 1 || checksum(part) != expected;
                std::string replacement;
                if (kind == VisualScript)
                    replacement = repairVisual(dir, part, damaged && version == 1);
                if (!damaged)
                    continue;
                discard(std::string("damaged optional data in ") + std::string(record.substr(0, 4)));
                if (kind == Transient)
                {
                    ++dropped;
                    repaired.append(data, copied, start - copied);
                    copied = start + record.size();
                    continue;
                }
                repaired.append(data, copied, start + offset - copied);
                repaired += replacement;
                copied = start + prev;
                removed += size - replacement.size();
            }
            if (pop(dir) != update(crc, record.substr(prev)))
                throw std::runtime_error("Save checksum mismatch in " + std::string(record.substr(0, 4)));
            if (removed)
            {
                repaired.append(data, copied, start + record.size() - copied);
                copied = start + record.size();
                patch(repaired, repaired.size() - (record.size() - removed) + 4,
                    narrow(record.size() - removed - sHeader));
            }
        }
        if (!dir.empty() || cursor != end)
            throw std::runtime_error("Save directory length mismatch");
        if (copied)
        {
            repaired.append(data, copied, end - copied);
            data.swap(repaired);
        }
        else
            data.resize(end);
        const File file(data);
        if (file.records.size() + dropped != count || read(data, file.countOffset) != count)
            throw std::runtime_error("Save directory record count mismatch");
        patch(data, file.countOffset, narrow(file.records.size() - 1));
    }

    std::string readFile(const std::filesystem::path& path)
    {
        std::ifstream in(path, std::ios::binary | std::ios::ate);
        const auto size = in.tellg();
        if (size <= 0 || size > std::numeric_limits<std::uint32_t>::max())
            throw std::runtime_error("Cannot read save or invalid file length");
        std::string result(static_cast<std::size_t>(size), '\0');
        if (!in.seekg(0).read(result.data(), size))
            throw std::runtime_error("Incomplete save read");
        return result;
    }

    std::filesystem::path backupPath(const std::filesystem::path& slot)
    {
        return slot.parent_path() / ".recovery" / slot.filename();
    }

    std::filesystem::path protectionPath(const std::filesystem::path& slot)
    {
        return slot.parent_path() / ".recovery" / "protected" / slot.filename();
    }
}
