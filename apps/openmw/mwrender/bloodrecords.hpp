#ifndef OPENMW_MWRENDER_BLOODRECORDS_H
#define OPENMW_MWRENDER_BLOODRECORDS_H

#include <components/esm3/saverecovery.hpp>

#include <array>
#include <cstring>

namespace MWRender::BloodRecords
{
    // One independently skippable mark per frame. Never trust a damaged
    // length to locate another entry. The outer Lua string bounds this store.
    constexpr std::size_t HeaderBytes = 16;
    enum Type : std::uint32_t
    {
        Weapon,
        Splat,
        Shoes,
        Pool,
        Decal
    };

    inline void put(std::string& data, std::uint32_t n)
    {
        data.append(reinterpret_cast<const char*>(&n), sizeof(n));
    }

    inline void append(std::string& data, Type type, std::string_view payload)
    {
        put(data, type);
        put(data, static_cast<std::uint32_t>(payload.size()));
        put(data, ~static_cast<std::uint32_t>(payload.size()));
        put(data, ESM::SaveRecovery::checksum(payload) ^ type);
        data += payload;
    }

    // The strictly checked payload decoders are shared with BWB3 and BMD1.
    // Rebuild their section counts only from complete frames, never from input counts.
    inline std::string unpack(std::string_view data, bool actor)
    {
        if (data.size() < 4)
        {
            ESM::SaveRecovery::discard("Truncated blood store header");
            data = {};
        }
        else
            data.remove_prefix(4);
        std::array<std::string, 5> sections;
        std::array<std::uint32_t, 5> counts{};
        while (!data.empty())
        {
            std::array<std::uint32_t, 4> header;
            if (data.size() < HeaderBytes)
            {
                ESM::SaveRecovery::discard("Truncated blood frame header");
                break;
            }
            std::memcpy(header.data(), data.data(), HeaderBytes);
            data.remove_prefix(HeaderBytes);
            auto [type, size, inverse, crc] = header;
            if (size != ~inverse)
            {
                // Both length copies are bounded by the outer string. Only use
                // one of the proposed boundaries if its mark checksum matches.
                const auto matches = [&](std::uint32_t n) {
                    return n <= data.size() && (ESM::SaveRecovery::checksum(data.substr(0, n)) ^ type) == crc;
                };
                ESM::SaveRecovery::discard("Damaged length in blood store");
                if (!matches(size))
                {
                    if (!matches(~inverse))
                        break;
                    size = ~inverse;
                }
            }
            if (size > data.size())
            {
                ESM::SaveRecovery::discard("Truncated blood store");
                break;
            }
            const auto payload = data.substr(0, size);
            data.remove_prefix(size);
            if (type > Decal || (type == Decal) != actor || (ESM::SaveRecovery::checksum(payload) ^ type) != crc)
            {
                ESM::SaveRecovery::discard("Damaged blood mark");
                continue;
            }
            ++counts[type];
            sections[type] += payload;
        }
        std::string result = actor ? "BMD1" : "BWB3";
        for (unsigned i = actor ? Decal : Weapon; i <= (actor ? Decal : Pool); ++i)
        {
            put(result, counts[i]);
            result += sections[i];
        }
        return result;
    }
}

#endif
