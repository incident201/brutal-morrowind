#include "compression.hpp"

#include <lz4.h>

#include <cstddef>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace Misc
{
    std::vector<std::byte> compress(const std::vector<std::byte>& data)
    {
        const std::size_t originalSize = data.size();
        if (originalSize > static_cast<std::size_t>(LZ4_MAX_INPUT_SIZE))
            throw std::runtime_error("Input too large to compress");
        const int bound = LZ4_compressBound(static_cast<int>(originalSize));
        if (bound <= 0)
            throw std::runtime_error("Failed to compute compress bound");
        std::vector<std::byte> result(static_cast<std::size_t>(bound) + sizeof(originalSize));
        const int size = LZ4_compress_default(reinterpret_cast<const char*>(data.data()),
            reinterpret_cast<char*>(result.data()) + sizeof(originalSize), static_cast<int>(originalSize), bound);
        if (size <= 0)
            throw std::runtime_error("Failed to compress");
        std::memcpy(result.data(), &originalSize, sizeof(originalSize));
        result.resize(static_cast<std::size_t>(size) + sizeof(originalSize));
        return result;
    }

    std::vector<std::byte> decompress(const std::vector<std::byte>& data)
    {
        if (data.size() < sizeof(std::size_t))
            throw std::runtime_error("Compressed buffer too small");
        std::size_t originalSize = 0;
        std::memcpy(&originalSize, data.data(), sizeof(originalSize));
        const std::size_t compressedSize = data.size() - sizeof(originalSize);
        if (compressedSize > static_cast<std::size_t>(std::numeric_limits<int>::max()))
            throw std::runtime_error("Compressed payload exceeds LZ4 limit");
        // LZ4 max expansion ratio is ~255x; also cap at INT_MAX (and 256 MiB) to reject corrupt headers before allocating.
        constexpr std::size_t maxDecompressedSize = 256u * 1024u * 1024u;
        const std::size_t maxForInput = compressedSize <= maxDecompressedSize / 256u
            ? std::max<std::size_t>(compressedSize * 256u, 4096u)
            : maxDecompressedSize;
        if (originalSize > std::min<std::size_t>(maxForInput, static_cast<std::size_t>(std::numeric_limits<int>::max())))
            throw std::runtime_error("Decompressed size exceeds safe bound");
        std::vector<std::byte> result(originalSize);
        const int size = LZ4_decompress_safe(reinterpret_cast<const char*>(data.data()) + sizeof(originalSize),
            reinterpret_cast<char*>(result.data()), static_cast<int>(compressedSize),
            static_cast<int>(result.size()));
        if (size < 0)
            throw std::runtime_error("Failed to decompress");
        if (originalSize != static_cast<std::size_t>(size))
            throw std::runtime_error("Size of decompressed data (" + std::to_string(size) + ") doesn't match stored ("
                + std::to_string(originalSize) + ")");
        return result;
    }
}
