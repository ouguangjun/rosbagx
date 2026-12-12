#include "internal.hpp"

#include "rosbagx/error.hpp"

#include <bzlib.h>
#include <lz4frame.h>

#include <algorithm>
#include <limits>
#include <string>

namespace rosbagx::detail {
namespace {

void decompress_bz2(const std::vector<std::uint8_t>& input, std::vector<std::uint8_t>& output) {
    if (input.size() > std::numeric_limits<unsigned int>::max() ||
        output.size() > std::numeric_limits<unsigned int>::max()) {
        throw Error("bz2 chunk is too large for the bzip2 API");
    }

    unsigned int output_size = static_cast<unsigned int>(output.size());
    const int result = BZ2_bzBuffToBuffDecompress(
        reinterpret_cast<char*>(output.data()), &output_size,
        const_cast<char*>(reinterpret_cast<const char*>(input.data())),
        static_cast<unsigned int>(input.size()), 0, 0);
    if (result != BZ_OK) {
        throw Error("failed to decompress bz2 chunk, error " +
                    std::to_string(result));
    }
    if (output_size != output.size()) {
        throw Error("bz2 chunk size mismatch: expected " +
                    std::to_string(output.size()) + ", got " +
                    std::to_string(output_size));
    }
}

void decompress_lz4(const std::vector<std::uint8_t>& input, std::vector<std::uint8_t>& output) {
    LZ4F_decompressionContext_t context = nullptr;
    const std::size_t create_result =
        LZ4F_createDecompressionContext(&context, LZ4F_VERSION);
    if (LZ4F_isError(create_result)) {
        throw Error(std::string("failed to create LZ4 context: ") +
                    LZ4F_getErrorName(create_result));
    }

    std::size_t source_offset = 0;
    std::size_t destination_offset = 0;
    std::size_t result = 1;
    while (result != 0) {
        if (source_offset >= input.size()) {
            LZ4F_freeDecompressionContext(context);
            throw Error("truncated ROS LZ4 frame");
        }

        std::size_t source_size = input.size() - source_offset;
        std::size_t destination_size = output.size() - destination_offset;
        result = LZ4F_decompress(
            context, output.data() + destination_offset, &destination_size,
            input.data() + source_offset, &source_size, nullptr);
        if (LZ4F_isError(result)) {
            const std::string error = LZ4F_getErrorName(result);
            LZ4F_freeDecompressionContext(context);
            throw Error("failed to decompress ROS LZ4 chunk: " + error);
        }
        source_offset += source_size;
        destination_offset += destination_size;

        if (destination_offset > output.size() ||
            (destination_size == 0 && source_size == 0 && result != 0)) {
            LZ4F_freeDecompressionContext(context);
            throw Error("invalid ROS LZ4 frame");
        }
    }

    LZ4F_freeDecompressionContext(context);
    if (destination_offset != output.size()) {
        throw Error("LZ4 chunk size mismatch: expected " +
                    std::to_string(output.size()) + ", got " +
                    std::to_string(destination_offset));
    }
}

}  // namespace

void decompress_chunk(const std::string& compression, const std::vector<std::uint8_t>& input,
                      std::vector<std::uint8_t>& output) {
    if (compression == "bz2") {
        return decompress_bz2(input, output);
    }
    if (compression == "lz4") {
        return decompress_lz4(input, output);
    }
    throw Error("unsupported rosbag compression: " + compression);
}

}  // namespace rosbagx::detail
