#include <rosbagx/bag_reader.hpp>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <string>

namespace {

struct PointField {
    std::uint32_t offset = 0;
    std::uint8_t datatype = 0;
    std::uint32_t count = 0;
};

std::size_t datatype_size(std::uint8_t datatype) {
    switch (datatype) {
        case 1:  // INT8
        case 2:  // UINT8
            return 1;
        case 3:  // INT16
        case 4:  // UINT16
            return 2;
        case 5:  // INT32
        case 6:  // UINT32
        case 7:  // FLOAT32
            return 4;
        case 8:  // FLOAT64
            return 8;
        default:
            throw rosbagx::Error("unsupported PointField datatype " +
                                 std::to_string(datatype));
    }
}

std::uint64_t load_unsigned(const std::uint8_t* data, std::size_t size,
                            bool big_endian) {
    std::uint64_t value = 0;
    for (std::size_t i = 0; i < size; ++i) {
        const std::size_t source = big_endian ? size - i - 1 : i;
        value |= static_cast<std::uint64_t>(data[source]) << (i * 8U);
    }
    return value;
}

std::int64_t as_signed(std::uint64_t value, std::size_t size) {
    if (size == 8) {
        std::int64_t result = 0;
        std::memcpy(&result, &value, sizeof(result));
        return result;
    }
    const unsigned bits = static_cast<unsigned>(size * 8);
    if ((value & (std::uint64_t{1} << (bits - 1U))) == 0) {
        return static_cast<std::int64_t>(value);
    }
    const std::uint64_t mask = (std::uint64_t{1} << bits) - 1U;
    return -static_cast<std::int64_t>(((~value) + 1U) & mask);
}

double read_point_field(const std::uint8_t* point, const PointField& field,
                        bool big_endian) {
    const std::size_t size = datatype_size(field.datatype);
    const std::uint64_t raw = load_unsigned(point + field.offset, size, big_endian);
    switch (field.datatype) {
        case 1: return static_cast<double>(as_signed(raw, 1));
        case 2: return static_cast<double>(raw);
        case 3: return static_cast<double>(as_signed(raw, 2));
        case 4: return static_cast<double>(raw);
        case 5: return static_cast<double>(as_signed(raw, 4));
        case 6: return static_cast<double>(raw);
        case 7: {
            const std::uint32_t bits = static_cast<std::uint32_t>(raw);
            float result = 0;
            std::memcpy(&result, &bits, sizeof(result));
            return result;
        }
        case 8: {
            double result = 0;
            std::memcpy(&result, &raw, sizeof(result));
            return result;
        }
        default: break;
    }
    throw rosbagx::Error("unsupported PointField datatype");
}

PointField find_field(const rosbagx::DynamicValue& message,
                      const std::string& requested_name) {
    const auto& fields = message.at("fields").as<rosbagx::DynamicValue::Array>();
    for (const rosbagx::DynamicValue& field : fields) {
        if (field.at("name").as<std::string>() == requested_name) {
            return PointField{
                field.at("offset").number<std::uint32_t>(),
                field.at("datatype").number<std::uint8_t>(),
                field.at("count").number<std::uint32_t>()};
        }
    }
    throw rosbagx::Error("PointCloud2 field not found: " + requested_name);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2 || argc > 4) {
        std::cerr << "usage: example_read_pointcloud2 <bag> "
                     "[topic=/points_raw] [max_points=5]\n";
        return 2;
    }

    const std::string bag_path = argv[1];
    const std::string topic = argc >= 3 ? argv[2] : "/points_raw";
    const std::size_t max_points = argc >= 4 ? std::stoull(argv[3]) : 5;

    try {
        rosbagx::BagReader bag(bag_path);
        rosbagx::MessageFilter filter;
        filter.topics = {topic};
        bool found_message = false;

        bag.for_each_message(filter, [&](const rosbagx::MessageView& message) {
            if (message.datatype() != "sensor_msgs/PointCloud2") {
                throw rosbagx::Error("topic is not sensor_msgs/PointCloud2: " +
                                     message.datatype());
            }
            const auto value = message.decode();

            const std::uint32_t width = value.at("width").number<std::uint32_t>();
            const std::uint32_t height = value.at("height").number<std::uint32_t>();
            const std::uint32_t point_step =
                value.at("point_step").number<std::uint32_t>();
            const std::uint32_t row_step = value.at("row_step").number<std::uint32_t>();
            const bool big_endian = value.at("is_bigendian").as<bool>();
            const auto& data = value.at("data").as<rosbagx::DynamicValue::Bytes>();
            const PointField x = find_field(value, "x");
            const PointField y = find_field(value, "y");
            const PointField z = find_field(value, "z");

            if (x.count == 0 || y.count == 0 || z.count == 0 || point_step == 0) {
                throw rosbagx::Error("invalid PointCloud2 XYZ fields or point_step");
            }
            for (const PointField* field : {&x, &y, &z}) {
                if (field->offset + datatype_size(field->datatype) > point_step) {
                    throw rosbagx::Error("PointCloud2 field extends past point_step");
                }
            }
            const std::uint64_t required_size =
                static_cast<std::uint64_t>(row_step) * height;
            if (required_size > data.size()) {
                throw rosbagx::Error("PointCloud2 data is shorter than row_step * height");
            }

            const auto& stamp = value.at_path("header.stamp").as<rosbagx::Timestamp>();
            const auto& frame = value.at_path("header.frame_id").as<std::string>();
            std::cout << "stamp=" << stamp.sec << '.' << std::setw(9)
                      << std::setfill('0') << stamp.nsec << std::setfill(' ')
                      << " frame_id=\"" << frame << "\" width=" << width
                      << " height=" << height << " point_step=" << point_step
                      << " points=" << static_cast<std::uint64_t>(width) * height
                      << '\n';

            std::size_t printed = 0;
            std::cout << std::fixed << std::setprecision(6);
            for (std::uint32_t row = 0; row < height && printed < max_points; ++row) {
                for (std::uint32_t column = 0;
                     column < width && printed < max_points; ++column) {
                    const std::size_t offset =
                        static_cast<std::size_t>(row) * row_step +
                        static_cast<std::size_t>(column) * point_step;
                    if (offset + point_step > data.size()) {
                        throw rosbagx::Error("PointCloud2 point extends past data");
                    }
                    const std::uint8_t* point = data.data() + offset;
                    std::cout << "  [" << printed << "] xyz = ["
                              << read_point_field(point, x, big_endian) << ", "
                              << read_point_field(point, y, big_endian) << ", "
                              << read_point_field(point, z, big_endian) << "]\n";
                    ++printed;
                }
            }
            found_message = true;
            return false;  // This example reads the first PointCloud2 message.
        });

        if (!found_message) {
            std::cerr << "no messages found on topic " << topic << '\n';
            return 1;
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "example_read_pointcloud2: " << error.what() << '\n';
        return 1;
    }
}
