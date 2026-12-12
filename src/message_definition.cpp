#include "rosbagx/message_definition.hpp"

#include "internal.hpp"
#include "ros2_types.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <type_traits>
#include <unordered_map>
#include <utility>

namespace rosbagx {
namespace {

constexpr std::size_t kMaxArrayElements = 10000000;
constexpr std::size_t kMaxDecodeDepth = 128;

std::string trim(std::string value) {
    const auto first = std::find_if_not(value.begin(), value.end(), [](unsigned char c) {
        return std::isspace(c) != 0;
    });
    const auto last = std::find_if_not(value.rbegin(), value.rend(), [](unsigned char c) {
        return std::isspace(c) != 0;
    }).base();
    if (first >= last) {
        return {};
    }
    return std::string(first, last);
}

std::string package_of(const std::string& type_name) {
    const auto slash = type_name.find('/');
    return slash == std::string::npos ? std::string{} : type_name.substr(0, slash);
}

PrimitiveType primitive_type(const std::string& name) {
    static const std::unordered_map<std::string, PrimitiveType> types = {
        {"bool", PrimitiveType::Bool},       {"byte", PrimitiveType::Int8},
        {"int8", PrimitiveType::Int8},       {"char", PrimitiveType::UInt8},
        {"uint8", PrimitiveType::UInt8},     {"int16", PrimitiveType::Int16},
        {"uint16", PrimitiveType::UInt16},   {"int32", PrimitiveType::Int32},
        {"uint32", PrimitiveType::UInt32},   {"int64", PrimitiveType::Int64},
        {"uint64", PrimitiveType::UInt64},   {"float32", PrimitiveType::Float32},
        {"float64", PrimitiveType::Float64}, {"string", PrimitiveType::String},
        {"time", PrimitiveType::Time},       {"duration", PrimitiveType::Duration},
    };
    const auto found = types.find(name);
    return found == types.end() ? PrimitiveType::None : found->second;
}

FieldSchema parse_field(std::string line, const std::string& owner_type, bool cdr) {
    const auto comment = line.find('#');
    if (comment != std::string::npos) {
        line.erase(comment);
    }
    line = trim(std::move(line));

    const auto whitespace = line.find_first_of(" \t");
    if (whitespace == std::string::npos) {
        throw Error("invalid message field in " + owner_type + ": " + line);
    }
    std::string type = line.substr(0, whitespace);
    std::string name = trim(line.substr(whitespace + 1));
    const auto name_end = name.find_first_of(" \t");
    if (name_end != std::string::npos) {
        name.erase(name_end);
    }
    if (name.empty()) {
        throw Error("message field has no name in " + owner_type);
    }

    FieldSchema field;
    field.name = std::move(name);
    field.declared_type = type;
    const auto bracket = type.find('[');
    if (bracket != std::string::npos) {
        if (type.back() != ']') {
            throw Error("invalid array type in " + owner_type + ": " + type);
        }
        field.is_array = true;
        const std::string length = type.substr(bracket + 1, type.size() - bracket - 2);
        type.erase(bracket);
        if (!length.empty() && length.rfind("<=", 0) != 0) {
            field.is_fixed_array = true;
            try {
                const unsigned long long parsed = std::stoull(length);
                if (parsed > kMaxArrayElements) {
                    throw Error("fixed array is too large in " + owner_type);
                }
                field.array_size = static_cast<std::size_t>(parsed);
            } catch (const std::invalid_argument&) {
                throw Error("invalid fixed array length in " + owner_type);
            } catch (const std::out_of_range&) {
                throw Error("fixed array length is too large in " + owner_type);
            }
        }
    }

    if (cdr) {
        type = detail::short_type(type);
        if (type == "builtin_interfaces/Time") type = "time";
        if (type == "builtin_interfaces/Duration") type = "duration";
        if (type == "byte") type = "uint8";
        if (type.rfind("string<=", 0) == 0) type = "string";
    }
    field.primitive = primitive_type(type);
    if (field.primitive != PrimitiveType::None) {
        field.type_name = type;
    } else if (type == "Header") {
        field.type_name = "std_msgs/Header";
    } else if (type.find('/') != std::string::npos) {
        field.type_name = type;
    } else {
        const std::string package = package_of(owner_type);
        field.type_name = package.empty() ? type : package + "/" + type;
    }
    return field;
}

class Cursor {
public:
    Cursor(const std::uint8_t* data, std::size_t size, bool cdr) : data_(data), size_(size), cdr_(cdr) {
        if (!cdr_) return;
        require(4, "CDR encapsulation");
        if (data[0] != 0 || data[1] > 1) throw Error("expected uncompressed plain CDR1 data");
        big_endian_ = data[1] == 0;
        // CDR alignment starts immediately after the encapsulation header.
        data_ += 4;
        size_ -= 4;
    }

    std::size_t remaining() const noexcept { return size_ - position_; }
    std::size_t position() const noexcept { return position_; }

    std::uint64_t read_unsigned(std::size_t bytes) {
        if (cdr_) {
            const auto padding = (bytes - position_ % bytes) % bytes;
            require(padding, "alignment");
            position_ += padding;
        }
        require(bytes, "numeric value");
        std::uint64_t value = 0;
        for (std::size_t i = 0; i < bytes; ++i) {
            const auto shift = (big_endian_ ? bytes - 1 - i : i) * 8U;
            value |= static_cast<std::uint64_t>(data_[position_ + i]) << shift;
        }
        position_ += bytes;
        return value;
    }

    std::int64_t read_signed(std::size_t bytes) {
        const std::uint64_t raw = read_unsigned(bytes);
        if (bytes == 8) {
            std::int64_t value = 0;
            std::memcpy(&value, &raw, sizeof(value));
            return value;
        }
        const unsigned bits = static_cast<unsigned>(bytes * 8);
        if ((raw & (std::uint64_t{1} << (bits - 1U))) == 0) {
            return static_cast<std::int64_t>(raw);
        }
        const std::uint64_t magnitude = ((~raw) + 1U) & ((std::uint64_t{1} << bits) - 1U);
        return -static_cast<std::int64_t>(magnitude);
    }

    float read_float32() {
        const std::uint32_t raw = static_cast<std::uint32_t>(read_unsigned(4));
        float value = 0;
        std::memcpy(&value, &raw, sizeof(value));
        return value;
    }

    double read_float64() {
        const std::uint64_t raw = read_unsigned(8);
        double value = 0;
        std::memcpy(&value, &raw, sizeof(value));
        return value;
    }

    std::string read_string() {
        const std::uint32_t length = static_cast<std::uint32_t>(read_unsigned(4));
        require(length, "string");
        std::string value(reinterpret_cast<const char*>(data_ + position_), length);
        position_ += length;
        if (cdr_) {
            if (value.empty() || value.back() != '\0') throw Error("missing CDR string terminator");
            value.pop_back();
        }
        return value;
    }

    DynamicValue::Bytes read_bytes(std::size_t size) {
        require(size, "byte array");
        DynamicValue::Bytes value(data_ + position_, data_ + position_ + size);
        position_ += size;
        return value;
    }

private:
    void require(std::size_t size, const char* what) const {
        if (size > remaining()) {
            throw Error(std::string("serialized message ended while reading ") + what,
                        position_);
        }
    }

    const std::uint8_t* data_;
    std::size_t size_;
    std::size_t position_ = 0;
    bool cdr_;
    bool big_endian_ = false;
};

void append_indent(std::ostringstream& output, bool pretty, int depth) {
    if (pretty) {
        output << '\n' << std::string(static_cast<std::size_t>(depth) * 2, ' ');
    }
}

void append_escaped(std::ostringstream& output, const std::string& value) {
    output << '"';
    for (const unsigned char c : value) {
        switch (c) {
            case '"': output << "\\\""; break;
            case '\\': output << "\\\\"; break;
            case '\b': output << "\\b"; break;
            case '\f': output << "\\f"; break;
            case '\n': output << "\\n"; break;
            case '\r': output << "\\r"; break;
            case '\t': output << "\\t"; break;
            default:
                if (c < 0x20) {
                    output << "\\u" << std::hex << std::setw(4) << std::setfill('0')
                           << static_cast<int>(c) << std::dec << std::setfill(' ');
                } else {
                    output << static_cast<char>(c);
                }
        }
    }
    output << '"';
}

void append_json(std::ostringstream& output, const DynamicValue& value,
                 bool pretty, int depth) {
    std::visit(
        [&](const auto& item) {
            using T = std::decay_t<decltype(item)>;
            if constexpr (std::is_same_v<T, bool>) {
                output << (item ? "true" : "false");
            } else if constexpr (std::is_same_v<T, std::int64_t> ||
                                 std::is_same_v<T, std::uint64_t>) {
                output << item;
            } else if constexpr (std::is_same_v<T, double>) {
                output << std::setprecision(17) << item;
            } else if constexpr (std::is_same_v<T, std::string>) {
                append_escaped(output, item);
            } else if constexpr (std::is_same_v<T, Timestamp>) {
                output << "{\"sec\":" << item.sec << ",\"nsec\":" << item.nsec << '}';
            } else if constexpr (std::is_same_v<T, Duration>) {
                output << "{\"sec\":" << item.sec << ",\"nsec\":" << item.nsec << '}';
            } else if constexpr (std::is_same_v<T, DynamicValue::Bytes>) {
                output << '[';
                for (std::size_t i = 0; i < item.size(); ++i) {
                    if (i != 0) output << ',';
                    output << static_cast<unsigned>(item[i]);
                }
                output << ']';
            } else if constexpr (std::is_same_v<T, DynamicValue::Array>) {
                output << '[';
                for (std::size_t i = 0; i < item.size(); ++i) {
                    if (i != 0) output << ',';
                    append_indent(output, pretty, depth + 1);
                    append_json(output, item[i], pretty, depth + 1);
                }
                if (!item.empty()) append_indent(output, pretty, depth);
                output << ']';
            } else if constexpr (std::is_same_v<T, DynamicValue::Object>) {
                output << '{';
                std::size_t index = 0;
                for (const auto& field : item) {
                    if (index++ != 0) output << ',';
                    append_indent(output, pretty, depth + 1);
                    append_escaped(output, field.first);
                    output << (pretty ? ": " : ":");
                    append_json(output, field.second, pretty, depth + 1);
                }
                if (!item.empty()) append_indent(output, pretty, depth);
                output << '}';
            }
        },
        value.storage());
}

}  // namespace

struct MessageDecoder::Impl {
    explicit Impl(const ConnectionInfo& connection) : root_type(connection.datatype) {
        if (root_type.empty()) {
            throw Error("connection has no datatype");
        }
        cdr = connection.serialization_format == "cdr";
        if (!cdr && connection.serialization_format != "ros1")
            throw Error("unsupported serialization: " + connection.serialization_format);
        if (cdr) root_type = detail::short_type(root_type);
        parse(connection.message_definition);
    }

    void parse(const std::string& definition) {
        std::map<std::string, std::vector<std::string>> sections;
        std::string current_type = root_type;
        std::istringstream input(definition);
        std::string line;
        while (std::getline(input, line)) {
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }
            const std::string stripped = trim(line);
            if (stripped.rfind("MSG:", 0) == 0) {
                current_type = trim(stripped.substr(4));
                if (cdr) current_type = detail::short_type(current_type);
                if (current_type.empty()) {
                    throw Error("empty MSG section in definition for " + root_type);
                }
                continue;
            }
            if (!stripped.empty() &&
                stripped.find_first_not_of('=') == std::string::npos) {
                continue;
            }
            sections[current_type].push_back(std::move(line));
        }

        std::vector<std::string> pending{root_type};
        while (!pending.empty()) {
            const auto type = pending.back();
            pending.pop_back();
            if (schemas.count(type)) continue;
            if (cdr && !sections.count(type)) {
                const auto builtin = detail::ros2_types.find(type);
                if (builtin != detail::ros2_types.end()) {
                    std::istringstream fields(builtin->second);
                    while (std::getline(fields, line)) sections[type].push_back(line);
                }
            }
            if (!sections.count(type)) throw Error("missing message definition for " + type);
            MessageSchema schema;
            schema.type_name = type;
            for (std::string field_line : sections.at(type)) {
                field_line = trim(std::move(field_line));
                if (field_line.empty() || field_line.front() == '#') {
                    continue;
                }
                // Constants have no wire data. ROS 2 bounds such as uint8[<=8] do.
                const auto eq = field_line.find('=');
                if (eq < field_line.find('#') && (eq == 0 || field_line[eq - 1] != '<')) continue;
                auto field = parse_field(std::move(field_line), type, cdr);
                if (field.primitive == PrimitiveType::None) pending.push_back(field.type_name);
                schema.fields.push_back(std::move(field));
            }
            schemas.emplace(type, std::move(schema));
        }
    }

    DynamicValue decode_primitive(PrimitiveType primitive, Cursor& cursor) const {
        switch (primitive) {
            case PrimitiveType::Bool:
                return DynamicValue(cursor.read_unsigned(1) != 0);
            case PrimitiveType::Int8:
                return DynamicValue(cursor.read_signed(1));
            case PrimitiveType::UInt8:
                return DynamicValue(cursor.read_unsigned(1));
            case PrimitiveType::Int16:
                return DynamicValue(cursor.read_signed(2));
            case PrimitiveType::UInt16:
                return DynamicValue(cursor.read_unsigned(2));
            case PrimitiveType::Int32:
                return DynamicValue(cursor.read_signed(4));
            case PrimitiveType::UInt32:
                return DynamicValue(cursor.read_unsigned(4));
            case PrimitiveType::Int64:
                return DynamicValue(cursor.read_signed(8));
            case PrimitiveType::UInt64:
                return DynamicValue(cursor.read_unsigned(8));
            case PrimitiveType::Float32:
                return DynamicValue(static_cast<double>(cursor.read_float32()));
            case PrimitiveType::Float64:
                return DynamicValue(cursor.read_float64());
            case PrimitiveType::String:
                return DynamicValue(cursor.read_string());
            case PrimitiveType::Time: {
                const auto seconds = static_cast<std::uint32_t>(cursor.read_unsigned(4));
                if (cdr && seconds > INT32_MAX) throw Error("negative ROS 2 time is not supported");
                return DynamicValue(Timestamp{seconds, static_cast<std::uint32_t>(cursor.read_unsigned(4))});
            }
            case PrimitiveType::Duration:
                return DynamicValue(Duration{
                    static_cast<std::int32_t>(cursor.read_signed(4)),
                    static_cast<std::int32_t>(cursor.read_signed(4))});
            case PrimitiveType::None:
                break;
        }
        throw Error("attempted to decode a non-primitive as a primitive");
    }

    DynamicValue decode_field_value(const FieldSchema& field, Cursor& cursor,
                                    std::size_t depth) const {
        if (field.primitive != PrimitiveType::None) {
            return decode_primitive(field.primitive, cursor);
        }
        const auto nested = schemas.find(field.type_name);
        if (nested == schemas.end()) {
            throw Error("unknown nested message type: " + field.type_name);
        }
        return decode_schema(nested->second, cursor, depth + 1);
    }

    DynamicValue decode_field(const FieldSchema& field, Cursor& cursor,
                              std::size_t depth) const {
        if (!field.is_array) {
            return decode_field_value(field, cursor, depth);
        }
        const std::size_t count = field.is_fixed_array
                                      ? field.array_size
                                      : static_cast<std::size_t>(cursor.read_unsigned(4));
        if (count > kMaxArrayElements) {
            throw Error("serialized array exceeds safety limit: " + field.name,
                        cursor.position());
        }

        if (field.primitive == PrimitiveType::UInt8) {
            return DynamicValue(cursor.read_bytes(count));
        }

        DynamicValue::Array result;
        result.reserve(count);
        for (std::size_t i = 0; i < count; ++i) {
            result.push_back(decode_field_value(field, cursor, depth));
        }
        return DynamicValue(std::move(result));
    }

    DynamicValue decode_schema(const MessageSchema& schema, Cursor& cursor,
                               std::size_t depth) const {
        if (depth > kMaxDecodeDepth) {
            throw Error("message nesting exceeds safety limit");
        }
        DynamicValue::Object result;
        for (const FieldSchema& field : schema.fields) {
            result.emplace(field.name, decode_field(field, cursor, depth));
        }
        return DynamicValue(std::move(result));
    }

    bool cdr = false;
    std::string root_type;
    std::map<std::string, MessageSchema> schemas;
};

MessageDecoder::MessageDecoder(const ConnectionInfo& connection)
    : impl_(std::make_unique<Impl>(connection)) {}

MessageDecoder::~MessageDecoder() = default;
MessageDecoder::MessageDecoder(MessageDecoder&&) noexcept = default;
MessageDecoder& MessageDecoder::operator=(MessageDecoder&&) noexcept = default;

const MessageSchema& MessageDecoder::root_schema() const {
    return impl_->schemas.at(impl_->root_type);
}

const MessageSchema& MessageDecoder::schema(const std::string& type_name) const {
    const auto it = impl_->schemas.find(type_name);
    if (it == impl_->schemas.end()) throw Error("unknown message type: " + type_name);
    return it->second;
}

DynamicValue MessageDecoder::decode(const std::uint8_t* data, std::size_t size) const {
    if (data == nullptr && size != 0) {
        throw Error("message data pointer is null");
    }
    Cursor cursor(data, size, impl_->cdr);
    DynamicValue result = impl_->decode_schema(root_schema(), cursor, 0);
    // The two low encapsulation option bits can describe trailing transport padding.
    const auto padding = impl_->cdr ? data[3] & 3U : 0;
    if (cursor.remaining() != 0 && cursor.remaining() != padding) {
        throw Error("serialized message has " + std::to_string(cursor.remaining()) +
                        " trailing bytes",
                    cursor.position());
    }
    return result;
}

std::string to_json(const DynamicValue& value, bool pretty) {
    std::ostringstream output;
    append_json(output, value, pretty, 0);
    return output.str();
}

}  // namespace rosbagx
