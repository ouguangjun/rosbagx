#pragma once

#include "rosbagx/error.hpp"

#include <cstdint>
#include <limits>
#include <map>
#include <string>
#include <utility>
#include <variant>
#include <vector>
#include <type_traits>

namespace rosbagx {

struct Timestamp {
    std::uint32_t sec = 0;
    std::uint32_t nsec = 0;

    double seconds() const noexcept {
        return static_cast<double>(sec) + static_cast<double>(nsec) * 1e-9;
    }

    std::uint64_t nanoseconds() const noexcept {
        return static_cast<std::uint64_t>(sec) * 1000000000ULL + nsec;
    }
};

struct Duration {
    std::int32_t sec = 0;
    std::int32_t nsec = 0;
};

class DynamicValue {
public:
    using Bytes = std::vector<std::uint8_t>;
    using Array = std::vector<DynamicValue>;
    using Object = std::map<std::string, DynamicValue>;
    using Storage = std::variant<bool, std::int64_t, std::uint64_t, double,
                                 std::string, Timestamp, Duration, Bytes, Array, Object>;

    template <typename T>
    explicit DynamicValue(T value) : value_(std::move(value)) {}

    const Storage& storage() const noexcept { return value_; }

    const DynamicValue& at(const std::string& name) const {
        const auto* object = std::get_if<Object>(&value_);
        if (!object) {
            throw Error("dynamic value is not an object");
        }
        const auto it = object->find(name);
        if (it == object->end()) {
            throw Error("message field not found: " + name);
        }
        return it->second;
    }

    const DynamicValue& at_path(const std::string& path) const {
        const DynamicValue* current = this;
        std::size_t begin = 0;
        while (begin < path.size()) {
            const std::size_t dot = path.find('.', begin);
            current = &current->at(path.substr(
                begin, dot == std::string::npos ? std::string::npos : dot - begin));
            if (dot == std::string::npos) {
                return *current;
            }
            begin = dot + 1;
        }
        if (path.empty()) {
            return *this;
        }
        throw Error("invalid empty field in path: " + path);
    }

    template <typename T>
    const T& as() const {
        const auto* result = std::get_if<T>(&value_);
        if (!result) {
            throw Error("dynamic value has a different type");
        }
        return *result;
    }

    template <typename T,
              typename = std::enable_if_t<std::is_arithmetic<T>::value>>
    T number() const {
        if (const auto* value = std::get_if<std::int64_t>(&value_)) {
            if constexpr (std::is_floating_point<T>::value) {
                return static_cast<T>(*value);
            } else if constexpr (std::is_signed<T>::value) {
                if (*value < static_cast<std::int64_t>(std::numeric_limits<T>::lowest()) ||
                    *value > static_cast<std::int64_t>(std::numeric_limits<T>::max())) {
                    throw Error("signed numeric field is out of requested type range");
                }
                return static_cast<T>(*value);
            } else {
                if (*value < 0 || static_cast<std::uint64_t>(*value) >
                                      static_cast<std::uint64_t>(std::numeric_limits<T>::max())) {
                    throw Error("signed numeric field is out of requested type range");
                }
                return static_cast<T>(*value);
            }
        }
        if (const auto* value = std::get_if<std::uint64_t>(&value_)) {
            if constexpr (std::is_floating_point<T>::value) {
                return static_cast<T>(*value);
            } else {
                if (*value > static_cast<std::uint64_t>(std::numeric_limits<T>::max())) {
                    throw Error("unsigned numeric field is out of requested type range");
                }
                return static_cast<T>(*value);
            }
        }
        if (const auto* value = std::get_if<double>(&value_)) {
            if constexpr (std::is_floating_point<T>::value) {
                return static_cast<T>(*value);
            }
        }
        if (const auto* value = std::get_if<bool>(&value_)) {
            return static_cast<T>(*value);
        }
        throw Error("dynamic value is not a compatible numeric type");
    }

private:
    Storage value_;
};

std::string to_json(const DynamicValue& value, bool pretty = false);

}  // namespace rosbagx
