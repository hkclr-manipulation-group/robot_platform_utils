#ifndef CUARM_WIRE_CODEC_H
#define CUARM_WIRE_CODEC_H

#include <charconv>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include "cuarm_state.h"

namespace cuarm_wire {
class InvalidPacket : public std::runtime_error {
public:
    explicit InvalidPacket(const char* reason) : std::runtime_error(reason) {}
};

inline void require_count(unsigned count, unsigned maximum) {
    if (count > maximum) throw InvalidPacket("UDP array count exceeds capacity");
}

// Reads complete '#' terminated fields inside the received datagram only.
// Older peers pad packets with zeros; only an entirely zero suffix is allowed.
class Reader {
    std::string_view input_;
public:
    Reader(const char* data, size_t length) : input_(data, length) {
        const auto zero = input_.find('\0');
        if (zero != std::string_view::npos) {
            for (size_t i = zero; i < input_.size(); ++i)
                if (input_[i] != '\0') throw InvalidPacket("UDP embedded NUL");
            input_ = input_.substr(0, zero);
        }
    }
    bool empty() const { return input_.empty(); }
    std::string_view next() {
        const auto end = input_.find('#');
        if (end == std::string_view::npos || end == 0)
            throw InvalidPacket("UDP missing or empty field");
        const auto field = input_.substr(0, end);
        input_.remove_prefix(end + 1);
        return field;
    }
    void finish() const {
        if (!empty()) throw InvalidPacket("UDP unexpected trailing fields");
    }
    template<size_t N> void read(char (&destination)[N]) {
        const auto field = next();
        if (field.size() >= N) throw InvalidPacket("UDP string too long");
        std::memcpy(destination, field.data(), field.size());
        destination[field.size()] = '\0';
    }
    template<typename T> void read(T& destination) {
        if constexpr (std::is_enum_v<T>) {
            std::underlying_type_t<T> value{};
            read(value);
            const auto result = magic_enum::enum_cast<T>(value);
            if (!result) throw InvalidPacket("UDP invalid enum");
            destination = *result;
        } else if constexpr (std::is_same_v<T, bool>) {
            unsigned value{};
            read(value);
            if (value > 1) throw InvalidPacket("UDP invalid boolean");
            destination = value != 0;
        } else if constexpr (std::is_integral_v<T>) {
            const auto field = next();
            T value{};
            const auto result = std::from_chars(field.data(), field.data()+field.size(), value);
            if (result.ec != std::errc{} || result.ptr != field.data()+field.size())
                throw InvalidPacket("UDP invalid or out-of-range integer");
            destination = value;
        } else {
            const auto field = next();
            if (field.size() > 64) throw InvalidPacket("UDP numeric field too long");
            char text[65];
            std::memcpy(text, field.data(), field.size()); text[field.size()] = '\0';
            char* end = nullptr;
            errno = 0;
            const double value = std::strtod(text, &end);
            if (end != text+field.size() || !std::isfinite(value) ||
                std::abs(value) > std::numeric_limits<T>::max())
                throw InvalidPacket("UDP invalid or non-finite number");
            destination = static_cast<T>(value);
        }
    }
};

class Writer {
    char* data_;
    size_t capacity_;
    size_t used_ = 0;
public:
    Writer(char* data, int capacity) : data_(data), capacity_(capacity > 0 ? capacity : 0) {
        if (!data || capacity <= 0) throw std::length_error("UDP invalid output capacity");
        std::memset(data_, 0, capacity_); // Preserve zero-padding for legacy fixed-size senders.
    }
    template<typename... Args> void append(const char* format, Args... args) {
        const int written = std::snprintf(data_+used_, capacity_-used_, format, args...);
        if (written < 0 || static_cast<size_t>(written) >= capacity_-used_) {
            data_[0] = '\0';
            throw std::length_error("UDP serialized packet exceeds capacity");
        }
        used_ += static_cast<size_t>(written);
    }
};

template<typename T> void validate_dimensions(const T& packet) {
    require_count(packet.ArmSize, MAX_ARM_SIZE);
    require_count(packet.GripperSize, MAX_ARM_SIZE);
    for (unsigned a=0; a<packet.ArmSize; ++a)
        require_count(packet.JointSize[a], std::is_same_v<T, PlannerState> ? MAX_MOTOR_SIZE : MAX_JOINT_SIZE);
    for (unsigned g=0; g<packet.GripperSize; ++g)
        require_count(packet.GripperJointSize[g], MAX_JOINT_SIZE);
    if constexpr (std::is_same_v<T, PanelCommand>) {
        require_count(packet.ArmWaypointSize, MAX_WAYPOINTS);
        for (unsigned a=0; a<packet.ArmSize; ++a) {
            const auto* end = static_cast<const char*>(std::memchr(packet.RobotName[a], '\0', MAX_ROBOTNAME_SIZE));
            if (!end || end == packet.RobotName[a] ||
                std::memchr(packet.RobotName[a], '#', end-packet.RobotName[a]))
                throw InvalidPacket("UDP invalid robot name");
        }
    }
}
} // namespace cuarm_wire
#endif
