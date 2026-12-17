#pragma once
#include <cstddef>
#include <cstdint>
namespace robot::platform::tcp_data {
// Authenticated System RPC, bounded UTF-8 JSON. Does not grant motion or apply a payload.
inline constexpr std::uint32_t kToolCapture = 15;
inline constexpr std::uint32_t kToolCaptureSchema = 1;
inline constexpr std::size_t kToolCaptureMaxBytes = 32768;
}
