#pragma once
#include "protocol_v2.h"
#include "platform_crypto.h"
#include <cmath>
#include <cstring>
#include <array>

namespace robot::platform::protocol_udp {
namespace base = protocol_v2;
constexpr std::uint32_t kMagic = 0x32555253; // SRU2, distinct from Legacy and TCP description.
constexpr std::size_t kHeaderSize = 80, kTagSize = 16, kMaxDatagram = 1200;
constexpr std::uint64_t kJointPosition = 1ull << 8, kOperationStatus = 1ull << 9;
constexpr std::uint64_t kFeatures = kJointPosition | kOperationStatus;
constexpr std::uint64_t kCartesianPose = 1ull << 10, kCartesianLine = 1ull << 11, kMixedSpace = 1ull << 12;
constexpr std::uint64_t kMixedFeatures = kFeatures | kCartesianPose | kCartesianLine | kMixedSpace;
constexpr std::uint64_t kJointPositionServo = 1ull << 13;
constexpr std::uint64_t kJointPositionServoVelocityActuator = 1ull << 14;
constexpr std::uint64_t kJointTrajectory = 1ull << 15;
constexpr std::uint64_t kJointVelocityServo = 1ull << 16;
constexpr std::uint64_t kTrajectoryFinalBatch = 1ull << 17;
enum class Kind : std::uint16_t {
    Submit = 1, Query = 2, Status = 3,
    ServoOpen = 4, ServoUpdate = 5, ServoEnd = 6, ServoQuery = 7, ServoStatus = 8, TrajectoryBatch = 9, VelocityOpen = 10, VelocityUpdate = 11
};
enum class Phase : std::uint16_t { Received = 1, Accepted = 2, Running = 3, Succeeded = 4,
    Failed = 5, Superseded = 6, Expired = 7, Unknown = 8 };
enum class Reason : std::uint16_t { None = 0, Invalid = 1, Unsupported = 2, Revision = 3,
    Expired = 4, Ownership = 5, Fault = 6, Capacity = 7, Conflict = 8, NotFound = 9, Planner = 10, SettleTimeout = 11 };
struct Context {
    std::uint16_t client = 0;
    std::uint32_t session = 0, sequence = 0;
    std::uint64_t command = 0, boot_high = 0, boot_low = 0, topology = 0, configuration = 0, issued_us = 0;
    std::uint32_t ttl_ms = 1000;
};
struct Target {
    std::uint32_t component = 0; std::vector<float> radians;
    std::uint16_t type = 1, frame = 0; // 1=Joint, 2=Cartesian pose, 3=Cartesian line; frame 0=model base/configured TCP.
    std::array<float,7> pose{}; // x,y,z in m, then unit quaternion w,x,y,z.
};
struct Command {
    // 0=speed-limited, 1=timed with independent velocity ceiling.
    std::uint16_t timing = 0;
    float velocity_scale = .2f, duration_sec = 0;
    std::vector<Target> targets;
};
struct Status { Phase phase = Phase::Received; Reason reason = Reason::None;
    std::uint32_t execution_sequence = 0; std::uint64_t diagnostics = 0; };
struct ServoOpen {
    std::uint32_t component = 0;
    std::uint32_t period_us = 0;
    std::uint32_t timeout_us = 0;
    bool velocity_mode = false; // derived from wire kind
};
struct ServoUpdate {
    std::uint64_t sample = 0;
    std::uint64_t acquired_us = 0;
    std::uint16_t joint_count = 0;
    std::array<float, base::kMaxJoints> radians{};
};
enum class ServoPhase : std::uint16_t { Unknown, Armed, Tracking, Stopping, Stopped, Fault };
struct ServoStatus {
    ServoPhase phase = ServoPhase::Unknown;
    Reason reason = Reason::None;
    std::uint32_t period_us = 0;
    std::uint32_t timeout_us = 0;
    std::uint64_t received_sample = 0;
    std::uint64_t applied_sample = 0;
};
struct TrajectoryPoint {
    std::uint64_t time_us = 0;
    std::vector<float> position, velocity; // rad, rad/s
};
struct TrajectoryBatch {
    std::uint64_t sequence = 0;
    std::vector<TrajectoryPoint> points;
    bool final = false;
};
struct Packet {
    Kind kind = Kind::Submit;
    Context context; // For servo packets, command is the session-scoped stream ID.
    Command command;
    Status status;
    ServoOpen servo_open;
    ServoUpdate servo_update;
    ServoStatus servo_status;
    TrajectoryBatch trajectory_batch;
};
inline bool isServo(Kind kind) {
    return (kind >= Kind::ServoOpen && kind <= Kind::ServoStatus) ||
        kind == Kind::VelocityOpen || kind == Kind::VelocityUpdate;
}
inline bool validServoTiming(std::uint32_t period_us, std::uint32_t timeout_us) {
    return period_us && timeout_us > period_us && timeout_us <= 5000000;
}
inline bool terminal(Phase p) { return p >= Phase::Succeeded; }
inline bool valid(const Context& c) {
    return c.client && c.session && c.sequence && c.command && (c.boot_high || c.boot_low) &&
        c.topology && c.configuration && c.issued_us && c.ttl_ms && c.ttl_ms <= 5000;
}
inline bool expired(const Context& c, std::uint64_t now) {
    return c.issued_us > now ? c.issued_us - now > 250000 : now - c.issued_us > std::uint64_t(c.ttl_ms) * 1000;
}
inline bool valid(const Command& c) {
    if (c.timing > 1 || !std::isfinite(c.velocity_scale) || c.velocity_scale <= 0 || c.velocity_scale > 1 ||
        !std::isfinite(c.duration_sec) || (c.timing == 0 ? c.duration_sec != 0 : c.duration_sec <= 0) ||
        c.targets.empty() || c.targets.size() > base::kMaxComponents) return false;
    for (std::size_t i = 0; i < c.targets.size(); ++i) {
        const auto& t = c.targets[i];
        if (!t.component || t.type<1 || t.type>3 || t.frame) return false;
        if (t.type==1) {
            if (t.radians.empty() || t.radians.size()>base::kMaxJoints) return false;
            for (float q:t.radians) if (!std::isfinite(q)) return false;
        } else {
            if (!t.radians.empty()) return false;
            for (float v:t.pose) if (!std::isfinite(v)) return false;
            double norm=0; for (int j=3;j<7;++j) norm+=double(t.pose[j])*t.pose[j];
            if (std::abs(norm-1)>1e-3) return false;
        }
        for (std::size_t j = 0; j < i; ++j) if (c.targets[j].component == t.component) return false;
    }
    return true;
}
inline bool putFloat(base::Writer& w, float v) {
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559, "IEEE754 float32 required");
    std::uint32_t bits; std::memcpy(&bits, &v, 4); return w.put(bits);
}
inline bool getFloat(base::Reader& r, float& v) {
    std::uint32_t bits; if (!r.get(bits)) return false; std::memcpy(&v, &bits, 4); return std::isfinite(v);
}
inline bool looksV2(const std::uint8_t* data, std::size_t size) {
    return data && size >= 4 && data[0] == 'S' && data[1] == 'R' && data[2] == 'U' && data[3] == '2';
}
// Datagram budget includes the authenticated envelope. Check before allocating
// point storage on decode or serializing a caller-provided batch.
inline bool validTrajectoryShape(std::size_t joints, std::size_t points) {
    return joints && joints <= base::kMaxJoints && points &&
        points <= (kMaxDatagram - kHeaderSize - kTagSize - 12) / (8 + 8 * joints);
}
inline bool encodeTrajectory(const TrajectoryBatch& batch, base::Writer& body) {
    if (!batch.sequence || batch.points.empty()) return false;
    const auto joints = batch.points.front().position.size();
    if (!validTrajectoryShape(joints, batch.points.size()) ||
        !body.put(batch.sequence) || !body.put(static_cast<std::uint16_t>(joints)) ||
        !body.put(static_cast<std::uint16_t>(batch.points.size() | (batch.final ? 0x8000 : 0)))) return false;
    std::uint64_t previous = 0;
    bool first = true;
    for (const auto& point : batch.points) {
        if (point.position.size() != joints || point.velocity.size() != joints ||
            (!first && point.time_us <= previous) || !body.put(point.time_us)) return false;
        for (float q : point.position) if (!std::isfinite(q) || !putFloat(body, q)) return false;
        for (float v : point.velocity) if (!std::isfinite(v) || !putFloat(body, v)) return false;
        previous = point.time_us;
        first = false;
    }
    return true;
}
inline bool decodeTrajectory(base::Reader& body, TrajectoryBatch& batch) {
    std::uint16_t joints, count;
    if (!body.get(batch.sequence) || !batch.sequence || !body.get(joints) ||
        !body.get(count)) return false;
    batch.final = (count & 0x8000) != 0;
    count &= 0x7fff;
    if (!validTrajectoryShape(joints, count) || body.remaining() != count * (8u + 8u * joints)) return false;
    batch.points.resize(count);
    std::uint64_t previous = 0;
    for (std::size_t i = 0; i < count; ++i) {
        auto& point = batch.points[i];
        if (!body.get(point.time_us) || (i && point.time_us <= previous)) return false;
        point.position.resize(joints);
        point.velocity.resize(joints);
        for (float& q : point.position) if (!getFloat(body, q)) return false;
        for (float& v : point.velocity) if (!getFloat(body, v)) return false;
        previous = point.time_us;
    }
    return true;
}
inline bool encodeServo(const Packet& p, base::Writer& body) {
    switch (p.kind) {
    case Kind::VelocityOpen:
    case Kind::ServoOpen: {
        const auto& open = p.servo_open;
        return open.component && validServoTiming(open.period_us, open.timeout_us) &&
            body.put(open.component) && body.put(open.period_us) && body.put(open.timeout_us);
    }
    case Kind::VelocityUpdate:
    case Kind::ServoUpdate: {
        const auto& update = p.servo_update;
        if (!update.sample || !update.acquired_us || !update.joint_count ||
            update.joint_count > update.radians.size() || !body.put(update.sample) ||
            !body.put(update.acquired_us) || !body.put(update.joint_count) ||
            !body.put(std::uint16_t(0))) return false;
        for (std::size_t i = 0; i < update.joint_count; ++i)
            if (!std::isfinite(update.radians[i]) || !putFloat(body, update.radians[i])) return false;
        return true;
    }
    case Kind::ServoStatus: {
        const auto& status = p.servo_status;
        return status.phase <= ServoPhase::Fault && status.reason <= Reason::SettleTimeout &&
            status.applied_sample <= status.received_sample &&
            ((!status.period_us && !status.timeout_us) || validServoTiming(status.period_us, status.timeout_us)) &&
            body.put(static_cast<std::uint16_t>(status.phase)) &&
            body.put(static_cast<std::uint16_t>(status.reason)) &&
            body.put(status.period_us) && body.put(status.timeout_us) &&
            body.put(status.received_sample) && body.put(status.applied_sample);
    }
    case Kind::ServoEnd:
    case Kind::ServoQuery:
        return true;
    default:
        return false;
    }
}
inline bool decodeServo(base::Reader& body, Packet& p) {
    switch (p.kind) {
    case Kind::VelocityOpen:
    case Kind::ServoOpen: {
        auto& open = p.servo_open;
        open.velocity_mode = p.kind == Kind::VelocityOpen;
        return body.get(open.component) && body.get(open.period_us) && body.get(open.timeout_us) &&
            !body.remaining() && open.component && validServoTiming(open.period_us, open.timeout_us);
    }
    case Kind::VelocityUpdate:
    case Kind::ServoUpdate: {
        auto& update = p.servo_update;
        std::uint16_t reserved;
        if (!body.get(update.sample) || !body.get(update.acquired_us) ||
            !body.get(update.joint_count) || !body.get(reserved) || reserved ||
            !update.sample || !update.acquired_us || !update.joint_count ||
            update.joint_count > update.radians.size() || body.remaining() != 4u * update.joint_count)
            return false;
        for (std::size_t i = 0; i < update.joint_count; ++i)
            if (!getFloat(body, update.radians[i])) return false;
        return true;
    }
    case Kind::ServoStatus: {
        auto& status = p.servo_status;
        std::uint16_t phase, reason;
        if (!body.get(phase) || !body.get(reason) || !body.get(status.period_us) ||
            !body.get(status.timeout_us) || !body.get(status.received_sample) ||
            !body.get(status.applied_sample) || body.remaining()) return false;
        status.phase = static_cast<ServoPhase>(phase);
        status.reason = static_cast<Reason>(reason);
        return status.phase <= ServoPhase::Fault && status.reason <= Reason::SettleTimeout &&
            status.applied_sample <= status.received_sample &&
            ((!status.period_us && !status.timeout_us) || validServoTiming(status.period_us, status.timeout_us));
    }
    case Kind::ServoEnd:
    case Kind::ServoQuery:
        return !body.remaining();
    default:
        return false;
    }
}
inline bool encode(const Packet& p, std::vector<std::uint8_t>& out) {
    if (!valid(p.context)) return false;
    base::Writer body;
    if (p.kind == Kind::Submit) {
        if (!valid(p.command)) return false;
        base::Writer timing;
        if (!timing.put(p.command.timing) || !timing.put(std::uint16_t(0)) ||
            !putFloat(timing, p.command.velocity_scale) || !putFloat(timing, p.command.duration_sec) || !body.field(1, timing)) return false;
        for (const auto& t : p.command.targets) {
            base::Writer target;
            if (!target.put(t.component) || !target.put(t.type) || !target.put(std::uint16_t(t.type==1?t.radians.size():7))) return false;
            if (t.type==1) { for (float q:t.radians) if (!putFloat(target,q)) return false; }
            else {
                if (!target.put(t.frame) || !target.put(std::uint16_t(0))) return false;
                for (float v:t.pose) if (!putFloat(target,v)) return false;
            }
            if (!body.field(20, target)) return false;
        }
    } else if (p.kind == Kind::Status) {
        if (p.status.phase < Phase::Received || p.status.phase > Phase::Unknown || p.status.reason > Reason::Planner) return false;
        if (!body.put(static_cast<std::uint16_t>(p.status.phase)) || !body.put(static_cast<std::uint16_t>(p.status.reason)) ||
            !body.put(p.status.execution_sequence) || !body.put(p.status.diagnostics)) return false;
    } else if (p.kind == Kind::TrajectoryBatch) {
        if (!encodeTrajectory(p.trajectory_batch, body)) return false;
    } else if (isServo(p.kind)) {
        if (!encodeServo(p, body)) return false;
    } else if (p.kind != Kind::Query) return false;
    if (kHeaderSize + body.data.size() + kTagSize > kMaxDatagram) return false;
    const auto& c = p.context;
    base::Writer w;
    if (!w.put(kMagic) || !w.put(std::uint16_t(2)) || !w.put(static_cast<std::uint16_t>(p.kind)) ||
        !w.put(std::uint16_t(kHeaderSize)) || !w.put(std::uint16_t(0)) || !w.put(std::uint32_t(body.data.size())) ||
        !w.put(c.client) || !w.put(std::uint16_t(0)) || !w.put(c.session) || !w.put(c.sequence) || !w.put(c.command) ||
        !w.put(c.boot_high) || !w.put(c.boot_low) || !w.put(c.topology) || !w.put(c.configuration) ||
        !w.put(c.issued_us) || !w.put(c.ttl_ms) || !w.append(body.data.data(), body.data.size())) return false;
    out = std::move(w.data); return true;
}
// Decode plaintext only after the transport has verified the complete signed datagram.
inline bool decode(const std::uint8_t* data, std::size_t size, Packet& out) {
    if (!data || size < kHeaderSize || size + kTagSize > kMaxDatagram) return false;
    base::Reader r(data, size); Packet p;
    std::uint32_t magic, length; std::uint16_t version, kind, header, flags, reserved;
    auto& c = p.context;
    if (!r.get(magic) || !r.get(version) || !r.get(kind) || !r.get(header) || !r.get(flags) || !r.get(length) ||
        !r.get(c.client) || !r.get(reserved) || !r.get(c.session) || !r.get(c.sequence) || !r.get(c.command) ||
        !r.get(c.boot_high) || !r.get(c.boot_low) || !r.get(c.topology) || !r.get(c.configuration) ||
        !r.get(c.issued_us) || !r.get(c.ttl_ms) || magic != kMagic || version != 2 || header != kHeaderSize ||
        flags || reserved || length != r.remaining() || !valid(c)) return false;
    p.kind = static_cast<Kind>(kind);
    if (p.kind == Kind::Submit) {
        bool timing_seen = false; unsigned fields = 0;
        while (r.remaining()) {
            base::Field f;
            if (++fields > base::kMaxFields || !base::nextField(r, f)) return false;
            base::Reader value(f.data, f.size);
            if (f.tag == 1) {
                if (timing_seen || f.size != 12 || !value.get(p.command.timing) || !value.get(reserved) || reserved ||
                    !getFloat(value, p.command.velocity_scale) || !getFloat(value, p.command.duration_sec)) return false;
                timing_seen = true;
            } else if (f.tag == 20) {
                Target t; std::uint16_t count, target_reserved;
                if (p.command.targets.size()>=base::kMaxComponents || !value.get(t.component) || !value.get(t.type) ||
                    !value.get(count) || t.type<1 || t.type>3 || !count || count>base::kMaxJoints) return false;
                if (t.type==1) {
                    if (value.remaining()!=4u*count) return false;
                    t.radians.resize(count); for (auto& q:t.radians) if (!getFloat(value,q)) return false;
                } else {
                    if (count!=7 || !value.get(t.frame) || !value.get(target_reserved) || target_reserved || t.frame || value.remaining()!=28) return false;
                    for (auto& v:t.pose) if (!getFloat(value,v)) return false;
                }
                p.command.targets.push_back(std::move(t));
            } else if (f.flags & base::kCritical) return false;
        }
        if (!timing_seen || !valid(p.command)) return false;
    } else if (p.kind == Kind::Status) {
        std::uint16_t phase, reason;
        if (r.remaining() != 16 || !r.get(phase) || !r.get(reason) || !r.get(p.status.execution_sequence) ||
            !r.get(p.status.diagnostics) || phase < 1 || phase > 8 || reason > 10) return false;
        p.status.phase = static_cast<Phase>(phase); p.status.reason = static_cast<Reason>(reason);
    } else if (p.kind == Kind::TrajectoryBatch) {
        if (!decodeTrajectory(r, p.trajectory_batch)) return false;
    } else if (isServo(p.kind)) {
        if (!decodeServo(r, p)) return false;
    } else if (p.kind != Kind::Query || r.remaining()) return false;
    out = std::move(p); return true;
}
inline bool sign(const Packet& p, const std::string& key, std::vector<std::uint8_t>& out) {
    std::vector<std::uint8_t> bytes;
    // Preserve Legacy key material: the registry stores text and Legacy uses
    // its first HMAC_KEY_SIZE bytes, without hex decoding. Do not reinterpret it.
    if (key.size() < kTagSize || !encode(p, bytes)) return false;
    std::uint8_t tag[kTagSize];
    if (!crypto::computeHmacMd5(bytes.data(), bytes.size(), reinterpret_cast<const std::uint8_t*>(key.data()), kTagSize, tag)) return false;
    bytes.insert(bytes.end(), tag, tag + kTagSize); out = std::move(bytes); return true;
}
inline bool authenticate(const std::uint8_t* data, std::size_t size, const std::string& key, Packet& out) {
    if (!data || size < kHeaderSize + kTagSize || size > kMaxDatagram || key.size() < kTagSize) return false;
    std::uint8_t tag[kTagSize];
    if (!crypto::computeHmacMd5(data, size - kTagSize, reinterpret_cast<const std::uint8_t*>(key.data()), kTagSize, tag)) return false;
    unsigned difference = 0;
    for (std::size_t i = 0; i < kTagSize; ++i) difference |= tag[i] ^ data[size - kTagSize + i];
    return !difference && decode(data, size - kTagSize, out);
}
inline bool sameIntent(const Packet& a, const Packet& b) {
    auto x = a, y = b; x.context.sequence = y.context.sequence = 1;
    std::vector<std::uint8_t> xb, yb;
    return encode(x, xb) && encode(y, yb) && xb == yb;
}
inline bool sameOperation(const Context& a, const Context& b) {
    return a.client == b.client && a.session == b.session && a.command == b.command &&
        a.boot_high == b.boot_high && a.boot_low == b.boot_low;
}
} // namespace robot::platform::protocol_udp
