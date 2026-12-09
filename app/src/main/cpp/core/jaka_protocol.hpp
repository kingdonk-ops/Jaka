// Everything specific to JAKA's TCP/IP remote protocol is in this file, so it is easy to check against
// the protocol document for your controller version and correct if needed.
// Commands go to cmd_port (10001) as JSON; the controller replies with the same cmdName plus errorCode ("0" = ok).
// The controller pushes a status JSON on status_port (10000).
#pragma once
#include <cstdio>
#include <string>

namespace tk::jaka {

inline std::string cmd(const char* name, const std::string& fields = "") {
    return std::string("{\"cmdName\":\"") + name + "\"" + (fields.empty() ? "" : "," + fields) + "}";
}
inline std::string power_on() { return cmd("power_on"); }
inline std::string enable_robot() { return cmd("enable_robot"); }
inline std::string servo_move(bool on) { return cmd("servo_move", on ? "\"relFlag\":1" : "\"relFlag\":0"); }
inline std::string stop_program() { return cmd("stop_program"); }

// Absolute Cartesian servo target: x y z (mm), rx ry rz (protocol angle unit), relFlag 0 = absolute.
inline std::string servo_p(const double v[6]) {
    char b[256];
    std::snprintf(b, sizeof b, "\"catPosition\":[%.4f,%.4f,%.4f,%.6f,%.6f,%.6f],\"relFlag\":0", v[0], v[1], v[2], v[3], v[4], v[5]);
    return cmd("servo_p", b);
}

// Reply / status field names.
constexpr const char* kErrorCode = "errorCode";
constexpr const char* kErrorMsg = "errorMsg";
constexpr const char* kStatusJoints = "joint_actual_position";  // 6 values, protocol angle unit
constexpr const char* kStatusTcp = "actual_position";           // x y z mm, rx ry rz protocol angle unit
constexpr const char* kStatusEstop = "emergency_stop";
constexpr const char* kStatusProtective = "protective_stop";

}  // namespace tk::jaka
