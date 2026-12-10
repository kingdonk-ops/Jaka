// Everything specific to JAKA's TCP/IP Control Protocol V3 is in this file.
// Checked against "JAKA TCP/IP Control Protocol V3" (sections 3.3, 3.4, 6.20, 7.7, 8.2-8.5).
// Commands go to cmd_port (10001) as JSON; the controller replies with the same cmdName plus errorCode (0 = ok,
// as a number or a string). The controller pushes a status JSON on status_port (10000), every ~20 ms by default.
#pragma once
#include <cstdio>
#include <cstdlib>
#include <string>

namespace tk::jaka {

inline std::string cmd(const char* name, const std::string& fields = "") {
    return std::string("{\"cmdName\":\"") + name + "\"" + (fields.empty() ? "" : "," + fields) + "}";
}
inline std::string power_on() { return cmd("power_on"); }
inline std::string enable_robot() { return cmd("enable_robot"); }
inline std::string clear_error() { return cmd("clear_error"); }
inline std::string power_off() { return cmd("power_off"); }
inline std::string disable_robot() { return cmd("disable_robot"); }
inline std::string set_auto_mode(bool automatic) { return cmd("set_auto_manual_mode", automatic ? "\"mode\":1" : "\"mode\":0"); }
inline std::string get_curr_tool_offset() { return cmd("get_curr_tool_offset"); }  // reply: tool_offset [x y z rx ry rz]
inline std::string get_version() { return cmd("get_version"); }
// Polled over port 10001: the port-10000 push may be slow (factory cycle can be 2000 ms) or switched off.
inline std::string get_joint_pos() { return cmd("get_joint_pos"); }      // reply: joint_pos [deg]
inline std::string get_tcp_pos() { return cmd("get_tcp_pos"); }          // reply: tcp_pos [mm, deg]
inline std::string get_robot_state() { return cmd("get_robot_state"); }  // reply: enable, power, errcode, msg
inline std::string get_port10000_delay_ms() { return cmd("get_port10000_delay_ms"); }
inline std::string get_dh_param() { return cmd("get_dh_param"); }
inline std::string servo_move(bool on) { return cmd("servo_move", on ? "\"relFlag\":1" : "\"relFlag\":0"); }
inline std::string stop_program() { return cmd("stop_program"); }
inline std::string set_tool_id(int id) { return cmd("set_tool_id", "\"tool_id\":" + std::to_string(id)); }
// motType 2 = stop program when the link is lost for timeLimit ms (6.20).
inline std::string network_watchdog(int ms) { return cmd("set_network_exception_handle", "\"motType\":2,\"timeLimit\":" + std::to_string(ms)); }

// Servo smoothing filters (8.5). Must be set while OUT of servo mode.
inline std::string filter_off() { return cmd("set_servo_move_filter", "\"filter_type\":0"); }
// Joint-space nonlinear filter: limits in deg/s, deg/s^2, deg/s^3.
inline std::string filter_joint(double vr, double ar, double jr) {
    char b[160];
    std::snprintf(b, sizeof b, "\"filter_type\":2,\"nlf_max_vr\":%.2f,\"nlf_max_ar\":%.2f,\"nlf_max_jr\":%.2f", vr, ar, jr);
    return cmd("set_servo_move_filter", b);
}
// Cartesian nonlinear filter: orientation limits in deg/s.., position limits in mm/s..
inline std::string filter_cart(double vr, double ar, double jr, double vp, double ap, double jp) {
    char b[256];
    std::snprintf(b, sizeof b,
                  "\"filter_type\":4,\"nlf_max_vr\":%.2f,\"nlf_max_ar\":%.2f,\"nlf_max_jr\":%.2f,"
                  "\"nlf_max_vp\":%.2f,\"nlf_max_ap\":%.2f,\"nlf_max_jp\":%.2f", vr, ar, jr, vp, ap, jp);
    return cmd("set_servo_move_filter", b);
}

// Absolute Cartesian servo target (8.4): x y z mm, rx ry rz degrees, RPY about fixed X, Y, Z (3.3).
// Sent every 8 ms; stepNum 1 = execute each point over one 8 ms cycle.
inline std::string servo_p(const double v[6]) {
    char b[256];
    std::snprintf(b, sizeof b, "\"catPosition\":[%.4f,%.4f,%.4f,%.6f,%.6f,%.6f],\"relFlag\":0,\"stepNum\":1",
                  v[0], v[1], v[2], v[3], v[4], v[5]);
    return cmd("servo_p", b);
}
// Absolute joint servo target (8.3): degrees. The controller rejects steps above 180 deg/s.
// stepNum: the robot spreads the move over stepNum x 8 ms, so it matches how often we send.
inline std::string servo_j(const double q[6], int step_num = 1) {
    char b[256];
    std::snprintf(b, sizeof b, "\"jointPosition\":[%.6f,%.6f,%.6f,%.6f,%.6f,%.6f],\"relFlag\":0,\"stepNum\":%d",
                  q[0], q[1], q[2], q[3], q[4], q[5], step_num);
    return cmd("servo_j", b);
}

// Reply / status field names.
constexpr const char* kErrorCode = "errorCode";
constexpr const char* kErrorMsg = "errorMsg";
constexpr const char* kDhParam = "dh_param";                    // [[alpha x6 deg], [a x6], [d x6], [joint_homeoff x6]]
constexpr const char* kStatusJoints = "joint_actual_position";  // 6 values, degrees
constexpr const char* kStatusTcp = "actual_position";           // x y z mm, rx ry rz degrees
constexpr const char* kStatusEstop = "emergency_stop";
constexpr const char* kStatusProtective = "protective_stop";
constexpr const char* kStatusErrMsg = "errmsg";
constexpr const char* kStatusErrCode = "errcode";       // hex string, "0x0" = no error
constexpr const char* kStatusPowered = "powered_on";    // 0/1
constexpr const char* kStatusEnabled = "enabled";       // true/false
constexpr const char* kStatusInpos = "inpos";
constexpr const char* kStatusDrag = "drag_status";
constexpr const char* kStatusTaskMode = "task_mode";    // 1 manual, 2 automatic, 4 drag
constexpr const char* kStatusToolId = "current_tool_id";
constexpr const char* kStatusUserId = "current_user_id";
constexpr const char* kStatusSoftLimit = "on_soft_limit";
constexpr const char* kToolOffset = "tool_offset";

// errorCode meanings (3.4.2).
inline const char* describe_error(const std::string& code) {
    static const char* t[] = {"ok", "unsupported command", "call failed", "permission denied - check the control source",
                              "power off first", "power on first", "disable the robot first", "enable the robot first",
                              "emergency stop", "protective stop", "parameter out of range", "duplicate variable name",
                              "not allowed while a program is running or paused", "invalid parameter"};
    char* end = nullptr;
    long n = std::strtol(code.c_str(), &end, 10);
    return (end && *end == 0 && n >= 0 && n <= 13) ? t[n] : "error";
}

}  // namespace tk::jaka
