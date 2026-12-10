// Settings, read from config.txt on the headset. Defaults below are written there on first run.
#pragma once
#include <array>
#include <cstdio>
#include <sstream>
#include <string>
#include <vector>
#include "kin.hpp"

namespace tk {

inline const char* kDefaultConfig = R"(# Quest JAKA teleop settings. Edit, then restart the app (or use the setup panel: Menu button).
# File lives on the headset at /sdcard/Android/data/com.questjaka.teleop/files/config.txt

# ---------- connection ----------
sim = 1                       # 1 = virtual arm only, no robot. Start here.
robot_ip = 10.5.5.100         # JAKA controller address (see README "Connect over Wi-Fi")
cmd_port = 10001              # JAKA TCP command port (only one client may use it)
status_port = 10000           # JAKA TCP status port
jaka_angle_unit = deg         # the V3 protocol uses degrees
rate_hz = 125                 # JAKA servo cycle is 8 ms
tool_id = -1                  # TCP (tool frame) to select on connect; -1 = keep the controller's current one
watchdog_ms = 1000            # controller stops the program if the link drops this long; 0 = don't set

# ---------- safety ----------
max_lin_speed_mm_s = 150      # start slow; raise once you trust the setup
max_ang_speed_deg_s = 45
joint_speed_deg_s = 30        # Joint mode / joint jog speed (robot limit 180)
jog_lin_speed_mm_s = 50       # window jog speed, linear (capped by max_lin_speed_mm_s)
jog_rot_speed_deg_s = 15      # window jog speed, rotation
joint_margin_deg = 2          # the arm stops this far inside each joint limit (all modes)
ik_joint_speed_deg_s = 90     # hand/jog modes: fastest any joint may turn; slower near singularities
timeout_s = 0.15              # app stops sending this long (paused, crashed) -> hold, trigger must be re-pressed
status_timeout_s = 0.5        # no position update from the robot this long -> E-STOP
poll_ms = 40                  # ask the robot for joints/TCP over port 10001 this often
max_jump_mm = 80              # mirror mode: hand jumps more than this in one frame -> treat as tracking glitch
mirror_scale = 1.0            # 0.5 = robot moves half as far as your hand
ws_min = -700 -700 50         # workspace box, robot base frame, mm. Tighten to your cell!
ws_max = 700 700 900
max_reach_mm = 780            # from the shoulder (Zu 7 reach is 819 mm)
min_xy_mm = 150               # keep out of the column directly above the base
servo_filter = 1              # controller-side smoothing of the servo stream (evens out Wi-Fi jitter)

# ---------- Zu 7 model (display + simulation; with a real robot the controller's own values are used) ----------
# JAKA convention, as get_dh_param reports it: alpha_deg a_mm d_mm offset_deg
mdh1 = 0    0     120.15  0
mdh2 = 90   0     0       0
mdh3 = 0    360   0       0
mdh4 = 0    303.5 -115.01 0
mdh5 = 90   0     113.5   0
mdh6 = -90  0     107     0
mirror_model = 0              # 1 = mirrored arm model. Only a fallback: on connect the app checks the model against the robot
joint_min = -360 -85 -175 -85 -360 -360
joint_max =  360 265  175 265  360  360
sim_start = -14.8 87 -91.3 94.3 90 104.8   # degrees: tool pointing down, 450 mm in front
send_gap_ms = 5               # the controller reads one command per packet: never send two closer than this

# ---------- display ----------
passthrough = 1               # see the real room
show_skeleton = 0             # thin stick arm over the model (alignment check)
)";

struct Config {
    bool sim = true;
    std::string robot_ip = "10.5.5.100";
    int cmd_port = 10001, status_port = 10000;
    bool angles_in_deg = true;
    double rate_hz = 125;
    int poll_ms = 40;
    double max_lin_speed_mm_s = 150, max_ang_speed_deg_s = 45, timeout_s = 0.15, status_timeout_s = 0.5;
    double max_jump_mm = 80, mirror_scale = 1.0;
    double joint_speed_deg_s = 30, joint_margin_deg = 2, ik_joint_speed_deg_s = 90, jog_lin_speed_mm_s = 50, jog_rot_speed_deg_s = 15;
    int tool_id = -1, watchdog_ms = 1000;
    bool servo_filter = true, model_mirror = false;
    int send_gap_ms = 5;
    DHTable model() const { return model_mirror ? mirror_dh(dh) : dh; }  // model for display and simulation
    V3 ws_min{-700, -700, 50}, ws_max{700, 700, 900};
    double max_reach_mm = 780, min_xy_mm = 150;
    DHTable dh = zu7_dh();
    std::array<std::array<double, 2>, 6> joint_limits{};
    Joints sim_start{};
    bool passthrough = true, show_skeleton = false;
    std::vector<std::string> warnings;

    Config() { parse(kDefaultConfig); }

    void parse(const std::string& text) {
        std::istringstream in(text);
        std::string line;
        int n = 0;
        while (std::getline(in, line)) {
            n++;
            line = line.substr(0, line.find('#'));
            auto eq = line.find('=');
            if (eq == std::string::npos) {
                if (line.find_first_not_of(" \t\r") != std::string::npos) warnings.push_back("line " + std::to_string(n) + ": no '='");
                continue;
            }
            std::string key = trim(line.substr(0, eq));
            std::istringstream v(line.substr(eq + 1));
            if (!set(key, v)) warnings.push_back("line " + std::to_string(n) + ": bad or unknown '" + key + "'");
        }
    }

private:
    static std::string trim(const std::string& s) {
        auto a = s.find_first_not_of(" \t\r"), b = s.find_last_not_of(" \t\r");
        return a == std::string::npos ? "" : s.substr(a, b - a + 1);
    }
    template <class T> static bool rd(std::istringstream& v, T& out) { T t; if (!(v >> t)) return false; out = t; return true; }
    // Range-checked read: an out-of-range value is rejected and the old value kept.
    static bool rdr(std::istringstream& v, double& out, double lo, double hi) {
        double t;
        if (!(v >> t) || !(t >= lo && t <= hi)) return false;
        out = t;
        return true;
    }
    static bool rdi(std::istringstream& v, int& out, int lo, int hi) {
        int t;
        if (!(v >> t) || t < lo || t > hi) return false;
        out = t;
        return true;
    }
    static bool rdv(std::istringstream& v, V3& out) { V3 t; if (!(v >> t.x >> t.y >> t.z)) return false; out = t; return true; }
    static bool rd6(std::istringstream& v, std::array<double, 6>& out) {
        std::array<double, 6> t;
        for (auto& x : t) if (!(v >> x)) return false;
        out = t;
        return true;
    }

    bool set(const std::string& k, std::istringstream& v) {
        int b;
        if (k == "sim") { if (!rd(v, b)) return false; sim = b != 0; return true; }
        if (k == "passthrough") { if (!rd(v, b)) return false; passthrough = b != 0; return true; }
        if (k == "show_skeleton") { if (!rd(v, b)) return false; show_skeleton = b != 0; return true; }
        if (k == "robot_ip") return rd(v, robot_ip);
        if (k == "cmd_port") return rd(v, cmd_port);
        if (k == "status_port") return rd(v, status_port);
        if (k == "jaka_angle_unit") {
            std::string u;
            if (!rd(v, u) || (u != "deg" && u != "rad")) return false;
            angles_in_deg = u == "deg";
            return true;
        }
        if (k == "rate_hz") return rdr(v, rate_hz, 10, 500);
        if (k == "max_lin_speed_mm_s") return rdr(v, max_lin_speed_mm_s, 1e-9, 1000);
        if (k == "max_ang_speed_deg_s") return rdr(v, max_ang_speed_deg_s, 1e-9, 180);
        if (k == "timeout_s") return rdr(v, timeout_s, 0.02, 1);
        if (k == "poll_ms") return rdi(v, poll_ms, 10, 200);
        if (k == "status_timeout_s") return rdr(v, status_timeout_s, 0.05, 2);
        if (k == "max_jump_mm") return rdr(v, max_jump_mm, 1, 500);
        if (k == "mirror_scale") return rdr(v, mirror_scale, 1e-9, 2);
        if (k == "ws_min") return rdv(v, ws_min);
        if (k == "ws_max") return rdv(v, ws_max);
        if (k == "max_reach_mm") return rdr(v, max_reach_mm, 1e-9, 1e9);
        if (k == "min_xy_mm") return rdr(v, min_xy_mm, 0, 1e9);
        if (k.size() == 4 && k.compare(0, 3, "mdh") == 0 && k[3] >= '1' && k[3] <= '6') {
            double al, a, d, off;
            if (!(v >> al >> a >> d >> off)) return false;
            dh[k[3] - '1'] = {al * kDeg, a, d, off * kDeg};
            return true;
        }
        if (k.size() == 3 && k[0] == 'd' && k[1] == 'h' && k[2] >= '1' && k[2] <= '6') return true;  // old model format: ignored
        if (k == "model_mirror") return true;  // old key (default was mirrored, which the real robot disproved): ignored
        if (k == "mirror_model") { if (!rd(v, b)) return false; model_mirror = b != 0; return true; }
        if (k == "send_gap_ms") return rdi(v, send_gap_ms, 0, 7);
        if (k == "jog_lin_speed_mm_s") return rdr(v, jog_lin_speed_mm_s, 1, 500);
        if (k == "jog_rot_speed_deg_s") return rdr(v, jog_rot_speed_deg_s, 1, 90);
        if (k == "servo_filter") { if (!rd(v, b)) return false; servo_filter = b != 0; return true; }
        if (k == "tool_id") { double t = 0; if (!rdr(v, t, -1, 15)) return false; tool_id = static_cast<int>(t); return true; }
        if (k == "watchdog_ms") { double t = 0; if (!rdr(v, t, 0, 10000)) return false; watchdog_ms = static_cast<int>(t); return true; }
        if (k == "joint_speed_deg_s") return rdr(v, joint_speed_deg_s, 1, 180);
        if (k == "joint_margin_deg") return rdr(v, joint_margin_deg, 0, 20);
        if (k == "ik_joint_speed_deg_s") return rdr(v, ik_joint_speed_deg_s, 5, 180);
        std::array<double, 6> t;
        if (k == "joint_min") { if (!rd6(v, t)) return false; for (int i = 0; i < 6; i++) joint_limits[i][0] = t[i] * kDeg; return true; }
        if (k == "joint_max") { if (!rd6(v, t)) return false; for (int i = 0; i < 6; i++) joint_limits[i][1] = t[i] * kDeg; return true; }
        if (k == "sim_start") {
            if (!rd6(v, t)) return false;
            if (t[0] == 14.8 && t[4] == -90 && t[1] == 87) { t[0] = -14.8; t[4] = 90; }  // old default, made for the mirrored model
            for (int i = 0; i < 6; i++) sim_start[i] = t[i] * kDeg;
            return true;
        }
        return false;
    }
};

// Returns `text` with the line for `key` set to "key = value" (comment kept), or the line appended if missing.
inline std::string set_config_value(const std::string& text, const std::string& key, const std::string& value) {
    std::istringstream in(text);
    std::string line, out;
    bool done = false;
    while (std::getline(in, line)) {
        auto eq = line.find('='), hash = line.find('#');
        if (!done && eq != std::string::npos && (hash == std::string::npos || eq < hash)) {
            std::string k = line.substr(0, eq);
            k.erase(0, k.find_first_not_of(" \t"));
            k.erase(k.find_last_not_of(" \t\r") + 1);
            if (k == key) {
                std::string comment = hash == std::string::npos ? "" : "   " + line.substr(hash);
                line = key + " = " + value + comment;
                done = true;
            }
        }
        out += line + "\n";
    }
    if (!done) out += key + " = " + value + "\n";
    return out;
}

}  // namespace tk
