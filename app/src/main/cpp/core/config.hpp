// Settings, read from config.txt on the headset. Defaults below are written there on first run.
#pragma once
#include <array>
#include <cstdio>
#include <sstream>
#include <string>
#include <vector>
#include "kin.hpp"

namespace tk {

inline const char* kDefaultConfig = R"(# Quest JAKA teleop settings. Edit, then restart the app.
# File lives on the headset at /sdcard/Android/data/com.questjaka.teleop/files/config.txt

# ---------- connection ----------
sim = 1                       # 1 = virtual arm only, no robot. Start here.
robot_ip = 192.168.1.100      # JAKA controller (TCP/IP remote control must be enabled on it)
cmd_port = 10001              # JAKA TCP command port
status_port = 10000           # JAKA TCP status port
jaka_angle_unit = deg         # unit of rx ry rz and joint angles in JAKA's TCP protocol: deg or rad
rate_hz = 125                 # JAKA servo cycle is 8 ms

# ---------- safety ----------
max_lin_speed_mm_s = 150      # start slow; raise once you trust the setup
max_ang_speed_deg_s = 45
timeout_s = 0.15              # app stops sending this long (paused, crashed) -> hold, trigger must be re-pressed
status_timeout_s = 0.5        # no status from the robot this long -> E-STOP
max_jump_mm = 80              # mirror mode: hand jumps more than this in one frame -> treat as tracking glitch
mirror_scale = 1.0            # 0.5 = robot moves half as far as your hand
ws_min = -700 -700 50         # workspace box, robot base frame, mm. Tighten to your cell!
ws_max = 700 700 900
max_reach_mm = 780            # from the shoulder (Zu 7 reach is ~819 mm)
min_xy_mm = 150               # keep out of the column directly above the base

# ---------- Zu 7 model (display + simulation only; the real robot uses its own kinematics) ----------
# Standard DH per joint: a_mm alpha_deg d_mm theta_offset_deg
dh1 = 0     90 120.15 0
dh2 = 360    0 0      0
dh3 = 303.5  0 0      0
dh4 = 0     90 115.01 0
dh5 = 0     90 113.5  0
dh6 = 0      0 107    0
joint_min = -360 -85 -175 -85 -360 -360
joint_max =  360 265  175 265  360  360
sim_start = 0 91.3 -105.2 103.9 -90 90   # degrees; tool pointing down, ~400 mm in front

# ---------- display ----------
passthrough = 1               # see the real room
show_skeleton = 1             # thin stick arm over the meshes (alignment check); set 0 once aligned
)";

struct Config {
    bool sim = true;
    std::string robot_ip = "192.168.1.100";
    int cmd_port = 10001, status_port = 10000;
    bool angles_in_deg = true;
    double rate_hz = 125;
    double max_lin_speed_mm_s = 150, max_ang_speed_deg_s = 45, timeout_s = 0.15, status_timeout_s = 0.5;
    double max_jump_mm = 80, mirror_scale = 1.0;
    V3 ws_min{-700, -700, 50}, ws_max{700, 700, 900};
    double max_reach_mm = 780, min_xy_mm = 150;
    DHTable dh = zu7_dh();
    std::array<std::array<double, 2>, 6> joint_limits{};
    Joints sim_start{};
    bool passthrough = true, show_skeleton = true;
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
        if (k == "status_timeout_s") return rdr(v, status_timeout_s, 0.05, 2);
        if (k == "max_jump_mm") return rdr(v, max_jump_mm, 1, 500);
        if (k == "mirror_scale") return rdr(v, mirror_scale, 1e-9, 2);
        if (k == "ws_min") return rdv(v, ws_min);
        if (k == "ws_max") return rdv(v, ws_max);
        if (k == "max_reach_mm") return rdr(v, max_reach_mm, 1e-9, 1e9);
        if (k == "min_xy_mm") return rdr(v, min_xy_mm, 0, 1e9);
        if (k.size() == 3 && k[0] == 'd' && k[1] == 'h' && k[2] >= '1' && k[2] <= '6') {
            double a, al, d, off;
            if (!(v >> a >> al >> d >> off)) return false;
            dh[k[2] - '1'] = {a, al * kDeg, d, off * kDeg};
            return true;
        }
        std::array<double, 6> t;
        if (k == "joint_min") { if (!rd6(v, t)) return false; for (int i = 0; i < 6; i++) joint_limits[i][0] = t[i] * kDeg; return true; }
        if (k == "joint_max") { if (!rd6(v, t)) return false; for (int i = 0; i < 6; i++) joint_limits[i][1] = t[i] * kDeg; return true; }
        if (k == "sim_start") { if (!rd6(v, t)) return false; for (int i = 0; i < 6; i++) sim_start[i] = t[i] * kDeg; return true; }
        return false;
    }
};

}  // namespace tk
