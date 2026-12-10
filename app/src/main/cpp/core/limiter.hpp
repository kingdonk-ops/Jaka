// Turns headset targets into a safe, rate-limited TCP command. All motion safety rules live here.
#pragma once
#include <string>

#include "config.hpp"
#include "kin.hpp"

namespace tk {

enum class Mode { Mirror, Grab, Jog };  // Grab: absolute target (the dragged head). Jog: velocity from the window.

class Limiter {
public:
    explicit Limiter(const Config& c) : cfg(c) {}

    V3 cmd_p, tgt_p;
    M3 cmd_R, tgt_R;
    bool engaged = false;
    std::string event;  // why it last let go, for the HUD ("" = nothing to report)

    // Hold at the given pose; the trigger must be released before anything moves again.
    void reset(V3 p, const M3& R) {
        cmd_p = tgt_p = raw_p = p;
        cmd_R = tgt_R = R;
        engaged = false;
        need_release = true;
        have_mode = false;
        jogging = false;
        last_rx = -1e9;
    }

    void disengage(const std::string& why = "") {
        engaged = false;
        need_release = true;
        jogging = false;
        if (!why.empty()) event = why;
    }

    void on_cmd(Mode mode, bool deadman, V3 p, const M3& R, double now) {
        last_rx = now;
        jogging = false;
        if (!deadman) { engaged = false; need_release = false; return; }
        if (need_release) return;
        if (!engaged || !have_mode || mode != cur_mode) {
            // Clutch in: remember where the hand and robot were at this moment.
            engaged = true; have_mode = true; cur_mode = mode;
            c0_p = p; c0_R = R; t0_p = cmd_p; t0_R = cmd_R;
            tgt_p = raw_p = cmd_p; tgt_R = cmd_R;
            event.clear();
        }
        V3 tp; M3 tR;
        if (mode == Mode::Mirror) {
            tp = t0_p + (p - c0_p) * cfg.mirror_scale;
            tR = R * c0_R.T() * t0_R;
            // tracking glitch: compare with the previous *unclamped* target, so a clamp never looks like a jump
            if (norm(tp - raw_p) > cfg.max_jump_mm) { disengage("hand tracking jumped - press trigger again"); return; }
        } else {
            tp = p; tR = R;  // grab: absolute target from the dragged head
        }
        raw_p = tp;
        tgt_p = clamp_workspace(tp);
        tgt_R = tR;
    }

    // Window jog: linear velocity v (mm/s) and angular velocity w (rad/s), both in the robot base frame.
    void on_jog(bool deadman, V3 v, V3 w, double now) {
        last_rx = now;
        if (!deadman) { engaged = false; need_release = false; jogging = false; return; }
        if (need_release) return;
        if (!engaged || cur_mode != Mode::Jog) { engaged = true; have_mode = true; cur_mode = Mode::Jog; event.clear(); }
        jogging = true;
        jog_v = v;
        jog_w = w;
    }

    // The workspace box, reach limit and keep-out column around the base. If the robot is already outside them
    // (e.g. parked upright), the limits are widened to wherever it is now: it may move back in or sideways, never
    // further out, and it never gets yanked into the box.
    V3 clamp_workspace(V3 p) const {
        for (int i = 0; i < 3; i++)
            p[i] = std::clamp(p[i], std::min(cfg.ws_min[i], cmd_p[i]), std::max(cfg.ws_max[i], cmd_p[i]));
        V3 shoulder{0, 0, cfg.dh[0].d};
        double reach = std::max(cfg.max_reach_mm, norm(cmd_p - shoulder));
        V3 v = p - shoulder;
        double r = norm(v);
        if (r > reach) p = shoulder + v * (reach / r);
        double min_xy = std::min(cfg.min_xy_mm, std::hypot(cmd_p.x, cmd_p.y));
        double xy = std::hypot(p.x, p.y);
        if (xy < min_xy) {  // keep out of the singular column above the base
            if (xy > 1e-6) { p.x *= min_xy / xy; p.y *= min_xy / xy; }
            else { p.x = min_xy; p.y = 0; }
        }
        return p;
    }

    bool outside_workspace() const { return norm(clamp_box_only(cmd_p) - cmd_p) > 0.5; }

    // Advance the command one control step toward the target.
    void tick(double now, double dt) {
        if (engaged && now - last_rx > cfg.timeout_s) disengage("headset stopped sending - press trigger again");
        if (!engaged) { tgt_p = raw_p = cmd_p; tgt_R = cmd_R; }
        dt = std::min(dt, 0.05);  // a stalled loop must not turn into one big step
        if (engaged && jogging) {
            tgt_p = clamp_workspace(cmd_p + jog_v * dt);
            tgt_R = exp_so3(jog_w * dt) * cmd_R;
        }
        V3 dp = tgt_p - cmd_p;
        double n = norm(dp), vmax = cfg.max_lin_speed_mm_s * dt;
        if (n > vmax) dp = dp * (vmax / n);
        cmd_p = cmd_p + dp;
        V3 w = log_so3(tgt_R * cmd_R.T());
        double a = norm(w), wmax = cfg.max_ang_speed_deg_s * kDeg * dt;
        if (a > wmax) w = w * (wmax / a);
        cmd_R = exp_so3(w) * cmd_R;
    }

private:
    V3 clamp_box_only(V3 p) const {  // the configured limits, without widening
        for (int i = 0; i < 3; i++) p[i] = std::clamp(p[i], cfg.ws_min[i], cfg.ws_max[i]);
        V3 shoulder{0, 0, cfg.dh[0].d}, v = p - shoulder;
        double r = norm(v);
        if (r > cfg.max_reach_mm) p = shoulder + v * (cfg.max_reach_mm / r);
        double xy = std::hypot(p.x, p.y);
        if (xy < cfg.min_xy_mm && xy > 1e-6) { p.x *= cfg.min_xy_mm / xy; p.y *= cfg.min_xy_mm / xy; }
        return p;
    }

    const Config& cfg;
    bool need_release = true, have_mode = false, jogging = false;
    Mode cur_mode = Mode::Mirror;
    V3 c0_p, t0_p, raw_p, jog_v, jog_w;
    M3 c0_R, t0_R;
    double last_rx = -1e9;
};

// Joint mode: moves one selected joint at a time, at a capped speed, inside the joint limits.
class JointLimiter {
public:
    explicit JointLimiter(const Config& c) : cfg(c) {}

    Joints cmd{};
    bool engaged = false;

    void reset(const Joints& q) {
        cmd = q;
        engaged = false;
        need_release = true;
        vel = 0;
        last_rx = -1e9;
    }

    void disengage() { engaged = false; need_release = true; vel = 0; }

    // vel_frac in -1..1 of joint_speed_deg_s for joint j (0..5).
    void on_cmd(bool deadman, int j, double vel_frac, double now) {
        last_rx = now;
        if (!deadman) { engaged = false; need_release = false; vel = 0; return; }
        if (need_release || j < 0 || j > 5) return;
        engaged = true;
        joint = j;
        vel = std::clamp(vel_frac, -1.0, 1.0) * cfg.joint_speed_deg_s * kDeg;
    }

    void tick(double now, double dt) {
        if (engaged && now - last_rx > cfg.timeout_s) disengage();
        if (!engaged) return;
        dt = std::min(dt, 0.05);
        double m = cfg.joint_margin_deg * kDeg;
        // like the workspace: a joint already past its margin may only move back toward the middle
        double lo = std::min(cfg.joint_limits[joint][0] + m, cmd[joint]), hi = std::max(cfg.joint_limits[joint][1] - m, cmd[joint]);
        cmd[joint] = std::clamp(cmd[joint] + vel * dt, lo, hi);
    }

private:
    const Config& cfg;
    bool need_release = true;
    int joint = 0;
    double vel = 0, last_rx = -1e9;
};

}  // namespace tk
