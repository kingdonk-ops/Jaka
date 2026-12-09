// Turns headset targets into a safe, rate-limited TCP command. All motion safety rules live here.
#pragma once
#include "config.hpp"
#include "kin.hpp"

namespace tk {

enum class Mode { Mirror, Twin };

class Limiter {
public:
    explicit Limiter(const Config& c) : cfg(c) {}

    V3 cmd_p, tgt_p;
    M3 cmd_R, tgt_R;
    bool engaged = false;

    // Hold at the given pose; the trigger must be released before anything moves again.
    void reset(V3 p, const M3& R) {
        cmd_p = tgt_p = p;
        cmd_R = tgt_R = R;
        engaged = false;
        need_release = true;
        have_mode = false;
        last_rx = -1e9;
    }

    void disengage() { engaged = false; need_release = true; }

    void on_cmd(Mode mode, bool deadman, V3 p, const M3& R, double now) {
        last_rx = now;
        if (!deadman) { engaged = false; need_release = false; return; }
        if (need_release) return;
        if (!engaged || !have_mode || mode != cur_mode) {
            // Clutch in: remember where the hand and robot were at this moment.
            engaged = true; have_mode = true; cur_mode = mode;
            c0_p = p; c0_R = R; t0_p = cmd_p; t0_R = cmd_R;
            tgt_p = cmd_p; tgt_R = cmd_R;
        }
        V3 tp; M3 tR;
        if (mode == Mode::Mirror) {
            tp = t0_p + (p - c0_p) * cfg.mirror_scale;
            tR = R * c0_R.T() * t0_R;
            if (norm(tp - tgt_p) > cfg.max_jump_mm) { disengage(); return; }  // tracking glitch
        } else {
            tp = p; tR = R;  // twin: absolute target from the virtual gizmo
        }
        tgt_p = clamp_workspace(tp);
        tgt_R = tR;
    }

    V3 clamp_workspace(V3 p) const {
        for (int i = 0; i < 3; i++) p[i] = std::clamp(p[i], cfg.ws_min[i], cfg.ws_max[i]);
        V3 shoulder{0, 0, cfg.dh[0].d};
        V3 v = p - shoulder;
        double r = norm(v);
        if (r > cfg.max_reach_mm) p = shoulder + v * (cfg.max_reach_mm / r);
        double xy = std::hypot(p.x, p.y);
        if (xy < cfg.min_xy_mm) {  // keep out of the singular column above the base
            if (xy > 1e-6) { p.x *= cfg.min_xy_mm / xy; p.y *= cfg.min_xy_mm / xy; }
            else { p.x = cfg.min_xy_mm; p.y = 0; }
        }
        return p;
    }

    // Advance the command one control step toward the target.
    void tick(double now, double dt) {
        if (engaged && now - last_rx > cfg.timeout_s) disengage();  // headset went quiet
        if (!engaged) { tgt_p = cmd_p; tgt_R = cmd_R; }
        dt = std::min(dt, 0.05);  // a stalled loop must not turn into one big step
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
    const Config& cfg;
    bool need_release = true, have_mode = false;
    Mode cur_mode = Mode::Mirror;
    V3 c0_p, t0_p;
    M3 c0_R, t0_R;
    double last_rx = -1e9;
};

}  // namespace tk
