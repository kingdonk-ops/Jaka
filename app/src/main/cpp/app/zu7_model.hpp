// A realistic-looking JAKA Zu 7 built from simple shapes. Sizes come from JAKA's STEP model; colours and details
// (red joint housings, silver JAKA end caps, silver bands, silver tubes, tall J1 turret) from photos of the robot.
// Everything is placed relative to the joint frames of the DH model in use (at all joints 0), so the housings land
// on whichever side that model puts them, and they follow the joints exactly like real meshes would.
// No OpenGL here: it only produces vertex arrays (pos3 + normal3), so it is unit-tested on a PC.
#pragma once
#include <array>
#include <cmath>
#include <vector>

#include "kin.hpp"

namespace zu7 {

using tk::M3;
using tk::V3;

enum Finish { Red, Silver, Cap, Glow, kFinishes };  // JAKA red housings, silver tubes/caps, dark parts, status light ring

struct Part { std::vector<float> v[kFinishes]; };  // vertices per finish, in the link's own frame
using Model = std::array<Part, 7>;                 // link 0 = base .. link 6 = flange

inline V3 unit(V3 v) { return v * (1.0 / tk::norm(v)); }

inline void basis(V3 axis, V3& u, V3& w) {
    V3 ref = std::fabs(axis.z) < 0.9 ? V3{0, 0, 1} : V3{1, 0, 0};
    u = unit(tk::cross(axis, ref));
    w = tk::cross(axis, u);
}

inline void put(std::vector<float>& v, V3 p, V3 n) {
    v.insert(v.end(), {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z),
                       static_cast<float>(n.x), static_cast<float>(n.y), static_cast<float>(n.z)});
}

// Closed cylinder from a to b, smooth sides, flat caps.
inline void cylinder(std::vector<float>& v, V3 a, V3 b, double r, int n = 40) {
    V3 ax = unit(b - a), u, w;
    basis(ax, u, w);
    for (int i = 0; i < n; i++) {
        double t0 = 2 * M_PI * i / n, t1 = 2 * M_PI * (i + 1) / n;
        V3 n0 = u * std::cos(t0) + w * std::sin(t0), n1 = u * std::cos(t1) + w * std::sin(t1);
        V3 a0 = a + n0 * r, a1 = a + n1 * r, b0 = b + n0 * r, b1 = b + n1 * r;
        put(v, a0, n0); put(v, a1, n1); put(v, b1, n1);
        put(v, a0, n0); put(v, b1, n1); put(v, b0, n0);
        put(v, b, ax); put(v, b0, ax); put(v, b1, ax);
        put(v, a, ax * -1.0); put(v, a1, ax * -1.0); put(v, a0, ax * -1.0);
    }
}

// Domed end cap (the silver JAKA caps): a short cylinder with a gently rounded face, pointing along dir.
inline void cap(std::vector<float>& v, V3 base, V3 dir, double len, double r, int n = 40) {
    dir = unit(dir);
    V3 top = base + dir * (len * 0.6);
    cylinder(v, base, top, r, n);
    V3 u, w;
    basis(dir, u, w);
    const int rings = 4;
    for (int k = 0; k < rings; k++) {
        double f0 = static_cast<double>(k) / rings, f1 = static_cast<double>(k + 1) / rings;
        double r0 = r * std::cos(f0 * M_PI / 2 * 0.8), r1 = r * std::cos(f1 * M_PI / 2 * 0.8);
        double h0 = len * 0.4 * std::sin(f0 * M_PI / 2), h1 = len * 0.4 * std::sin(f1 * M_PI / 2);
        for (int i = 0; i < n; i++) {
            double t0 = 2 * M_PI * i / n, t1 = 2 * M_PI * (i + 1) / n;
            V3 d0 = u * std::cos(t0) + w * std::sin(t0), d1 = u * std::cos(t1) + w * std::sin(t1);
            V3 p00 = top + d0 * r0 + dir * h0, p01 = top + d1 * r0 + dir * h0, p10 = top + d0 * r1 + dir * h1, p11 = top + d1 * r1 + dir * h1;
            V3 n0 = unit(d0 * (1 - f0) + dir * (0.4 + f0)), n1 = unit(d1 * (1 - f0) + dir * (0.4 + f0));
            V3 m0 = unit(d0 * (1 - f1) + dir * (0.4 + f1)), m1 = unit(d1 * (1 - f1) + dir * (0.4 + f1));
            put(v, p00, n0); put(v, p01, n1); put(v, p11, m1);
            put(v, p00, n0); put(v, p11, m1); put(v, p10, m0);
        }
        if (k == rings - 1) {  // close the top
            V3 c = top + dir * h1;
            for (int i = 0; i < n; i++) {
                double t0 = 2 * M_PI * i / n, t1 = 2 * M_PI * (i + 1) / n;
                put(v, c, dir);
                put(v, c + (u * std::cos(t0) + w * std::sin(t0)) * r1, dir);
                put(v, c + (u * std::cos(t1) + w * std::sin(t1)) * r1, dir);
            }
        }
    }
}

inline void sphere(std::vector<float>& v, V3 c, double r, int st = 16, int sl = 32) {
    auto P = [&](int i, int j) {
        double th = M_PI * i / st, ph = 2 * M_PI * j / sl;
        return V3{std::sin(th) * std::cos(ph), std::sin(th) * std::sin(ph), std::cos(th)};
    };
    for (int i = 0; i < st; i++)
        for (int j = 0; j < sl; j++) {
            V3 p[4] = {P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1)};
            for (int k : {0, 1, 2, 0, 2, 3}) put(v, c + p[k] * r, p[k]);
        }
}

// Tube with rounded ends: the arm segments.
inline void capsule(std::vector<float>& v, V3 a, V3 b, double r) {
    cylinder(v, a, b, r);
    sphere(v, a, r);
    sphere(v, b, r);
}

// Thin silver band around a housing, like the trim rings on the real robot.
inline void band(std::vector<float>& v, V3 c, V3 axis, double r) {
    axis = unit(axis);
    cylinder(v, c - axis * 2.5, c + axis * 2.5, r + 1.5);
}

inline void box(std::vector<float>& v, V3 lo, V3 hi) {
    V3 c[8];
    for (int i = 0; i < 8; i++) c[i] = {(i & 1) ? hi.x : lo.x, (i & 2) ? hi.y : lo.y, (i & 4) ? hi.z : lo.z};
    struct F { int a, b, cc, d; V3 n; };
    F f[6] = {{0, 2, 3, 1, {0, 0, -1}}, {4, 5, 7, 6, {0, 0, 1}}, {0, 1, 5, 4, {0, -1, 0}},
              {2, 6, 7, 3, {0, 1, 0}}, {0, 4, 6, 2, {-1, 0, 0}}, {1, 3, 7, 5, {1, 0, 0}}};
    for (auto& q : f) for (int k : {q.a, q.b, q.cc, q.a, q.cc, q.d}) put(v, c[k], q.n);
}

// Move every vertex of a part from the zero-pose world into the link frame given by `link_from_world`.
inline void to_link(std::vector<float>& v, const tk::Pose& link_from_world) {
    for (size_t i = 0; i + 5 < v.size(); i += 6) {
        V3 p = link_from_world.R * V3{v[i], v[i + 1], v[i + 2]} + link_from_world.p;
        V3 n = link_from_world.R * V3{v[i + 3], v[i + 4], v[i + 5]};
        for (int k = 0; k < 3; k++) { v[i + k] = static_cast<float>(p[k]); v[i + 3 + k] = static_cast<float>(n[k]); }
    }
}

// Key points of the arm at all joints 0, from the DH model (robot base frame, mm).
struct Layout {
    V3 S, E, Wx, W1, W2, F;          // shoulder, elbow, forearm end, wrist 1, wrist 2, flange face (on joint axes)
    V3 up{0, 0, 1}, a, s, down, t;   // arm direction, side of the wrist offset, wrist-2 direction, flange direction
};

inline Layout layout(const tk::DHTable& dh) {
    tk::Frames f = tk::fk_frames(tk::Joints{}, dh);
    Layout L;
    L.S = f[2].p;
    L.E = f[3].p;
    L.W1 = f[4].p;
    L.W2 = f[5].p;
    L.F = f[6].p;
    L.a = unit(L.E - L.S);
    L.s = unit(L.W1 - L.E - L.a * tk::dot(L.W1 - L.E, L.a));  // sideways part of elbow -> wrist 1
    L.Wx = L.W1 - L.s * tk::dot(L.W1 - L.E, L.s);
    L.down = unit(L.W2 - L.W1);
    L.t = unit(L.F - L.W2);
    return L;
}

// Where each joint's housing sits (zero pose): centre, axis, radius. Used for the joint-select highlight.
struct Ring { V3 c, axis; double r; };
inline std::array<Ring, 6> joint_rings(const Layout& L) {
    return {{{L.S - L.up * 35, L.up, 66}, {L.S + L.s * 150, L.s, 66}, {L.E + L.s * 150, L.s, 66},
             {L.Wx + L.s * 10, L.s, 46}, {L.W1 + L.down * 40, L.up, 46}, {L.W2 + L.t * -5, L.t, 46}}};
}

inline Model build(const tk::DHTable& dh) {
    Model m;
    Layout L = layout(dh);
    const V3 up = L.up, a = L.a, s = L.s, t = L.t;
    // link 0: base flange (r 80, Z 0..40) and cable connector
    cylinder(m[0].v[Silver], {0, 0, 0}, {0, 0, 34}, 80);
    cylinder(m[0].v[Cap], {0, 0, 34}, {0, 0, 40}, 76);
    box(m[0].v[Cap], {78, -24, 6}, {128, 24, 32});
    // link 1: tall J1 turret (r 61, Z 40..197) with a silver top cap; the J2 housing sits beside it
    cylinder(m[1].v[Red], {0, 0, 40}, L.S + up * 62, 61);
    band(m[1].v[Silver], {0, 0, 46}, up, 61);
    band(m[1].v[Silver], L.S + up * 62, up, 61);
    cap(m[1].v[Silver], L.S + up * 64, up, 13, 58);
    // link 2: J2 housing beside the turret, upper arm tube, elbow (J3) housing
    for (V3 c : {L.S, L.E}) {
        cylinder(m[2].v[Red], c + s * 64, c + s * 205, 60);
        band(m[2].v[Silver], c + s * 66, s, 60);
        band(m[2].v[Silver], c + s * 203, s, 60);
        cap(m[2].v[Silver], c + s * 205, s, 16, 57);
    }
    capsule(m[2].v[Silver], L.S + s * 150 + a * 55, L.E + s * 150 - a * 55, 44);
    cylinder(m[2].v[Silver], L.S + s * 150 + a * 40, L.S + s * 150 + a * 70, 50);  // flared sleeves
    cylinder(m[2].v[Silver], L.E + s * 150 - a * 70, L.E + s * 150 - a * 40, 50);
    // link 3: elbow hub, forearm tube, J4 drive
    cylinder(m[3].v[Red], L.E - s * 40, L.E + s * 64, 42);
    cap(m[3].v[Silver], L.E - s * 40, s * -1.0, 15, 39);
    band(m[3].v[Silver], L.E + s * 60, s, 42);
    capsule(m[3].v[Silver], L.E + a * 45 + s * 10, L.Wx - a * 45 + s * 10, 33);
    cylinder(m[3].v[Silver], L.E + a * 30 + s * 10, L.E + a * 55 + s * 10, 38);
    cylinder(m[3].v[Silver], L.Wx - a * 55 + s * 10, L.Wx - a * 30 + s * 10, 38);
    cylinder(m[3].v[Red], L.Wx - s * 48, L.Wx + s * 69, 41);
    cap(m[3].v[Silver], L.Wx - s * 48, s * -1.0, 12, 38);
    // link 4: wrist 1 (J4 housing and the column down to J5)
    cylinder(m[4].v[Red], L.Wx + s * 69, L.Wx + s * 150, 41);
    band(m[4].v[Silver], L.Wx + s * 71, s, 41);
    cap(m[4].v[Silver], L.Wx + s * 150, s, 12, 38);
    cylinder(m[4].v[Red], L.W1 + L.down * 68, L.W1, 41);
    // link 5: wrist 2 (J5 column and J6 drive), status light ring
    cylinder(m[5].v[Red], L.W2, L.W2 - L.down * 45.35, 41);
    band(m[5].v[Silver], L.W2 - L.down * 43, L.down, 41);
    cylinder(m[5].v[Red], L.W2 + t * -67, L.W2 + t * 60, 41);
    cap(m[5].v[Silver], L.W2 + t * -67, t * -1.0, 12, 38);
    cylinder(m[5].v[Glow], L.W2 + t * 60, L.W2 + t * 68, 42);
    // link 6: tool flange (63 mm), ending at the flange face
    double l6 = tk::norm(L.F - L.W2);
    cylinder(m[6].v[Silver], L.W2 + t * 68, L.W2 + t * (l6 - 12), 34);
    cylinder(m[6].v[Cap], L.W2 + t * (l6 - 12), L.F, 31.5);

    tk::Frames f0 = tk::fk_frames(tk::Joints{}, dh);
    for (int k = 0; k < 7; k++)
        for (auto& v : m[k].v) to_link(v, tk::inverse(f0[k]));
    return m;
}

// Ring highlight for joint j (0..5), in the frame of link j+1 (it turns with the joint; it is round, so it looks still).
inline std::vector<float> ring_verts(int j, const tk::DHTable& dh) {
    Ring r = joint_rings(layout(dh))[static_cast<size_t>(j)];
    std::vector<float> v;
    cylinder(v, r.c - r.axis * 9, r.c + r.axis * 9, r.r);
    to_link(v, tk::inverse(tk::fk_frames(tk::Joints{}, dh)[static_cast<size_t>(j + 1)]));
    return v;
}

}  // namespace zu7
