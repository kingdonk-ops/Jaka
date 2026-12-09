// A realistic-looking JAKA Zu 7 built from simple shapes, with sizes measured from JAKA's STEP model
// ("JAKA Zu 7-V2.0", parts Zu 7 00..06). Shapes are laid out in the zero pose (all joints 0, robot base frame,
// mm, Z up) and then moved into each link's DH frame, so they follow the joints exactly like real meshes would.
// No OpenGL here: it only produces vertex arrays (pos3 + normal3), so it is unit-tested on a PC.
#pragma once
#include <array>
#include <cmath>
#include <vector>

#include "kin.hpp"

namespace zu7 {

using tk::M3;
using tk::V3;

enum Finish { Red, Silver, Cap, Glow, kFinishes };  // JAKA red housings, silver tubes, dark caps, status light ring

struct Part { std::vector<float> v[kFinishes]; };  // vertices per finish, in the link's own frame
using Model = std::array<Part, 7>;         // link 0 = base .. link 6 = flange

inline void basis(V3 axis, V3& u, V3& w) {
    V3 ref = std::fabs(axis.z) < 0.9 ? V3{0, 0, 1} : V3{1, 0, 0};
    u = tk::cross(axis, ref);
    u = u * (1.0 / tk::norm(u));
    w = tk::cross(axis, u);
}

inline void put(std::vector<float>& v, V3 p, V3 n) {
    v.insert(v.end(), {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z),
                       static_cast<float>(n.x), static_cast<float>(n.y), static_cast<float>(n.z)});
}

// Closed cylinder from a to b (zero-pose mm), smooth sides, flat caps.
inline void cylinder(std::vector<float>& v, V3 a, V3 b, double r, int n = 36) {
    V3 ax = b - a;
    ax = ax * (1.0 / tk::norm(ax));
    V3 u, w;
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

inline void sphere(std::vector<float>& v, V3 c, double r, int st = 14, int sl = 28) {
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

// Where each joint's housing sits (zero pose): centre, axis, radius. Used for the joint-select highlight.
struct Ring { V3 c, axis; double r; };
inline std::array<Ring, 6> joint_rings() {
    double z = 120.15;
    return {{{{0, 0, 85}, {0, 0, 1}, 66}, {{0, 150, z}, {0, 1, 0}, 66}, {{360, 150, z}, {0, 1, 0}, 66},
             {{663.5, 10, z}, {0, 1, 0}, 46}, {{663.5, 115, 80}, {0, 0, 1}, 46}, {{663.5, 120, 6.65}, {0, 1, 0}, 46}}};
}

inline Model build(const tk::DHTable& dh) {
    Model m;
    const double z = 120.15;  // shoulder / elbow / wrist-1 axis height
    // link 0: base (X -82..130, Y +-79, Z 0..40)
    cylinder(m[0].v[Silver], {0, 0, 0}, {0, 0, 34}, 80);
    cylinder(m[0].v[Cap], {0, 0, 34}, {0, 0, 40}, 76);
    box(m[0].v[Cap], {78, -24, 6}, {128, 24, 32});  // cable connector
    // link 1: shoulder (X,Y +-61, Z 40..197): turret + joint-2 drive across Y -62..64
    cylinder(m[1].v[Red], {0, 0, 48}, {0, 0, z}, 60);
    cylinder(m[1].v[Red], {0, -56, z}, {0, 64, z}, 62);
    cylinder(m[1].v[Silver], {0, -62, z}, {0, -56, z}, 54);
    cylinder(m[1].v[Cap], {0, 0, 40}, {0, 0, 48}, 61);
    // link 2: upper arm (X -62..422, Y 64..221, Z 60..180): two drive housings joined by a tube
    cylinder(m[2].v[Red], {0, 64, z}, {0, 212, z}, 60);
    cylinder(m[2].v[Silver], {0, 212, z}, {0, 221, z}, 52);
    cylinder(m[2].v[Red], {360, 64, z}, {360, 212, z}, 60);
    cylinder(m[2].v[Silver], {360, 212, z}, {360, 221, z}, 52);
    capsule(m[2].v[Silver], {40, 150, z}, {320, 150, z}, 47);
    // link 3: forearm (X 301..705, Y -55..70, Z 80..161): elbow hub, tube, wrist-1 drive
    cylinder(m[3].v[Red], {360, -40, z}, {360, 64, z}, 41);
    cylinder(m[3].v[Silver], {360, -48, z}, {360, -40, z}, 36);
    capsule(m[3].v[Silver], {380, 10, z}, {640, 10, z}, 34);
    cylinder(m[3].v[Red], {663.5, -48, z}, {663.5, 69, z}, 41);
    cylinder(m[3].v[Silver], {663.5, -55, z}, {663.5, -48, z}, 36);
    // link 4: wrist 1 (X 623..704, Y 69..157, Z 52..177)
    cylinder(m[4].v[Red], {663.5, 69, z}, {663.5, 150, z}, 41);
    cylinder(m[4].v[Red], {663.5, 115, 52}, {663.5, 115, z}, 41);
    cylinder(m[4].v[Silver], {663.5, 150, z}, {663.5, 157, z}, 36);
    // link 5: wrist 2 (X 623..704, Y 47..190, Z -35..52)
    cylinder(m[5].v[Red], {663.5, 115, 6.65}, {663.5, 115, 52}, 41);
    cylinder(m[5].v[Red], {663.5, 55, 6.65}, {663.5, 182, 6.65}, 41);
    cylinder(m[5].v[Silver], {663.5, 182, 6.65}, {663.5, 190, 6.65}, 36);
    cylinder(m[5].v[Glow], {663.5, 47, 6.65}, {663.5, 55, 6.65}, 42);  // status light ring
    // link 6: tool flange (63 mm, Y 8..47)
    cylinder(m[6].v[Silver], {663.5, 20, 6.65}, {663.5, 47, 6.65}, 34);
    cylinder(m[6].v[Cap], {663.5, 8.01, 6.65}, {663.5, 20, 6.65}, 31.5);

    tk::Frames f0 = tk::fk_frames(tk::Joints{}, dh);
    for (int k = 0; k < 7; k++)
        for (auto& v : m[k].v) to_link(v, tk::inverse(f0[k]));
    return m;
}

// Ring highlight for joint j (0..5), in the frame of link j+1 (it turns with the joint; it is round, so it looks still).
inline std::vector<float> ring_verts(int j, const tk::DHTable& dh) {
    Ring r = joint_rings()[static_cast<size_t>(j)];
    std::vector<float> v;
    cylinder(v, r.c - r.axis * 9, r.c + r.axis * 9, r.r);
    to_link(v, tk::inverse(tk::fk_frames(tk::Joints{}, dh)[static_cast<size_t>(j + 1)]));
    return v;
}

}  // namespace zu7
