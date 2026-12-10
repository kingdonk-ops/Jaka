// Kinematics helpers. Units: mm and radians. Header-only, no Android dependencies (unit-tested on PC).
#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace tk {

struct V3 {
    double x = 0, y = 0, z = 0;
    V3() = default;
    V3(double a, double b, double c) : x(a), y(b), z(c) {}
    double operator[](int i) const { return i == 0 ? x : i == 1 ? y : z; }
    double& operator[](int i) { return i == 0 ? x : i == 1 ? y : z; }
};
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double norm(V3 a) { return std::sqrt(dot(a, a)); }

struct M3 {
    double m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    V3 col(int j) const { return {m[0][j], m[1][j], m[2][j]}; }
    M3 T() const { M3 r; for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) r.m[i][j] = m[j][i]; return r; }
};
inline M3 operator*(const M3& a, const M3& b) {
    M3 r;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) r.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
    return r;
}
inline V3 operator*(const M3& a, V3 v) {
    return {a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z,
            a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
            a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z};
}

struct Pose { M3 R; V3 p; };
inline Pose operator*(const Pose& a, const Pose& b) { return {a.R * b.R, a.R * b.p + a.p}; }

constexpr double kDeg = M_PI / 180.0;

// One row per joint i, in JAKA's (modified / Craig) DH convention, exactly as get_dh_param reports it:
// frame i = frame i-1 * Rx(alpha) * Tx(a) * Rz(q_i + offset) * Tz(d).  a, d in mm; alpha, offset in rad.
// Joint i turns about the z axis of frame i.
struct DH { double alpha, a, d, offset; };
using DHTable = std::array<DH, 6>;
using Joints = std::array<double, 6>;
using Frames = std::array<Pose, 7>;  // base, joint frames 1..6 (last = flange)

// JAKA Zu 7 in the form JAKA's controller reports DH tables (see the TCP/IP protocol's get_dh_param example).
inline DHTable zu7_dh() {
    return {{{0, 0, 120.15, 0}, {90 * kDeg, 0, 0, 0}, {0, 360, 0, 0},
             {0, 303.5, -115.01, 0}, {90 * kDeg, 0, 113.5, 0}, {-90 * kDeg, 0, 107.0, 0}}};
}

// The same arm with the wrist offset on the other side (d4 and alpha6 flipped). This is the libjaka driver's Zu 7
// model, and it matches photos of the real robot. The app tests both against the robot's reported TCP on connect.
inline DHTable mirror_dh(DHTable d) {
    d[3].d = -d[3].d;
    d[5].alpha = -d[5].alpha;
    return d;
}

inline Pose dh_pose(const DH& h, double theta) {
    double ca = std::cos(h.alpha), sa = std::sin(h.alpha), ct = std::cos(theta), st = std::sin(theta);
    Pose P;
    double r[3][3] = {{ct, -st, 0}, {st * ca, ct * ca, -sa}, {st * sa, ct * sa, ca}};
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) P.R.m[i][j] = r[i][j];
    P.p = {h.a, -h.d * sa, h.d * ca};
    return P;
}

inline Frames fk_frames(const Joints& q, const DHTable& dh) {
    Frames f;
    for (int i = 0; i < 6; i++) f[i + 1] = f[i] * dh_pose(dh[i], q[i] + dh[i].offset);
    return f;
}

inline Pose inverse(const Pose& P) { M3 Rt = P.R.T(); return {Rt, Rt * (P.p * -1.0)}; }

inline M3 exp_so3(V3 w) {
    double th = norm(w);
    if (th < 1e-12) return M3{};
    V3 k = w * (1.0 / th);
    double K[3][3] = {{0, -k.z, k.y}, {k.z, 0, -k.x}, {-k.y, k.x, 0}};
    double s = std::sin(th), c = 1 - std::cos(th);
    M3 R;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            double kk = K[i][0] * K[0][j] + K[i][1] * K[1][j] + K[i][2] * K[2][j];
            R.m[i][j] = (i == j ? 1.0 : 0.0) + s * K[i][j] + c * kk;
        }
    return R;
}

inline V3 log_so3(const M3& R) {
    double tr = R.m[0][0] + R.m[1][1] + R.m[2][2];
    double th = std::acos(std::clamp((tr - 1) / 2, -1.0, 1.0));
    if (th < 1e-9) return {};
    if (M_PI - th < 1e-6) {  // near 180 deg the usual formula divides by ~0
        int i = 0;
        for (int k = 1; k < 3; k++) if (R.m[k][k] > R.m[i][i]) i = k;
        double aii = (R.m[i][i] + 1) / 2;
        V3 v;
        for (int k = 0; k < 3; k++) v[k] = ((R.m[k][i] + (k == i ? 1.0 : 0.0)) / 2) / std::sqrt(aii);
        return v * th;
    }
    return V3{R.m[2][1] - R.m[1][2], R.m[0][2] - R.m[2][0], R.m[1][0] - R.m[0][1]} * (th / (2 * std::sin(th)));
}

// JAKA rx, ry, rz (rad): R = Rz(rz) * Ry(ry) * Rx(rx)
inline M3 rpy_to_R(double rx, double ry, double rz) {
    double cx = std::cos(rx), sx = std::sin(rx), cy = std::cos(ry), sy = std::sin(ry), cz = std::cos(rz), sz = std::sin(rz);
    M3 R;
    double r[3][3] = {{cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx},
                      {sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx},
                      {-sy, cy * sx, cy * cx}};
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) R.m[i][j] = r[i][j];
    return R;
}

inline V3 R_to_rpy(const M3& R) {
    double ry = std::asin(-std::clamp(R.m[2][0], -1.0, 1.0));
    if (std::cos(ry) < 1e-6) return {0.0, ry, std::atan2(-R.m[0][1], R.m[1][1])};  // gimbal lock
    return {std::atan2(R.m[2][1], R.m[2][2]), ry, std::atan2(R.m[1][0], R.m[0][0])};
}

// Solve A x = b (6x6) by Gaussian elimination with partial pivoting.
inline bool solve6(double A[6][6], double b[6]) {
    for (int c = 0; c < 6; c++) {
        int piv = c;
        for (int r = c + 1; r < 6; r++) if (std::fabs(A[r][c]) > std::fabs(A[piv][c])) piv = r;
        if (std::fabs(A[piv][c]) < 1e-15) return false;
        if (piv != c) { std::swap(A[piv], A[c]); std::swap(b[piv], b[c]); }
        for (int r = c + 1; r < 6; r++) {
            double f = A[r][c] / A[c][c];
            for (int k = c; k < 6; k++) A[r][k] -= f * A[c][k];
            b[r] -= f * b[c];
        }
    }
    for (int r = 5; r >= 0; r--) {
        for (int k = r + 1; k < 6; k++) b[r] -= A[r][k] * b[k];
        b[r] /= A[r][r];
    }
    return true;
}

// Damped least squares IK, warm-started from q0. Returns best joints found (closest if unreachable).
inline Joints ik(V3 p, const M3& R, Joints q, const DHTable& dh, const std::array<std::array<double, 2>, 6>& lim,
                 int iters = 20, double damping = 0.02) {
    for (int it = 0; it < iters; it++) {
        Frames T = fk_frames(q, dh);
        V3 pe = T[6].p;
        V3 ep = (p - pe) * 0.001, er = log_so3(R * T[6].R.T());
        double e[6] = {ep.x, ep.y, ep.z, er.x, er.y, er.z};
        double en = 0;
        for (double v : e) en += v * v;
        if (en < 1e-12) break;
        double J[6][6];
        for (int i = 0; i < 6; i++) {  // joint i+1 turns about z of frame i+1
            V3 z = T[i + 1].R.col(2), lin = cross(z, (pe - T[i + 1].p) * 0.001);
            J[0][i] = lin.x; J[1][i] = lin.y; J[2][i] = lin.z; J[3][i] = z.x; J[4][i] = z.y; J[5][i] = z.z;
        }
        double A[6][6];
        for (int r = 0; r < 6; r++)
            for (int c = 0; c < 6; c++) {
                double s = 0;
                for (int k = 0; k < 6; k++) s += J[r][k] * J[c][k];
                A[r][c] = s + (r == c ? damping * damping : 0);
            }
        if (!solve6(A, e)) break;
        for (int i = 0; i < 6; i++) {
            double dq = 0;
            for (int r = 0; r < 6; r++) dq += J[r][i] * e[r];
            q[i] = std::clamp(q[i] + dq, lim[i][0], lim[i][1]);
        }
    }
    return q;
}

// One control step of hand/jog motion: the joints that put the flange at (p, R), found from the previous joints so
// the arm never flips to another configuration. Each joint stays inside its limits less `margin` (a joint already
// past that may only move back), and no joint moves more than `max_step` (rad) - near a singularity the whole step
// is scaled down instead. Returns the new joints; `reached` says whether they hit the target (else the closest
// pose the arm can get to).
inline Joints ik_track(V3 p, const M3& R, const Joints& q0, const DHTable& dh, const std::array<std::array<double, 2>, 6>& limits,
                       double margin, double max_step, bool& reached) {
    std::array<std::array<double, 2>, 6> lim;
    for (int i = 0; i < 6; i++) {
        lim[i][0] = std::min(limits[i][0] + margin, q0[i]);
        lim[i][1] = std::max(limits[i][1] - margin, q0[i]);
    }
    Joints q = ik(p, R, q0, dh, lim, 12, 0.03);
    double worst = 0;
    for (int i = 0; i < 6; i++) worst = std::max(worst, std::fabs(q[i] - q0[i]));
    if (worst > max_step) {
        double k = max_step / worst;
        for (int i = 0; i < 6; i++) q[i] = q0[i] + (q[i] - q0[i]) * k;
    }
    Pose f = fk_frames(q, dh)[6];
    reached = worst <= max_step && norm(f.p - p) < 1.0 && norm(log_so3(R * f.R.T())) < 0.01;
    return q;
}

}  // namespace tk
