// Checks the headset<->robot frame mapping and drawing math. Needs a GLES3 header to compile
// (the real one on Android; on PC the CI uses tests/stubs).
#include <cstdio>
#include <cstdlib>
#include "anchor.hpp"
#include "gfx.hpp"
using namespace tk;
#define CHECK(c) do { if (!(c)) { std::printf("FAILED line %d: %s\n", __LINE__, #c); std::exit(1); } } while (0)
static bool near(V3 a, V3 b, double e = 1e-6) { return norm(a - b) < e; }

int main() {
    Anchor A;
    // controller held level, pointing to world -X (user turned left) at 1 m height
    M3 R = exp_so3({0, M_PI / 2, 0});  // yaw +90 deg about +Y: local -Z -> world -X
    CHECK(near(R * V3{0, 0, -1}, {-1, 0, 0}));
    CHECK(A.place({2, 1, 3}, R));
    CHECK(near(A.point_to_world({0, 0, 0}), {2, 1, 3}));
    CHECK(near(A.point_to_world({1000, 0, 0}), {1, 1, 3}));          // robot +X = where the controller pointed
    CHECK(near(A.point_to_world({0, 0, 1000}), {2, 2, 3}));          // robot +Z = up
    CHECK(near(A.point_to_world({0, 1000, 0}), {2, 1, 4}));          // robot +Y = left of the pointing direction
    M3 W = A.W();
    CHECK(std::fabs(dot(cross(W.col(0), W.col(1)), W.col(2)) - 1) < 1e-9);  // right-handed, proper rotation
    for (V3 p : {V3{100, -50, 300}, V3{-400, 220, 0}}) CHECK(near(A.to_robot_mm(A.point_to_world(p)), p, 1e-9));
    M3 tool = rpy_to_R(0.3, -0.2, 1.1), back = A.rot_to_robot(A.rot_to_world(tool));
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) CHECK(std::fabs(back.m[i][j] - tool.m[i][j]) < 1e-12);
    CHECK(!A.place({0, 0, 0}, exp_so3({M_PI / 2, 0, 0})));     // pointing straight up: refused

    // mirror: moving the hand 10 cm toward robot +X moves the target 100 mm in +X
    V3 h0{1.5, 1.2, 3.1};
    CHECK(near(A.to_robot_mm(h0 + V3{-0.1, 0, 0}) - A.to_robot_mm(h0), {100, 0, 0}, 1e-9));

    // render matrix agrees with to_world
    gx::Mat4 m = A.mat();
    V3 p{120, -80, 500}, w = A.point_to_world(p);
    float x = m.m[0] * p.x + m.m[4] * p.y + m.m[8] * p.z + m.m[12];
    float z = m.m[2] * p.x + m.m[6] * p.y + m.m[10] * p.z + m.m[14];
    CHECK(std::fabs(x - w.x) < 1e-5 && std::fabs(z - w.z) < 1e-5);

    // invert_rigid
    gx::Mat4 T = gx::from_pose(rpy_to_R(0.4, 0.1, -0.7), {1, 2, 3}), I = gx::mul(T, gx::invert_rigid(T));
    for (int k = 0; k < 16; k++) CHECK(std::fabs(I.m[k] - (k % 5 == 0 ? 1 : 0)) < 1e-5);

    // projection: a point straight ahead on the optical axis maps to depth in (-1, 1) and centre for a symmetric fov
    gx::Mat4 P = gx::projection(-0.8f, 0.8f, 0.8f, -0.8f, 0.05f, 50.f);
    float cz = P.m[10] * -2 + P.m[14], cw = P.m[11] * -2;
    CHECK(cw > 0 && cz / cw > -1 && cz / cw < 1);

    // segment: unit cylinder top lands on b
    gx::Mat4 S = gx::segment({0, 0, 0}, {0.3, 0.4, 0}, 0.02f);
    CHECK(std::fabs(S.m[4] - 0.3f) < 1e-6 && std::fabs(S.m[5] - 0.4f) < 1e-6);

    // text wrapping
    std::vector<std::string> L;
    std::string msg = "E-STOP: cannot reach 192.168.1.100:10001 (Connection refused) (hold Y to retry)", joined;
    gx::wrap(msg, 30, L, 6);
    for (auto& l : L) { CHECK(l.size() <= 30); joined += (joined.empty() ? "" : " ") + l; }
    CHECK(joined == msg);  // nothing lost
    L.clear();
    gx::wrap(std::string(70, 'x'), 30, L, 6);  // over-long word is split, not dropped
    CHECK(L.size() == 3 && L[2].size() == 10);
    CHECK(!gx::text_verts({"OK"}).empty());

    std::printf("app math checks passed\n");
}
