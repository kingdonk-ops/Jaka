// Mapping between the headset's tracking space and the robot base frame.
#pragma once
#include <cmath>
#include "gfx.hpp"
#include "kin.hpp"

namespace tk {

// OpenXR space: metres, Y up, -Z forward.  Robot base frame: mm, X = anchor forward, Y = anchor left, Z = up.
// M maps anchor-local OpenXR axes to robot axes.
inline M3 robot_from_xr() {
    M3 M;
    double r[3][3] = {{0, 0, -1}, {-1, 0, 0}, {0, 1, 0}};
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) M.m[i][j] = r[i][j];
    return M;
}

struct Anchor {
    V3 pos{0, 0.8, -0.6};  // metres, stage space
    double yaw = 0;        // radians about +Y
    M3 yaw_R() const {
        M3 A;
        double c = std::cos(yaw), s = std::sin(yaw);
        A.m[0][0] = c; A.m[0][2] = s; A.m[2][0] = -s; A.m[2][2] = c;
        return A;
    }
    // world rotation of the robot base frame
    M3 W() const { return yaw_R() * robot_from_xr().T(); }
    V3 to_robot_mm(V3 world) const { return W().T() * (world - pos) * 1000.0; }
    M3 rot_to_robot(const M3& world) const { return W().T() * world; }
    V3 point_to_world(V3 robot_mm) const { return pos + W() * (robot_mm * 0.001); }
    M3 rot_to_world(const M3& robot) const { return W() * robot; }
    gx::Mat4 mat() const { return gx::mul(gx::from_pose(W(), pos), gx::scale(0.001f, 0.001f, 0.001f)); }
    // Place the robot base at a controller pose: base at its position, robot +X along its horizontal pointing direction.
    bool place(V3 p, const M3& R) {
        V3 fwd = R * V3{0, 0, -1};
        if (std::hypot(fwd.x, fwd.z) < 0.1) return false;  // pointing straight up/down: yaw undefined
        pos = p;
        yaw = std::atan2(-fwd.x, -fwd.z);
        return true;
    }
};

}  // namespace tk
