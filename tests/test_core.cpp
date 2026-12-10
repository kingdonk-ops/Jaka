// Tests the headset's safety/kinematics/protocol core on a PC, against a fake JAKA controller.
// Build & run:  g++ -std=c++17 -O2 -pthread -I../app/src/main/cpp/core test_core.cpp ../app/src/main/cpp/core/robot.cpp -o t && ./t
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <random>
#include <thread>
#include <set>
#include <vector>

#include "jaka_protocol.hpp"
#include "robot.hpp"

using namespace tk;
#define CHECK(c) do { if (!(c)) { std::printf("FAILED line %d: %s\n", __LINE__, #c); std::exit(1); } } while (0)

static void sleep_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

template <class F> static bool wait_for(F f, double s) {
    double end = now_s() + s;
    while (now_s() < end) { if (f()) return true; sleep_ms(5); }
    return false;
}

// ---------- fake JAKA controller ----------
struct FakeJaka {
    int cmd_port = 0, status_port = 0;
    std::atomic<bool> run{true}, push_status{true}, fail_servo{false}, answer_poll{true}, push_tcp{true};
    std::mutex m;
    std::vector<std::string> cmds;  // every cmdName received, in order
    std::set<std::string> unsupported{"set_auto_manual_mode", "get_curr_tool_id"};
    std::atomic<int> merged{0};
    std::string last_servo, last_servo_j;
    double q_deg[6] = {-14.8, 87, -91.3, 94.3, 90, 104.8};
    std::string tool = "[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]";
    int user_id = 0;
    double tcp[6] = {450, 0, 350, 180, 0, 0};  // mm, deg (updated from the model in main)
    int lfd_c, lfd_s;
    std::thread tc, ts;

    static int listen_any(int& port) {
        int fd = socket(AF_INET, SOCK_STREAM, 0), one = 1;
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        bind(fd, (sockaddr*)&a, sizeof a);
        listen(fd, 4);
        socklen_t l = sizeof a;
        getsockname(fd, (sockaddr*)&a, &l);
        port = ntohs(a.sin_port);
        return fd;
    }

    FakeJaka() {
        lfd_c = listen_any(cmd_port);
        lfd_s = listen_any(status_port);
        tc = std::thread([this] {
            while (run) {
                int fd = accept(lfd_c, nullptr, nullptr);
                if (fd < 0) return;
                std::string buf, obj;
                char tmp[4096];
                ssize_t n;
                while ((n = recv(fd, tmp, sizeof tmp, 0)) > 0) {
                    // like the real controller (firmware 1.7.1): whatever one read returns is parsed as ONE command
                    buf.assign(tmp, n);
                    int objs = 0;
                    for (std::string probe = buf, o; pop_json_object(probe, o);) objs++;
                    std::string nm = objs == 1 ? json_string(buf, "cmdName") : "";
                    if (objs != 1 || unsupported.count(nm)) {
                        merged += objs > 1;
                        const char* e = "{\"errorCode\": \"1\", \"errorMsg\": \"Exception: function call failed\"}";
                        send(fd, e, std::strlen(e), MSG_NOSIGNAL);
                        continue;
                    }
                    while (pop_json_object(buf, obj)) {
                        std::string name = json_string(obj, "cmdName");
                        bool bad = (name == "servo_p" || name == "servo_j") && fail_servo;
                        bool poll = name == "get_joint_pos" || name == "get_tcp_pos" || name == "get_robot_state";
                        if (poll && !answer_poll) continue;
                        if (!poll) {
                            std::lock_guard<std::mutex> g(m);
                            std::string tag = name;
                            if (name == "servo_move") tag += json_string(obj, "relFlag");
                            if (name == "set_servo_move_filter") tag += json_string(obj, "filter_type");
                            cmds.push_back(tag);
                            if (name == "servo_p") last_servo = obj;
                            if (name == "servo_j") last_servo_j = obj;
                        }
                        std::string extra;
                        if (name == "get_curr_tool_offset") extra = ",\"tool_offset\": " + tool;
                        char pb[256];
                        if (name == "get_joint_pos") {
                            std::snprintf(pb, sizeof pb, ",\"joint_pos\":[%f,%f,%f,%f,%f,%f]", q_deg[0], q_deg[1], q_deg[2], q_deg[3], q_deg[4], q_deg[5]);
                            extra = pb;
                        }
                        if (name == "get_tcp_pos") {
                            std::snprintf(pb, sizeof pb, ",\"tcp_pos\":[%f,%f,%f,%f,%f,%f]", tcp[0], tcp[1], tcp[2], tcp[3], tcp[4], tcp[5]);
                            extra = pb;
                        }
                        if (name == "get_robot_state") extra = ",\"enable\": \"robot_enabled\", \"power\": \"powered_on\"";
                        if (name == "get_port10000_delay_ms") extra = ",\"port10000_delay_ms\":2000";
                        if (name == "get_version") extra = ",\"robot_name\":\"JAKA Zu 7\",\"version\":\"2.1.4\"";
                        if (name == "get_dh_param")  // integer errorCode, as some controllers send it
                            extra = ",\"dh_param\": [[0.0, 90.0, 0.0, 0.0, 90.0, -90.0], [0.0, 0.0, 360.0, 303.5, 0.0, 0.0],"
                                    " [120.15, 0.0, 0.0, -115.01, 113.5, 107.0], [0.7546, 0.4083, 0.339, 0.364, -0.4044, 1.0143]]";  // real home offsets
                        std::string r = "{\"cmdName\":\"" + name + "\",\"errorCode\":" + (bad ? "\"9\"" : "0") +
                                        ",\"errorMsg\":\"" + (bad ? "protective stop" : "") + "\"" + extra + "}";
                        send(fd, r.data(), r.size(), MSG_NOSIGNAL);
                    }
                }
                close(fd);
            }
        });
        ts = std::thread([this] {
            while (run) {
                int fd = accept(lfd_s, nullptr, nullptr);
                if (fd < 0) return;
                while (run) {
                    if (push_status) {
                        char b[512];
                        std::snprintf(b, sizeof b,
                                      "{\"len\":1,\"joint_actual_position\":[%f,%f,%f,%f,%f,%f],\"x\":{\"s\":\"a}b\"},"
                                      "\"actual_position\":[%f,%f,%f,%f,%f,%f],\"emergency_stop\":0,\"protective_stop\":0,"
                                      "\"powered_on\":1,\"enabled\":true,\"inpos\":false,\"task_mode\":2,\"current_user_id\":%d,\"errcode\":\"0x0\"}",
                                      q_deg[0], q_deg[1], q_deg[2], q_deg[3], q_deg[4], q_deg[5],
                                      tcp[0], tcp[1], tcp[2], tcp[3], tcp[4], tcp[5], user_id);
                        if (send(fd, b, std::strlen(b), MSG_NOSIGNAL) < 0) break;
                    }
                    sleep_ms(8);
                }
                close(fd);
            }
        });
    }
    ~FakeJaka() {
        run = false;
        shutdown(lfd_c, SHUT_RDWR); shutdown(lfd_s, SHUT_RDWR);
        close(lfd_c); close(lfd_s);
        tc.join(); ts.join();
    }
    std::vector<std::string> log() { std::lock_guard<std::mutex> g(m); return cmds; }
    int count(const std::string& c) { int n = 0; for (auto& s : log()) n += s == c; return n; }
};

int main() {
    std::mt19937 rng(0);
    std::uniform_real_distribution<double> U(-3, 3), small(-0.05, 0.05);

    // ---- config ----
    Config cfg;
    CHECK(cfg.warnings.empty());
    CHECK(cfg.sim && cfg.cmd_port == 10001 && std::fabs(cfg.joint_limits[1][1] - 265 * kDeg) < 1e-9);
    { Config c; c.parse("max_lin_speed_mm_s = abc\nfoo = 1\nrate_hz = 5\nnonsense\nws_min = 1 2 3\n"); CHECK(c.warnings.size() == 4 && c.ws_min.z == 3 && c.rate_hz == 125); }
    { Config c; c.parse("dh1 = 0 90 120.15 0\ntool_id = 3\njoint_speed_deg_s = 500\nmdh4 = 0 303.5 -115 1\n");
      CHECK(c.warnings.size() == 1 && c.tool_id == 3 && c.joint_speed_deg_s == 30 && c.dh[3].d == -115 && std::fabs(c.dh[3].offset - kDeg) < 1e-12); }
    CHECK(cfg.robot_ip == "10.5.5.100");

    // ---- Zu 7 models: as JAKA reports it, and mirrored (wrist on the side the real robot has it) ----
    {
        Frames z = fk_frames(Joints{}, cfg.dh);
        CHECK(norm(z[1].p - V3{0, 0, 120.15}) < 1e-9 && norm(z[4].p - V3{663.5, 115.01, 120.15}) < 1e-9);
        CHECK(norm(z[6].p - V3{663.5, 8.01, 6.65}) < 1e-9 && z[6].R.col(2).y < -0.999);  // flange points -Y
        Frames m = fk_frames(Joints{}, mirror_dh(cfg.dh));
        CHECK(!cfg.model_mirror && norm(m[4].p - V3{663.5, -115.01, 120.15}) < 1e-9 && norm(m[6].p - V3{663.5, -8.01, 6.65}) < 1e-9);
        // mirrored chain = the reported one reflected in the XZ plane, with joints 1 and 5 turning the other way
        Joints q{0.3, 1.1, -0.7, 0.4, 0.9, -1.2}, qm{-0.3, 1.1, -0.7, 0.4, -0.9, -1.2};
        Frames fa = fk_frames(q, cfg.dh), fb = fk_frames(qm, mirror_dh(cfg.dh));
        for (int k = 1; k < 7; k++) CHECK(norm(fb[k].p - V3{fa[k].p.x, -fa[k].p.y, fa[k].p.z}) < 1e-6);
        // model check: picks whichever model reproduces the robot's TCP with the tool offset
        Pose tool{rpy_to_R(0, 0, 30 * kDeg), {0, 0, 130}};
        Pose tcp_b = fk_frames(q, mirror_dh(cfg.dh))[6] * tool;
        ModelCheck mc = check_model(cfg.dh, mirror_dh(cfg.dh), q, tool, tcp_b);
        CHECK(mc.pick == 1 && mc.err_b < 1e-6 && mc.err_a > 20);
        CHECK(check_model(cfg.dh, mirror_dh(cfg.dh), q, tool, fk_frames(q, cfg.dh)[6] * tool).pick == 0);
        CHECK(check_model(cfg.dh, mirror_dh(cfg.dh), q, Pose{}, tcp_b).pick == -1);  // wrong tool offset: undecided
        DHTable d;
        CHECK(parse_dh_param("{\"dh_param\": [[0.0, 90.0, 0.0, 0.0, 90.0, -90.0],[0,0,360,303.5,0,0],[120.15,0,0,-115.01,113.5,107],[0,0,0,0,0,0]]}", d));
        for (int i = 0; i < 6; i++) CHECK(std::fabs(d[i].alpha - cfg.dh[i].alpha) < 1e-9 && d[i].a == cfg.dh[i].a && d[i].d == cfg.dh[i].d);
        CHECK(!parse_dh_param("{\"dh_param\": [[0,0,0,0,0,0],[0,0,0,0,0,0],[0,0,0,0,0,0],[0,0,0,0,0,0]]}", d));
        CHECK(!parse_dh_param("{\"errorCode\":\"1\"}", d));
        CHECK(std::string(jaka::describe_error("9")) == "protective stop" && std::string(jaka::describe_error("x")) == "error");
    }

    // ---- joint limiter ----
    {
        JointLimiter J(cfg);
        J.reset(cfg.sim_start);
        double t = 0, dt = 1 / cfg.rate_hz;
        J.on_cmd(true, 2, 1, t); J.tick(t, dt);
        CHECK(!J.engaged && J.cmd == cfg.sim_start);  // must release first
        J.on_cmd(false, 2, 0, t);
        for (int k = 0; k < 125; k++) { t += dt; J.on_cmd(true, 2, 1, t); J.tick(t, dt); }
        CHECK(std::fabs(J.cmd[2] - (cfg.sim_start[2] + cfg.joint_speed_deg_s * kDeg)) < 1e-6);  // 1 s at jog speed
        for (int i : {0, 1, 3, 4, 5}) CHECK(J.cmd[i] == cfg.sim_start[i]);                      // others untouched
        for (int k = 0; k < 20000; k++) { t += dt; J.on_cmd(true, 2, 1, t); J.tick(t, dt); }
        CHECK(std::fabs(J.cmd[2] - (cfg.joint_limits[2][1] - cfg.joint_margin_deg * kDeg)) < 1e-9);  // stops short of limit
        double before = J.cmd[1];
        t += cfg.timeout_s + 0.01;
        J.tick(t, dt);
        CHECK(!J.engaged && J.cmd[1] == before);  // headset silent -> hold
    }

    // ---- rotations ----
    for (int k = 0; k < 300; k++) {
        double rx = U(rng), ry = U(rng) / 2.2, rz = U(rng);
        M3 R = rpy_to_R(rx, ry, rz), R2;
        V3 e = R_to_rpy(R);
        R2 = rpy_to_R(e.x, e.y, e.z);
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) CHECK(std::fabs(R.m[i][j] - R2.m[i][j]) < 1e-9);
        V3 w{U(rng), U(rng), U(rng)};
        if (norm(w) > 3.1) continue;
        M3 A = exp_so3(w), B = exp_so3(log_so3(A));
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) CHECK(std::fabs(A.m[i][j] - B.m[i][j]) < 1e-6);
    }
    { M3 A = exp_so3({M_PI - 1e-8, 0, 0}), B = exp_so3(log_so3(A)); CHECK(std::fabs(A.m[1][1] - B.m[1][1]) < 1e-6); }
    { M3 A = rpy_to_R(0.3, M_PI / 2, 1.0); V3 e = R_to_rpy(A); M3 B = rpy_to_R(e.x, e.y, e.z); CHECK(std::fabs(A.m[0][1] - B.m[0][1]) < 1e-9); }

    // ---- IK tracks small moves ----
    Joints q = cfg.sim_start;
    for (int k = 0; k < 300; k++) {
        Joints g = q;
        for (auto& v : g) v += small(rng);
        Pose T = fk_frames(g, cfg.model())[6];
        q = ik(T.p, T.R, q, cfg.model(), cfg.joint_limits);
        CHECK(norm(fk_frames(q, cfg.model())[6].p - T.p) < 0.1);
    }
    { Pose T = fk_frames(cfg.sim_start, cfg.model())[6]; CHECK(T.R.m[2][2] < -0.99 && T.p.x > 350); }  // sim starts tool-down

    // ---- limiter ----
    {
        Pose p0 = fk_frames(cfg.sim_start, cfg.model())[6];
        Limiter L(cfg);
        L.reset(p0.p, p0.R);
        double dt = 1 / cfg.rate_hz, t = 0;
        auto step = [&](Mode m, bool d, V3 p, const M3& R) { t += dt; L.on_cmd(m, d, p, R, t); L.tick(t, dt); };
        V3 hand{0, 0, 1000};
        step(Mode::Mirror, true, hand + V3{100, 0, 0}, p0.R);
        CHECK(norm(L.cmd_p - p0.p) < 1e-9 && !L.engaged);  // must release trigger first
        step(Mode::Mirror, false, hand, p0.R);
        step(Mode::Mirror, true, hand, p0.R);
        CHECK(L.engaged && norm(L.cmd_p - p0.p) < 1e-9);  // clutching in doesn't move
        step(Mode::Mirror, true, hand + V3{50, 0, 0}, p0.R);
        CHECK(norm(L.cmd_p - p0.p) <= cfg.max_lin_speed_mm_s * dt + 1e-9);
        step(Mode::Mirror, true, hand + V3{500, 0, 0}, p0.R);
        CHECK(!L.engaged);  // glitch latches
        step(Mode::Mirror, true, hand + V3{50, 0, 0}, p0.R);
        CHECK(!L.engaged);
        step(Mode::Mirror, false, hand, p0.R);
        step(Mode::Mirror, true, hand, p0.R);
        CHECK(L.engaged);
        V3 before = L.cmd_p;
        t += cfg.timeout_s + 0.01;
        L.tick(t, dt);
        CHECK(!L.engaged && norm(before - L.cmd_p) < 1e-9);  // headset silent -> hold
        step(Mode::Grab, false, p0.p, p0.R);
        for (int k = 0; k < 4000; k++) step(Mode::Grab, true, {5000, 0, -500}, p0.R);
        for (int i = 0; i < 3; i++) CHECK(L.cmd_p[i] >= cfg.ws_min[i] - 1e-6 && L.cmd_p[i] <= cfg.ws_max[i] + 1e-6);
        CHECK(norm(L.cmd_p - V3{0, 0, cfg.dh[0].d}) <= cfg.max_reach_mm + 1e-6);
        M3 Rb = L.cmd_R, goal = exp_so3({0, 0, M_PI / 2}) * p0.R;
        step(Mode::Grab, true, L.cmd_p, goal);
        CHECK(norm(log_so3(L.cmd_R * Rb.T())) <= cfg.max_ang_speed_deg_s * kDeg * dt + 1e-9);
        CHECK(norm(L.clamp_workspace({0, 0, 400}) - V3{cfg.min_xy_mm, 0, 400}) < 1e-9);
    }

    // ---- robot parked outside the workspace (upright, close to the column): it must still follow ----
    {
        Limiter L(cfg);
        V3 park{60, -115, 950};  // above ws_max z, inside min_xy, beyond reach
        M3 R0;
        L.reset(park, R0);
        CHECK(L.outside_workspace());
        double dt = 1 / cfg.rate_hz, t = 0;
        auto step = [&](V3 hand) { t += dt; L.on_cmd(Mode::Mirror, true, hand, R0, t); L.tick(t, dt); };
        L.on_cmd(Mode::Mirror, false, {}, R0, t);
        V3 hand{0, 0, 1000};
        for (int k = 0; k < 125; k++) step(hand + V3{k * 2.0, 0, -k * 2.0});  // move out and down: 250 mm each
        CHECK(L.engaged && L.cmd_p.x > park.x + 100 && L.cmd_p.z < park.z - 100);  // followed, no glitch latch
        V3 before = L.cmd_p;
        for (int k = 0; k < 50; k++) step(hand + V3{250, 0, -250} + V3{0, 0, k * 10.0});  // try to go up past where it started
        V3 sh{0, 0, cfg.dh[0].d};
        double start_reach = norm(park - sh);
        CHECK(L.cmd_p.z <= park.z + 1e-6 && norm(L.cmd_p - sh) <= std::max(cfg.max_reach_mm, start_reach) + 1e-6);
        CHECK(norm(L.cmd_p - before) > 1);  // still moving: not latched
        // jog: velocity in the base frame, stops on release
        L.on_jog(false, {}, {}, t);
        V3 j0 = L.cmd_p;
        for (int k = 0; k < 125; k++) { t += dt; L.on_jog(true, {-40, 0, 0}, {}, t); L.tick(t, dt); }
        CHECK(std::fabs(L.cmd_p.x - (j0.x - 40)) < 1 && std::fabs(L.cmd_p.y - j0.y) < 1e-9);
        L.on_jog(false, {}, {}, t);
        L.tick(t + dt, dt);
        V3 j1 = L.cmd_p;
        L.tick(t + 2 * dt, dt);
        CHECK(norm(L.cmd_p - j1) < 1e-9);
    }

    // ---- controller, simulation ----
    std::vector<std::string> logs;
    std::mutex lm;
    Logger log = [&](const std::string& s) { std::lock_guard<std::mutex> g(lm); logs.push_back(s); };
    {
        Controller C(cfg, log);
        CHECK(wait_for([&] { return C.state().ready && !C.state().estop; }, 1));
        Pose p0 = fk_frames(cfg.sim_start, cfg.model())[6];
        V3 hand{0, 0, 1000};
        C.on_cmd(Mode::Mirror, false, hand, p0.R);
        for (int k = 0; k < 100; k++) { C.on_cmd(Mode::Mirror, true, hand + V3{0, 0, k * 0.5}, p0.R); sleep_ms(8); }
        auto s = C.state();
        CHECK(s.engaged && s.tcp.z > p0.p.z + 30);
        CHECK(norm(s.frames[6].p - s.tcp) < 2);  // sim joints follow the command
        // switch to joint mode: hold, release, jog joint 1
        auto j_start = C.state().q;
        for (int k = 0; k < 20; k++) { C.on_joint(false, 0, 0); sleep_ms(8); }
        CHECK(wait_for([&] { return C.state().kind == Kind::Joint && !C.state().busy; }, 1));
        j_start = C.state().q;
        for (int k = 0; k < 60; k++) { C.on_joint(true, 0, -1); sleep_ms(8); }
        s = C.state();
        CHECK(s.engaged && s.q[0] < j_start[0] - 5 * kDeg && std::fabs(s.q[1] - j_start[1]) < 1e-9);
        CHECK(s.target_q[0] == s.q[0]);  // sim follows the joint target exactly
        for (int k = 0; k < 5; k++) { C.on_cmd(Mode::Mirror, false, hand, p0.R); sleep_ms(8); }
        CHECK(wait_for([&] { return C.state().kind == Kind::Cart && !C.state().busy; }, 1));
        // window jog and power actions (simulation)
        for (int k = 0; k < 5; k++) { C.on_jog(false, {}, {}); sleep_ms(8); }
        CHECK(wait_for([&] { return C.state().kind == Kind::Cart && !C.state().busy; }, 1));
        V3 jp = C.state().tcp;
        for (int k = 0; k < 60; k++) { C.on_jog(true, {0, 0, 50}, {}); sleep_ms(8); }
        CHECK(C.state().tcp.z > jp.z + 15);
        C.action(Action::Disable);
        CHECK(wait_for([&] { return C.state().estop && !C.state().robot.enabled; }, 1));
        C.action(Action::Enable);
        CHECK(wait_for([&] { return !C.state().estop && C.state().robot.enabled; }, 1));
        C.estop("test");
        CHECK(C.state().estop && !C.state().engaged);
        C.reset();
        CHECK(wait_for([&] { return !C.state().estop; }, 1));
    }

    // ---- grab target dragged anywhere (out of reach, through the base column, wrist singularity): the arm never
    //      jumps, never flips configuration and never leaves its joint limits ----
    {
        Config c = cfg;
        c.max_lin_speed_mm_s = 500;
        c.max_ang_speed_deg_s = 90;
        c.ws_min = {-2000, -2000, -2000};
        c.ws_max = {2000, 2000, 2000};
        Controller C(c, log);
        CHECK(wait_for([&] { return C.state().ready && !C.state().estop; }, 1));
        Pose p0 = fk_frames(c.sim_start, c.model())[6];
        C.on_cmd(Mode::Grab, false, p0.p, p0.R);
        sleep_ms(20);
        std::vector<std::pair<V3, M3>> path = {
            {{1500, 0, 300}, p0.R},                       // far out of reach
            {{0, 0, 300}, p0.R},                          // through the base column
            {{350, -150, 700}, rpy_to_R(M_PI / 2, 0, 0)}, // turn the tool sideways, high up
            {{300, 300, -400}, p0.R},                     // below the base
            {{450, 0, 350}, rpy_to_R(M_PI, 0.02, 0)},     // near the wrist singularity
            {{-500, 0, 300}, rpy_to_R(M_PI, 0, M_PI)},    // behind the robot
        };
        Joints prev = C.state().q;
        double worst_step = 0, worst_lim = 0;
        int samples = 0;
        for (auto& [tp, tR] : path)
            for (int k = 0; k < 120; k++) {
                C.on_cmd(Mode::Grab, true, tp, tR);
                sleep_ms(8);
                auto st = C.state();
                for (int i = 0; i < 6; i++) {
                    worst_step = std::max(worst_step, std::fabs(st.q[i] - prev[i]));
                    double m = c.joint_margin_deg * kDeg - 1e-9;
                    worst_lim = std::max({worst_lim, c.joint_limits[i][0] + m - st.q[i], st.q[i] - (c.joint_limits[i][1] - m)});
                }
                prev = st.q;
                samples++;
            }
        // samples are ~8 ms apart but a slow test machine can skip control ticks: allow a few ticks' worth
        CHECK(samples > 500 && worst_step < c.ik_joint_speed_deg_s * kDeg * 0.05);
        CHECK(worst_lim <= 0);
        CHECK(!C.state().estop);
    }

    // ---- controller, real protocol against fake JAKA ----
    {
        FakeJaka J;
        {   // status consistent with the model
            Joints q;
            for (int i = 0; i < 6; i++) q[i] = J.q_deg[i] * kDeg;
            Pose T = fk_frames(q, cfg.model())[6];
            V3 r = R_to_rpy(T.R);
            double v[6] = {T.p.x, T.p.y, T.p.z, r.x / kDeg, r.y / kDeg, r.z / kDeg};
            for (int i = 0; i < 6; i++) J.tcp[i] = v[i];
        }
        Config c;
        c.parse("sim = 0\nrobot_ip = 127.0.0.1\ncmd_port = " + std::to_string(J.cmd_port) + "\nstatus_port = " + std::to_string(J.status_port) + "\n");
        CHECK(c.warnings.empty());
        {
            Controller C(c, log);
            CHECK(wait_for([&] { return C.state().ready && !C.state().estop; }, 3));
            auto L = J.log();
            std::vector<std::string> expect = {"get_version", "get_port10000_delay_ms", "power_on", "enable_robot", "get_dh_param", "set_network_exception_handle", "get_curr_tool_offset",
                                               "servo_move0", "clear_error", "enable_robot", "set_servo_move_filter2", "servo_move1"};
            CHECK(L.size() >= expect.size() && std::equal(expect.begin(), expect.end(), L.begin()));
            auto s = C.state();
            CHECK(s.info == "JAKA Zu 7 2.1.4");
            CHECK(s.model_note.rfind("MODEL CHECK OK: ROBOT", 0) == 0);  // status TCP was made with the reported model, home offsets ignored
            CHECK(s.robot.valid && s.robot.powered && s.robot.enabled && s.robot.task_mode == 2 && s.robot.errcode == "0x0");
            CHECK(norm(s.frames[6].p - s.actual_tcp.p) < 1e-2);
            CHECK(std::fabs(s.q[1] - 87 * kDeg) < 1e-6);                            // joints from status, deg -> rad
            CHECK(norm(s.tcp - V3{J.tcp[0], J.tcp[1], J.tcp[2]}) < 1e-3 && s.tcpR.m[2][2] < -0.999);  // start pose from status
            CHECK(norm(s.frames[6].p - s.tcp) < 1e-2);                              // model read from the robot agrees
            CHECK(wait_for([&] { return J.count("servo_j") > 20; }, 1));          // hand modes stream joints (headset IK)
            double v[6], st = 0;
            { std::lock_guard<std::mutex> g(J.m); CHECK(json_number_array(J.last_servo_j, "jointPosition", v, 6)); CHECK(json_number(J.last_servo_j, "stepNum", st)); }
            for (int i = 0; i < 6; i++) CHECK(std::fabs(v[i] - J.q_deg[i]) < 1e-4);  // holding: exactly the measured joints, degrees
            CHECK(st == 1 && J.count("servo_p") == 0);
            // Joint mode: leaves servo mode, sets the joint filter, re-enters, streams servo_j in degrees
            for (int k = 0; k < 10; k++) { C.on_joint(false, 5, 0); sleep_ms(8); }
            CHECK(wait_for([&] { return C.state().kind == Kind::Joint && !C.state().busy && J.count("servo_j") > 5; }, 3));
            CHECK(J.count("set_servo_move_filter2") == 2 && J.count("servo_move1") == 2);
            { std::lock_guard<std::mutex> g(J.m); CHECK(json_number_array(J.last_servo_j, "jointPosition", v, 6)); }
            CHECK(std::fabs(v[1] - 87) < 1e-4 && std::fabs(v[5] - 104.8) < 1e-4);  // holds the measured joints, degrees
            for (int k = 0; k < 10; k++) { C.on_cmd(Mode::Mirror, false, {}, M3{}); sleep_ms(8); }
            CHECK(wait_for([&] { return C.state().kind == Kind::Cart && !C.state().busy; }, 3));
            CHECK(J.merged == 0);  // no two commands ever reached the controller in one packet
            C.action(Action::Auto);  // this firmware does not have the command: reported at once, nothing breaks
            CHECK(wait_for([&] { return C.state().msg.find("automatic mode failed") != std::string::npos; }, 1));
            CHECK(C.state().msg.find("unsupported command") != std::string::npos && !C.state().estop);
            J.fail_servo = true;  // controller rejects a command
            CHECK(wait_for([&] { return C.state().estop; }, 1));
            CHECK(C.state().msg.find("servo_j rejected: protective stop") != std::string::npos);
            CHECK(wait_for([&] { return J.count("servo_move0") >= 1; }, 1));   // left servo mode
            J.fail_servo = false;
            sleep_ms(50);
            int sent = J.count("servo_j");
            sleep_ms(100);
            CHECK(J.count("servo_j") == sent);  // nothing sent while E-STOPped
            C.reset();
            CHECK(wait_for([&] { return C.state().ready && !C.state().estop; }, 3));
            J.push_status = false;  // the port-10000 push stops: polling carries on, nothing happens
            sleep_ms(300);
            CHECK(!C.state().estop && C.state().robot.push_age > 0.2);
            J.answer_poll = false;  // and the robot stops answering position requests too
            CHECK(wait_for([&] { return C.state().estop; }, 2));
            CHECK(C.state().msg.find("position updates stopped") != std::string::npos);
            J.push_status = true;
            J.answer_poll = true;
            C.reset();
            CHECK(wait_for([&] { return !C.state().estop; }, 3));
        }
        sleep_ms(50);
        CHECK(J.log().back() == "stop_program");  // shutting the app down stops the robot
    }

    // ---- port 10000 silent (like a controller with a slow or disabled push): connects and moves via polling ----
    {
        FakeJaka J;
        J.push_status = false;
        Joints q;
        for (int i = 0; i < 6; i++) q[i] = J.q_deg[i] * kDeg;
        Pose T = fk_frames(q, cfg.model())[6];
        V3 r = R_to_rpy(T.R);
        double v[6] = {T.p.x, T.p.y, T.p.z, r.x / kDeg, r.y / kDeg, r.z / kDeg};
        for (int i = 0; i < 6; i++) J.tcp[i] = v[i];
        Config c;
        c.parse("sim = 0\nrobot_ip = 127.0.0.1\ncmd_port = " + std::to_string(J.cmd_port) + "\nstatus_port = " + std::to_string(J.status_port) + "\n");
        Controller C(c, log);
        CHECK(wait_for([&] { return C.state().ready && !C.state().estop; }, 3));
        auto s = C.state();
        CHECK(s.robot.powered && s.robot.enabled && s.robot.push_age < 0 && s.robot.push_ms == 2000);
        CHECK(std::fabs(s.q[1] - 87 * kDeg) < 1e-6 && s.model_note.rfind("MODEL CHECK OK: ROBOT", 0) == 0);
        sleep_ms(300);
        CHECK(!C.state().estop && J.count("servo_j") > 20);
        J.q_deg[0] = 20;  // the robot moves: the headset sees it
        CHECK(wait_for([&] { return std::fabs(C.state().q[0] - 20 * kDeg) < 1e-6; }, 1));
    }
    {   // nothing listening on 10000 at all
        FakeJaka J;
        Joints q;
        for (int i = 0; i < 6; i++) q[i] = J.q_deg[i] * kDeg;
        Pose T = fk_frames(q, cfg.model())[6];
        V3 r = R_to_rpy(T.R);
        double v[6] = {T.p.x, T.p.y, T.p.z, r.x / kDeg, r.y / kDeg, r.z / kDeg};
        for (int i = 0; i < 6; i++) J.tcp[i] = v[i];
        Config c;
        c.parse("sim = 0\nrobot_ip = 127.0.0.1\ncmd_port = " + std::to_string(J.cmd_port) + "\nstatus_port = 1\n");
        Controller C(c, log);
        CHECK(wait_for([&] { return C.state().ready && !C.state().estop; }, 4));
    }

    // ---- connect: robot's TCP matches the reported model (with a tool), user frame active ----
    {
        FakeJaka J;
        J.tool = "[0.0, 0.0, 130.0, 0.0, 0.0, -90.0]";
        Joints q;
        for (int i = 0; i < 6; i++) q[i] = J.q_deg[i] * kDeg;
        Pose T = fk_frames(q, mirror_dh(cfg.dh))[6] * Pose{rpy_to_R(0, 0, -90 * kDeg), {0, 0, 130}};
        V3 r = R_to_rpy(T.R);
        double v[6] = {T.p.x, T.p.y, T.p.z, r.x / kDeg, r.y / kDeg, r.z / kDeg};
        for (int i = 0; i < 6; i++) J.tcp[i] = v[i];
        J.user_id = 2;
        Config c;
        c.parse("sim = 0\nrobot_ip = 127.0.0.1\ncmd_port = " + std::to_string(J.cmd_port) + "\nstatus_port = " + std::to_string(J.status_port) + "\n");
        Controller C(c, log);
        CHECK(wait_for([&] { return C.state().ready && !C.state().estop; }, 3));
        auto s = C.state();
        CHECK(s.model_note.rfind("MODEL CHECK OK: MIRRORED DH", 0) == 0);  // checked OK, so user frame doesn't block
        CHECK(s.robot.user_id == 2);
    }
    {
        FakeJaka J;
        J.tool = "[0.0, 0.0, 999.0, 0.0, 0.0, 0.0]";  // doesn't fit either model: undecided
        J.user_id = 1;
        Config c;
        c.parse("sim = 0\nrobot_ip = 127.0.0.1\ncmd_port = " + std::to_string(J.cmd_port) + "\nstatus_port = " + std::to_string(J.status_port) + "\n");
        Controller C(c, log);
        CHECK(wait_for([&] { return C.state().msg.find("user frame 1") != std::string::npos; }, 3));
        auto s = C.state();
        CHECK(s.estop && s.connected && s.model_note.rfind("MODEL CHECK UNDECIDED", 0) == 0);  // Cartesian refused
        CHECK(J.count("servo_move1") == 0);
        for (int k = 0; k < 10; k++) { C.on_joint(false, 0, 0); sleep_ms(8); }  // joint mode is still allowed
        C.reset();
        CHECK(wait_for([&] { return C.state().kind == Kind::Joint && !C.state().estop; }, 3));
        C.action(Action::Disconnect);
        CHECK(wait_for([&] { return !C.state().connected; }, 2));
    }

    // ---- controller, robot unreachable ----
    {
        Config c;
        c.parse("sim = 0\nrobot_ip = 127.0.0.1\ncmd_port = 1\nstatus_port = 2\n");
        Controller C(c, log);
        CHECK(wait_for([&] { return C.state().msg.find("cannot reach") != std::string::npos; }, 3));
        CHECK(C.state().estop && !C.state().ready);
    }

    std::printf("all checks passed\n");
    return 0;
}
