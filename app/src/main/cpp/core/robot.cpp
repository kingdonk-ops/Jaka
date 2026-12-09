#include "robot.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

#include "jaka_protocol.hpp"

namespace tk {

double now_s() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// ---------------- JSON helpers ----------------

static size_t find_value(const std::string& msg, const char* key) {
    std::string k = std::string("\"") + key + "\"";
    size_t at = msg.find(k);
    if (at == std::string::npos) return at;
    at = msg.find(':', at + k.size());
    if (at == std::string::npos) return at;
    at = msg.find_first_not_of(" \t\r\n", at + 1);
    return at;
}

bool json_number_array(const std::string& msg, const char* key, double* out, int n) {
    size_t at = find_value(msg, key);
    if (at == std::string::npos || msg[at] != '[') return false;
    const char* s = msg.c_str() + at + 1;
    for (int i = 0; i < n; i++) {
        while (*s == ' ' || *s == ',' || *s == '\n' || *s == '\r' || *s == '\t' || *s == '[' || *s == ']') s++;
        char* end;
        double v = std::strtod(s, &end);
        if (end == s) return false;
        out[i] = v;
        s = end;
    }
    return true;
}

bool json_number(const std::string& msg, const char* key, double& out) {
    size_t at = find_value(msg, key);
    if (at == std::string::npos) return false;
    if (msg[at] == '"') at++;  // some fields are numbers sent as strings
    char* end;
    double v = std::strtod(msg.c_str() + at, &end);
    if (end == msg.c_str() + at) return false;
    out = v;
    return true;
}

std::string json_string(const std::string& msg, const char* key) {
    size_t at = find_value(msg, key);
    if (at == std::string::npos) return "";
    if (msg[at] == '"') {
        size_t e = msg.find('"', at + 1);
        return e == std::string::npos ? "" : msg.substr(at + 1, e - at - 1);
    }
    size_t e = msg.find_first_of(",}] \r\n", at);
    return msg.substr(at, e == std::string::npos ? std::string::npos : e - at);
}

bool pop_json_object(std::string& buf, std::string& obj) {
    size_t start = buf.find('{');
    if (start == std::string::npos) { buf.clear(); return false; }
    int depth = 0;
    bool in_str = false, esc = false;
    for (size_t i = start; i < buf.size(); i++) {
        char c = buf[i];
        if (in_str) {
            if (esc) esc = false;
            else if (c == '\\') esc = true;
            else if (c == '"') in_str = false;
        } else if (c == '"') in_str = true;
        else if (c == '{') depth++;
        else if (c == '}' && --depth == 0) {
            obj = buf.substr(start, i - start + 1);
            buf.erase(0, i + 1);
            return true;
        }
    }
    if (start > 0) buf.erase(0, start);
    return false;
}

bool parse_dh_param(const std::string& reply, DHTable& out) {
    double v[24];
    if (!json_number_array(reply, jaka::kDhParam, v, 24)) return false;
    // TCP/IP protocol reports angles in degrees; accept radians too (all |alpha| <= pi).
    bool rad = true;
    for (int i = 0; i < 6; i++) if (std::fabs(v[i]) > 3.2) rad = false;
    double u = rad ? 1.0 : kDeg;
    DHTable dh;
    for (int i = 0; i < 6; i++) {
        dh[i] = {v[i] * u, v[6 + i], v[12 + i], v[18 + i] * u};
        if (!std::isfinite(dh[i].a) || !std::isfinite(dh[i].d) || std::fabs(dh[i].a) > 3000 || std::fabs(dh[i].d) > 3000) return false;
    }
    double reach = 0;
    for (auto& h : dh) reach += std::fabs(h.a) + std::fabs(h.d);
    if (reach < 100) return false;  // all zeros: not a real answer
    out = dh;
    return true;
}

// ---------------- SimRobot ----------------

SimRobot::SimRobot(const Config& c) : cfg(c), q(c.sim_start) {}

void SimRobot::connect() { q = cfg.sim_start; }

void SimRobot::send_p(const Pose& tcp) { q = ik(tcp.p, tcp.R, q, cfg.dh, cfg.joint_limits); }

// ---------------- JakaRobot ----------------

static int tcp_connect(const std::string& ip, int port, int timeout_ms) {
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<uint16_t>(port));
    if (inet_pton(AF_INET, ip.c_str(), &a.sin_addr) != 1) throw std::runtime_error("robot_ip is not a valid IPv4 address");
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) throw std::runtime_error("socket() failed");
    int fl = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    int r = ::connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof a);
    if (r < 0 && errno == EINPROGRESS) {
        pollfd p{fd, POLLOUT, 0};
        int err = 0;
        socklen_t len = sizeof err;
        if (poll(&p, 1, timeout_ms) == 1) getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len);
        else err = ETIMEDOUT;
        r = err ? -1 : 0;
        errno = err;
    }
    if (r < 0) {
        std::string e = std::strerror(errno);
        ::close(fd);
        throw std::runtime_error("cannot reach " + ip + ":" + std::to_string(port) + " (" + e + ")");
    }
    fcntl(fd, F_SETFL, fl);
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    timeval tv{0, 100000};  // a stuck send must not freeze the control loop
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
    return fd;
}

JakaRobot::JakaRobot(const Config& c, Logger l) : cfg(c), log(std::move(l)), dh(c.dh) {}
JakaRobot::~JakaRobot() { close(); }

void JakaRobot::send_raw(const std::string& json) {
    std::lock_guard<std::mutex> g(send_mtx);
    size_t off = 0;
    while (off < json.size()) {
        ssize_t n = ::send(cmd_fd, json.data() + off, json.size() - off, MSG_NOSIGNAL);
        if (n <= 0) throw std::runtime_error("send to robot failed (network?)");
        off += static_cast<size_t>(n);
    }
}

std::string JakaRobot::request(const std::string& json, const char* name, double timeout_s, bool must_succeed) {
    {
        std::lock_guard<std::mutex> g(mtx);
        waiting_for = name;
        reply.clear();
    }
    send_raw(json);
    std::unique_lock<std::mutex> lk(mtx);
    if (!cv.wait_for(lk, std::chrono::duration<double>(timeout_s), [&] { return waiting_for.empty(); })) {
        waiting_for.clear();
        if (must_succeed) throw std::runtime_error(std::string("no reply to ") + name);
        return "";
    }
    std::string code = json_string(reply, jaka::kErrorCode);
    if (code != "0") {
        std::string m = std::string(name) + " failed: " + jaka::describe_error(code) + " (" + code + ") " + json_string(reply, jaka::kErrorMsg);
        if (must_succeed) throw std::runtime_error(m);
        log(m);
        return "";
    }
    return reply;
}

void JakaRobot::cmd_reader() {
    std::string buf, obj;
    char tmp[4096];
    while (running) {
        ssize_t n = recv(cmd_fd, tmp, sizeof tmp, 0);
        if (n <= 0) {
            if (running) { std::lock_guard<std::mutex> g(mtx); fault_msg = "lost connection to robot (another app took port 10001?)"; }
            return;
        }
        buf.append(tmp, static_cast<size_t>(n));
        if (buf.size() > (1u << 20)) buf.clear();
        while (pop_json_object(buf, obj)) {
            std::string name = json_string(obj, "cmdName"), code = json_string(obj, jaka::kErrorCode);
            bool streaming = name == "servo_p" || name == "servo_j";
            std::lock_guard<std::mutex> g(mtx);
            if (!waiting_for.empty() && name == waiting_for) {
                reply = obj;
                waiting_for.clear();
                cv.notify_all();
            } else if (streaming && !code.empty() && code != "0") {
                fault_msg = name + " rejected: " + jaka::describe_error(code) + " " + json_string(obj, jaka::kErrorMsg);
            }
            if (!streaming || code != "0") log("robot: " + obj);
        }
    }
}

void JakaRobot::status_reader() {
    std::string buf, obj;
    std::vector<char> tmp(65536);
    double u = cfg.angles_in_deg ? kDeg : 1.0;
    while (running) {
        ssize_t n = recv(status_fd, tmp.data(), tmp.size(), 0);
        if (n <= 0) return;  // fault() reports the status timeout
        buf.append(tmp.data(), static_cast<size_t>(n));
        if (buf.size() > (4u << 20)) buf.clear();
        while (pop_json_object(buf, obj)) {
            double q[6], x[6], es = 0, ps = 0;
            if (!json_number_array(obj, jaka::kStatusJoints, q, 6) || !json_number_array(obj, jaka::kStatusTcp, x, 6)) continue;
            json_number(obj, jaka::kStatusEstop, es);
            json_number(obj, jaka::kStatusProtective, ps);
            std::lock_guard<std::mutex> g(mtx);
            for (int i = 0; i < 6; i++) status_q[i] = q[i] * u;
            status_tcp.p = {x[0], x[1], x[2]};
            status_tcp.R = rpy_to_R(x[3] * u, x[4] * u, x[5] * u);
            status_time = now_s();
            have_status = true;
            if (es != 0) fault_msg = "robot emergency stop is pressed";
            else if (ps != 0) fault_msg = "robot protective stop (collision?) - fix it, then hold Y to reset";
        }
    }
}

void JakaRobot::wait_status(double timeout_s) {
    double t_end = now_s() + timeout_s;
    while (now_s() < t_end) {
        {
            std::lock_guard<std::mutex> g(mtx);
            if (have_status && now_s() - status_time < cfg.status_timeout_s) return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    throw std::runtime_error("no status from robot on port " + std::to_string(cfg.status_port));
}

void JakaRobot::connect() {
    cmd_fd = tcp_connect(cfg.robot_ip, cfg.cmd_port, 3000);
    status_fd = tcp_connect(cfg.robot_ip, cfg.status_port, 3000);
    running = true;
    cmd_thread = std::thread(&JakaRobot::cmd_reader, this);
    status_thread = std::thread(&JakaRobot::status_reader, this);

    std::string v = request(jaka::get_version(), "get_version", 3, false);
    if (!v.empty()) {
        std::lock_guard<std::mutex> g(mtx);
        robot_info = json_string(v, "robot_name") + " " + json_string(v, "version");
    }
    if (!v.empty()) log("robot: " + info());
    request(jaka::power_on(), "power_on", 20);
    request(jaka::enable_robot(), "enable_robot", 20);
    std::string d = request(jaka::get_dh_param(), "get_dh_param", 3, false);
    DHTable got;
    if (!d.empty() && parse_dh_param(d, got)) {
        std::lock_guard<std::mutex> g(mtx);
        dh = got;
    } else {
        log("robot did not report its DH parameters; using the Zu 7 model from config.txt");
    }
    if (cfg.tool_id >= 0) request(jaka::set_tool_id(cfg.tool_id), "set_tool_id", 3, false);
    if (cfg.watchdog_ms > 0) request(jaka::network_watchdog(cfg.watchdog_ms), "set_network_exception_handle", 3, false);
    wait_status(3.0);
    double off = norm(fk_frames(joints(), model())[6].p - tcp().p);
    if (off > 5)
        log("note: TCP is " + std::to_string(static_cast<int>(off)) + " mm from the flange - expected with a tool offset (tool_id)");
}

void JakaRobot::arm(Kind k) {
    { std::lock_guard<std::mutex> g(mtx); fault_msg.clear(); }
    request(jaka::servo_move(false), "servo_move", 5, false);  // leave servo mode; filters can only be set outside it
    request(jaka::clear_error(), "clear_error", 3, false);
    request(jaka::enable_robot(), "enable_robot", 20);
    if (cfg.servo_filter) {
        double vp = cfg.max_lin_speed_mm_s * 1.5, vr = cfg.max_ang_speed_deg_s * 1.5, vj = cfg.joint_speed_deg_s * 1.5;
        request(k == Kind::Cart ? jaka::filter_cart(vr, vr * 5, vr * 50, vp, vp * 5, vp * 50) : jaka::filter_joint(vj, vj * 5, vj * 50),
                "set_servo_move_filter", 3, false);
    } else {
        request(jaka::filter_off(), "set_servo_move_filter", 3, false);
    }
    wait_status(3.0);
    request(jaka::servo_move(true), "servo_move", 5);
    std::lock_guard<std::mutex> g(mtx);
    if (!fault_msg.empty()) throw std::runtime_error(fault_msg);
}

void JakaRobot::send_p(const Pose& tcp) {
    V3 r = R_to_rpy(tcp.R);
    double u = cfg.angles_in_deg ? 1.0 / kDeg : 1.0;
    double v[6] = {tcp.p.x, tcp.p.y, tcp.p.z, r.x * u, r.y * u, r.z * u};
    send_raw(jaka::servo_p(v));
}

void JakaRobot::send_j(const Joints& q) {
    double u = cfg.angles_in_deg ? 1.0 / kDeg : 1.0;
    double v[6];
    for (int i = 0; i < 6; i++) v[i] = q[i] * u;
    send_raw(jaka::servo_j(v));
}

Joints JakaRobot::joints() { std::lock_guard<std::mutex> g(mtx); return status_q; }
Pose JakaRobot::tcp() { std::lock_guard<std::mutex> g(mtx); return status_tcp; }
DHTable JakaRobot::model() { std::lock_guard<std::mutex> g(mtx); return dh; }
std::string JakaRobot::info() { std::lock_guard<std::mutex> g(mtx); return robot_info; }

std::string JakaRobot::fault() {
    std::lock_guard<std::mutex> g(mtx);
    if (!fault_msg.empty()) return fault_msg;
    if (now_s() - status_time > cfg.status_timeout_s) return "no status from robot (Wi-Fi?)";
    return "";
}

void JakaRobot::stop() {
    if (cmd_fd < 0) return;
    for (auto& m : {jaka::servo_move(false), jaka::stop_program()}) {
        try { send_raw(m); } catch (...) {}  // best effort; the hardware e-stop is the real backstop
    }
}

void JakaRobot::close() {
    if (!running && cmd_fd < 0) return;
    stop();
    running = false;
    for (int fd : {cmd_fd, status_fd}) if (fd >= 0) shutdown(fd, SHUT_RDWR);
    if (cmd_thread.joinable()) cmd_thread.join();
    if (status_thread.joinable()) status_thread.join();
    for (int* fd : {&cmd_fd, &status_fd}) if (*fd >= 0) { ::close(*fd); *fd = -1; }
}

// ---------------- Controller ----------------

Controller::Controller(const Config& c, Logger l) : cfg(c), log(std::move(l)), lim(c), jlim(c), last_q(c.sim_start), model(c.dh) {
    if (cfg.sim) robot = std::make_unique<SimRobot>(cfg);
    else robot = std::make_unique<JakaRobot>(cfg, log);
    Pose p = fk_frames(cfg.sim_start, cfg.dh)[6];
    lim.reset(p.p, p.R);
    jlim.reset(cfg.sim_start);
    thread = std::thread(&Controller::loop, this);
}

Controller::~Controller() {
    running = false;
    if (thread.joinable()) thread.join();
    robot->close();
}

void Controller::estop_locked(const std::string& why) {
    if (ready) robot->stop();
    is_estop = true;
    lim.disengage();
    jlim.disengage();
    msg = "E-STOP: " + why;
    log(msg);
}

void Controller::estop(const std::string& why) {
    std::lock_guard<std::mutex> g(mtx);
    estop_locked(why);
}

void Controller::reset() {
    std::lock_guard<std::mutex> g(mtx);
    if (!is_estop) return;
    if (ready) want_rearm = true;  // the control thread does the (slow) talking to the robot
    else want_connect = true;
}

void Controller::request_kind(Kind k) {
    if (k == want_kind) return;
    want_kind = k;
    if (ready && !is_estop) want_rearm = true;
}

void Controller::on_cmd(Mode mode, bool deadman, V3 p, const M3& R) {
    std::lock_guard<std::mutex> g(mtx);
    request_kind(Kind::Cart);
    if (ready && !is_estop && !busy && kind == Kind::Cart) lim.on_cmd(mode, deadman, p, R, now_s());
}

void Controller::on_joint(bool deadman, int joint, double vel_frac) {
    std::lock_guard<std::mutex> g(mtx);
    request_kind(Kind::Joint);
    if (ready && !is_estop && !busy && kind == Kind::Joint) jlim.on_cmd(deadman, joint, vel_frac, now_s());
}

// Runs on the control thread. The lock is released while talking to the robot.
void Controller::connect_locked(std::unique_lock<std::mutex>& g, bool full) {
    Kind k = want_kind;
    busy = true;
    msg = full ? (cfg.sim ? "starting simulation" : "connecting to " + cfg.robot_ip + "...") : "arming servo mode...";
    g.unlock();
    std::string err;
    try {
        if (full) { robot->close(); robot->connect(); }
        robot->arm(k);
    } catch (const std::exception& e) {
        err = e.what();
    }
    g.lock();
    busy = false;
    if (!err.empty()) {
        if (full) { robot->close(); ready = false; }
        is_estop = true;
        msg = "E-STOP: " + err + " (hold Y to retry)";
        log(msg);
        return;
    }
    ready = true;
    is_estop = false;
    kind = k;
    model = robot->model();
    info = robot->info();
    Pose p = robot->tcp();
    last_q = robot->joints();
    lim.reset(p.p, p.R);
    jlim.reset(last_q);
    msg = std::string(cfg.sim ? "simulation" : "robot") + " ready - release trigger to start";
    log(msg);
}

void Controller::loop() {
    auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(1.0 / cfg.rate_hz));
    auto next = std::chrono::steady_clock::now();
    double last = now_s();
    while (running) {
        {
            std::unique_lock<std::mutex> g(mtx);
            if (want_connect || want_rearm) {
                bool full = want_connect || !ready;
                want_connect = want_rearm = false;
                connect_locked(g, full);
                last = now_s();
                next = std::chrono::steady_clock::now();
            } else if (ready && !is_estop) {
                double t = now_s();
                std::string f = robot->fault();
                if (!f.empty()) {
                    estop_locked(f);
                } else {
                    try {
                        if (kind == Kind::Cart) { lim.tick(t, t - last); robot->send_p({lim.cmd_R, lim.cmd_p}); }
                        else { jlim.tick(t, t - last); robot->send_j(jlim.cmd); }
                        last_q = robot->joints();
                    } catch (const std::exception& e) {
                        estop_locked(e.what());
                    }
                }
                last = t;
            }
        }
        next += period;
        auto now = std::chrono::steady_clock::now();
        if (now - next > period) next = now;  // fell behind, don't try to catch up
        std::this_thread::sleep_until(next);
    }
}

Controller::State Controller::state() {
    std::lock_guard<std::mutex> g(mtx);
    State s;
    s.q = last_q;
    s.model = model;
    s.frames = fk_frames(s.q, model);
    s.target_q = kind == Kind::Joint ? jlim.cmd : last_q;
    s.tcp = lim.cmd_p;
    s.tcpR = lim.cmd_R;
    s.kind = kind;
    s.estop = is_estop;
    s.engaged = !is_estop && (kind == Kind::Cart ? lim.engaged : jlim.engaged);
    s.sim = cfg.sim;
    s.ready = ready;
    s.busy = busy || want_rearm || kind != want_kind;
    s.msg = msg;
    s.info = info;
    return s;
}

}  // namespace tk
