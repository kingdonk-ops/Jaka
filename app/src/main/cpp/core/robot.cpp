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
        while (*s == ' ' || *s == ',' || *s == '\n' || *s == '\r' || *s == '\t') s++;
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

// ---------------- SimRobot ----------------

SimRobot::SimRobot(const Config& c) : cfg(c), q(c.sim_start) {}

Pose SimRobot::connect() {
    q = cfg.sim_start;
    return fk_frames(q, cfg.dh)[6];
}

void SimRobot::send(const Pose& tcp) { q = ik(tcp.p, tcp.R, q, cfg.dh, cfg.joint_limits); }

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

JakaRobot::JakaRobot(const Config& c, Logger l) : cfg(c), log(std::move(l)) {}
JakaRobot::~JakaRobot() { close(); }

void JakaRobot::send_raw(const std::string& json) {
    std::lock_guard<std::mutex> g(send_mtx);
    size_t off = 0;
    while (off < json.size()) {
        ssize_t n = ::send(cmd_fd, json.data() + off, json.size() - off, MSG_NOSIGNAL);
        if (n <= 0) throw std::runtime_error("send to robot failed");
        off += static_cast<size_t>(n);
    }
}

void JakaRobot::request(const std::string& json, const char* name, double timeout_s) {
    {
        std::lock_guard<std::mutex> g(mtx);
        waiting_for = name;
        reply.clear();
    }
    send_raw(json);
    std::unique_lock<std::mutex> lk(mtx);
    if (!cv.wait_for(lk, std::chrono::duration<double>(timeout_s), [&] { return waiting_for.empty(); })) {
        waiting_for.clear();
        throw std::runtime_error(std::string("no reply to ") + name);
    }
    std::string code = json_string(reply, jaka::kErrorCode);
    if (code != "0") throw std::runtime_error(std::string(name) + " failed: " + code + " " + json_string(reply, jaka::kErrorMsg));
}

void JakaRobot::cmd_reader() {
    std::string buf, obj;
    char tmp[4096];
    while (running) {
        ssize_t n = recv(cmd_fd, tmp, sizeof tmp, 0);
        if (n <= 0) {
            if (running) { std::lock_guard<std::mutex> g(mtx); fault_msg = "lost connection to robot"; }
            return;
        }
        buf.append(tmp, static_cast<size_t>(n));
        if (buf.size() > (1u << 20)) buf.clear();
        while (pop_json_object(buf, obj)) {
            std::string name = json_string(obj, "cmdName"), code = json_string(obj, jaka::kErrorCode);
            std::lock_guard<std::mutex> g(mtx);
            if (!waiting_for.empty() && name == waiting_for) {
                reply = obj;
                waiting_for.clear();
                cv.notify_all();
            } else if (!code.empty() && code != "0") {
                fault_msg = name + " error " + code + ": " + json_string(obj, jaka::kErrorMsg);
            }
            if (name != "servo_p" || code != "0") log("robot: " + obj);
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
            else if (ps != 0) fault_msg = "robot protective stop (collision?) - clear it on the robot";
        }
    }
}

Pose JakaRobot::status_pose(double timeout_s) {
    double t_end = now_s() + timeout_s;
    while (now_s() < t_end) {
        {
            std::lock_guard<std::mutex> g(mtx);
            if (have_status && now_s() - status_time < cfg.status_timeout_s) return status_tcp;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    throw std::runtime_error("no status from robot on port " + std::to_string(cfg.status_port));
}

Pose JakaRobot::connect() {
    cmd_fd = tcp_connect(cfg.robot_ip, cfg.cmd_port, 2000);
    status_fd = tcp_connect(cfg.robot_ip, cfg.status_port, 2000);
    running = true;
    cmd_thread = std::thread(&JakaRobot::cmd_reader, this);
    status_thread = std::thread(&JakaRobot::status_reader, this);
    request(jaka::power_on(), "power_on", 20);
    Pose p = restart();
    double off = norm(fk_frames(joints(), cfg.dh)[6].p - p.p);
    if (off > 5)
        log("WARNING: DH model is " + std::to_string(static_cast<int>(off)) +
            " mm off the controller's TCP. Expected if a tool offset is set; otherwise fix dh1..dh6 (display only).");
    return p;
}

Pose JakaRobot::restart() {
    { std::lock_guard<std::mutex> g(mtx); fault_msg.clear(); }
    request(jaka::enable_robot(), "enable_robot", 20);
    Pose p = status_pose(3.0);
    request(jaka::servo_move(true), "servo_move", 5);
    { std::lock_guard<std::mutex> g(mtx); if (!fault_msg.empty()) throw std::runtime_error(fault_msg); }
    return p;
}

void JakaRobot::send(const Pose& tcp) {
    V3 r = R_to_rpy(tcp.R);
    double u = cfg.angles_in_deg ? 1.0 / kDeg : 1.0;
    double v[6] = {tcp.p.x, tcp.p.y, tcp.p.z, r.x * u, r.y * u, r.z * u};
    send_raw(jaka::servo_p(v));
}

Joints JakaRobot::joints() {
    std::lock_guard<std::mutex> g(mtx);
    return status_q;
}

std::string JakaRobot::fault() {
    std::lock_guard<std::mutex> g(mtx);
    if (!fault_msg.empty()) return fault_msg;
    if (now_s() - status_time > cfg.status_timeout_s) return "no status from robot (network?)";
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

Controller::Controller(const Config& c, Logger l) : cfg(c), log(std::move(l)), lim(c) {
    if (cfg.sim) robot = std::make_unique<SimRobot>(cfg);
    else robot = std::make_unique<JakaRobot>(cfg, log);
    lim.reset(fk_frames(cfg.sim_start, cfg.dh)[6].p, fk_frames(cfg.sim_start, cfg.dh)[6].R);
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
    msg = "E-STOP: " + why;
    log(msg);
}

void Controller::estop(const std::string& why) {
    std::lock_guard<std::mutex> g(mtx);
    estop_locked(why);
}

void Controller::reset() {
    std::lock_guard<std::mutex> g(mtx);
    if (is_estop) want_connect = true;  // the control thread does the (slow) reconnect
}

void Controller::on_cmd(Mode mode, bool deadman, V3 p, const M3& R) {
    std::lock_guard<std::mutex> g(mtx);
    if (ready && !is_estop) lim.on_cmd(mode, deadman, p, R, now_s());
}

// Runs on the control thread, without the lock held while talking to the robot.
void Controller::connect_locked(std::unique_lock<std::mutex>& g) {
    bool first = !ready;
    msg = first ? (cfg.sim ? "starting simulation" : "connecting to " + cfg.robot_ip + "...") : "resetting...";
    g.unlock();
    Pose p;
    std::string err;
    try {
        if (first) robot->close();
        p = first ? robot->connect() : robot->restart();
    } catch (const std::exception& e) {
        err = e.what();
    }
    g.lock();
    if (!err.empty()) {
        if (first) robot->close();
        ready = !first && ready;
        is_estop = true;
        msg = "E-STOP: " + err + " (hold Y to retry)";
        log(msg);
        return;
    }
    ready = true;
    is_estop = false;
    lim.reset(p.p, p.R);
    msg = cfg.sim ? "simulation - release trigger to start" : "robot ready - release trigger to start";
    log(msg);
}

void Controller::loop() {
    auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(1.0 / cfg.rate_hz));
    auto next = std::chrono::steady_clock::now();
    double last = now_s();
    while (running) {
        {
            std::unique_lock<std::mutex> g(mtx);
            if (want_connect) {
                want_connect = false;
                connect_locked(g);
                last = now_s();
                next = std::chrono::steady_clock::now();
            } else if (ready && !is_estop) {
                double t = now_s();
                std::string f = robot->fault();
                if (!f.empty()) estop_locked(f);
                else {
                    lim.tick(t, t - last);
                    try { robot->send({lim.cmd_R, lim.cmd_p}); }
                    catch (const std::exception& e) { estop_locked(e.what()); }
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
    s.q = ready ? robot->joints() : cfg.sim_start;
    s.frames = fk_frames(s.q, cfg.dh);
    s.tcp = lim.cmd_p;
    s.tcpR = lim.cmd_R;
    s.estop = is_estop;
    s.engaged = lim.engaged && !is_estop;
    s.sim = cfg.sim;
    s.ready = ready;
    s.msg = msg;
    return s;
}

}  // namespace tk
