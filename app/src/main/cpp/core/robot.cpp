#include "robot.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstdio>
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
    if (msg.compare(at, 4, "true") == 0) { out = 1; return true; }
    if (msg.compare(at, 5, "false") == 0) { out = 0; return true; }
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
        // The 4th row (joint_homeoff) is the encoder zero calibration, already inside the joint angles the robot
        // reports: measured on a real Zu 7, FK without it matches get_tcp_pos to 0.00 mm, with it it is 11 mm off.
        dh[i] = {v[i] * u, v[6 + i], v[12 + i], 0.0};
        if (!std::isfinite(dh[i].a) || !std::isfinite(dh[i].d) || std::fabs(dh[i].a) > 3000 || std::fabs(dh[i].d) > 3000) return false;
    }
    double reach = 0;
    for (auto& h : dh) reach += std::fabs(h.a) + std::fabs(h.d);
    if (reach < 100) return false;  // all zeros: not a real answer
    out = dh;
    return true;
}

ModelCheck check_model(const DHTable& a, const DHTable& b, const Joints& q, const Pose& tool, const Pose& tcp) {
    auto err = [&](const DHTable& m) {
        Pose p = fk_frames(q, m)[6] * tool;
        return norm(p.p - tcp.p) + norm(log_so3(p.R * tcp.R.T())) / kDeg;  // mm + degrees
    };
    ModelCheck c;
    c.err_a = err(a);
    c.err_b = err(b);
    double lo = std::min(c.err_a, c.err_b), hi = std::max(c.err_a, c.err_b);
    if (lo < 5 && hi > 3 * lo + 10) c.pick = c.err_a <= c.err_b ? 0 : 1;
    return c;
}

static std::string fmt1(double v) { char b[32]; std::snprintf(b, sizeof b, "%.1f", v); return b; }

// ---------------- SimRobot ----------------

SimRobot::SimRobot(const Config& c) : cfg(c), q(c.sim_start) {}

void SimRobot::connect() { q = cfg.sim_start; }

void SimRobot::send_p(const Pose& tcp) { q = ik(tcp.p, tcp.R, q, cfg.model(), cfg.joint_limits); sent++; }

RobotStatus SimRobot::status() {
    RobotStatus s;
    s.valid = true;
    s.powered = powered;
    s.enabled = enabled;
    s.task_mode = automatic ? 2 : 1;
    s.tool_id = s.user_id = 0;
    s.errcode = "0x0";
    s.inpos = true;
    return s;
}

std::string SimRobot::command(Action a) {
    switch (a) {
        case Action::PowerOn: powered = true; break;
        case Action::PowerOff: powered = enabled = false; break;
        case Action::Enable: if (!powered) return "power on first"; enabled = true; break;
        case Action::Disable: enabled = false; break;
        case Action::Auto: automatic = true; break;
        case Action::Manual: automatic = false; break;
        default: break;
    }
    return "";
}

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

JakaRobot::JakaRobot(const Config& c, Logger l) : cfg(c), log(std::move(l)), dh(c.model()) {}
JakaRobot::~JakaRobot() { close(); }

void JakaRobot::send_raw(const std::string& json) {
    std::lock_guard<std::mutex> g(send_mtx);
    // The controller parses each packet it reads as ONE command (measured: three commands sent together get a single
    // "function call failed"). So commands never go out back to back.
    double wait = last_send + cfg.send_gap_ms / 1000.0 - now_s();
    if (wait > 0) std::this_thread::sleep_for(std::chrono::duration<double>(wait));
    size_t off = 0;
    while (off < json.size()) {
        ssize_t n = ::send(cmd_fd, json.data() + off, json.size() - off, MSG_NOSIGNAL);
        if (n <= 0) throw std::runtime_error("send to robot failed (network?)");
        off += static_cast<size_t>(n);
    }
    last_send = now_s();
}

std::string JakaRobot::request(const std::string& json, const char* name, double timeout_s, bool must_succeed) {
    // let replies to the servo stream arrive first, so an unnamed error reply can only belong to this request
    double quiet = last_servo + 0.08 - now_s();
    if (quiet > 0) std::this_thread::sleep_for(std::chrono::duration<double>(quiet));
    {
        std::lock_guard<std::mutex> g(mtx);
        waiting_for = name;
        reply.clear();
        request_sent = now_s();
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
            bool poll = name == "get_joint_pos" || name == "get_tcp_pos" || name == "get_robot_state";
            if (poll && code == "0") on_poll_reply(name, obj);  // also falls through: request() may be waiting for it
            if (streaming) (code == "0" ? n_ok : n_rejected)++;
            std::lock_guard<std::mutex> g(mtx);
            if (name.empty() && !code.empty() && code != "0") {
                // Error replies carry no cmdName. With a request pending it is that request's answer (this firmware
                // does not have the command); otherwise it is stream packets that ran together: count, carry on.
                if (!waiting_for.empty() && now_s() >= request_sent) {
                    reply = obj;
                    waiting_for.clear();
                    cv.notify_all();
                } else {
                    n_dropped++;
                }
                continue;
            }
            if (!waiting_for.empty() && name == waiting_for) {
                reply = obj;
                waiting_for.clear();
                cv.notify_all();
            } else if (streaming && !code.empty() && code != "0") {
                fault_msg = name + " rejected: " + jaka::describe_error(code) + " " + json_string(obj, jaka::kErrorMsg);
            }
            if ((!streaming && !poll) || code != "0") log("robot: " + obj);
        }
    }
}

void JakaRobot::status_reader() {
    std::string buf, obj;
    std::vector<char> tmp(65536);
    double u = cfg.angles_in_deg ? kDeg : 1.0;
    while (running) {
        ssize_t n = recv(status_fd, tmp.data(), tmp.size(), 0);
        if (n <= 0) return;  // optional channel: polling over 10001 keeps the status fresh
        buf.append(tmp.data(), static_cast<size_t>(n));
        if (buf.size() > (4u << 20)) buf.clear();
        while (pop_json_object(buf, obj)) {
            double q[6], x[6], f;
            bool hq = json_number_array(obj, jaka::kStatusJoints, q, 6), hx = json_number_array(obj, jaka::kStatusTcp, x, 6);
            std::lock_guard<std::mutex> g(mtx);
            RobotStatus& s = st;
            auto flag = [&](const char* k, bool& out) { if (json_number(obj, k, f)) out = f != 0; };
            auto num = [&](const char* k, int& out) { if (json_number(obj, k, f)) out = static_cast<int>(f); };
            flag(jaka::kStatusEstop, s.estop);
            flag(jaka::kStatusProtective, s.protective);
            flag(jaka::kStatusPowered, s.powered);
            flag(jaka::kStatusEnabled, s.enabled);
            flag(jaka::kStatusInpos, s.inpos);
            flag(jaka::kStatusDrag, s.drag);
            flag(jaka::kStatusSoftLimit, s.soft_limit);
            num(jaka::kStatusTaskMode, s.task_mode);
            num(jaka::kStatusToolId, s.tool_id);
            num(jaka::kStatusUserId, s.user_id);
            if (obj.find(std::string("\"") + jaka::kStatusErrCode + "\"") != std::string::npos) {
                s.errcode = json_string(obj, jaka::kStatusErrCode);
                s.errmsg = json_string(obj, jaka::kStatusErrMsg);
            }
            double now = now_s();
            push_time = now;
            // the push is only "fresh" robot motion data if it arrives often; otherwise the 10001 poll is newer
            if (hq && now - q_time > 0.1) { for (int i = 0; i < 6; i++) status_q[i] = q[i] * u; q_time = now; }
            if (hx && now - tcp_time > 0.1) {
                status_tcp.p = {x[0], x[1], x[2]};
                status_tcp.R = rpy_to_R(x[3] * u, x[4] * u, x[5] * u);
                tcp_time = now;
            }
            if (q_time > 0) { s.valid = true; have_status = true; status_time = q_time; }
            if (s.estop) fault_msg = "robot emergency stop is pressed";
            else if (s.protective) fault_msg = "robot protective stop (collision?) - fix it, then hold Y or ENABLE";
        }
    }
}

// Replies to the 10001 poll. These keep the robot's pose current whatever the port-10000 push does.
void JakaRobot::on_poll_reply(const std::string& name, const std::string& obj) {
    double v[6], u = cfg.angles_in_deg ? kDeg : 1.0, f;
    double now = now_s();
    std::lock_guard<std::mutex> g(mtx);
    if (name == "get_joint_pos" && json_number_array(obj, "joint_pos", v, 6)) {
        for (int i = 0; i < 6; i++) status_q[i] = v[i] * u;
        q_time = now;
    } else if (name == "get_tcp_pos" && json_number_array(obj, "tcp_pos", v, 6)) {
        status_tcp.p = {v[0], v[1], v[2]};
        status_tcp.R = rpy_to_R(v[3] * u, v[4] * u, v[5] * u);
        tcp_time = now;
    } else if (name == "get_robot_state") {
        // V3 firmware: true / 1. 1.7 firmware: "robot_enabled" / "powered_on" (and "robot_disabled" / "powered_off")
        std::string en = json_string(obj, "enable"), pw = json_string(obj, "power");
        if (!en.empty()) st.enabled = en == "true" || en == "1" || en == "robot_enabled";
        if (!pw.empty()) st.powered = pw == "true" || pw == "1" || pw == "powered_on";
        if (now - push_time > 1.0 && json_number(obj, "errcode", f)) {  // the push carries the richer error text
            char b[24];
            std::snprintf(b, sizeof b, "0x%X", static_cast<unsigned>(f));
            st.errcode = b;
            st.errmsg = json_string(obj, "msg");
        }
    }
    if (q_time > 0) {  // alive = joints keep arriving; the TCP is only for display and the model check
        st.valid = true;
        have_status = true;
        status_time = q_time;
    }
}

// Asks over port 10001 only for what the port-10000 push is not delivering, one question per turn, and never
// while a request is waiting for its answer.
void JakaRobot::poller() {
    int k = 0;
    double last_state = -1e9;
    while (running) {
        std::string q;
        {
            std::lock_guard<std::mutex> g(mtx);
            double now = now_s();
            if (waiting_for.empty()) {
                bool need_q = now - q_time > 0.15, need_tcp = now - tcp_time > 0.3;
                if (now - push_time > 1.0 && now - last_state > 1.0) { q = jaka::get_robot_state(); last_state = now; }
                else if (need_q && (!need_tcp || k % 2 == 0)) q = jaka::get_joint_pos();
                else if (need_tcp) q = jaka::get_tcp_pos();
                k++;
            }
        }
        if (!q.empty()) {
            try {
                send_raw(q);
            } catch (const std::exception&) {
                std::lock_guard<std::mutex> g(mtx);
                if (running) fault_msg = "lost connection to robot (network?)";
                return;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(cfg.poll_ms));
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
    throw std::runtime_error("robot does not answer position requests on port " + std::to_string(cfg.cmd_port));
}

// Decide which arm model matches this robot by asking: which one, with the current tool offset, gives exactly the
// TCP the robot reports? (A mirrored model draws the arm with its joints on the wrong sides.)
void JakaRobot::choose_model(const DHTable& reported, bool have_reported) {
    DHTable a = have_reported ? reported : cfg.dh, b = mirror_dh(a);
    std::string t = request(jaka::get_curr_tool_offset(), "get_curr_tool_offset", 3, false);
    double o[6];
    std::string m;
    DHTable pick = cfg.model_mirror ? b : a;
    if (!t.empty() && json_number_array(t, jaka::kToolOffset, o, 6)) {
        Pose tool{rpy_to_R(o[3] * kDeg, o[4] * kDeg, o[5] * kDeg), {o[0], o[1], o[2]}};
        Joints qn = joints();
        Pose pn = tcp();
        double v[6];
        std::string rq = request(jaka::get_joint_pos(), "get_joint_pos", 2, false), rt = request(jaka::get_tcp_pos(), "get_tcp_pos", 2, false);
        if (!rq.empty() && !rt.empty() && json_number_array(rq, "joint_pos", v, 6)) {
            for (int i = 0; i < 6; i++) qn[i] = v[i] * kDeg;
            if (json_number_array(rt, "tcp_pos", v, 6)) pn = {rpy_to_R(v[3] * kDeg, v[4] * kDeg, v[5] * kDeg), {v[0], v[1], v[2]}};
        }
        ModelCheck c = check_model(a, b, qn, tool, pn);
        std::string errs = " (errors " + fmt1(c.err_a) + " / " + fmt1(c.err_b) + ")";
        if (c.pick == 0) { pick = a; m = "MODEL CHECK OK: ROBOT'S DH AS REPORTED" + errs; }
        else if (c.pick == 1) { pick = b; m = "MODEL CHECK OK: MIRRORED DH" + errs; }
        else m = std::string("MODEL CHECK UNDECIDED") + errs + (status().user_id > 0 ? " - USER FRAME ACTIVE?" : "") +
                 " - USING " + (cfg.model_mirror ? "MIRRORED" : "REPORTED");
    } else {
        m = std::string("MODEL CHECK SKIPPED (NO TOOL OFFSET) - USING ") + (cfg.model_mirror ? "MIRRORED" : "REPORTED");
    }
    log(m + (have_reported ? "" : " [robot sent no DH, used config]"));
    std::lock_guard<std::mutex> g(mtx);
    dh = pick;
    note = m;
}

void JakaRobot::connect() {
    cmd_fd = tcp_connect(cfg.robot_ip, cfg.cmd_port, 3000);
    running = true;
    cmd_thread = std::thread(&JakaRobot::cmd_reader, this);
    try {  // optional: extra flags (e-stop, mode, frames) when the controller pushes them
        status_fd = tcp_connect(cfg.robot_ip, cfg.status_port, 2000);
        status_thread = std::thread(&JakaRobot::status_reader, this);
    } catch (const std::exception& e) {
        log(std::string("status port: ") + e.what() + " - carrying on with polling");
    }
    poll_thread = std::thread(&JakaRobot::poller, this);

    std::string v = request(jaka::get_version(), "get_version", 3, false);
    if (!v.empty()) {
        std::lock_guard<std::mutex> g(mtx);
        robot_info = json_string(v, "robot_name") + " " + json_string(v, "version");
    }
    if (!v.empty()) log("robot: " + info());
    std::string pd = request(jaka::get_port10000_delay_ms(), "get_port10000_delay_ms", 2, false);
    double pms;
    if (!pd.empty() && json_number(pd, "port10000_delay_ms", pms)) {
        std::lock_guard<std::mutex> g(mtx);
        st.push_ms = static_cast<int>(pms);
    }
    if (!pd.empty()) log("robot: " + pd);
    request(jaka::power_on(), "power_on", 20);
    request(jaka::enable_robot(), "enable_robot", 20);
    DHTable got{};
    std::string d = request(jaka::get_dh_param(), "get_dh_param", 3, false);
    bool have = !d.empty() && parse_dh_param(d, got);
    if (!d.empty()) log("robot DH: " + d);
    if (cfg.tool_id >= 0) request(jaka::set_tool_id(cfg.tool_id), "set_tool_id", 3, false);
    if (cfg.watchdog_ms > 0) request(jaka::network_watchdog(cfg.watchdog_ms), "set_network_exception_handle", 3, false);
    wait_status(3.0);
    choose_model(got, have);
}

void JakaRobot::arm(Kind k) {
    { std::lock_guard<std::mutex> g(mtx); fault_msg.clear(); }
    request(jaka::servo_move(false), "servo_move", 5, false);  // leave servo mode; filters can only be set outside it
    request(jaka::clear_error(), "clear_error", 3, false);
    request(jaka::enable_robot(), "enable_robot", 20);
    if (cfg.servo_filter) {
        double vp = cfg.max_lin_speed_mm_s * 1.5, vr = cfg.max_ang_speed_deg_s * 1.5, vj = cfg.joint_speed_deg_s * 1.5;
        (void)vp; (void)vr;  // hand/jog modes stream joints too (headset IK), so both use the joint filter
        if (k == Kind::Cart) vj = cfg.ik_joint_speed_deg_s * 1.5;
        request(jaka::filter_joint(vj, vj * 5, vj * 50), "set_servo_move_filter", 3, false);
    } else {
        request(jaka::filter_off(), "set_servo_move_filter", 3, false);
    }
    wait_status(3.0);
    if (k == Kind::Cart) {
        std::lock_guard<std::mutex> g(mtx);
        if (note.rfind("MODEL CHECK UNDECIDED", 0) == 0)  // hand motion could come out mirrored: refuse it
            throw std::runtime_error(st.user_id > 0 ? "user frame " + std::to_string(st.user_id) +
                                                          " is active on the robot - select user frame 0 (base), or use JOINT jog"
                                                    : std::string("arm model check failed - use JOINT jog, see MONITOR"));
    }
    request(jaka::servo_move(true), "servo_move", 5);
    std::lock_guard<std::mutex> g(mtx);
    if (!fault_msg.empty()) throw std::runtime_error(fault_msg);
}

std::string JakaRobot::command(Action a) {
    try {
        switch (a) {
            case Action::PowerOn: request(jaka::power_on(), "power_on", 20); break;
            case Action::PowerOff:
                request(jaka::servo_move(false), "servo_move", 5, false);
                request(jaka::power_off(), "power_off", 20);
                break;
            case Action::Enable: request(jaka::enable_robot(), "enable_robot", 20); break;
            case Action::Disable:
                request(jaka::servo_move(false), "servo_move", 5, false);
                request(jaka::disable_robot(), "disable_robot", 20);
                break;
            case Action::ClearError: request(jaka::clear_error(), "clear_error", 3); break;
            case Action::Auto: request(jaka::set_auto_mode(true), "set_auto_manual_mode", 3); break;
            case Action::Manual: request(jaka::set_auto_mode(false), "set_auto_manual_mode", 3); break;
            case Action::Disconnect: close(); break;
        }
    } catch (const std::exception& e) {
        return e.what();
    }
    return "";
}

void JakaRobot::send_p(const Pose& tcp) {
    V3 r = R_to_rpy(tcp.R);
    double u = cfg.angles_in_deg ? 1.0 / kDeg : 1.0;
    double v[6] = {tcp.p.x, tcp.p.y, tcp.p.z, r.x * u, r.y * u, r.z * u};
    send_raw(jaka::servo_p(v));
    n_sent++;
}

void JakaRobot::send_j(const Joints& q) {
    double u = cfg.angles_in_deg ? 1.0 / kDeg : 1.0;
    double v[6];
    for (int i = 0; i < 6; i++) v[i] = q[i] * u;
    send_raw(jaka::servo_j(v, std::max(1, static_cast<int>(std::lround(125.0 / cfg.rate_hz)))));
    last_servo = now_s();
    n_sent++;
}

Joints JakaRobot::joints() { std::lock_guard<std::mutex> g(mtx); return status_q; }
Pose JakaRobot::tcp() { std::lock_guard<std::mutex> g(mtx); return status_tcp; }
DHTable JakaRobot::model() { std::lock_guard<std::mutex> g(mtx); return dh; }
RobotStatus JakaRobot::status() {
    std::lock_guard<std::mutex> g(mtx);
    RobotStatus s = st;
    s.push_age = push_time > 0 ? now_s() - push_time : -1;
    s.dropped = n_dropped;
    return s;
}
std::string JakaRobot::info() { std::lock_guard<std::mutex> g(mtx); return robot_info; }
std::string JakaRobot::model_note() { std::lock_guard<std::mutex> g(mtx); return note; }
void JakaRobot::counters(long& s, long& o, long& r) { s = n_sent; o = n_ok; r = n_rejected; }

std::string JakaRobot::fault() {
    std::lock_guard<std::mutex> g(mtx);
    if (!fault_msg.empty()) return fault_msg;
    if (now_s() - status_time > cfg.status_timeout_s) return "robot position updates stopped (Wi-Fi?)";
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
    if (poll_thread.joinable()) poll_thread.join();
    if (status_thread.joinable()) status_thread.join();
    for (int* fd : {&cmd_fd, &status_fd}) if (*fd >= 0) { ::close(*fd); *fd = -1; }
}

// ---------------- Controller ----------------

static const char* kEdge = "target out of reach or at a joint limit - arm stops at the edge";

Controller::Controller(const Config& c, Logger l)
    : cfg(c), log(std::move(l)), lim(c), jlim(c), last_q(c.sim_start), model(c.model()) {
    if (cfg.sim) robot = std::make_unique<SimRobot>(cfg);
    else robot = std::make_unique<JakaRobot>(cfg, log);
    Pose p = fk_frames(cfg.sim_start, model)[6];
    last_tcp = p;
    lim.reset(p.p, p.R);
    jlim.reset(cfg.sim_start);
    qcmd = cfg.sim_start;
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

void Controller::action(Action a) {
    std::lock_guard<std::mutex> g(mtx);
    if (actions.size() < 8) actions.push_back(a);
}

void Controller::request_kind(Kind k) {
    if (k == want_kind) return;
    want_kind = k;
    if (ready && !is_estop) want_rearm = true;
}

void Controller::prefer(Kind k) {
    std::lock_guard<std::mutex> g(mtx);
    request_kind(k);
    if (k == Kind::Cart) lim.on_cmd(Mode::Jog, false, {}, M3{}, now_s());
    else jlim.on_cmd(false, 0, 0, now_s());
}

void Controller::on_cmd(Mode mode, bool deadman, V3 p, const M3& R) {
    std::lock_guard<std::mutex> g(mtx);
    request_kind(Kind::Cart);
    if (ready && !is_estop && !busy && kind == Kind::Cart) lim.on_cmd(mode, deadman, p, R, now_s());
}

void Controller::on_jog(bool deadman, V3 v, V3 w) {
    std::lock_guard<std::mutex> g(mtx);
    request_kind(Kind::Cart);
    if (ready && !is_estop && !busy && kind == Kind::Cart) lim.on_jog(deadman, v, w, now_s());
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
    bool linked = false;
    try {
        if (full) { robot->close(); robot->connect(); }
        linked = true;
        robot->arm(k);
    } catch (const std::exception& e) {
        err = e.what();
    }
    g.lock();
    busy = false;
    if (linked) {  // connected even if arming failed: show the real arm and its state
        connected = true;
        model = robot->model();
        info = robot->info();
        note = robot->model_note();
        last_q = robot->joints();
        last_tcp = robot->tcp();
    }
    if (!err.empty()) {
        if (!linked) { robot->close(); connected = false; }
        ready = linked;
        is_estop = true;
        msg = "E-STOP: " + err + (linked ? " (fix it, then ENABLE or hold Y)" : " (CONNECT again or hold Y)");
        log(msg);
        return;
    }
    ready = true;
    is_estop = false;
    kind = k;
    Pose f = fk_frames(last_q, model)[6];  // hand/jog modes steer the flange of this model, from the real joints
    lim.reset(f.p, f.R);
    jlim.reset(last_q);
    qcmd = last_q;
    msg = std::string(cfg.sim ? "simulation" : "robot") + " ready - release trigger to start";
    log(msg);
}

void Controller::action_locked(std::unique_lock<std::mutex>& g, Action a) {
    static const char* names[] = {"power on", "power off", "enable", "disable", "clear error", "automatic mode", "manual mode", "disconnect"};
    const char* name = names[static_cast<int>(a)];
    if (!connected && a != Action::Enable) { msg = "not connected - CONNECT first"; return; }
    if (!connected) { want_connect = true; return; }
    bool stops = a == Action::PowerOff || a == Action::Disable || a == Action::Disconnect;
    if (stops && !is_estop) estop_locked(std::string(name) + " from window");
    busy = true;
    g.unlock();
    std::string err = robot->command(a);
    g.lock();
    busy = false;
    if (a == Action::Disconnect) {
        ready = connected = false;
        is_estop = true;
        msg = "disconnected - press CONNECT in SETUP";
        log(msg);
        return;
    }
    if (!err.empty()) { msg = std::string(name) + " failed: " + err; log(msg); return; }
    if (a == Action::Enable || a == Action::ClearError) {  // re-arm: clears errors, enables, enters servo mode
        if (is_estop) want_rearm = true;
        else if (a == Action::ClearError) msg = "error cleared";
        return;
    }
    msg = std::string(name) + " done" + (a == Action::PowerOn ? " - now press ENABLE" : "");
    log(msg);
}

void Controller::loop() {
    auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(1.0 / cfg.rate_hz));
    auto next = std::chrono::steady_clock::now();
    double last = now_s();
    while (running) {
        {
            std::unique_lock<std::mutex> g(mtx);
            if (!actions.empty()) {
                Action a = actions.front();
                actions.pop_front();
                action_locked(g, a);
                last = now_s();
                next = std::chrono::steady_clock::now();
            } else if (want_connect || want_rearm) {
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
                        if (kind == Kind::Cart) {
                            double dt = std::clamp(t - last, 0.001, 0.05);
                            lim.tick(t, dt);
                            bool reached = true;
                            qcmd = ik_track(lim.cmd_p, lim.cmd_R, qcmd, model, cfg.joint_limits, cfg.joint_margin_deg * kDeg,
                                            cfg.ik_joint_speed_deg_s * kDeg * dt, reached);
                            if (!reached) {  // at a joint limit, out of reach or slowed by a singularity: stay on the arm
                                Pose f = fk_frames(qcmd, model)[6];
                                lim.cmd_p = f.p;
                                lim.cmd_R = f.R;
                                if (lim.engaged) lim.event = kEdge;
                            } else if (lim.event == kEdge) {
                                lim.event.clear();
                            }
                            robot->send_j(qcmd);
                        }
                        else { jlim.tick(t, t - last); robot->send_j(jlim.cmd); }
                    } catch (const std::exception& e) {
                        estop_locked(e.what());
                    }
                }
                last = t;
            }
            if (connected) {  // keep the display live even while stopped
                last_q = robot->joints();
                last_tcp = robot->tcp();
                rstat = robot->status();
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
    bool streaming = ready && !is_estop && kind == Kind::Cart;
    s.target_q = kind == Kind::Joint && ready && !is_estop ? jlim.cmd : streaming ? qcmd : last_q;
    s.tcp = streaming ? lim.cmd_p : last_tcp.p;
    s.tcpR = streaming ? lim.cmd_R : last_tcp.R;
    s.actual_tcp = last_tcp;
    s.kind = kind;
    s.robot = rstat;
    s.estop = is_estop;
    s.engaged = !is_estop && (kind == Kind::Cart ? lim.engaged : jlim.engaged);
    s.sim = cfg.sim;
    s.ready = ready;
    s.connected = connected;
    s.busy = busy || want_rearm || want_connect || kind != want_kind;
    s.outside_ws = streaming && lim.outside_workspace();
    s.msg = msg;
    s.info = info;
    s.model_note = note;
    s.event = lim.event;
    robot->counters(s.sent, s.acked, s.rejected);
    return s;
}

}  // namespace tk
