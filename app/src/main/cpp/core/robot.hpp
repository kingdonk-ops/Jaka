// Robot backends (simulation, JAKA over TCP) and the control loop that runs the limiters at a steady rate.
#pragma once
#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "config.hpp"
#include "kin.hpp"
#include "limiter.hpp"

namespace tk {

using Logger = std::function<void(const std::string&)>;

// Small JSON helpers: the JAKA messages are flat enough that key lookup is all we need.
bool json_number_array(const std::string& msg, const char* key, double* out, int n);  // also reads nested arrays flat
bool json_number(const std::string& msg, const char* key, double& out);
std::string json_string(const std::string& msg, const char* key);
// Pops complete top-level {...} objects off the front of a stream buffer.
bool pop_json_object(std::string& buf, std::string& obj);
// Parses get_dh_param's reply into a DH table; false if missing or implausible.
bool parse_dh_param(const std::string& reply, DHTable& out);

enum class Kind { Cart, Joint };  // servo_p vs servo_j streaming

class Robot {
public:
    virtual ~Robot() = default;
    virtual void connect() = 0;                 // throws std::runtime_error
    virtual void arm(Kind k) = 0;               // (re)enter servo mode for this kind; throws
    virtual void send_p(const Pose& tcp) = 0;   // throws
    virtual void send_j(const Joints& q) = 0;   // throws
    virtual Joints joints() = 0;
    virtual Pose tcp() = 0;
    virtual DHTable model() = 0;                // kinematic model for display / preview
    virtual std::string info() { return ""; }
    virtual std::string fault() { return ""; }  // non-empty -> controller E-STOPs
    virtual void stop() {}
    virtual void close() {}
};

class SimRobot : public Robot {
public:
    explicit SimRobot(const Config& c);
    void connect() override;
    void arm(Kind) override {}
    void send_p(const Pose& tcp) override;
    void send_j(const Joints& q) override { this->q = q; }
    Joints joints() override { return q; }
    Pose tcp() override { return fk_frames(q, cfg.dh)[6]; }
    DHTable model() override { return cfg.dh; }
private:
    const Config& cfg;
    Joints q;
};

class JakaRobot : public Robot {
public:
    JakaRobot(const Config& c, Logger log);
    ~JakaRobot() override;
    void connect() override;
    void arm(Kind k) override;
    void send_p(const Pose& tcp) override;
    void send_j(const Joints& q) override;
    Joints joints() override;
    Pose tcp() override;
    DHTable model() override;
    std::string info() override;
    std::string fault() override;
    void stop() override;
    void close() override;

private:
    std::string request(const std::string& json, const char* name, double timeout_s, bool must_succeed = true);
    void send_raw(const std::string& json);
    void cmd_reader();
    void status_reader();
    void wait_status(double timeout_s);

    const Config& cfg;
    Logger log;
    int cmd_fd = -1, status_fd = -1;
    std::atomic<bool> running{false};
    std::thread cmd_thread, status_thread;
    std::mutex send_mtx, mtx;
    std::condition_variable cv;
    std::string waiting_for, reply;  // synchronous request() bookkeeping
    std::string fault_msg, robot_info;
    double status_time = -1e9;
    Joints status_q{};
    Pose status_tcp;
    bool have_status = false;
    DHTable dh;
};

class Controller {
public:
    struct State {
        Joints q{};             // measured joints
        Frames frames;          // measured pose of every joint frame
        Joints target_q{};      // Joint mode: commanded joints
        V3 tcp;                 // commanded TCP (Cartesian modes)
        M3 tcpR;
        DHTable model{};
        Kind kind = Kind::Cart;
        bool estop = true, engaged = false, sim = true, ready = false, busy = false;
        std::string msg, info;
    };

    Controller(const Config& c, Logger log);
    ~Controller();
    void on_cmd(Mode mode, bool deadman, V3 p, const M3& R);       // Mirror / Grab
    void on_joint(bool deadman, int joint, double vel_frac);       // Joint mode
    void estop(const std::string& why);
    void reset();  // after E-STOP or a failed connect
    State state();

private:
    void loop();
    void connect_locked(std::unique_lock<std::mutex>& g, bool full);
    void estop_locked(const std::string& why);
    void request_kind(Kind k);

    const Config& cfg;
    Logger log;
    std::unique_ptr<Robot> robot;
    Limiter lim;
    JointLimiter jlim;
    std::mutex mtx;
    Kind kind = Kind::Cart, want_kind = Kind::Cart;
    bool is_estop = true, ready = false, busy = false, want_connect = true, want_rearm = false;
    Joints last_q{};
    DHTable model{};
    std::string msg = "starting", info;
    std::atomic<bool> running{true};
    std::thread thread;
};

double now_s();

}  // namespace tk
