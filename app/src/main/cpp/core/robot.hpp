// Robot backends (simulation, JAKA over TCP) and the control loop that runs the limiters at a steady rate.
#pragma once
#include <atomic>
#include <condition_variable>
#include <deque>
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
bool json_number(const std::string& msg, const char* key, double& out);               // also true/false -> 1/0
std::string json_string(const std::string& msg, const char* key);
// Pops complete top-level {...} objects off the front of a stream buffer.
bool pop_json_object(std::string& buf, std::string& obj);
// Parses get_dh_param's reply into a DH table; false if missing or implausible.
bool parse_dh_param(const std::string& reply, DHTable& out);

// Which of two candidate models reproduces the robot's own reported TCP? (flange FK * tool offset vs actual TCP)
struct ModelCheck {
    double err_a = -1, err_b = -1;  // mm + deg combined error of model A (as reported) and B (mirrored)
    int pick = -1;                  // 0 = A, 1 = B, -1 = undecided
};
ModelCheck check_model(const DHTable& a, const DHTable& b, const Joints& q, const Pose& tool, const Pose& tcp);

enum class Kind { Cart, Joint };  // servo_p vs servo_j streaming
enum class Action { PowerOn, PowerOff, Enable, Disable, ClearError, Auto, Manual, Disconnect };

struct RobotStatus {
    bool valid = false, powered = false, enabled = false, estop = false, protective = false, inpos = false, drag = false,
         soft_limit = false;
    int task_mode = -1, tool_id = -1, user_id = -1;
    std::string errcode, errmsg;
    long dropped = 0;      // replies the controller could not match to a command (packets that ran together)
    double push_age = -1;  // seconds since the last port-10000 status packet; -1 = none received
    int push_ms = -1;      // the controller's port-10000 cycle, if it told us
};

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
    virtual RobotStatus status() = 0;
    virtual std::string command(Action a) = 0;  // "" = ok, else the error
    virtual std::string info() { return ""; }
    virtual std::string model_note() { return ""; }
    virtual std::string fault() { return ""; }  // non-empty -> controller E-STOPs
    virtual void counters(long& sent, long& ok, long& rejected) { sent = ok = rejected = 0; }
    virtual void stop() {}
    virtual void close() {}
};

class SimRobot : public Robot {
public:
    explicit SimRobot(const Config& c);
    void connect() override;
    void arm(Kind) override {}
    void send_p(const Pose& tcp) override;
    void send_j(const Joints& q) override { this->q = q; sent++; }
    Joints joints() override { return q; }
    Pose tcp() override { return fk_frames(q, cfg.model())[6]; }
    DHTable model() override { return cfg.model(); }
    RobotStatus status() override;
    std::string command(Action a) override;
    std::string model_note() override { return cfg.model_mirror ? "SIM MODEL: REAL-ROBOT SIDE" : "SIM MODEL: AS REPORTED"; }
    void counters(long& s, long& o, long& r) override { s = o = sent; r = 0; }
private:
    const Config& cfg;
    Joints q;
    bool powered = true, enabled = true, automatic = true;
    long sent = 0;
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
    RobotStatus status() override;
    std::string command(Action a) override;
    std::string info() override;
    std::string model_note() override;
    std::string fault() override;
    void counters(long& sent, long& ok, long& rejected) override;
    void stop() override;
    void close() override;

private:
    std::string request(const std::string& json, const char* name, double timeout_s, bool must_succeed = true);
    void send_raw(const std::string& json);
    void cmd_reader();
    void status_reader();
    void poller();
    void on_poll_reply(const std::string& name, const std::string& obj);
    void wait_status(double timeout_s);
    void choose_model(const DHTable& reported, bool have_reported);

    const Config& cfg;
    Logger log;
    int cmd_fd = -1, status_fd = -1;
    std::atomic<bool> running{false};
    std::thread cmd_thread, status_thread, poll_thread;
    std::mutex send_mtx, mtx;
    std::condition_variable cv;
    std::string waiting_for, reply;  // synchronous request() bookkeeping
    std::string fault_msg, robot_info, note;
    double status_time = -1e9, push_time = -1e9, q_time = -1e9, tcp_time = -1e9;
    Joints status_q{};
    Pose status_tcp;
    RobotStatus st;
    bool have_status = false;
    DHTable dh;
    std::atomic<long> n_sent{0}, n_ok{0}, n_rejected{0}, n_dropped{0};
    std::atomic<double> last_send{-1e9}, last_servo{-1e9};
    double request_sent = 0;  // when the pending request() went out
};

class Controller {
public:
    struct State {
        Joints q{};             // measured joints
        Frames frames;          // measured pose of every joint frame (display model)
        Joints target_q{};      // Joint mode: commanded joints
        V3 tcp;                 // commanded TCP (Cartesian modes)
        M3 tcpR;
        Pose actual_tcp;        // TCP the robot reports
        DHTable model{};
        Kind kind = Kind::Cart;
        RobotStatus robot;
        bool estop = true, engaged = false, sim = true, ready = false, busy = false, connected = false, outside_ws = false;
        long sent = 0, acked = 0, rejected = 0;
        std::string msg, info, model_note, event;
    };

    Controller(const Config& c, Logger log);
    ~Controller();
    void on_cmd(Mode mode, bool deadman, V3 p, const M3& R);       // Mirror / Grab
    void on_jog(bool deadman, V3 v_mm_s, V3 w_rad_s);              // window jog, base frame
    void on_joint(bool deadman, int joint, double vel_frac);       // Joint mode / joint jog
    void prefer(Kind k);                                           // arm this kind ahead of use (no motion)
    void action(Action a);                                         // window buttons (power, enable, ...)
    void estop(const std::string& why);
    void reset();  // after E-STOP or a failed connect
    State state();

private:
    void loop();
    void connect_locked(std::unique_lock<std::mutex>& g, bool full);
    void action_locked(std::unique_lock<std::mutex>& g, Action a);
    void estop_locked(const std::string& why);
    void request_kind(Kind k);

    const Config& cfg;
    Logger log;
    std::unique_ptr<Robot> robot;
    Limiter lim;
    JointLimiter jlim;
    std::mutex mtx;
    Kind kind = Kind::Cart, want_kind = Kind::Cart;
    bool is_estop = true, ready = false, busy = false, want_connect = true, want_rearm = false, connected = false;
    std::deque<Action> actions;
    Joints last_q{};
    Joints qcmd{};  // hand/jog modes: joints streamed to the robot (headset IK)
    Pose last_tcp;
    DHTable model{};
    RobotStatus rstat;
    std::string msg = "starting", info, note;
    std::atomic<bool> running{true};
    std::thread thread;
};

double now_s();

}  // namespace tk
