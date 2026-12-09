// Robot backends (simulation, JAKA over TCP) and the control loop that runs the limiter at a steady rate.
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
bool json_number_array(const std::string& msg, const char* key, double* out, int n);
bool json_number(const std::string& msg, const char* key, double& out);
std::string json_string(const std::string& msg, const char* key);
// Pops complete top-level {...} objects off the front of a stream buffer.
bool pop_json_object(std::string& buf, std::string& obj);

class Robot {
public:
    virtual ~Robot() = default;
    virtual Pose connect() = 0;   // throws std::runtime_error; returns current TCP pose
    virtual Pose restart() = 0;   // re-enter servo mode after an E-STOP
    virtual void send(const Pose& tcp) = 0;
    virtual Joints joints() = 0;
    virtual std::string fault() { return ""; }  // non-empty -> controller E-STOPs
    virtual void stop() {}
    virtual void close() {}
};

class SimRobot : public Robot {
public:
    explicit SimRobot(const Config& c);
    Pose connect() override;
    Pose restart() override { return connect(); }
    void send(const Pose& tcp) override;
    Joints joints() override { return q; }
private:
    const Config& cfg;
    Joints q;
};

class JakaRobot : public Robot {
public:
    JakaRobot(const Config& c, Logger log);
    ~JakaRobot() override;
    Pose connect() override;
    Pose restart() override;
    void send(const Pose& tcp) override;
    Joints joints() override;
    std::string fault() override;
    void stop() override;
    void close() override;

private:
    void request(const std::string& json, const char* name, double timeout_s);
    void send_raw(const std::string& json);
    void cmd_reader();
    void status_reader();
    Pose status_pose(double timeout_s);

    const Config& cfg;
    Logger log;
    int cmd_fd = -1, status_fd = -1;
    std::atomic<bool> running{false};
    std::thread cmd_thread, status_thread;
    std::mutex send_mtx, mtx;
    std::condition_variable cv;
    std::string waiting_for, reply;           // synchronous request() bookkeeping
    std::string fault_msg;
    double status_time = -1e9;
    Joints status_q{};
    Pose status_tcp;
    bool have_status = false;
};

class Controller {
public:
    struct State {
        Joints q{};
        Frames frames;
        V3 tcp;
        M3 tcpR;
        bool estop = true, engaged = false, sim = true, ready = false;
        std::string msg;
    };

    Controller(const Config& c, Logger log);
    ~Controller();
    void on_cmd(Mode mode, bool deadman, V3 p, const M3& R);
    void estop(const std::string& why);
    void reset();  // after E-STOP or a failed connect
    State state();

private:
    void loop();
    void connect_locked(std::unique_lock<std::mutex>& g);
    void estop_locked(const std::string& why);

    const Config& cfg;
    Logger log;
    std::unique_ptr<Robot> robot;
    Limiter lim;
    std::mutex mtx;
    bool is_estop = true, ready = false, want_connect = true;
    std::string msg = "starting";
    std::atomic<bool> running{true};
    std::thread thread;
};

double now_s();

}  // namespace tk
