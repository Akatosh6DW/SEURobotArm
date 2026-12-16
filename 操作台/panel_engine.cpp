#include "panel_bus.h"
#include "joint_encoder.h"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <iomanip>
#include <locale>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <conio.h>
#include <io.h>
#else
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#endif

namespace {
using Clock = std::chrono::steady_clock;
using Milliseconds = std::chrono::milliseconds;
constexpr int stable_cycles = 100;
constexpr int settle_timeout_cycles = 3000;
constexpr int settled_error = 20;
constexpr int stationary_variation = 4;
constexpr int joint_moving_limit = 360;
constexpr int joint_holding_limit = 100;
constexpr int servo_following_limit = 7282;
constexpr auto feedback_timeout = Milliseconds(200);
constexpr auto changeover_time = Milliseconds(50);

volatile std::sig_atomic_t interrupted = 0;
void on_signal(int signal) { interrupted = signal; }

void install_signals()
{
    const int signals[] = {SIGINT, SIGTERM
#ifndef _WIN32
                           , SIGHUP, SIGQUIT, SIGTSTP, SIGPIPE
#endif
    };
    for (int signal : signals) {
        if (std::signal(signal, on_signal) == SIG_ERR)
            throw std::runtime_error("无法安装退出信号处理器。");
    }
}

std::string json_string(const std::string& text)
{
    std::string result = "\"";
    const char hex[] = "0123456789abcdef";
    for (unsigned char byte : text) {
        if (byte == '"' || byte == '\\') {
            result += '\\';
            result += static_cast<char>(byte);
        } else if (byte < 32) {
            result += "\\u00";
            result += hex[byte >> 4];
            result += hex[byte & 15];
        } else {
            result += static_cast<char>(byte);
        }
    }
    return result + '"';
}

class Protocol {
public:
    Protocol()
    {
        // The reused IK routines log to std::cout. Reserve the original stdout
        // for the JSON stream and send native diagnostics to stderr.
#ifdef _WIN32
        fd_ = _dup(_fileno(stdout));
        if (fd_ < 0 || _dup2(_fileno(stderr), _fileno(stdout)) < 0)
            throw std::runtime_error("无法打开操作台输出流。");
        const HANDLE pipe = reinterpret_cast<HANDLE>(_get_osfhandle(fd_));
        DWORD mode = PIPE_NOWAIT;
        if (GetFileType(pipe) == FILE_TYPE_PIPE) SetNamedPipeHandleState(pipe, &mode, nullptr, nullptr);
#else
        fd_ = dup(STDOUT_FILENO);
        if (fd_ < 0 || dup2(STDERR_FILENO, STDOUT_FILENO) < 0)
            throw std::runtime_error("无法打开操作台输出流。");
        const int flags = fcntl(fd_, F_GETFL);
        if (flags < 0 || fcntl(fd_, F_SETFL, flags | O_NONBLOCK) < 0)
            throw std::runtime_error("无法设置操作台输出流。");
#endif
    }

    ~Protocol()
    {
#ifdef _WIN32
        _close(fd_);
#else
        close(fd_);
#endif
    }

    void send(const std::string& json) const
    {
        const std::string line = json + '\n';
#ifdef _WIN32
        const auto written = _write(fd_, line.data(), static_cast<unsigned>(line.size()));
#else
        const auto written = write(fd_, line.data(), line.size());
#endif
        if (written < 0 || static_cast<std::size_t>(written) != line.size())
            throw std::runtime_error("操作台输出连接中断或来不及读取。");
    }

    void event(bool error, const std::string& message) const
    {
        send(std::string("{\"type\":\"event\",\"level\":\"") + (error ? "error" : "info")
             + "\",\"text\":" + json_string(message) + '}');
    }

    void acknowledge(std::uint64_t id, const std::string& error = {}) const
    {
        if (id == 0) return;
        send("{\"type\":\"ack\",\"id\":" + std::to_string(id)
             + ",\"ok\":" + (error.empty() ? "true" : "false")
             + ",\"message\":" + json_string(error) + '}');
    }

private:
    int fd_ = -1;
};

// 0 means no bytes are available, -1 means the command connection closed.
int read_input(char* bytes, unsigned capacity, int timeout_ms)
{
#ifdef _WIN32
    const HANDLE input = GetStdHandle(STD_INPUT_HANDLE);
    if (input == INVALID_HANDLE_VALUE || input == nullptr) return -1;
    if (GetFileType(input) == FILE_TYPE_PIPE) {
        DWORD available = 0;
        if (!PeekNamedPipe(input, nullptr, 0, nullptr, &available, nullptr)) {
            if (GetLastError() == ERROR_BROKEN_PIPE) return -1;
            throw std::runtime_error("无法读取操作台命令管道。");
        }
        if (!available) {
            std::this_thread::sleep_for(Milliseconds(timeout_ms));
            return 0;
        }
        capacity = std::min(capacity, static_cast<unsigned>(available));
    } else if (GetFileType(input) == FILE_TYPE_CHAR) {
        if (!_kbhit()) {
            std::this_thread::sleep_for(Milliseconds(timeout_ms));
            return 0;
        }
        const int key = _getch();
        if (key == 26) return -1;
        if (key == 0 || key == 224) {
            (void)_getch();
            return 0;
        }
        bytes[0] = static_cast<char>(key == '\r' ? '\n' : key);
        return 1;
    }
    DWORD count = 0;
    if (!ReadFile(input, bytes, capacity, &count, nullptr)) {
        if (GetLastError() == ERROR_BROKEN_PIPE) return -1;
        throw std::runtime_error("无法读取操作台命令。");
    }
#else
    pollfd input{STDIN_FILENO, POLLIN, 0};
    const int ready = poll(&input, 1, timeout_ms);
    if (!ready || (ready < 0 && errno == EINTR)) return 0;
    if (ready < 0 || (input.revents & (POLLERR | POLLNVAL)))
        throw std::runtime_error("无法读取操作台命令管道。");
    if (input.revents & POLLHUP) return -1;
    const auto count = read(STDIN_FILENO, bytes, capacity);
    if (count < 0 && (errno == EINTR || errno == EAGAIN)) return 0;
    if (count < 0) throw std::runtime_error("无法读取操作台命令。");
#endif
    return count ? static_cast<int>(count) : -1;
}

enum class CommandKind { empty, invalid, enable, jog, jog_mm, joint, output, clear, stop, quit };
struct Command {
    CommandKind kind = CommandKind::empty;
    std::uint64_t id = 0;
    int index = 0;
    int value = 0;
    double degrees = 0;
    int speed_percent = default_motion_speed_percent;
    double distance_mm = 0;
};

bool read_motion_speed(std::istringstream& fields, int& percent)
{
    std::string token, extra;
    if (!(fields >> token)) return true;
    std::istringstream speed(token);
    speed.imbue(std::locale::classic());
    return (speed >> percent) && speed.eof() && valid_motion_speed_percent(percent)
        && !(fields >> extra);
}

Command parse(const std::string& line)
{
    std::istringstream fields(line);
    fields.imbue(std::locale::classic());
    std::string verb, argument, value, extra;
    Command command;
    if (!(fields >> verb)) return command;
    command.kind = CommandKind::invalid;
    if (verb == "cmd") {
        std::string ticket;
        if (!(fields >> ticket) || ticket.empty() || ticket.size() > 18 ||
            ticket.find_first_not_of("0123456789") != std::string::npos) return command;
        command.id = std::stoull(ticket);
        if (!command.id || !(fields >> verb)) return command;
        if (verb == "quit") return command;
    }
    if (verb == "stop" || verb == "quit" || verb == "clear") {
        if (!(fields >> extra)) {
            if (verb == "stop") command.kind = CommandKind::stop;
            if (verb == "quit") command.kind = CommandKind::quit;
            if (verb == "clear") command.kind = CommandKind::clear;
        }
        return command;
    }
    if (verb == "enable") {
        if ((fields >> value) && !(fields >> extra) && (value == "0" || value == "1")) {
            command.kind = CommandKind::enable;
            command.value = value == "1";
        }
        return command;
    }
    if (verb == "jog" || verb == "jog-mm") {
        if (!(fields >> argument >> value) || argument.size() != 1) return command;
        const char axis = argument[0];
        if (axis < 'x' || axis > 'z' || (value != "+1" && value != "-1")) return command;
        if (verb == "jog-mm") {
            if (!(fields >> command.distance_mm) || !valid_cartesian_jog_mm(command.distance_mm)
                || (fields >> extra)) return command;
            command.kind = CommandKind::jog_mm;
        } else {
            if (!read_motion_speed(fields, command.speed_percent)) return command;
            command.kind = CommandKind::jog;
        }
        command.index = axis - 'x';
        command.value = value == "+1" ? 1 : -1;
        return command;
    }
    if (verb == "joint") {
        if (!(fields >> argument >> value) || argument.size() != 1
            || !read_motion_speed(fields, command.speed_percent)) return command;
        const char axis = argument[0];
        if (axis < '1' || axis > '6') return command;
        std::istringstream angle(value);
        angle.imbue(std::locale::classic());
        if ((angle >> command.degrees) && angle.eof() && std::isfinite(command.degrees)) {
            command.kind = CommandKind::joint;
            command.index = axis - '1';
        }
        return command;
    }
    if (verb == "out" && (fields >> command.index >> value) && !(fields >> extra)
        && command.index >= 0 && command.index < 16 && (value == "0" || value == "1")) {
        command.kind = CommandKind::output;
        command.value = value == "1";
    }
    return command;
}

class Input {
public:
    bool receive(std::vector<Command>& batch)
    {
        char bytes[512];
        for (int read = 0; read < 8; ++read) {
            const int count = read_input(bytes, sizeof(bytes), read ? 0 : 5);
            if (count < 0) return false;
            if (!count) break;
            for (int i = 0; i < count; ++i) {
                const char byte = bytes[i];
                if (byte == '\n') {
                    Command command;
                    if (invalid_) command.kind = CommandKind::invalid;
                    else command = parse(line_);
                    batch.push_back(command);
                    line_.clear();
                    invalid_ = false;
                } else if (!byte || line_.size() >= 256) {
                    invalid_ = true;
                } else if (!invalid_) {
                    line_ += byte;
                }
            }
        }
        return true;
    }

private:
    std::string line_;
    bool invalid_ = false;
};

enum class Phase { disabled, enabling, idle, planning, moving, settling, stopping, fault };

const char* phase_name(Phase phase)
{
    switch (phase) {
    case Phase::disabled: return "disabled";
    case Phase::enabling: return "enabling";
    case Phase::idle: return "idle";
    case Phase::planning: return "planning";
    case Phase::moving: return "moving";
    case Phase::settling: return "settling";
    case Phase::stopping: return "stopping";
    case Phase::fault: return "fault";
    }
    return "fault";
}

struct Snapshot {
    PanelSample sample{};
    Clock::time_point received{};
    Phase phase = Phase::disabled;
    std::uint16_t sent_outputs = 0;
    const char* error = nullptr;
    const char* notice = nullptr;
};

bool fresh(const Snapshot& snapshot, Clock::time_point now)
{
    return snapshot.received != Clock::time_point{} && now - snapshot.received < feedback_timeout;
}

void publish(const Protocol& protocol, const Snapshot& state)
{
    const auto& sample = state.sample;
    const XYZ xyz = flange_mm(sample.actual);
    std::ostringstream json;
    json.imbue(std::locale::classic());
    json << std::boolalpha << std::fixed << std::setprecision(6)
         << "{\"type\":\"state\",\"enabled\":" << sample.enabled
         << ",\"io_ready\":" << sample.io_ready
         << ",\"command_ack\":true,\"phase\":\"" << phase_name(state.phase)
         << "\",\"q\":[";
    for (int axis = 0; axis < 6; ++axis) {
        if (axis) json << ',';
        json << joint_encoder::degrees(axis, sample.actual[axis]);
    }
    json << "],\"xyz\":[" << xyz[0] << ',' << xyz[1] << ',' << xyz[2]
         << "],\"outputs\":" << static_cast<unsigned>(sample.outputs) << ",\"inputs\":";
    if (sample.io_ready) json << static_cast<unsigned>(sample.inputs);
    else json << "null";
    json << '}';
    protocol.send(json.str());
}

bool within(const Frame& first, const Frame& second, int limit, int moving_axis = -1)
{
    for (int axis = 0; axis < static_cast<int>(first.size()); ++axis) {
        const auto difference = static_cast<std::int64_t>(first[axis]) - second[axis];
        const int bound = axis == moving_axis ? joint_moving_limit : limit;
        if (difference < -bound || difference > bound) return false;
    }
    return true;
}

struct PlanRequest {
    Command command;
    Frame actual{}, start{};
    std::uint64_t id = 0;
};

struct Plan {
    PlanRequest request;
    std::vector<Frame> path;
    int destination = 0;
    std::uint64_t duration = 0;
    double step_mm = 0.0;
    std::string error;
};

class Planner {
public:
    Planner() : thread_([this] { run(); }) {}

    ~Planner()
    {
        {
            std::lock_guard<std::mutex> guard(mutex_);
            stopping_ = true;
        }
        ready_.notify_one();
        thread_.join();
    }

    void schedule(const PlanRequest& request)
    {
        {
            std::lock_guard<std::mutex> guard(mutex_);
            pending_ = request;
        }
        ready_.notify_one();
    }

    void cancel()
    {
        std::lock_guard<std::mutex> guard(mutex_);
        pending_.id = 0;
    }

    std::unique_ptr<Plan> result()
    {
        std::lock_guard<std::mutex> guard(mutex_);
        return std::move(result_);
    }

private:
    void run()
    {
        for (;;) {
            PlanRequest request;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                ready_.wait(lock, [&] { return stopping_ || pending_.id; });
                if (stopping_) return;
                request = pending_;
                pending_.id = 0;
            }
            std::unique_ptr<Plan> plan(new Plan);
            plan->request = request;
            try {
                const Command& cmd = request.command;
                if (cmd.kind == CommandKind::jog || cmd.kind == CommandKind::jog_mm) {
                    plan->path = cmd.kind == CommandKind::jog_mm
                        ? plan_step_mm(request.start, cmd.index, cmd.value, cmd.distance_mm)
                        : plan_step(request.start, cmd.index, cmd.value, cmd.speed_percent);
                    if (plan->path.empty()) throw std::runtime_error("未生成笛卡尔目标。");
                    plan->duration = plan->path.size();
                    plan->step_mm = std::abs(flange_mm(plan->path.back())[cmd.index]
                                             - flange_mm(request.start)[cmd.index]);
                } else {
                    const int actual = request.actual[cmd.index];
                    plan->destination = joint_encoder::relative_target(cmd.index, actual, cmd.degrees);
                    if (plan->destination == actual) throw std::invalid_argument("位移不足一个编码器计数。");
                    const auto distance = static_cast<std::int64_t>(plan->destination) - request.start[cmd.index];
                    // The unit quintic peaks at 15/8 of its average rate.
                    const double base_duration = std::max(250.0, std::abs(static_cast<double>(distance))
                                                          * 1875.0 / joint_encoder::counts_per_degree);
                    plan->duration = static_cast<std::uint64_t>(std::ceil(
                        base_duration * default_motion_speed_percent / cmd.speed_percent));
                }
            } catch (const std::out_of_range&) {
                plan->error = request.command.kind == CommandKind::joint
                    ? "目标超出有符号 32 位编码器范围。" : "笛卡尔规划超出编码器范围。";
            } catch (const std::exception& error) {
                plan->error = std::string("规划未执行：") + error.what();
            }
            std::lock_guard<std::mutex> guard(mutex_);
            result_.swap(plan);
        }
    }

    std::mutex mutex_;
    std::condition_variable ready_;
    bool stopping_ = false;
    PlanRequest pending_;
    std::unique_ptr<Plan> result_;
    std::thread thread_;
};

class Controller {
public:
    void tick(const PanelSample& sample, PanelCommand& command)
    {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (!lock.owns_lock()) return; // Preserve the last complete command and target.
        const bool was_enabled = state_.sample.enabled;
        state_.sample = sample;
        state_.received = Clock::now();
        update_motion(sample, was_enabled);
        command.target = target_;
        command.enable = enable_requested_ && !state_.error;
        command.outputs = sample.io_ready && !state_.error ? outputs_ : 0;
        state_.sent_outputs = command.outputs;
    }

    Snapshot snapshot(bool take_notice = false)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const Snapshot copy = state_;
        if (take_notice) state_.notice = nullptr;
        return copy;
    }

    void enable(bool value)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_.error || enable_requested_ == value) return;
        if (value && state_.received != Clock::time_point{} && state_.sample.enabled)
            throw std::runtime_error("请等待退使能完成后再使能。");
        enable_requested_ = value;
        stationary_ = 0;
        pending_id_ = 0;
        active_axis_ = -1;
        joint_hold_ = false;
        state_.phase = value ? Phase::enabling : Phase::disabled;
    }

    void stop_motion()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_id_ = 0;
        if (state_.phase == Phase::planning) state_.phase = Phase::idle;
        if (state_.phase == Phase::moving || state_.phase == Phase::settling) begin_settling(Phase::stopping);
    }

    void outputs(std::uint16_t value)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        outputs_ = value;
    }

    PlanRequest reserve(const Command& command)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        PlanRequest request;
        if (!fresh(state_, Clock::now()) || !state_.sample.enabled || !enable_requested_)
            throw std::runtime_error("请等待伺服使能和有效反馈。");
        if (state_.phase == Phase::enabling || (state_.phase == Phase::idle && stationary_ != stable_cycles))
            throw std::runtime_error("六轴反馈尚未稳定。");
        if (state_.phase != Phase::idle) throw std::runtime_error("已有运动任务，请等待完成或停止。");
        request.command = command;
        request.actual = state_.sample.actual;
        request.start = target_;
        request.id = pending_id_ = ++next_id_;
        state_.phase = Phase::planning;
        return request;
    }

    // nullptr means the plan was cancelled before it finished.
    const char* start(Plan& plan, bool& started)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        started = false;
        const auto& request = plan.request;
        if (state_.phase != Phase::planning || pending_id_ != request.id) return nullptr;
        pending_id_ = 0;
        state_.phase = Phase::idle;
        if (!plan.error.empty()) return plan.error.c_str();
        if (!fresh(state_, Clock::now()) || stationary_ != stable_cycles || target_ != request.start
            || (request.command.kind == CommandKind::joint
                && !within(state_.sample.actual, request.actual, stationary_variation)))
            return "规划期间六轴反馈发生变化，请在反馈稳定后重试。";
        path_.swap(plan.path);
        step_ = 0;
        duration_ = plan.duration;
        destination_ = plan.destination;
        joint_origin_ = request.start[request.command.index];
        active_axis_ = request.command.kind == CommandKind::joint ? request.command.index : -1;
        joint_hold_ = active_axis_ >= 0;
        state_.phase = Phase::moving;
        started = true;
        return nullptr;
    }

private:
    void update_motion(const PanelSample& sample, bool was_enabled)
    {
        if (state_.error) return;
        if (enable_requested_ && was_enabled && !sample.enabled) {
            fail("伺服意外退出使能，已停止运动并清零输出。");
            return;
        }
        if (!enable_requested_ || !sample.enabled || !was_enabled) {
            target_ = sample.actual;
            stationary_ = 0;
            state_.phase = enable_requested_ ? Phase::enabling : Phase::disabled;
            return;
        }

        const int limit = joint_hold_ ? joint_holding_limit : servo_following_limit;
        const Frame previous = target_;
        if (state_.phase == Phase::moving) {
            advance();
        } else {
            update_stationary(sample.actual);
            if (state_.phase == Phase::enabling && stationary_ == stable_cycles) {
                state_.phase = Phase::idle;
            } else if (state_.phase == Phase::settling || state_.phase == Phase::stopping) {
                if (stationary_ == stable_cycles) {
                    state_.notice = state_.phase == Phase::settling ? "运动完成。" : "已停止并保持目标。";
                    state_.phase = Phase::idle;
                } else if (++settling_cycles_ >= settle_timeout_cycles) {
                    fail("保持目标后反馈未在 3 秒内稳定，已退使能并清零输出。");
                }
            }
        }
        if (!within(sample.actual, previous, limit, active_axis_)
            || !within(sample.actual, target_, limit, active_axis_)) {
            target_ = previous;
            fail(joint_hold_ ? "单轴跟随误差超限（运动轴 360 counts，其余轴 100 counts），已退使能并清零输出。"
                             : "伺服跟随误差超限，已退使能并清零输出。");
        }
        if (state_.phase == Phase::idle) active_axis_ = -1;
    }

    void advance()
    {
        if (active_axis_ < 0) {
            target_ = path_[static_cast<std::size_t>(step_++)];
            if (step_ == path_.size()) begin_settling(Phase::settling);
            return;
        }
        if (++step_ == duration_) {
            target_[active_axis_] = destination_;
            begin_settling(Phase::settling);
            return;
        }
        const double u = static_cast<double>(step_) / duration_;
        const double progress = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
        const auto distance = static_cast<std::int64_t>(destination_) - joint_origin_;
        target_[active_axis_] = static_cast<int>(joint_origin_ + std::llround(progress * distance));
    }

    void update_stationary(const Frame& actual)
    {
        if (!within(actual, target_, settled_error)) {
            stationary_ = 0;
        } else if (!stationary_ || !within(actual, stationary_origin_, stationary_variation)) {
            stationary_origin_ = actual;
            stationary_ = 1;
        } else if (stationary_ < stable_cycles) {
            ++stationary_;
        }
    }

    void begin_settling(Phase phase)
    {
        state_.phase = phase;
        stationary_ = 0;
        settling_cycles_ = 0;
    }

    void fail(const char* error)
    {
        state_.error = error;
        state_.phase = Phase::fault;
    }

    std::mutex mutex_;
    Snapshot state_;
    Frame target_{}, stationary_origin_{};
    bool enable_requested_ = false;
    bool joint_hold_ = false;
    std::uint16_t outputs_ = 0;
    int active_axis_ = -1;
    int stationary_ = 0, settling_cycles_ = 0;
    int joint_origin_ = 0, destination_ = 0;
    std::uint64_t next_id_ = 0, pending_id_ = 0;
    std::uint64_t step_ = 0, duration_ = 0;
    std::vector<Frame> path_;
};

constexpr std::uint16_t tool_pair = (1u << 0) | (1u << 1);
constexpr std::uint16_t vacuum_pair = (1u << 4) | (1u << 5);

class Outputs {
public:
    void set(int port, bool on)
    {
        const auto bit = static_cast<std::uint16_t>(1u << port);
        if (!on) {
            desired_ &= ~bit;
        } else {
            if (bit & tool_pair) desired_ &= ~tool_pair;
            if (bit & vacuum_pair) desired_ &= ~vacuum_pair;
            desired_ |= bit;
        }
    }

    void clear() { desired_ = 0; }

    std::uint16_t service(const Snapshot& state, Clock::time_point now)
    {
        if (!fresh(state, now) || !state.sample.io_ready) clear();
        std::uint16_t combined = desired_ & ~(tool_pair | vacuum_pair);
        combined |= tool_.service(tool_pair, desired_, state, now);
        combined |= vacuum_.service(vacuum_pair, desired_, state, now);
        return combined;
    }

private:
    class Pair {
    public:
        std::uint16_t service(std::uint16_t mask, std::uint16_t desired,
                              const Snapshot& state, Clock::time_point now)
        {
            const std::uint16_t selected = desired & mask;
            if (output_ && selected != output_) {
                output_ = 0;
                zero_requested_ = now;
                zero_confirmed_ = Clock::time_point{};
                return 0;
            }
            if (!output_ && last_on_ && zero_confirmed_ == Clock::time_point{}
                && state.received > zero_requested_ && state.sample.io_ready
                && !(mask & (state.sample.outputs | state.sent_outputs))) {
                zero_confirmed_ = now;
            }
            if (selected && (selected == last_on_ || !last_on_ ||
                (zero_confirmed_ != Clock::time_point{} && now - zero_confirmed_ >= changeover_time))) {
                output_ = last_on_ = selected;
            }
            return output_;
        }

    private:
        std::uint16_t output_ = 0, last_on_ = 0;
        Clock::time_point zero_requested_{}, zero_confirmed_{};
    };

    std::uint16_t desired_ = 0;
    Pair tool_, vacuum_;
};

#ifdef _WIN32
class SimulationTimer {
public:
    SimulationTimer()
    {
        // This flag was added after earlier MinGW SDKs shipped their headers.
        constexpr DWORD high_resolution = 0x00000002;
        timer_ = CreateWaitableTimerExW(nullptr, nullptr, high_resolution, TIMER_MODIFY_STATE | SYNCHRONIZE);
        if (!timer_) timer_ = CreateWaitableTimerW(nullptr, FALSE, nullptr);
        if (!timer_) throw std::runtime_error("无法创建模拟周期计时器。");
    }

    ~SimulationTimer() { CloseHandle(timer_); }

    void wait_until(Clock::time_point next)
    {
        using TimerTicks = std::chrono::duration<std::int64_t, std::ratio<1, 10000000>>;
        const auto ticks = std::chrono::duration_cast<TimerTicks>(next - Clock::now()).count();
        if (ticks <= 0) return;
        LARGE_INTEGER remaining;
        remaining.QuadPart = -ticks;
        if (!SetWaitableTimer(timer_, &remaining, 0, nullptr, nullptr, FALSE)
            || WaitForSingleObject(timer_, INFINITE) != WAIT_OBJECT_0)
            throw std::runtime_error("模拟周期计时器失效。");
    }

private:
    HANDLE timer_ = nullptr;
};
#endif

void simulate(const PanelTick& tick, const std::atomic<bool>& stop)
{
    PanelSample sample{};
    sample.actual = simulation_start();
    sample.io_ready = true;
    PanelCommand command{};
    command.target = sample.actual;
#ifdef _WIN32
    SimulationTimer timer;
#endif
    auto next = Clock::now();
    while (!stop.load()) {
        tick(sample, command);
        sample.enabled = command.enable;
        if (sample.enabled) sample.actual = command.target;
        sample.outputs = command.outputs;
        next += Milliseconds(1);
        const auto now = Clock::now();
        if (next <= now) next = now + Milliseconds(1);
#ifdef _WIN32
        timer.wait_until(next);
#else
        std::this_thread::sleep_until(next);
#endif
    }
}

bool process(const std::vector<Command>& commands, Controller& controller, Planner& planner,
             Outputs& outputs, const Protocol& protocol)
{
    bool stop = false, disable = false, clear = false;
    for (const Command& command : commands) {
        if (command.kind == CommandKind::quit) return false;
        if (command.kind == CommandKind::stop) stop = true;
        if (command.kind == CommandKind::clear) clear = true;
        if (command.kind == CommandKind::enable && !command.value) disable = true;
    }
    if (disable || stop) planner.cancel();
    if (disable) controller.enable(false);
    if (stop) controller.stop_motion();

    for (const Command& command : commands) {
        try {
            switch (command.kind) {
            case CommandKind::empty: case CommandKind::stop: case CommandKind::quit: break;
            case CommandKind::invalid:
                throw std::runtime_error("命令无效。");
            case CommandKind::enable:
                if (command.value && disable && command.id) throw std::runtime_error("使能请求已由退使能取消。");
                if (command.value && !disable) controller.enable(true);
                break;
            case CommandKind::jog: case CommandKind::jog_mm: case CommandKind::joint:
                if ((disable || stop) && command.id) throw std::runtime_error("运动已由停止或退使能取消。");
                if (!disable && !stop) planner.schedule(controller.reserve(command));
                break;
            case CommandKind::output:
                if (command.value && (disable || stop || clear) && command.id)
                    throw std::runtime_error("输出指令已由停止、退使能或清零取消。");
                if (command.value && (disable || stop || clear)) break;
                if (command.value) {
                    const auto state = controller.snapshot();
                    if (!fresh(state, Clock::now()) || !state.sample.io_ready || state.error)
                        throw std::runtime_error("数字 I/O 尚未就绪。");
                }
                outputs.set(command.index, command.value != 0);
                break;
            case CommandKind::clear:
                outputs.clear();
                break;
            }
            protocol.acknowledge(command.id);
        } catch (const std::exception& error) {
            protocol.acknowledge(command.id, error.what());
            protocol.event(true, error.what());
        }
    }
    return true;
}

int run(bool hardware, const Protocol& protocol)
{
    Controller controller;
    Planner planner;
    Outputs outputs;
    Input input;
    std::atomic<bool> stop{false}, ended{false};
    std::exception_ptr bus_error;
    std::thread bus([&] {
        try {
            const PanelTick tick = [&](const PanelSample& sample, PanelCommand& command) {
                controller.tick(sample, command);
            };
#ifndef PANEL_SIM_ONLY
            if (hardware) run_panel_bus(tick, stop);
            else simulate(tick, stop);
#else
            (void)hardware;
            simulate(tick, stop);
#endif
        } catch (...) { bus_error = std::current_exception(); }
        ended.store(true);
    });

    std::exception_ptr protocol_error;
    try {
        Clock::time_point last_published{}, next_report{};
        std::vector<Command> commands;
        while (!interrupted && !ended.load()) {
            commands.clear();
            if (!input.receive(commands) || interrupted || ended.load()
                || !process(commands, controller, planner, outputs, protocol)) break;
            const Snapshot state = controller.snapshot(true);
            const auto now = Clock::now();
            if (state.error) {
                if (fresh(state, now)) publish(protocol, state);
                throw std::runtime_error(state.error);
            }
            if (state.received != Clock::time_point{} && !fresh(state, now))
                throw std::runtime_error("伺服反馈已超过 200 毫秒未更新，已请求清零并退使能。");

            if (state.notice) protocol.event(false, state.notice);
            controller.outputs(outputs.service(state, now));
            if (auto plan = planner.result()) {
                bool started;
                if (const char* error = controller.start(*plan, started)) protocol.event(true, error);
                else if (started) {
                    const Command& command = plan->request.command;
                    const bool joint = command.kind == CommandKind::joint;
                    std::ostringstream message;
                    message.imbue(std::locale::classic());
                    if (command.kind == CommandKind::jog_mm) {
                        message << "开始笛卡尔点动，请求步距 " << std::setprecision(9) << command.distance_mm
                                << " mm，规划步距 " << std::fixed << std::setprecision(3) << plan->step_mm
                                << " mm，规划时长 " << plan->duration << " ms";
                    } else {
                        message << (joint ? "开始单轴相对运动，倍率 " : "开始笛卡尔点动，倍率 ")
                                << command.speed_percent << "%，规划时长 " << plan->duration << " ms";
                        if (!joint) message << "，步长 " << std::fixed << std::setprecision(2) << plan->step_mm << " mm";
                    }
                    protocol.event(false, message.str() + "。");
                }
            }
            if (now >= next_report && fresh(state, now) && state.received != last_published) {
                publish(protocol, state);
                last_published = state.received;
                next_report = now + Milliseconds(100);
            }
        }
    } catch (...) { protocol_error = std::current_exception(); }

    stop.store(true); // run_panel_bus always sends zero and disables during cleanup.
    bus.join();
    if (bus_error) std::rethrow_exception(bus_error);
    if (protocol_error) std::rethrow_exception(protocol_error);
    return interrupted ? 128 + interrupted : 0;
}
} // namespace

int main(int argc, char** argv)
{
    try {
        install_signals();
        const Protocol protocol;
        try {
            const bool hardware = argc == 2 && std::string(argv[1]) == "--hardware";
            if (argc != 2 || (!hardware && std::string(argv[1]) != "--simulate")) {
                protocol.event(true, "用法：panel_engine --simulate | --hardware");
                return 2;
            }
#ifdef PANEL_SIM_ONLY
            if (hardware) {
                protocol.event(true, "此版本仅支持模拟模式。");
                return 2;
            }
#endif
            return run(hardware, protocol);
        } catch (const std::exception& error) {
            protocol.event(true, error.what());
        }
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
    }
    return 1;
}
