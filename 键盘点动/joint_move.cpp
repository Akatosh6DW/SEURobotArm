#include "jog.h"
#include "joint_encoder.h"

#include <cerrno>
#include <chrono>
#include <cctype>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <limits>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace {

using Clock = std::chrono::steady_clock;
constexpr int min_count = std::numeric_limits<std::int32_t>::min();
constexpr int max_count = std::numeric_limits<std::int32_t>::max();
constexpr int moving_limit = 360;
constexpr int holding_limit = 100;
constexpr int settled_error = 20;
constexpr int stationary_variation = 4;
constexpr int stationary_cycles = 100;
constexpr int settle_timeout_cycles = 3000;
constexpr double peak_degrees_per_second = 1.0;
constexpr std::uint64_t min_duration_ms = 250;
constexpr auto cycle_period = std::chrono::milliseconds(1);
constexpr auto input_quiet_time = std::chrono::milliseconds(30);

static_assert(ATOMIC_BOOL_LOCK_FREE == 2, "Shutdown must be signal-safe.");
std::atomic<bool> shutdown_requested{false};

void on_signal(int) { shutdown_requested.store(true, std::memory_order_relaxed); }

void install_handlers()
{
    struct sigaction action{};
    action.sa_handler = on_signal;
    sigemptyset(&action.sa_mask);
    for (int signal : {SIGINT, SIGTERM, SIGHUP, SIGQUIT, SIGTSTP, SIGPIPE}) {
        if (sigaction(signal, &action, nullptr) != 0) {
            throw std::runtime_error("无法安装退出信号处理器。");
        }
    }
}

void help()
{
    std::puts("arm_joint [--simulate | --execute | --help]\n"
              "默认模拟。实机运行需显式指定 --execute，并从交互终端输入。\n"
              "do N degree  J1–J6 的相对角度，N 为 1–6。例：do 3 -2.5\n"
              "p / status  查看六轴实际位置和目标。\n"
              "stop        停止本次运动，保持上一帧目标。\n"
              "q           退出，实机退使能。");
}

class Terminal {
public:
    explicit Terminal(bool hardware)
    {
        if (!isatty(STDIN_FILENO)) {
            if (hardware) throw std::runtime_error("实机模式需要交互终端（SSH 请用 ssh -t）。");
            return;
        }
        if (tcgetattr(STDIN_FILENO, &saved_) != 0) {
            throw std::runtime_error("无法读取终端设置。");
        }
        termios settings = saved_;
        settings.c_lflag |= ICANON | ISIG;
        settings.c_iflag &= ~(IXON | IXOFF);
        if (tcsetattr(STDIN_FILENO, TCSAFLUSH, &settings) != 0) {
            throw std::runtime_error("无法设置终端行输入模式。");
        }
        configured_ = true;
        if (isatty(STDOUT_FILENO)) {
            const char enable[] = "\033[?2004h";
            bracketed_ = write(STDOUT_FILENO, enable, sizeof(enable) - 1)
                == static_cast<ssize_t>(sizeof(enable) - 1);
        }
    }

    ~Terminal()
    {
        if (configured_) tcsetattr(STDIN_FILENO, TCSAFLUSH, &saved_);
        if (bracketed_) {
            const char disable[] = "\033[?2004l";
            (void)write(STDOUT_FILENO, disable, sizeof(disable) - 1);
        }
    }

private:
    termios saved_{};
    bool configured_ = false;
    bool bracketed_ = false;
};

struct Move {
    int axis = -1;
    double degrees = 0.0;
    std::int64_t delta = 0;
    std::uint64_t duration = 0;
};

Move prepare_move(int axis, double degrees)
{
    // Convert from the opposite endpoint to allow the full signed-32-bit travel span.
    const bool negative_counts = (degrees < 0.0) != (joint_encoder::direction[axis] < 0);
    const int endpoint = negative_counts ? max_count : min_count;
    const auto delta = static_cast<std::int64_t>(joint_encoder::relative_target(axis, endpoint, degrees))
        - endpoint;
    if (!delta) throw std::invalid_argument("位移不足一个编码器计数。");
    Move move;
    move.axis = axis;
    move.degrees = degrees;
    move.delta = delta;
    return move;
}

std::uint64_t duration_for_counts(std::int64_t distance)
{
    // The derivative of the unit quintic reaches 15/8 at the midpoint.
    const auto duration = static_cast<std::uint64_t>(std::ceil(
        std::abs(static_cast<double>(distance)) * 1875.0
        / (joint_encoder::counts_per_degree * peak_degrees_per_second)));
    return duration < min_duration_ms ? min_duration_ms : duration;
}

enum class Phase { waiting, idle, moving, settling, holding };
enum class Event { none, started, completed, held, not_stationary, out_of_range };

struct Snapshot {
    Frame actual{}, target{};
    Phase phase = Phase::waiting;
    Event event = Event::none;
    std::uint64_t serial = 0;
    Move move;
    int destination = 0;
};

bool count_error_exceeds(int actual, int target, int limit)
{
    const auto error = static_cast<std::int64_t>(actual) - target;
    return error < -limit || error > limit;
}

bool within(const Frame& actual, const Frame& target, int limit, int active_axis = -1)
{
    for (int axis = 0; axis < static_cast<int>(actual.size()); ++axis) {
        if (count_error_exceeds(actual[axis], target[axis], axis == active_axis ? moving_limit : limit)) {
            return false;
        }
    }
    return true;
}

class Motion {
public:
    void tick(const Frame& actual, Frame& target)
    {
        state_.actual = actual;
        state_.target = target;
        const int active_axis = state_.phase == Phase::idle || state_.phase == Phase::waiting
            ? -1 : state_.move.axis;
        if (!within(actual, target, holding_limit, active_axis)) {
            fail("关节跟随误差超限，正在退使能（运动轴 360 counts，其余轴 100 counts）。");
            return;
        }

        if (state_.phase != Phase::moving) update_stationary(actual, target);
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        bool held = false;
        if (lock.owns_lock() && hold_requested_) {
            hold_requested_ = false;
            held = true;
            if (state_.phase == Phase::moving || state_.phase == Phase::settling) {
                begin_settling(Phase::holding);
            }
            announce(Event::held);
        }

        if (state_.phase == Phase::moving) {
            advance(target);
        } else if (state_.phase == Phase::settling || state_.phase == Phase::holding) {
            if (stationary_ == stationary_cycles) {
                if (state_.phase == Phase::settling) announce(Event::completed);
                state_.phase = Phase::idle;
            } else if (++settling_cycles_ >= settle_timeout_cycles) {
                fail("到达保持目标后反馈未在 3 秒内稳定，正在退使能。");
                return;
            }
        } else if (state_.phase == Phase::waiting && stationary_ == stationary_cycles) {
            state_.phase = Phase::idle;
        } else if (state_.phase == Phase::idle && lock.owns_lock() && !held && pending_.axis >= 0) {
            const auto request = pending_;
            pending_ = Move{};
            start(request, actual, target);
        }

        if (!within(actual, target, holding_limit, active_axis)) {
            target = state_.target;
            fail("下一帧关节目标的跟随误差超限，正在退使能。");
            return;
        }
        state_.target = target;
        if (lock.owns_lock()) published_ = state_;
    }

    Snapshot snapshot()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return published_;
    }

    const char* submit(const Move& move)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (published_.phase == Phase::waiting) return "等待六轴反馈稳定。";
        if (published_.phase != Phase::idle || pending_.axis >= 0 || hold_requested_) return "忙。";
        pending_ = move;
        return nullptr;
    }

    void hold()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_ = Move{};
        hold_requested_ = true;
    }

    const char* fault() const { return fault_; }  // Read after joining the cyclic thread.

private:
    void update_stationary(const Frame& actual, const Frame& target)
    {
        if (!within(actual, target, settled_error)) {
            stationary_ = 0;
            return;
        }
        if (!stationary_ || !within(actual, stationary_origin_, stationary_variation)) {
            stationary_origin_ = actual;
            stationary_ = 1;
        } else if (stationary_ < stationary_cycles) {
            ++stationary_;
        }
    }

    void start(const Move& request, const Frame& actual, const Frame& target)
    {
        if (stationary_ != stationary_cycles) {
            announce(Event::not_stationary);
            return;
        }
        const auto origin = actual[request.axis];
        const auto destination = origin + request.delta;
        if (destination < min_count || destination > max_count) {
            announce(Event::out_of_range);
            return;
        }
        state_.move = request;
        state_.destination = static_cast<int>(destination);
        state_.phase = Phase::moving;
        // Measure the commanded displacement from fresh feedback. The profile starts
        // at the held target so residual tracking error cannot cause a step change.
        movement_origin_ = target[request.axis];
        state_.move.duration = duration_for_counts(destination - movement_origin_);
        movement_cycle_ = 0;
        announce(Event::started);
    }

    void advance(Frame& target)
    {
        const Move& move = state_.move;
        if (++movement_cycle_ == move.duration) {
            target[move.axis] = state_.destination;
            begin_settling(Phase::settling);
            return;
        }
        const double u = static_cast<double>(movement_cycle_) / move.duration;
        const double fraction = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
        const double progress = fraction > 1.0 ? 1.0 : fraction;
        const auto distance = static_cast<std::int64_t>(state_.destination) - movement_origin_;
        target[move.axis] = static_cast<int>(movement_origin_ + std::llround(progress * distance));
    }

    void begin_settling(Phase phase)
    {
        state_.phase = phase;
        stationary_ = 0;
        settling_cycles_ = 0;
    }

    void announce(Event event)
    {
        state_.event = event;
        ++state_.serial;
    }

    void fail(const char* message)
    {
        fault_ = message;
        shutdown_requested.store(true, std::memory_order_relaxed);
    }

    std::mutex mutex_;
    Snapshot published_;
    Move pending_;
    bool hold_requested_ = false;

    Snapshot state_;
    Frame stationary_origin_{};
    int stationary_ = 0;
    int settling_cycles_ = 0;
    int movement_origin_ = 0;
    std::uint64_t movement_cycle_ = 0;
    const char* fault_ = nullptr;
};

void simulate(const JogTick& tick)
{
    Frame actual{};
    for (int axis = 0; axis < static_cast<int>(actual.size()); ++axis) {
        actual[axis] = static_cast<int>(std::lround(joint_encoder::zero_deg[axis]
                                                 * joint_encoder::counts_per_degree));
    }
    Frame target = actual;
    auto next = Clock::now();
    while (!shutdown_requested.load(std::memory_order_relaxed)) {
        tick(actual, target);
        actual = target;
        next += cycle_period;
        const auto now = Clock::now();
        if (next <= now) next = now + cycle_period;
        std::this_thread::sleep_until(next);
    }
}

const char* phase_name(Phase phase)
{
    switch (phase) {
    case Phase::waiting: return "等待就绪";
    case Phase::idle: return "空闲";
    case Phase::moving: return "运动中";
    case Phase::settling: return "等待反馈";
    case Phase::holding: return "等待保持反馈";
    }
    return "未知";
}

void show(const char* event, const Snapshot& state)
{
    std::printf("%s（%s）\n", event, phase_name(state.phase));
    if (state.phase == Phase::waiting) return;
    for (int axis = 0; axis < static_cast<int>(state.actual.size()); ++axis) {
        const int actual = state.actual[axis];
        const int target = state.target[axis];
        std::printf("  J%d 实际 %+.6f° (%d counts)  目标 %+.6f° (%d counts)\n", axis + 1,
                    joint_encoder::degrees(axis, actual), actual,
                    joint_encoder::degrees(axis, target), target);
    }
}

void show_event(const Snapshot& state)
{
    switch (state.event) {
    case Event::none: break;
    case Event::started:
        std::printf("开始 J%d %+.6f°，目标 %d counts，指令时长 %llu ms\n",
                    state.move.axis + 1, state.move.degrees, state.destination,
                    static_cast<unsigned long long>(state.move.duration));
        break;
    case Event::completed: show("完成", state); break;
    case Event::held: show("保持", state); break;
    case Event::not_stationary: std::puts("未执行：反馈尚未稳定在保持目标附近。"); break;
    case Event::out_of_range: std::puts("未执行：绝对目标超出有符号 32 位编码器表示范围。"); break;
    }
}

const char* skip_space(const char* text)
{
    while (std::isspace(static_cast<unsigned char>(*text))) ++text;
    return text;
}

struct Batch {
    int move_lines = 0;
    bool suppress_motion = false;
    bool quit = false;
    bool hold = false;
    bool status = false;
    bool busy = false;
    bool awaiting_ready = false;
    int axis = 0;
    double degrees = 0.0;
    const char* error = nullptr;
};

class Input {
public:
    void append(char byte, Phase phase, Batch& batch)
    {
        if (byte == '\n') {
            if (in_paste_) paste_has_newline_ = true;
            line_[size_] = '\0';
            finish_line(phase, batch);
            size_ = 0;
            invalid_line_ = false;
            multiline_tail_ = false;
            escape_length_ = 0;
            return;
        }

        if (!byte || size_ == sizeof(line_) - 1) invalid_line_ = true;
        if (!invalid_line_) line_[size_++] = byte;
        track_paste(byte);
    }

private:
    void finish_line(Phase phase, Batch& batch)
    {
        if (invalid_line_) {
            batch.suppress_motion = true;
            batch.error = "输入行过长或含无效字符。";
            return;
        }
        const char* command = skip_space(line_);
        char* end = line_ + size_;
        while (end > command && std::isspace(static_cast<unsigned char>(end[-1]))) --end;
        *end = '\0';
        if (!*command) return;
        if (in_paste_ || multiline_tail_) {
            batch.suppress_motion = true;
            batch.error = "请逐条输入命令，并手动按回车。";
        } else if (std::strcmp(command, "q") == 0) {
            batch.quit = true;
        } else if (std::strcmp(command, "stop") == 0) {
            batch.hold = true;
            batch.suppress_motion = true;
        } else if (std::strcmp(command, "p") == 0 || std::strcmp(command, "status") == 0) {
            batch.status = true;
        } else if (std::strncmp(command, "do", 2) == 0
                   && (!command[2] || std::isspace(static_cast<unsigned char>(command[2])))) {
            if (batch.move_lines < 2) ++batch.move_lines;
            batch.busy = batch.busy || (phase != Phase::idle && phase != Phase::waiting);
            batch.awaiting_ready = batch.awaiting_ready || phase == Phase::waiting;
            parse_move(command + 2, batch);
        } else {
            batch.error = "未知命令，请使用 do N degree、p、status、stop 或 q。";
        }
    }

    void parse_move(const char* args, Batch& batch)
    {
        const char* axis_start = skip_space(args);
        char* axis_end;
        errno = 0;
        const long axis = std::strtol(axis_start, &axis_end, 10);
        if (errno == ERANGE || axis < 1 || axis > 6 || axis_end == axis_start
                || !std::isspace(static_cast<unsigned char>(*axis_end))) {
            batch.error = "用法：do N degree，N 为 1–6，degree 为有限角度。";
            return;
        }
        const char* degrees_start = skip_space(axis_end);
        char* degrees_end;
        errno = 0;
        const double degrees = std::strtod(degrees_start, &degrees_end);
        if (errno == ERANGE || degrees_end == degrees_start || *skip_space(degrees_end)
                || !std::isfinite(degrees)) {
            batch.error = "用法：do N degree，N 为 1–6，degree 为有限角度。";
            return;
        }
        batch.axis = static_cast<int>(axis - 1);
        batch.degrees = degrees;
    }

    void track_paste(char byte)
    {
        // Terminals with bracketed paste surround pasted input with ESC[200~ and ESC[201~.
        constexpr char prefix[] = "\033[20";
        if (byte == '\033') {
            escape_length_ = 1;
        } else if (escape_length_ > 0 && escape_length_ < 4 && byte == prefix[escape_length_]) {
            ++escape_length_;
        } else if (escape_length_ == 4 && (byte == '0' || byte == '1')) {
            paste_start_ = byte == '0';
            ++escape_length_;
        } else {
            if (escape_length_ == 5 && byte == '~') {
                if (!invalid_line_) size_ -= 6;
                if (paste_start_ && !in_paste_) {
                    in_paste_ = true;
                    paste_has_newline_ = false;
                } else if (!paste_start_ && in_paste_) {
                    in_paste_ = false;
                    multiline_tail_ = multiline_tail_ || (paste_has_newline_ && size_ != 0);
                }
            }
            escape_length_ = 0;
        }
    }

    char line_[256]{};
    std::size_t size_ = 0;
    int escape_length_ = 0;
    bool invalid_line_ = false;
    bool multiline_tail_ = false;
    bool in_paste_ = false;
    bool paste_start_ = false;
    bool paste_has_newline_ = false;
};

void finish_batch(const Batch& batch, Motion& motion)
{
    if (batch.error) {
        std::printf("未执行：%s\n", batch.error);
        return;
    }
    if (batch.suppress_motion || !batch.move_lines) return;
    if (batch.move_lines > 1) {
        std::puts("未执行：一批输入含多条运动命令，请逐条键入。");
    } else if (batch.busy) {
        std::puts("未执行：忙。");
    } else if (batch.awaiting_ready) {
        std::puts("未执行：等待六轴反馈稳定。");
    } else {
        try {
            if (const char* error = motion.submit(prepare_move(batch.axis, batch.degrees))) {
                std::printf("未执行：%s\n", error);
            }
        } catch (const std::exception& error) {
            std::printf("未执行：%s\n", error.what());
        }
    }
}

void keyboard(Motion& motion)
{
    const bool canonical_input = isatty(STDIN_FILENO) != 0;
    Input input;
    Batch batch;
    bool announced = false;
    std::uint64_t last_event = 0;
    auto batch_deadline = Clock::time_point::min();

    while (!shutdown_requested.load(std::memory_order_relaxed)) {
        const Snapshot state = motion.snapshot();
        if (state.phase != Phase::waiting && !announced) {
            announced = true;
            show("就绪", state);
        }
        if (state.serial != last_event) {
            last_event = state.serial;
            show_event(state);
        }
        pollfd in{STDIN_FILENO, POLLIN, 0};
        const int result = poll(&in, 1, 15);
        if (result < 0 && errno == EINTR) continue;
        if (result < 0 || in.revents & (POLLERR | POLLHUP | POLLNVAL)) return;
        if (result > 0 && in.revents & POLLIN) {
            char bytes[4096];
            const auto count = read(STDIN_FILENO, bytes, sizeof(bytes));
            if (count < 0 && errno == EINTR) continue;
            if (count <= 0) return;
            // At this buffer size the Linux canonical line discipline returns a
            // complete line, or a line cut short by Ctrl-D.
            if (canonical_input && bytes[count - 1] != '\n') return;
            for (ssize_t i = 0; i < count; ++i) input.append(bytes[i], state.phase, batch);
            batch_deadline = Clock::now() + input_quiet_time;
            if (batch.quit) return;
            if (batch.hold) {
                motion.hold();
                batch.hold = false;
            }
            if (batch.status) {
                show("反馈", motion.snapshot());
                batch.status = false;
            }
        } else if (Clock::now() >= batch_deadline) {
            finish_batch(batch, motion);
            batch = Batch{};
            batch_deadline = Clock::time_point::max();
        }
    }
}

}  // namespace

int main(int argc, char** argv)
{
    const bool hardware = argc == 2 && std::strcmp(argv[1], "--execute") == 0;
    if (argc == 2 && std::strcmp(argv[1], "--help") == 0) {
        help();
        return 0;
    }
    if (argc != 1 && !(argc == 2 && (hardware || std::strcmp(argv[1], "--simulate") == 0))) {
        help();
        return 2;
    }

    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    try {
        install_handlers();
        Terminal terminal(hardware);
        Motion motion;
        std::exception_ptr servo_error;
        help();
        std::puts(hardware ? "实机模式，等待六轴就绪……" : "模拟模式");
        std::thread servo([&] {
            try {
                const JogTick tick = [&](const Frame& actual, Frame& target) { motion.tick(actual, target); };
                if (hardware) run_servo(tick, shutdown_requested);
                else simulate(tick);
            } catch (...) {
                servo_error = std::current_exception();
            }
            shutdown_requested.store(true, std::memory_order_relaxed);
        });
        try {
            keyboard(motion);
        } catch (...) {
            shutdown_requested.store(true, std::memory_order_relaxed);
            servo.join();
            throw;
        }
        shutdown_requested.store(true, std::memory_order_relaxed);
        servo.join();
        if (motion.fault()) std::fprintf(stderr, "关节点动保护：%s\n", motion.fault());
        if (servo_error) std::rethrow_exception(servo_error);
        if (motion.fault()) return 1;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "关节点动结束：%s\n", error.what());
        return 1;
    }
    return 0;
}
