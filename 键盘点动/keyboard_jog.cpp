#include "jog.h"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <mutex>
#include <poll.h>
#include <stdexcept>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace {
volatile std::sig_atomic_t interrupted = 0;
void on_signal(int) { interrupted = 1; }
using Clock = std::chrono::steady_clock;

struct Direction { char key; int axis; int sign; };
const Direction directions[] = {
    {'w', 0, 1}, {'s', 0, -1}, {'a', 1, 1},
    {'d', 1, -1}, {'c', 2, 1}, {'z', 2, -1}
};

void help()
{
    std::puts("arm_jog [--simulate | --execute]\n"
              "基座坐标系：W 前 +X / S 后 -X，A 左 +Y / D 右 -Y，C 升 +Z / Z 降 -Z。\n"
              "英文小写，无需回车。每步最多 15 mm，满步指令时长 0.58 秒，受限时自动缩步。空格停止本步，p 看位置，q 退出。");
}

class Terminal {
    termios saved_{};
public:
    Terminal()
    {
        if (!isatty(STDIN_FILENO) || tcgetattr(STDIN_FILENO, &saved_) != 0)
            throw std::runtime_error("需要交互终端。通过 SSH 启动时请分配终端（ssh -t）。");
        termios raw = saved_;
        raw.c_lflag &= ~(ICANON | ECHO);
        raw.c_iflag &= ~(IXON | IXOFF);
        raw.c_cc[VMIN] = 1;
        raw.c_cc[VTIME] = 0;
        if (tcsetattr(STDIN_FILENO, TCSAFLUSH, &raw) != 0)
            throw std::runtime_error("无法切换键盘输入模式");
    }
    ~Terminal() { tcsetattr(STDIN_FILENO, TCSAFLUSH, &saved_); }
};

// Consume queued repeats together. Quit/stop override every movement in a batch.
char read_key(int timeout_ms)
{
    pollfd in{STDIN_FILENO, POLLIN, 0};
    char key = 0;
    for (;;) {
        const int n = poll(&in, 1, timeout_ms);
        if (n < 0 && errno == EINTR) return interrupted ? 'q' : key;
        if (n < 0 || (in.revents & (POLLHUP | POLLERR | POLLNVAL))) return 'q';
        if (!n) return key;
        char bytes[128];
        const ssize_t count = read(STDIN_FILENO, bytes, sizeof(bytes));
        if (count < 0 && errno == EINTR) continue;
        if (count <= 0) return 'q';
        for (ssize_t i = 0; i < count; ++i) {
            if (bytes[i] == 'q' || bytes[i] == 27) return 'q';
            if (bytes[i] == ' ' || bytes[i] == 'p' || !key) {
                if (key != ' ') key = bytes[i];
            }
        }
        timeout_ms = 0;
    }
}

struct State {
    Frame actual{}, target{}, origin{};
    bool ready = false, moving = false;
};

class Motion {
    std::mutex mutex_;
    State state_;
    std::vector<Frame> path_;
    std::size_t next_ = 0;
public:
    void tick(const Frame& actual, Frame& target)
    {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (!lock.owns_lock()) return;  // Keep the servo's previous target this cycle.
        state_.actual = actual;
        if (!state_.ready) {
            state_.origin = actual;
            state_.target = target;
            state_.ready = true;
        }
        if (state_.moving) {
            state_.target = path_[next_++];
            state_.moving = next_ < path_.size();
        }
        target = state_.target;
    }
    State snapshot()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return state_;
    }
    void start(std::vector<Frame>& path)
    {
        if (path.empty()) throw std::runtime_error("规划未产生有效目标");
        std::lock_guard<std::mutex> lock(mutex_);
        // Begin the next step only once feedback is close to the held target.
        for (std::size_t i = 0; i < state_.target.size(); ++i) {
            const auto delta = static_cast<std::int64_t>(state_.actual[i]) - state_.target[i];
            if (delta < -218 || delta > 218)
                throw std::runtime_error("关节反馈尚未跟上保持位置（0.15°），请检查反馈后再试。");
        }
        path_.swap(path);
        next_ = 0;
        state_.moving = true;
    }
    void hold()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        state_.moving = false;
    }
};

void simulate(const JogTick& tick, const std::atomic<bool>& stop)
{
    Frame actual = simulation_start(), target = actual;
    auto next = Clock::now();
    while (!stop.load()) {
        tick(actual, target);
        actual = target;
        next += std::chrono::milliseconds(1);
        if (next < Clock::now()) next = Clock::now() + std::chrono::milliseconds(1);
        std::this_thread::sleep_until(next);
    }
}

void show(const char* event, const Frame& frame)
{
    const XYZ xyz = flange_mm(frame);
    std::printf("%s  X=%+.3f  Y=%+.3f  Z=%+.3f mm\n", event, xyz[0], xyz[1], xyz[2]);
}

void keyboard(Motion& motion, const std::atomic<bool>& ended)
{
    bool announced = false;
    bool report_end = false;
    while (!interrupted && !ended.load()) {
        const State state = motion.snapshot();
        if (state.ready && !announced) {
            // Discard direction keys typed during drive enable. Honour quit.
            if (read_key(0) == 'q') break;
            announced = true;
            show("就绪", state.actual);
        }
        if (report_end && !state.moving) {
            show("步末目标", state.target);
            report_end = false;
        }
        const char key = read_key(15);
        if (key == 'q' || interrupted || ended.load()) break;
        if (key == ' ') {
            motion.hold();
            report_end = false;
            if (announced) show("保持", motion.snapshot().target);
            continue;
        }
        if (!state.ready || !key) continue;
        if (key == 'p') {
            show("反馈", state.actual);
            continue;
        }
        if (state.moving) continue;
        for (const auto& d : directions) {
            if (d.key != key) continue;
            try {
                auto path = plan_step(state.target, state.origin, d.axis, d.sign);
                const double distance = std::abs(flange_mm(path.back())[d.axis] -
                                                 flange_mm(state.target)[d.axis]);
                // IK runs outside the cyclic thread. Stop/disconnect wins even
                // if it arrived while this step was being calculated.
                const char pending = read_key(0);
                if (pending == 'q' || interrupted || ended.load()) return;
                if (pending == ' ') break;
                const auto duration_ms = path.size(); // One target per 1 ms cycle.
                motion.start(path);
                report_end = true;
                std::printf("点动 %c  %c 轴 %+.3f mm，指令时长 %zu ms\n",
                            key, "XYZ"[d.axis], distance * d.sign, duration_ms);
            } catch (const std::exception& e) {
                std::fprintf(stderr, "未执行 %c：%s\n", key, e.what());
            }
            break;
        }
    }
}
} // namespace

int main(int argc, char** argv)
{
    const bool hardware = argc == 2 && std::strcmp(argv[1], "--execute") == 0;
    if (argc == 2 && std::strcmp(argv[1], "--help") == 0) { help(); return 0; }
    if (argc != 1 && !(argc == 2 && (hardware || std::strcmp(argv[1], "--simulate") == 0))) {
        help(); return 2;
    }
    struct sigaction action{};
    action.sa_handler = on_signal;
    sigemptyset(&action.sa_mask);
    for (int signal : {SIGINT, SIGTERM, SIGHUP, SIGQUIT, SIGTSTP, SIGPIPE})
        sigaction(signal, &action, nullptr);
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    try {
        Terminal terminal;
        Motion motion;
        std::atomic<bool> stop{false}, ended{false};
        std::exception_ptr servo_error;
        help();
        std::puts(hardware ? "实机模式，等待六轴就绪……" : "模拟模式");
        std::thread servo([&] {
            try {
                JogTick tick = [&](const Frame& actual, Frame& target) { motion.tick(actual, target); };
                if (hardware) run_servo(tick, stop);
                else simulate(tick, stop);
            } catch (...) { servo_error = std::current_exception(); }
            ended.store(true);
        });
        try { keyboard(motion, ended); }
        catch (...) { stop.store(true); servo.join(); throw; }
        stop.store(true);
        servo.join();
        if (servo_error) std::rethrow_exception(servo_error);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "点动结束：%s\n", e.what());
        return 1;
    }
    return 0;
}
