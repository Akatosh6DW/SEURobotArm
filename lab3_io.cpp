#include "lab3_bus.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <exception>
#include <initializer_list>
#include <memory>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unistd.h>

volatile sig_atomic_t lab3_stop = 0;

namespace {
constexpr uint16_t mount = 1u << 0, unmount = 1u << 1;
constexpr uint16_t vacuum = 1u << 4, vent = 1u << 5;
constexpr unsigned changeover_cycles = 50;  // 1 ms per EtherCAT exchange

void stop_on_signal(int signo) { lab3_stop = signo; }

void help()
{
    std::puts("用法: ./lab3_io [--simulate | --execute]\n"
              "每行输入一个命令，回车执行。\n"
              "  1 mount     DO0 装载工具     2 unmount   DO1 卸载工具\n"
              "  3 vacuum    DO4 吸气         4 vent      DO5 放气 / 关闭吸气\n"
              "  do N on     打开 DO N        do N off    关闭 DO N（N 为 0–15）\n"
              "              on/off 也可写为 1/0，例如 do 8 1\n"
              "  0 off       关闭全部 DO      s status    查看输出指令和数字输入\n"
              "  q quit      清零退出         h help      显示菜单");
}

class Controller {
public:
    explicit Controller(LabBus* bus) : bus_(bus) {}

    void tick()
    {
        if (bus_) inputs_ = bus_->cycle(outputs_).inputs;
    }

    void clear()
    {
        outputs_ = 0;
        tick();
        report("OFF");
    }

    void report(const char* event) const
    {
        std::printf("%s DO=0x%04X DO0=%u DO1=%u DO4=%u DO5=%u ",
                    event, unsigned(outputs_), unsigned(bool(outputs_ & mount)),
                    unsigned(bool(outputs_ & unmount)), unsigned(bool(outputs_ & vacuum)),
                    unsigned(bool(outputs_ & vent)));
        std::fputs("ON=[", stdout);
        const char* sep = "";
        for (unsigned port = 0; port < 16; ++port) {
            if (outputs_ & (1u << port)) {
                std::printf("%sDO%u", sep, port);
                sep = ",";
            }
        }
        std::fputs("] ", stdout);
        if (bus_) std::printf("DI=0x%04X\n", unsigned(inputs_));
        else std::puts("DI=---- (模拟)");
        if (std::fflush(stdout) != 0 || std::ferror(stdout))
            throw std::runtime_error("终端输出连接异常");
    }

    void set_output(uint16_t bit, bool on)
    {
        uint16_t opposite = 0;
        if (bit & (mount | unmount)) opposite = (mount | unmount) ^ bit;
        if (bit & (vacuum | vent))   opposite = (vacuum | vent) ^ bit;
        if (on && (outputs_ & opposite)) {
            outputs_ &= ~opposite;
            for (unsigned i = 0; i < changeover_cycles && !lab3_stop; ++i) tick();
            report("BREAK");
        }
        if (lab3_stop) return;
        if (on) outputs_ |= bit;
        else    outputs_ &= ~bit;
        tick();
        report("SET");
    }

private:
    LabBus* bus_;
    uint16_t outputs_ = 0;
    uint16_t inputs_ = 0;
};

bool port_command(const std::string& cmd, Controller& io)
{
    std::istringstream fields(cmd);
    std::string verb, number, state, extra;
    if (!(fields >> verb >> number >> state) || verb != "do" || (fields >> extra))
        return false;
    if (number.size() > 2 || number.find_first_not_of("0123456789") != std::string::npos)
        return false;
    const unsigned port = static_cast<unsigned>(std::stoi(number));
    const bool on = state == "on" || state == "1";
    if (port >= 16 || (!on && state != "off" && state != "0")) return false;
    io.set_output(static_cast<uint16_t>(1u << port), on);
    return true;
}

bool command(const std::string& line, Controller& io, bool& invalid)
{
    const auto first = line.find_first_not_of(" \r\t");
    if (first == std::string::npos) return true;
    const auto last = line.find_last_not_of(" \r\t");
    const std::string cmd = line.substr(first, last - first + 1);
    if (cmd == "1" || cmd == "mount")        io.set_output(mount, true);
    else if (cmd == "2" || cmd == "unmount") io.set_output(unmount, true);
    else if (cmd == "3" || cmd == "vacuum")  io.set_output(vacuum, true);
    else if (cmd == "4" || cmd == "vent")    io.set_output(vent, true);
    else if (cmd == "0" || cmd == "off")     io.clear();
    else if (cmd == "s" || cmd == "status")  io.report("STATUS");
    else if (cmd == "h" || cmd == "help")    help();
    else if (cmd == "q" || cmd == "quit")    return false;
    else if (!port_command(cmd, io)) {
        std::fputs("输入无效，输出保持原状态。输入 h 查看命令。\n", stderr);
        invalid = true;
    }
    return true;
}

// 分次读取终端输入，等待操作者按回车期间仍然发送周期 PDO。
int run(Controller& io, bool hardware)
{
    std::string line;
    bool overflow = false, invalid = false;
    pollfd keyboard{STDIN_FILENO, POLLIN, 0};
    io.tick();
    io.report("READY");
    while (!lab3_stop) {
        io.tick();
        const int ready = poll(&keyboard, 1, hardware ? 0 : -1);
        if (ready < 0 && errno == EINTR) continue;
        if (ready < 0 || (keyboard.revents & (POLLERR | POLLNVAL)))
            throw std::runtime_error("终端输入连接异常");
        if (!ready) continue;
        char c;
        const ssize_t count = read(STDIN_FILENO, &c, 1);
        if (count < 0 && errno == EINTR) continue;
        if (count < 0) throw std::runtime_error("读取终端失败");
        if (count == 0 || c == '\n') {
            if (overflow) {
                std::fputs("命令过长，已忽略该行。\n", stderr);
                invalid = true;
            } else if ((!count && hardware) || !command(line, io, invalid)) break;
            line.clear();
            overflow = false;
            if (!count) break;
        } else if (line.size() < 80) line += c;
        else overflow = true;
    }
    if (lab3_stop) return 128 + lab3_stop;  // LabBus 析构时尝试发零
    io.clear();
    return invalid && !isatty(STDIN_FILENO) ? 2 : 0;
}
} // namespace

int main(int argc, char** argv)
{
    if (argc == 2 && std::strcmp(argv[1], "--help") == 0) { help(); return 0; }
    const bool hardware = argc == 2 && std::strcmp(argv[1], "--execute") == 0;
    if (argc > 1 && !(argc == 2 && (hardware || std::strcmp(argv[1], "--simulate") == 0))) {
        help();
        return 2;
    }
    struct sigaction action{};
    action.sa_handler = stop_on_signal;
    sigemptyset(&action.sa_mask);
    for (int signo : {SIGINT, SIGTERM, SIGHUP}) sigaction(signo, &action, nullptr);
    action.sa_handler = SIG_IGN;
    sigaction(SIGPIPE, &action, nullptr);
    try {
        std::unique_ptr<LabBus> bus;
        if (hardware) bus.reset(new LabBus);
        std::puts(hardware ? "实机模式：MSC 数字 I/O" : "离线模拟：仅读写程序中的输出状态");
        help();
        Controller io(bus.get());
        const int result = run(io, hardware);
        if (bus) bus->close();
        return result;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "实验结束：%s\n", e.what());
        return lab3_stop ? 128 + lab3_stop : 1;
    }
}
