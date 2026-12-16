#ifndef LAB3_BUS_H
#define LAB3_BUS_H

#include <cstdint>
#include <memory>
#include <signal.h>

extern volatile sig_atomic_t lab3_stop;

struct Feedback {
    std::uint16_t inputs;  // Bit n is DI n (0–15).
};

class LabBus {
public:
    // Opens MSC slave 0 and exchanges zero outputs until OP and full WKC.
    LabBus();
    ~LabBus();
    LabBus(const LabBus&) = delete;
    LabBus& operator=(const LabBus&) = delete;

    // One exchange paced at 1 ms. Bit n requests DO n (0–15).
    // A bus fault or stop request clears outputs and terminates the session.
    Feedback cycle(std::uint16_t outputs);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

#endif
