#include "lab3_bus.h"
#include "ecrt.h"

#include <chrono>
#include <cstdio>
#include <stdexcept>
#include <time.h>

namespace {
constexpr std::uint32_t msc_vendor = 0x0000060a;
constexpr std::uint32_t msc_product = 0x00000001;
constexpr long period_ns = 1000000L;
constexpr long ns_per_second = 1000000000L;
constexpr int cleanup_cycles = 20;
constexpr std::uint16_t config_index = 0x2000;
constexpr std::uint8_t config_subindex = 0x01;

// Keep the MSC's complete PDO layout from the working lab framework.
// The application uses only the byte-wide digital entries.
ec_pdo_entry_info_t msc_entries[] = {
    {0x6200, 0x01, 8}, {0x6200, 0x02, 8},
    {0x6411, 0x01, 16}, {0x6411, 0x02, 16},
    {0x6411, 0x03, 16}, {0x6411, 0x04, 16},
    {0x6000, 0x01, 8}, {0x6000, 0x02, 8},
    {0x6401, 0x01, 16}, {0x6401, 0x02, 16},
    {0x6401, 0x03, 16}, {0x6401, 0x04, 16},
};
ec_pdo_info_t msc_pdos[] = {
    {0x1600, 6, msc_entries},
    {0x1a00, 6, msc_entries + 6},
};
const ec_sync_info_t msc_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, nullptr, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, nullptr, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, msc_pdos, EC_WD_ENABLE},
    {3, EC_DIR_INPUT, 1, msc_pdos + 1, EC_WD_DISABLE},
};

void require(bool condition, const char* message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

// MSC 0x6200:01 carries DO0–DO7, 0x6200:02 carries DO8–DO15.
void write_digital_outputs(std::uint8_t* low, std::uint8_t* high, std::uint16_t outputs) noexcept
{
    EC_WRITE_U8(low, static_cast<std::uint8_t>(outputs & 0xffu));
    EC_WRITE_U8(high, static_cast<std::uint8_t>(outputs >> 8));
}

timespec next_tick(timespec time) noexcept
{
    time.tv_nsec += period_ns;
    if (time.tv_nsec >= ns_per_second) {
        ++time.tv_sec;
        time.tv_nsec -= ns_per_second;
    }
    return time;
}
}  // namespace

struct LabBus::Impl {
    std::unique_ptr<ec_master_t, decltype(&ecrt_release_master)> master{
        nullptr, ecrt_release_master};
    ec_domain_t* domain = nullptr;
    ec_slave_config_t* msc = nullptr;
    ec_sdo_request_t* config = nullptr;
    bool restore_config = false;
    std::uint8_t* data = nullptr;
    unsigned int output_low = 0;
    unsigned int output_high = 0;
    unsigned int input_low = 0;
    unsigned int input_high = 0;
    timespec wake{};

    ~Impl()
    {
        try {
            close();
        } catch (const std::exception& e) {
            std::fprintf(stderr, "MSC cleanup: %s\n", e.what());
        }
    }

    void connect()
    {
        require(!lab3_stop, "EtherCAT connection interrupted");
        master.reset(ecrt_request_master(0));
        require(master != nullptr, "Cannot open EtherCAT master 0");
        domain = ecrt_master_create_domain(master.get());
        require(domain != nullptr, "Cannot create EtherCAT domain");
        msc = ecrt_master_slave_config(master.get(), 0, 0, msc_vendor, msc_product);
        require(msc != nullptr, "Cannot configure MSC at EtherCAT position 0");
        require(ecrt_slave_config_pdos(msc, 4, msc_syncs) == 0,
                "Cannot configure MSC PDOs");
        ecrt_slave_config_dc(msc, 0x0300, period_ns, period_ns / 2, 0, 0);
        require(ecrt_slave_config_sdo16(msc, config_index, config_subindex, 0) == 0,
                "Cannot configure MSC startup value 0x2000:01 = 0");
        config = ecrt_slave_config_create_sdo_request(msc, config_index, config_subindex, 2);
        require(config != nullptr, "Cannot create MSC 0x2000:01 request");
        ecrt_sdo_request_timeout(config, 1500);

        const ec_pdo_entry_reg_t regs[] = {
            {0, 0, msc_vendor, msc_product, 0x6200, 0x01, &output_low, nullptr},
            {0, 0, msc_vendor, msc_product, 0x6200, 0x02, &output_high, nullptr},
            {0, 0, msc_vendor, msc_product, 0x6000, 0x01, &input_low, nullptr},
            {0, 0, msc_vendor, msc_product, 0x6000, 0x02, &input_high, nullptr},
            {},
        };
        require(ecrt_domain_reg_pdo_entry_list(domain, regs) == 0,
                "Cannot register MSC digital I/O");
        require(ecrt_master_activate(master.get()) == 0, "Cannot activate EtherCAT master");
        data = ecrt_domain_data(domain);
        require(data != nullptr, "Cannot access MSC process data");

        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(35);
        do {
            receive_cycle();
            const char* error = bus_error();
            send_outputs(0);
            if (!error) {
                restore_config = true;
                set_config(0xffff, false);
                return;
            }
        } while (std::chrono::steady_clock::now() < deadline);
        throw std::runtime_error("Timed out waiting for MSC OP and full EtherCAT WKC");
    }

    Feedback cycle(std::uint16_t outputs)
    {
        require(data != nullptr, "EtherCAT session has stopped");
        receive_cycle();
        if (const char* error = bus_error()) {
            throw std::runtime_error(error);
        }
        const std::uint16_t low = EC_READ_U8(data + input_low);
        const std::uint16_t high = EC_READ_U8(data + input_high);
        require(!lab3_stop, "EtherCAT exchange interrupted");
        send_outputs(outputs);
        return Feedback{static_cast<std::uint16_t>(low | (high << 8))};
    }

    bool wait_tick() noexcept
    {
        timespec now{};
        if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
            return false;
        }
        wake = next_tick(wake);
        if (wake.tv_sec < now.tv_sec ||
            (wake.tv_sec == now.tv_sec && wake.tv_nsec <= now.tv_nsec)) {
            wake = next_tick(now);  // Resume pacing after a missed deadline.
        }
        return clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wake, nullptr) == 0;
    }

    void receive_cycle()
    {
        require(!lab3_stop, "EtherCAT exchange interrupted");
        const bool on_time = wait_tick();
        require(!lab3_stop, "EtherCAT exchange interrupted");
        require(on_time, "EtherCAT cycle timer failed");
        receive();
    }

    void receive() noexcept
    {
        const auto time_ns = static_cast<std::uint64_t>(wake.tv_sec) * ns_per_second + wake.tv_nsec;
        ecrt_master_application_time(master.get(), time_ns);
        ecrt_master_receive(master.get());
        ecrt_domain_process(domain);
    }

    const char* bus_error() const noexcept
    {
        ec_domain_state_t exchange{};
        ecrt_domain_state(domain, &exchange);
        if (exchange.wc_state != EC_WC_COMPLETE || exchange.working_counter == 0) {
            return "Incomplete EtherCAT working counter for MSC digital I/O";
        }
        ec_slave_config_state_t state{};
        ecrt_slave_config_state(msc, &state);
        if (!state.online || !state.operational || state.al_state != 8) {
            return "MSC is not operational";
        }
        return nullptr;
    }

    void send_outputs(std::uint16_t requested) noexcept
    {
        write_digital_outputs(data + output_low, data + output_high, requested);
        ecrt_master_sync_reference_clock(master.get());
        ecrt_master_sync_slave_clocks(master.get());
        ecrt_domain_queue(domain);
        ecrt_master_send(master.get());
    }

    // Keep sending zero PDOs while the mailbox transaction is in flight.
    ec_request_state_t wait_config(bool closing)
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        ec_request_state_t state;
        while ((state = ecrt_sdo_request_state(config)) == EC_REQUEST_BUSY) {
            require(closing || !lab3_stop, "MSC configuration interrupted");
            require(std::chrono::steady_clock::now() < deadline, "MSC 0x2000:01 request timed out");
            if (!wait_tick()) continue;
            receive();
            send_outputs(0);
        }
        return state;
    }

    void set_config(std::uint16_t value, bool closing)
    {
        // An interrupted startup write may still be pending when close() begins.
        wait_config(closing);
        EC_WRITE_U16(ecrt_sdo_request_data(config), value);
        ecrt_sdo_request_write(config);
        require(wait_config(closing) == EC_REQUEST_SUCCESS, "MSC 0x2000:01 write failed");
        ecrt_sdo_request_read(config);
        require(wait_config(closing) == EC_REQUEST_SUCCESS, "MSC 0x2000:01 readback failed");
        require(ecrt_sdo_request_data_size(config) == 2 &&
                EC_READ_U16(ecrt_sdo_request_data(config)) == value,
                "MSC 0x2000:01 readback mismatch");
        if (!closing) {
            require(!lab3_stop, "MSC configuration interrupted");
            if (const char* error = bus_error()) throw std::runtime_error(error);
        }
        std::fprintf(stderr, "MSC 0x2000:01 = 0x%04X (verified)\n", unsigned(value));
    }

    void close()
    {
        if (!data) {
            return;
        }
        for (int count = 0; count < cleanup_cycles; ++count) {
            const bool paced = wait_tick();
            if (paced) {
                receive();
            }
            send_outputs(0);
            if (!paced) {
                break;
            }
        }
        try {
            if (restore_config) set_config(0, true);
        } catch (...) {
            data = nullptr;
            throw;
        }
        data = nullptr;
    }
};

LabBus::LabBus() : impl_(new Impl)
{
    impl_->connect();
}

LabBus::~LabBus() = default;

void LabBus::close()
{
    impl_->close();
}

Feedback LabBus::cycle(std::uint16_t outputs)
{
    return impl_->cycle(outputs);
}
