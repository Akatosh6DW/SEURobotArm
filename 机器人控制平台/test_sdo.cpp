// Standalone diagnostic tests. Deliberately link no EtherCAT library.
#include "servo_diagnostics.h"
#include <cassert>
#include <iostream>

struct ec_slave_config { unsigned id; };
struct ec_sdo_request {
    alignas(4) std::uint8_t value[2]{};
    std::size_t size = 0;
    int reads = 0;
    ec_request_state_t state = EC_REQUEST_UNUSED;
    bool hold = false;
};
ec_sdo_request handles[6][3];
int calls;

ec_sdo_request_t* ecrt_slave_config_create_sdo_request(ec_slave_config_t* cfg,
        std::uint16_t index, std::uint8_t subindex, std::size_t size)
{
    assert(!subindex && cfg->id < 6 && (index == 0x6040 || index == 0x6060 || index == 0x603f));
    assert(size == (index == 0x6060 ? 1u : 2u));
    if (cfg->id == 5 && index == 0x603f) return nullptr;
    auto& item = handles[cfg->id][index == 0x6040 ? 0 : index == 0x6060 ? 1 : 2];
    item.size = size;
    return &item;
}
void ecrt_sdo_request_timeout(ec_sdo_request_t*, std::uint32_t ms) { assert(ms>0); }
void ecrt_sdo_request_read(ec_sdo_request_t* r) {
    assert(r->state != EC_REQUEST_BUSY);
    ++r->reads;
    ++calls;
    r->state = EC_REQUEST_BUSY;
}
ec_request_state_t ecrt_sdo_request_state(ec_sdo_request_t* r) {
    ++calls;
    if (r->state == EC_REQUEST_BUSY && !r->hold) r->state = EC_REQUEST_SUCCESS;
    return r->state;
}
std::size_t ecrt_sdo_request_data_size(const ec_sdo_request_t* r) {
    assert(r->state == EC_REQUEST_SUCCESS);
    return r->size;
}
std::uint8_t* ecrt_sdo_request_data(ec_sdo_request_t* r) {
    assert(r->state == EC_REQUEST_SUCCESS);
    return r->value;
}

int main()
{
    lab3_servo::ServoDiagnostics diag;
    DriveFeedback f;
    f.stage = DriveStage::resetting;
    f.pdo = 0x0080;
    for (unsigned i=0; i<6; ++i) {
        ec_slave_config cfg{i};
        diag.configure(i, &cfg);
        EC_WRITE_U16(handles[i][0].value, 0x0080);
        EC_WRITE_S8(handles[i][1].value, -3);
    }
    auto tick = [&](int t,bool allow=true) {
        calls = 0;
        diag.poll(t*1000000LL,f,allow);
        assert(calls<=1);
    };
    for(int t=0;t<10;++t) tick(t,false);
    assert(!handles[0][0].reads && f.sdo[0].control.state == SdoState::pending);
    handles[2][0].hold = true;
    handles[4][0].size = 1;
    for(int t=10;t<32;++t) tick(t);
    handles[3][0].state = EC_REQUEST_ERROR;
    for(int t=32;t<=400;++t) tick(t);
    assert(f.sdo[0].control.state == SdoState::ok && f.sdo[0].control.value == 128);
    assert(f.sdo[0].mode.value == -3 && f.sdo[0].error.value == 0);
    assert(f.sdo[0].error.state == SdoState::ok);
    assert(f.sdo[2].control.state == SdoState::timeout && handles[2][0].reads == 1);
    assert(f.sdo[3].control.state == SdoState::error);
    assert(f.sdo[4].control.state == SdoState::error);
    assert(f.sdo[5].error.state == SdoState::unavailable);
    for (int t=401;t<=2000;++t) tick(t,false);
    assert(f.sdo[0].control.state == SdoState::stale);
    assert(handles[2][0].reads == 1);

    // Old replies that arrive after a stage change can never be compared
    // against the new PDO (even if the new stage reuses the same word).
    f.stage = DriveStage::preparing;
    f.pdo = 6;
    auto& first = handles[0][0];
    first.hold = true;
    tick(2001);
    assert(f.sdo[0].control.state == SdoState::pending);
    assert(f.sdo[2].control.state != SdoState::ok);
    f.stage = DriveStage::ready;
    first.hold = false;
    tick(2002);
    assert(f.sdo[0].control.state == SdoState::pending);
    EC_WRITE_U16(first.value, 0x0006);
    for(int t=2003;t<=2050;++t) tick(t);
    assert(f.sdo[0].control.state == SdoState::ok && f.sdo[0].control.value == 6);
    assert(f.sdo[0].control.age_ms < 20);
    f.pdo = 7;
    tick(2051);
    assert(f.sdo[0].control.state == SdoState::pending);
    f.mode_cmd.fill(8);
    tick(2052);
    assert(f.sdo[0].mode.state == SdoState::pending);
    std::cout << "PASS async SDO cadence, validity, error, timeout, freshness and stage isolation\n";
}
