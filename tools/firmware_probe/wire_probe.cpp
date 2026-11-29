// Invoke the unmodified, pinned firmware UART entry points. No command dispatch,
// control task, simulated ACK, GPIO backend, or physical device access.
#include "Arduino.h"
#include "comms/mavlink_bridge.h"
#include "drivers/thruster_link.h"
#include "thruster_link_proto.h"
#include "config.h"

#include <algorithm>
#include <array>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>

static void require(bool value, const char* meaning) {
    if (!value) throw std::runtime_error(meaning);
}

static void mavlink_probe(const char* input, const char* output) {
    std::ifstream rx(input, std::ios::binary);
    require(rx.good(), "wire input not readable");
    const std::vector<uint8_t> frame((std::istreambuf_iterator<char>(rx)), {});
    require(frame.size() > 12 && frame.size() <= MAVLINK_MAX_PACKET_LEN && frame[0] == 0xfd,
            "expected a single MAVLink 2 frame");
    auto corrupt = frame;
    corrupt.back() ^= 0x40;
    Serial.rx.insert(Serial.rx.end(), corrupt.begin(), corrupt.end());
    mavlink_message_t message{};
    require(!mav::poll(message), "corrupt MAVLink frame accepted");
    Serial.rx.insert(Serial.rx.end(), frame.begin(), frame.begin() + 7);
    require(!mav::poll(message), "partial MAVLink frame accepted");
    Serial.rx.insert(Serial.rx.end(), frame.begin() + 7, frame.end());
    require(mav::poll(message), "valid fragments did not reassemble after CRC failure");
    require(message.msgid == MAVLINK_MSG_ID_COMMAND_LONG && message.sysid == 245 && message.compid == 191,
            "unexpected command sender or message id");
    mavlink_command_long_t cmd{};
    mavlink_msg_command_long_decode(&message, &cmd);
    require(cmd.command == 31000 && cmd.target_system == 1 && cmd.target_component == 1 &&
            cmd.param1 == 0.0f && cmd.param2 == 0.75f && cmd.param3 == 0.2f && cmd.param5 == 2.5f,
            "decoded command does not match the test frame");
    require(!mav::poll(message), "decoded one frame more than once");
    Serial.tx_capacity = 1;
    require(!mav::tx(message) && Serial.tx.empty(), "TX wrote a partial frame");
    const auto start = millis();
    require(!mav::txReliable(message, 11) && millis() - start == 11 && Serial.tx.empty(),
            "reliable send did not obey its deadline");
    Serial.tx_capacity = 1024;
    require(mav::txReliable(message), "could not send after backpressure cleared");
    require(Serial.tx == frame, "roundtrip bytes changed");
    std::ofstream tx(output, std::ios::binary);
    tx.write(reinterpret_cast<const char*>(Serial.tx.data()), Serial.tx.size());
    require(tx.good(), "wire output not writable");
    std::cout << "PASS: real UART0 MAVLink codec, fragment/CRC recovery, backpressure and timeout\n";
}

static void pico_link_probe() {
    static_assert(NUM_THRUSTERS == 8 && TL_NUM_THRUSTERS == 8);
    constexpr std::array<int16_t, 8> setpoints = {-900, 800, 0, 700, -600, 500, -400, 300};
    thruster_link::begin();
    thruster_link::send(setpoints.data(), true, false, true, false);
    require(Serial2.tx.size() == sizeof(tl_cmd_t) && pin_level == LOW, "first command frame or stop pin");
    tl_cmd_t command{};
    std::memcpy(&command, Serial2.tx.data(), sizeof command);
    require(command.magic0 == TL_MAGIC_CMD_0 && command.magic1 == TL_MAGIC_CMD_1 &&
            command.crc == tl_cmd_crc(&command) && command.flags == (TL_FLAG_ARMED | TL_FLAG_MODE_RPM),
            "bad command magic, flags, or CRC");
    for (size_t i = 0; i < setpoints.size(); ++i)
        require(command.cmd[i] == setpoints[i], "target signs or channel order changed");
    const std::array<int16_t, 8> neutral{};
    Serial2.tx_capacity = 0;
    thruster_link::send(neutral.data(), false, true, true, false);
    require(Serial2.tx.size() == sizeof(tl_cmd_t) && pin_level == HIGH,
            "stop pin must still assert when an entire serial frame is dropped");

    tl_tlm_t telemetry{};
    telemetry.magic0 = TL_MAGIC_TLM_0;
    telemetry.magic1 = TL_MAGIC_TLM_1;
    telemetry.seq = command.seq;
    telemetry.fault_mask = 0x20;
    telemetry.uptime_ms = 3900;
    for (size_t i = 0; i < setpoints.size(); ++i) {
        telemetry.rpm[i] = setpoints[i];
        telemetry.status[i] = TL_ST_PRESENT | TL_ST_RPM_VALID;
    }
    telemetry.crc = tl_tlm_crc(&telemetry);
    const auto* wire = reinterpret_cast<const uint8_t*>(&telemetry);
    std::vector<uint8_t> damaged(wire, wire + sizeof telemetry);
    damaged.back() ^= 1;
    Serial2.rx.insert(Serial2.rx.end(), damaged.begin(), damaged.end());
    std::array<int16_t, 8> rpm{};
    std::array<uint8_t, 8> status{};
    uint8_t fault = 0;
    simulated_ms = 1000;
    require(!thruster_link::poll(rpm.data(), status.data(), fault) && !thruster_link::linkOk(),
            "bad CRC appears healthy");
    Serial2.rx.insert(Serial2.rx.end(), wire, wire + 4);
    require(!thruster_link::poll(rpm.data(), status.data(), fault), "accepted partial Pico frame");
    Serial2.rx.insert(Serial2.rx.end(), wire + 4, wire + sizeof telemetry);
    require(thruster_link::poll(rpm.data(), status.data(), fault) && thruster_link::linkOk() &&
            rpm == setpoints && fault == 0x20 && thruster_link::picoUptime() == 3900 &&
            std::all_of(status.begin(), status.end(), [](auto s) { return s == (TL_ST_PRESENT | TL_ST_RPM_VALID); }),
            "Pico telemetry did not restore signed RPM, status, and freshness");
    simulated_ms += PICO_LINK_TIMEOUT_MS - 1;
    require(thruster_link::linkOk(), "Pico timeout was early");
    ++simulated_ms;
    require(!thruster_link::linkOk(), "stale Pico telemetry stayed healthy");
    std::cout << "PASS: real UART2 eight-slot frame, signed RPM/flags, CRC, stop pin and freshness\n";
}

int main(int argc, char** argv) try {
    require(argc == 3, "usage: wire_probe MAVLINK_IN MAVLINK_OUT");
    mavlink_probe(argv[1], argv[2]);
    pico_link_probe();
    return 0;
} catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
}
