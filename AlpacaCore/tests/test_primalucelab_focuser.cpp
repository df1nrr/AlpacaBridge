// AlpacaCore
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaCore.
//
// AlpacaCore is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

// PrimaLuceLab SESTO SENSO 3 / ESATTO focuser. The sweep entry (contract_sweep.h) covers the
// NotConnected and unsupported Action/Command codes (cases 3 and 4); this file carries cases
// 1, 2 and 5-8 over FakePrimaLuceLabFocuser on a FakeTaskClock.

#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <chrono>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_primalucelab_focuser.h"
#include "fake_pty_write.h"
#include "fake_task_clock.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::FakePrimaLuceLabFocuser;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
namespace plc = alpacacore::vendor::primalucelab;

constexpr auto kPeriod = std::chrono::milliseconds(500);
constexpr auto kBound = std::chrono::milliseconds(5000);

// A fake focuser and a driver on a fake clock, connected and with its poll parked.
struct Rig {
    explicit Rig(const std::string& modname = "SESTOSENSO3") : focuser(modname) {
        focuser.set_manual_moves(true);
        driver = plc::create_primalucelab_focuser(0, focuser.slave_path(), clock);
    }
    ~Rig() {
        try {
            if (driver && driver->get_connected()) driver->set_connected(false);
        } catch (...) {  // a destructor must not throw
        }
    }
    bool connect() { return alpacacore::test::connect_and_park(*driver, clock, kBound); }
    void tick(int n = 1, std::chrono::milliseconds bound = kBound) {
        for (int i = 0; i < n; ++i) alpacacore::test::tick(clock, kPeriod, bound);
    }
    FakeTaskClock clock;
    FakePrimaLuceLabFocuser focuser;
    std::unique_ptr<alpacacore::FocuserDriver> driver;
};

// 6.0's driver_rig.h has neither helper: the code a call threw (0 when none) and its message.
int error_code_of(const std::function<void()>& fn, std::string* message = nullptr) {
    try {
        fn();
    } catch (const alpacacore::AlpacaException& e) {
        if (message) *message = e.what();
        return e.error_code();
    }
    return 0;
}

template <typename Pred>
bool wait_until(Pred&& pred, std::chrono::milliseconds bound) {
    const auto end = std::chrono::steady_clock::now() + bound;
    while (std::chrono::steady_clock::now() < end) {
        if (pred()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return pred();
}

plc::FocuserConnectionConfig port_config(const std::string& port) {
    plc::FocuserConnectionConfig cfg;
    cfg.serial_port = port;
    cfg.reply_timeout_ms = 300;
    return cfg;
}

}  // namespace

TEST_CASE("PrimaLuceLab Focuser Driver - Defaults", "[primalucelab][focuser][unit]") {
    auto driver = plc::create_primalucelab_focuser(0, "/dev/ttyACM0");
    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Focuser);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "PrimaLuceLab Focuser");  // no MODNAME reply has named the model yet
    CHECK(driver->get_connecting() == false);
    CHECK(driver->get_device_firmware() == std::nullopt);
    require_alpaca_error([&]() { (void)driver->get_absolute(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_temp_comp_available(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_max_step(); }, AlpacaError::NotConnected);
}

TEST_CASE("PrimaLuceLab Focuser Driver - Device metadata", "[primalucelab][focuser][unit]") {
    auto driver = plc::create_primalucelab_focuser(3, "/dev/ttyACM0");
    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "PrimaLuceLab focuser (SESTO SENSO 3, ESATTO, SESTO SENSO 2) over USB");
    CHECK(driver->get_driver_info() == "AlpacaCore PrimaLuceLab Focuser Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 4);
    CHECK(driver->get_unique_id() == "PRIMALUCELAB_FOCUSER_3");
}

TEST_CASE("PrimaLuceLab Focuser Driver - Protocol parsing", "[primalucelab][focuser][unit]") {
    // Replies as INDI's primalucacommandset.cpp documents them.
    CHECK(plc::primalucelab_reply_value(R"({"res":{"get":{"MODNAME":"SESTOSENSO3"}}})", "get", "", "MODNAME") ==
          "SESTOSENSO3");
    CHECK(plc::primalucelab_reply_value(R"({"res":{"get":{"MOT1":{"ABS_POS_STEP":12345}}}})", "get", "MOT1",
                                        "ABS_POS_STEP") == "12345");
    CHECK(plc::primalucelab_reply_value(R"({"res":{"cmd":{"MOT1":{"GOTO":"done"}}}})", "cmd", "MOT1", "GOTO") ==
          "done");
    const auto status = plc::primalucelab_reply_value(
        R"({"res":{"get":{"MOT1":{"STATUS":{"MST":"stop","BUSY":0}}}}})", "get", "MOT1", "STATUS");
    CHECK(status == R"({"MST":"stop","BUSY":0})");
    CHECK_FALSE(plc::primalucelab_status_moving(status));
    CHECK(plc::primalucelab_status_moving(R"({"MST":"CstSpeed","BUSY":1})"));
    CHECK(plc::primalucelab_status_moving(R"({"MST":"dec","BUSY":0})"));  // braking: still moving
    CHECK(plc::primalucelab_status_moving(R"({"BUSY":1})"));
    require_alpaca_error([] { (void)plc::primalucelab_status_moving(R"({"OVERHEAT":0})"); },
                         AlpacaError::DriverException);

    std::string message;
    CHECK(error_code_of(
              [] {
                  (void)plc::primalucelab_reply_value(R"({"res":{"get":{"MOT1":{"ERROR":"no such key"}}}})", "get",
                                                      "MOT1", "ABS_POS_STEP");
              },
              &message) == static_cast<int>(AlpacaError::DriverException));
    CHECK(message.find("no such key") != std::string::npos);
    require_alpaca_error([] { (void)plc::primalucelab_reply_value("#garbage#", "get", "", "SN"); },
                         AlpacaError::DriverException);
    require_alpaca_error([] { (void)plc::primalucelab_reply_value(R"({"res":{"get":{"SN":"x"})", "get", "", "SN"); },
                         AlpacaError::DriverException);

    CHECK(plc::family_for_model("SESTOSENSO3") == plc::FocuserFamily::SestoSenso3);
    CHECK(plc::family_for_model("Sesto Senso 3") == plc::FocuserFamily::SestoSenso3);
    CHECK(plc::family_for_model("ESATTO2LP") == plc::FocuserFamily::Esatto);
    CHECK(plc::family_for_model("SESTOSENSO2") == plc::FocuserFamily::SestoSenso2);
    CHECK_FALSE(plc::family_for_model("ARCO2").has_value());
    CHECK_FALSE(plc::family_for_model("SESTOSENSO").has_value());  // the first model's protocol is not JSON

    plc::FocuserIdentity id;
    id.family = plc::FocuserFamily::SestoSenso3;
    id.submodel = "SESTOSENSO3SC";
    CHECK(plc::display_model(id) == "SESTO SENSO 3 SC");
    id.submodel = "";
    CHECK(plc::display_model(id) == "SESTO SENSO 3");
    id.family = plc::FocuserFamily::Esatto;
    id.model = "ESATTO2LP";
    CHECK(plc::display_model(id) == "ESATTO 2\" LP");
    id.model = "ESATTO3";
    CHECK(plc::display_model(id) == "ESATTO 3\"");
}

TEST_CASE("PrimaLuceLab Focuser Driver - Value range validation", "[primalucelab][focuser][unit]") {
    // A Move outside 0..MaxStep is clamped, not refused (ConformU, #2028).
    Rig rig;
    rig.focuser.set_max_position(50000);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_max_step() == 50000);
    CHECK(rig.driver->get_max_increment() == 50000);
    rig.focuser.clear_requests();
    rig.driver->move(-100);
    CHECK(rig.focuser.target() == 0);
    CHECK(rig.focuser.count("\"GOTO\":0}") == 1);
    rig.driver->move(60000);
    CHECK(rig.focuser.target() == 50000);
    CHECK(rig.focuser.count("\"GOTO\":50000}") == 1);
}

TEST_CASE("PrimaLuceLab Focuser Driver - Unsupported methods", "[primalucelab][focuser][unit]") {
    auto driver = plc::create_primalucelab_focuser(0, "/dev/ttyACM0");
    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&]() { driver->action("test", ""); }, AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); }, AlpacaError::MethodNotImplemented);

    Rig rig;
    REQUIRE(rig.connect());
    CHECK_FALSE(rig.driver->get_temp_comp_available());
    CHECK_FALSE(rig.driver->get_temp_comp());
    require_alpaca_error([&]() { rig.driver->set_temp_comp(true); }, AlpacaError::PropertyNotImplemented);
    require_alpaca_error([&]() { (void)rig.driver->get_step_size(); }, AlpacaError::PropertyNotImplemented);
}

TEST_CASE("PrimaLuceLab Focuser Driver - State machine", "[primalucelab][focuser][unit]") {
    auto driver = plc::create_primalucelab_focuser(0, "/dev/ttyACM0");
    require_alpaca_error([&]() { (void)driver->get_is_moving(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_position(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_temperature(); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->move(10); }, AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->halt(); }, AlpacaError::NotConnected);
    CHECK(driver->get_device_state().empty());

    Rig rig;
    rig.focuser.set_submodel("SESTOSENSO3SC");
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_connected());
    CHECK(rig.driver->get_name() == "PrimaLuceLab SESTO SENSO 3 SC");
    CHECK(rig.driver->get_absolute());
    CHECK_FALSE(rig.driver->get_is_moving());
    CHECK(rig.driver->get_position() == 30000);
    CHECK(rig.driver->get_temperature() == Catch::Approx(21.5));  // no external probe: the motor's NTC
    CHECK_FALSE(rig.driver->get_device_state().empty());
    REQUIRE(rig.driver->get_device_firmware().has_value());
    CHECK(*rig.driver->get_device_firmware() == "3.10.2");

    rig.driver->set_connected(false);
    CHECK_FALSE(rig.driver->get_connected());
    CHECK(rig.driver->get_device_firmware() == std::nullopt);
    CHECK(rig.driver->get_name() == "PrimaLuceLab SESTO SENSO 3 SC");  // the model stays known after a disconnect
}

TEST_CASE("PrimaLuceLab Focuser Driver - Move, arrive and IsMoving", "[primalucelab][focuser][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.focuser.clear_requests();

    rig.driver->move(31000);
    CHECK(rig.focuser.count(R"({"req":{"cmd":{"MOT1":{"GOTO":31000}}}})") == 1);
    // Moving at once, before any poll has seen the motor.
    CHECK(rig.driver->get_is_moving());
    rig.tick(2);
    CHECK(rig.driver->get_is_moving());

    rig.focuser.finish_move();
    rig.tick();
    CHECK_FALSE(rig.driver->get_is_moving());
    CHECK(rig.driver->get_position() == 31000);
}

TEST_CASE("PrimaLuceLab Focuser Driver - The ESATTO moves with MOVE_ABS", "[primalucelab][focuser][fake]") {
    Rig rig("ESATTO2LP");
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_name() == "PrimaLuceLab ESATTO 2\" LP");
    CHECK(rig.focuser.count("GET_MODEL_SUBMODEL") == 0);  // asked of the SESTO SENSO 3 only
    rig.focuser.clear_requests();
    rig.driver->move(1234);
    CHECK(rig.focuser.count(R"({"req":{"cmd":{"MOT1":{"MOVE_ABS":{"STEP":1234}}}}})") == 1);
    CHECK(rig.focuser.count("GOTO") == 0);
}

TEST_CASE("PrimaLuceLab Focuser Driver - A braking motor still reads moving", "[primalucelab][focuser][fake]") {
    Rig rig("ESATTO2");
    rig.focuser.set_manual_moves(false);
    rig.focuser.set_brake_time(std::chrono::milliseconds(60000));
    REQUIRE(rig.connect());
    rig.driver->move(30100);
    REQUIRE(wait_until([&] { return !rig.focuser.moving(); }, std::chrono::seconds(5)));
    rig.tick(6);  // well past the start grace
    CHECK(rig.driver->get_is_moving());  // BUSY 0 but MST "dec" (INDI isMotorBusy)
}

TEST_CASE("PrimaLuceLab Focuser Driver - A move that stops short ends after the start grace",
          "[primalucelab][focuser][fake]") {
    Rig rig;
    rig.focuser.set_manual_moves(false);
    rig.focuser.set_stall_at(30200);
    REQUIRE(rig.connect());
    rig.driver->move(40000);
    REQUIRE(wait_until([&] { return !rig.focuser.moving(); }, std::chrono::seconds(5)));
    rig.tick();
    CHECK(rig.driver->get_is_moving());  // inside the grace the stop could be the motor not yet reporting
    rig.tick(5);                         // past the 2 s grace
    CHECK_FALSE(rig.driver->get_is_moving());
    CHECK(rig.driver->get_position() == 30200);
}

TEST_CASE("PrimaLuceLab Focuser Driver - Halt stops the motor", "[primalucelab][focuser][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.driver->move(40000);
    CHECK(rig.driver->get_is_moving());
    rig.driver->halt();
    CHECK(rig.focuser.count("MOT_STOP") == 1);
    CHECK_FALSE(rig.focuser.moving());
    CHECK_FALSE(rig.driver->get_is_moving());
    rig.tick();
    CHECK_FALSE(rig.driver->get_is_moving());
}

TEST_CASE("PrimaLuceLab Focuser Driver - External probe temperature wins", "[primalucelab][focuser][fake]") {
    Rig rig;
    rig.focuser.set_external_temperature(4.25);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_temperature() == Catch::Approx(4.25));
}

TEST_CASE("PrimaLuceLab Focuser Driver - A refused move throws and changes nothing", "[primalucelab][focuser][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.focuser.set_refuse("GOTO");
    std::string message;
    CHECK(error_code_of([&] { rig.driver->move(100); }, &message) ==
          static_cast<int>(AlpacaError::DriverException));
    CHECK(message.find("refused GOTO") != std::string::npos);
    CHECK_FALSE(rig.driver->get_is_moving());
}

TEST_CASE("PrimaLuceLab Focuser Driver - ERR lines are skipped", "[primalucelab][focuser][fake]") {
    Rig rig;
    rig.focuser.set_err_lines(true);
    REQUIRE(rig.connect());
    CHECK(rig.driver->get_position() == 30000);
}

TEST_CASE("PrimaLuceLab Focuser Driver - An uncalibrated focuser refuses the connect", "[primalucelab][focuser][fake]") {
    Rig rig;
    rig.focuser.set_max_position(0);
    std::string message;
    CHECK(error_code_of([&] { rig.driver->set_connected(true); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(message.find("calibrate it") != std::string::npos);
    CHECK_FALSE(rig.driver->get_connected());
}

TEST_CASE("PrimaLuceLab Focuser Driver - Another PrimaLuceLab product refuses the connect",
          "[primalucelab][focuser][fake]") {
    FakePrimaLuceLabFocuser focuser("ARCO2");
    auto driver = plc::create_primalucelab_focuser(0, focuser.slave_path());
    std::string message;
    CHECK(error_code_of([&] { driver->set_connected(true); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(message.find("ARCO2") != std::string::npos);
    CHECK(focuser.count("MODNAME") == 1);  // a named model is not retried
    CHECK_FALSE(driver->get_connected());

    // A port that never answers: each attempt times out, and the connect is refused.
    FakePrimaLuceLabFocuser silent;
    silent.set_muted(true);
    plc::PrimaLuceLabFocuserProtocolWrapper wrapper;
    require_alpaca_error([&] { (void)wrapper.connect(port_config(silent.slave_path())); }, AlpacaError::NotConnected);
    CHECK(silent.count("MODNAME") == 3);
    CHECK(wrapper.link_alive());  // a refused handshake closes the port; it is not a lost link
}

TEST_CASE("PrimaLuceLab Focuser Driver - A silent focuser faults, then recovers", "[primalucelab][focuser][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.focuser.set_garbage_replies(true);
    rig.tick(3);
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, AlpacaError::DriverException);
    require_alpaca_error([&] { rig.driver->move(10); }, AlpacaError::DriverException);
    CHECK(rig.driver->get_connected());
    rig.focuser.set_garbage_replies(false);
    rig.tick();
    CHECK(rig.driver->get_position() == 30000);
}

TEST_CASE("PrimaLuceLab Focuser Driver - An unplugged focuser loses the link", "[primalucelab][focuser][fake]") {
    Rig rig;
    REQUIRE(rig.connect());
    rig.focuser.unplug();
    rig.clock.advance(kPeriod);
    REQUIRE(rig.clock.wait_for_woken_settled(kBound));
    CHECK_FALSE(rig.driver->get_connected());
    require_alpaca_error([&] { (void)rig.driver->get_position(); }, AlpacaError::NotConnected);
    // The lost driver is torn down first; the pulled port then refuses the new connect.
    require_alpaca_error([&] { rig.driver->set_connected(true); }, AlpacaError::NotConnected);
    CHECK_FALSE(rig.driver->get_connected());
}

TEST_CASE("PrimaLuceLab Focuser Driver - Deferred connect resolves the port at connect",
          "[primalucelab][focuser][fake]") {
    FakePrimaLuceLabFocuser focuser;
    int scans = 0;
    auto driver = plc::create_primalucelab_focuser_deferred(0, [&] {
        ++scans;
        plc::FocuserConnectionConfig cfg;
        cfg.serial_port = focuser.slave_path();
        cfg.auto_detect_index = 0;
        return cfg;
    });
    CHECK(scans == 0);  // construction touches no port
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(scans == 1);  // the resolved port is reused across a reconnect
    driver->set_connected(false);

    require_alpaca_error([] { (void)plc::create_primalucelab_focuser_deferred(0, {}); }, AlpacaError::InvalidValue);
    auto empty = plc::create_primalucelab_focuser_deferred(0, [] { return plc::FocuserConnectionConfig{}; });
    std::string message;
    CHECK(error_code_of([&] { empty->set_connected(true); }, &message) ==
          static_cast<int>(AlpacaError::NotConnected));
    CHECK(message.find("set portPath") != std::string::npos);
}

TEST_CASE("PrimaLuceLab focuser wrapper - A port pulled during a reply loses the link",
          "[primalucelab][focuser][fake]") {
    FakePrimaLuceLabFocuser focuser;
    plc::PrimaLuceLabFocuserProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(port_config(focuser.slave_path())).family == plc::FocuserFamily::SestoSenso3);
    require_alpaca_error([&] { (void)plc::PrimaLuceLabFocuserProtocolWrapper().get_status(); },
                         AlpacaError::NotConnected);
    focuser.set_unplug_on("STATUS");  // the write goes in; the read meets the hangup
    require_alpaca_error([&] { (void)wrapper.get_status(); }, AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(wrapper.link_fault().empty());
    // Released: the next command is refused without touching the port.
    require_alpaca_error([&] { wrapper.move_to(10); }, AlpacaError::NotConnected);
}

