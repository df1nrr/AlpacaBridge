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

#include <alpacacore/async_connectable.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace alpacacore::vendor::primalucelab {

namespace {

// Two exchanges per poll (STATUS, ABS_POS_STEP) at 115200 baud; INDI polls every 500 ms too.
constexpr auto kStatePollPeriod = std::chrono::milliseconds(500);
constexpr int kFaultThreshold = 3;
// The temperatures change slowly: read them on every tenth poll (INDI SESTO_TEMPERATURE_FREQ).
constexpr int kTemperatureEveryPolls = 10;
// After GOTO/MOVE_ABS the motor may take a moment to report BUSY: until a poll measured this long after
// the command says otherwise, an unfinished move reads IsMoving (INDI esatto.h MOVE_START_GRACE_MS).
constexpr auto kMoveStartGrace = std::chrono::seconds(2);

}  // namespace

class PrimaLuceLabFocuserDriver : public FocuserDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    PrimaLuceLabFocuserDriver(int device_number, FocuserConnectionConfig config,
                              util::ConnectionResolver<FocuserConnectionConfig> resolver = {},
                              util::TaskClock& clock = util::default_task_clock())
        : AsyncConnectable("PrimaLuceLab"),
          clock_(clock),
          device_number_(device_number),
          config_(std::move(config)),
          resolver_(std::move(resolver)),
          state_(
              clock_, state_poll_generation_, poll_config(), [this] { return probe(); },
              // A port the wrapper saw gone is already released; its disconnect() would clear the
              // loss reason get_link_fault() keeps until the next Connect or Disconnect (decision 0009 rule 5).
              [this] {
                  if (protocol_.link_alive()) protocol_.disconnect();
              }) {}

    ~PrimaLuceLabFocuserDriver() override {
        // Blocks new connection tasks, then joins the in-flight one: first, before members it touches die.
        shutdown_connection();
        poll_cancelled_.store(true);
        state_.stop_and_join();
        // The teardown throws nothing (it stops the poll, clears state and closes the port).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (connected_.load()) teardown_locked();
    }

    // --- Common Alpaca device interface ---

    int get_device_number() const override { return device_number_; }

    // Decision 0024 rule 1: brand and product family until MODNAME has named the model.
    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(identity_mutex_);
        if (model_.empty()) return "PrimaLuceLab Focuser";
        return "PrimaLuceLab " + model_;
    }

    DeviceType get_device_type() const override { return DeviceType::Focuser; }

    std::string fallback_unique_id() const override { return "PRIMALUCELAB_FOCUSER_" + std::to_string(device_number_); }

    std::string get_description() const override {
        return "PrimaLuceLab focuser (SESTO SENSO 3, ESATTO, SESTO SENSO 2) over USB";
    }

    std::string get_driver_info() const override { return "AlpacaCore PrimaLuceLab Focuser Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // SWVERS.SWAPP captured at connect; web UI only, never DriverInfo.
    std::optional<std::string> get_device_firmware() const override {
        std::lock_guard<std::mutex> lock(identity_mutex_);
        if (firmware_.empty()) return std::nullopt;
        return firmware_;
    }

    int get_interface_version() const override { return 4; }

    bool get_connected() const override { return connected_.load() && link_up(); }

    std::string get_link_fault() const override {
        if (auto lost = protocol_.link_fault(); !lost.empty()) return lost;
        if (auto fault = state_.fault(); !fault.empty()) return fault;
        return state_.link_lost() ? "no answer to the state poll" : std::string();
    }

    void connect() override { start_connection_task(true); }
    void disconnect() override { start_connection_task(false); }
    bool get_connecting() const override { return connection_task_active(); }

    std::vector<std::string> get_supported_actions() const override { return {}; }
    std::string action(std::string_view action_name, std::string_view) override {
        throw AlpacaException("Action not supported: " + std::string(action_name), AlpacaError::ActionNotImplemented);
    }
    bool can_action(std::string_view) const override { return false; }
    std::string command_blind(std::string_view, bool) override {
        throw AlpacaException("Command not supported", AlpacaError::MethodNotImplemented);
    }
    bool command_bool(std::string_view, bool) override {
        throw AlpacaException("Command not supported", AlpacaError::MethodNotImplemented);
    }
    std::string command_string(std::string_view, bool) override {
        throw AlpacaException("Command not supported", AlpacaError::MethodNotImplemented);
    }

    void set_connected(bool connected) override {
        // A connect is a multi-second handshake: serialise set_connected() against itself (#528).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        // Raw flag for disconnect, link-aware value for connect (decision 0009).
        const bool live = connected_.load() && link_up();
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) {
            return;
        }
        if (connected && consume_pending_disconnect(live)) {
            return;
        }
        if (connected ? live : !connected_.load()) {
            return;
        }

        if (!connected) {
            teardown_locked();
            ALPACA_LOG_INFO("PrimaLuceLab", "Focuser disconnected");
            return;
        }
        if (connected_.load()) {
            teardown_locked();  // a lost link: start from a clean driver
        }
        FocuserIdentity identity;
        util::connect_resolved(
            config_, resolved_, resolver_,
            [this, &identity](const FocuserConnectionConfig& cfg) {
                if (cfg.serial_port.empty()) {
                    throw AlpacaException(
                        "PrimaLuceLab focuser: set portPath, or choose auto-detect with a focuser index",
                        AlpacaError::NotConnected);
                }
                try {
                    identity = protocol_.connect(cfg);
                } catch (const AlpacaException& e) {
                    // Only a vanished node or a port another connected device now holds re-scans.
                    if (util::serial_endpoint_stale(cfg.serial_port)) {
                        throw util::StaleEndpoint(e.what(), e.error_code());
                    }
                    throw;
                }
            },
            "PrimaLuceLab");

        // MaxStep (and MaxIncrement, and the Move clamp) is a limit, read once here and published with
        // the connect (decision 0016 rule 3): a getter never asks the focuser.
        std::int32_t max_step = 0;
        try {
            max_step = protocol_.get_max_position();
        } catch (const AlpacaException& e) {
            protocol_.disconnect();
            if (e.error_code() == AlpacaError::NotConnected) throw;
            throw AlpacaException(std::string("PrimaLuceLab focuser did not report its travel (CAL_MAXPOS): ") +
                                      e.what(),
                                  AlpacaError::DriverException);
        }
        if (max_step <= 0) {
            protocol_.disconnect();
            throw AlpacaException(
                "The " + display_model(identity) +
                    " reports no calibrated travel; calibrate it in the PrimaLuceLab app (or INDI), then connect again",
                AlpacaError::NotConnected);
        }

        state_.reset();
        poll_count_ = 0;
        poll_cancelled_.store(false);
        if (!state_.start()) {
            const bool lost = !protocol_.link_alive();
            state_.stop_and_join();
            state_.reset();
            protocol_.disconnect();
            throw AlpacaException(lost ? "PrimaLuceLab focuser link lost during connect"
                                       : "PrimaLuceLab focuser did not answer the first status poll",
                                  lost ? AlpacaError::NotConnected : AlpacaError::DriverException);
        }
        max_step_.store(max_step);
        {
            std::lock_guard<std::mutex> lock(identity_mutex_);
            model_ = display_model(identity);  // kept across a disconnect: the Name names the last model read
            firmware_ = identity.firmware;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            move_pending_ = false;
        }
        connected_.store(true);
        ALPACA_LOG_INFO("PrimaLuceLab", "Focuser connected (max step " + std::to_string(max_step) + ")");
    }

    // --- Focuser interface ---

    // A static capability: answered while disconnected too (contract sweep case_can_getters).
    bool get_absolute() const override { return true; }

    bool get_is_moving() const override {
        const auto reading = served();
        std::lock_guard<std::mutex> lock(mutex_);
        return moving_locked(reading);
    }

    // Published at connect (decision 0016 rule 3); never waits on the wire.
    int get_max_step() const override {
        ensure_connected();
        return max_step_.load();
    }

    int get_max_increment() const override {
        ensure_connected();
        return max_step_.load();
    }

    int get_position() const override { return served().value.position; }

    double get_step_size() const override {
        ensure_connected();
        // TODO(primalucelab): the protocol reports no step size; it differs by model (SESTO SENSO 3,
        // ESATTO 2"/3"/4", LP) and INDI exposes none.
        throw AlpacaException("Step size not available for this focuser", AlpacaError::PropertyNotImplemented);
    }

    bool get_temp_comp_available() const override {
        ensure_connected();
        return false;
    }

    bool get_temp_comp() const override {
        ensure_connected();
        return false;
    }

    void set_temp_comp(bool) override {
        ensure_connected();
        throw AlpacaException("Temperature compensation not supported", AlpacaError::PropertyNotImplemented);
    }

    // The external probe when one is plugged in, else the motor's NTC (the only two the protocol has).
    double get_temperature() const override {
        const auto frame = served().value;
        if (!frame.temperature.has_value()) {
            throw AlpacaException("Focuser temperature not available", AlpacaError::DriverException);
        }
        return *frame.temperature;
    }

    void halt() override {
        // Never refused for a poll fault: Halt is the safety stop.
        ensure_connected();
        std::lock_guard<std::mutex> command(command_mutex_);
        protocol_.stop();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            move_pending_ = false;
        }
        state_.write([](Frame& f) { f.moving = false; });
    }

    void move(int position) override {
        (void)served();  // refused while the link is faulted or lost
        const int max_step = max_step_.load();  // the limit published at connect
        // ConformU expects a Move outside 0..MaxStep to stop at the limit, not an exception (#2028).
        if (position < 0) {
            position = 0;
        } else if (position > max_step) {
            position = max_step;
        }
        std::lock_guard<std::mutex> command(command_mutex_);
        protocol_.move_to(position);  // throws when the focuser refused or did not answer: nothing changed
        {
            std::lock_guard<std::mutex> lock(mutex_);
            move_pending_ = true;
            move_target_ = position;
            move_command_at_ = clock_.now();
        }
        // Write-through: IsMoving reads true right after a successful Move (decision 0010, point 3).
        state_.write([](Frame& f) { f.moving = true; });
    }


private:
    // What one poll measured.
    struct Frame {
        bool moving = false;
        std::int32_t position = 0;
        std::optional<double> temperature;  // empty: not read yet, or neither sensor answered
    };
    using Reading = util::StateSnapshot<Frame>::Reading;

    static util::PolledState<Frame>::Config poll_config() {
        return {kStatePollPeriod, kFaultThreshold, 2 * kStatePollPeriod, "PrimaLuceLab focuser"};
    }

    // Caller holds mutex_. A Move stays reported until a poll measured after the command shows the
    // motor stopped: at the target at once, anywhere else once the start grace has passed.
    // TODO(primalucelab): a move that ends away from its target (a stall) is not reported as a failure;
    // the poll's position then tells the client where the focuser stopped.
    bool moving_locked(const Reading& reading) const {
        if (!move_pending_) return reading.value.moving;
        if (reading.measured_at <= move_command_at_ || reading.value.moving) return true;
        if (reading.value.position != move_target_ && clock_.now() - move_command_at_ < kMoveStartGrace) {
            return true;
        }
        move_pending_ = false;
        return false;
    }

    void teardown_locked() {
        {
            std::lock_guard<std::mutex> lock(identity_mutex_);
            firmware_.clear();
        }
        connected_.store(false);
        // max_step_ keeps its value: a Move that passed the connection check just before this store
        // clamps against the real limit, never 0 (the next connect publishes a fresh one).
        poll_cancelled_.store(true);  // the poll in flight ends after its current exchange
        state_.stop_and_join();
        state_.reset();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            move_pending_ = false;
        }
        // After a lost link the wrapper has already released the port; this close is a no-op and
        // clears the kept loss reason.
        protocol_.disconnect();
    }

    Frame probe() {
        // An exchange that saw the port gone throws NotConnected and leaves the wrapper's loss verdict set.
        try {
            Frame frame = measure();
            // The optional temperature read swallows its own failure, so a hangup there returns normally.
            if (!protocol_.link_alive()) {
                throw AlpacaException("PrimaLuceLab focuser link lost during the poll", AlpacaError::NotConnected);
            }
            return frame;
        } catch (...) {
            if (!protocol_.link_alive()) state_.lose_link();
            throw;
        }
    }

    // Poll thread only (and the connect's first poll before it starts): never concurrent.
    Frame measure() {
        Frame frame;
        const FocuserStatus status = protocol_.get_status();
        frame.moving = status.moving;
        frame.position = status.position;
        if (const auto last = state_.read(); last && last->value.temperature) {
            frame.temperature = last->value.temperature;  // kept between temperature reads
        }
        if (poll_cancelled_.load()) return frame;
        if (poll_count_++ % kTemperatureEveryPolls == 0) {
            try {
                frame.temperature = protocol_.get_external_temperature();
                if (!frame.temperature && !poll_cancelled_.load()) {
                    frame.temperature = protocol_.get_motor_temperature();
                }
            } catch (const AlpacaException& e) {
                if (e.error_code() == AlpacaError::NotConnected) throw;
                ALPACA_LOG_DEBUG("PrimaLuceLab", std::string("Focuser temperature read failed: ") + e.what());
            }
        }
        return frame;
    }

    bool link_up() const { return protocol_.link_alive() && !state_.link_lost(); }

    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException("Focuser not connected", AlpacaError::NotConnected);
        }
        if (!link_up()) {
            throw AlpacaException("Focuser link lost; set Connected false then true to reconnect",
                                  AlpacaError::NotConnected);
        }
    }

    // The polled frame (decisions 0009 and 0010): NotConnected while disconnected or lost,
    // DriverException while faulted; a stale frame is served.
    Reading served() const {
        ensure_connected();
        return state_.served();
    }

    // The TimeStamp of DeviceState is when the frame was measured (decision 0010).
    std::optional<std::chrono::nanoseconds> device_state_age() const override { return state_.age(); }

    util::TaskClock& clock_;
    int device_number_;
    FocuserConnectionConfig config_;
    // Set by the by-index factory; empty for an explicit port. resolved_ is true once a connect has
    // run the resolver, so a later connect retries that port before scanning again (#659).
    util::ConnectionResolver<FocuserConnectionConfig> resolver_;
    bool resolved_ = false;
    std::atomic<bool> connected_{false};
    std::atomic<int> max_step_{0};
    std::atomic<bool> poll_cancelled_{false};  // set by teardown before the poll join
    int poll_count_ = 0;                       // poll thread only
    PrimaLuceLabFocuserProtocolWrapper protocol_;

    // Lock order: transition_mutex_ -> command_mutex_ (an I/O-level lock: the command's wire
    // exchange and its state commit) -> mutex_ (short state leaf). Getters take mutex_ only.
    std::mutex transition_mutex_;
    std::mutex command_mutex_;
    mutable std::mutex mutex_;
    mutable bool move_pending_ = false;  // cleared by the first read that sees the move ended
    std::int32_t move_target_ = 0;
    util::TaskClock::clock::time_point move_command_at_{};

    // A leaf of its own (the Gemini firmware_mutex_ shape): the identity read at connect.
    mutable std::mutex identity_mutex_;
    std::string model_;     // the display model; kept across a disconnect
    std::string firmware_;  // web UI only; cleared at disconnect

    // Declared last: the poll body touches everything above, so the module (whose destructor joins) goes first.
    util::OperationGeneration state_poll_generation_;
    util::PolledState<Frame> state_;
};

std::unique_ptr<FocuserDriver> create_primalucelab_focuser(int device_number, const std::string& serial_port,
                                                           util::TaskClock& clock) {
    FocuserConnectionConfig config;
    config.serial_port = serial_port;
    return std::make_unique<PrimaLuceLabFocuserDriver>(
        device_number, std::move(config), util::ConnectionResolver<FocuserConnectionConfig>{}, clock);
}

std::unique_ptr<FocuserDriver> create_primalucelab_focuser_deferred(
    int device_number, util::ConnectionResolver<FocuserConnectionConfig> resolver, util::TaskClock& clock) {
    if (!resolver) {
        throw AlpacaException("PrimaLuceLab focuser: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<PrimaLuceLabFocuserDriver>(device_number, FocuserConnectionConfig{}, std::move(resolver),
                                                       clock);
}

FocuserConnectionConfig resolve_primalucelab_focuser_by_index(int focuser_index) {
    const auto ports = enumerate_primalucelab_focuser_ports();
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message("PrimaLuceLab focuser"),
                              AlpacaError::NotConnected);
    }
    if (focuser_index < 0 || focuser_index >= static_cast<int>(ports.size())) {
        throw AlpacaException("Focuser index " + std::to_string(focuser_index) + " out of range (detected " +
                                  std::to_string(ports.size()) + ")",
                              AlpacaError::NotConnected);
    }
    FocuserConnectionConfig config;
    config.serial_port = ports[static_cast<std::size_t>(focuser_index)].port_path;
    config.auto_detect_index = focuser_index;
    ALPACA_LOG_INFO("PrimaLuceLab", "Auto-detected focuser at " + config.serial_port);
    return config;
}

std::unique_ptr<FocuserDriver> create_primalucelab_focuser_by_index(int device_number, int focuser_index) {
    // The scan runs at connect, never here (serial-autodetect rules, #659).
    return create_primalucelab_focuser_deferred(
        device_number, [focuser_index] { return resolve_primalucelab_focuser_by_index(focuser_index); });
}

}  // namespace alpacacore::vendor::primalucelab
