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

#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace alpacacore::vendor::primalucelab {

/**
 * @brief Connection settings for a PrimaLuceLab focuser (SESTO SENSO 3, ESATTO, SESTO SENSO 2).
 *
 * The focuser enumerates as a USB CDC port and runs at 115200 8N1 (INDI sestosenso3.cpp,
 * esatto.cpp: setDefaultBaudRate(B_115200)).
 */
struct FocuserConnectionConfig {
    std::string serial_port;  // e.g. "/dev/ttyACM0"; empty with auto_detect_index >= 0 scans at connect
    int auto_detect_index = -1;
    int reply_timeout_ms = 3000;  // INDI's Communication::DRIVER_TIMEOUT is 5 s; the focuser answers in ms
};

/// The family the MODNAME reply names. The families share the JSON command set and differ in the
/// move command: the SESTO SENSO 3 takes {"GOTO": n}, the ESATTO and SESTO SENSO 2 {"MOVE_ABS": {"STEP": n}}
/// (INDI primalucacommandset.cpp, SestoSenso3::goAbsolutePosition / Focuser::goAbsolutePosition).
enum class FocuserFamily : std::uint8_t { SestoSenso3, Esatto, SestoSenso2 };

/// What the handshake read: SN, MODNAME, SWVERS.SWAPP and the GET_MODEL_SUBMODEL service (SESTO SENSO 3 only).
struct FocuserIdentity {
    FocuserFamily family = FocuserFamily::SestoSenso3;
    std::string model;     // MODNAME as the focuser reports it, e.g. "SESTOSENSO3" or "ESATTO2LP"
    std::string submodel;  // e.g. "SESTOSENSO3SC"; empty when not reported
    std::string serial_number;
    std::string firmware;  // SWVERS.SWAPP
};

/// One poll: MOT1 STATUS (BUSY, MST) and the absolute position.
struct FocuserStatus {
    bool moving = false;
    std::int32_t position = 0;
};

/// The family MODNAME names; nullopt for a model this driver does not drive.
std::optional<FocuserFamily> family_for_model(const std::string& modname);

/// The display model for get_name(): "SESTO SENSO 3", "SESTO SENSO 3 SC", "ESATTO 2\" LP", ...
std::string display_model(const FocuserIdentity& identity);

/// USB descriptor tokens of the focuser's port, shared by the scan and the
/// catalog's attached-device identity (issue #2312).
const std::vector<std::string>& primalucelab_focuser_usb_tokens();

struct FocuserPortInfo {
    std::string port_path;
    std::string model;  // empty when a connected sibling holds the port (not probed)
};

/// Ports that answer the MODNAME query as a PrimaLuceLab focuser, in scan order.
std::vector<FocuserPortInfo> enumerate_primalucelab_focuser_ports();

/// The MODNAME handshake on one port under a probe claim.
bool probe_primalucelab_focuser_port(const std::string& port_path, std::string& model);

/// Parses one reply line and returns the value at res.<type>.[node.]<key> as text (a JSON string's
/// contents, or a number or boolean as written). Exposed for tests; no JSON type crosses this header
/// (decision 0013 rule 4). Throws AlpacaException(DriverException) for a reply that is not the
/// answer to that key, naming the focuser's ERROR text when it sent one.
std::string primalucelab_reply_value(const std::string& line, const std::string& type, const std::string& node,
                                     const std::string& key);

/// The motor-is-moving rule of INDI's isMotorBusy(): BUSY=1, or an MST other than "stop".
/// @p status_object is the STATUS reply's object text. Exposed for tests.
bool primalucelab_status_moving(const std::string& status_object);

/**
 * @brief Serial protocol wrapper for PrimaLuceLab focusers.
 *
 * Requests are JSON objects such as {"req":{"get":{"MOT1":{"ABS_POS_STEP":""}}}}, sent with no
 * terminator; each reply is one JSON line {"res":{"get":{"MOT1":{"ABS_POS_STEP":1234}}}}. Lines
 * starting "ERR:" are skipped. Protocol per INDI drivers/focuser/primalucacommandset.cpp and
 * sestosenso3.cpp (2026, PrimaLuceLab USB protocol document v4.0); not confirmed against the
 * vendor's ASCOM driver.
 *
 * One mutex serialises the wire; the loss verdict is the util::SerialLink's
 * (lock-free) and its text never waits on an exchange.
 */
class PrimaLuceLabFocuserProtocolWrapper {
public:
    PrimaLuceLabFocuserProtocolWrapper();
    ~PrimaLuceLabFocuserProtocolWrapper();

    PrimaLuceLabFocuserProtocolWrapper(const PrimaLuceLabFocuserProtocolWrapper&) = delete;
    PrimaLuceLabFocuserProtocolWrapper& operator=(const PrimaLuceLabFocuserProtocolWrapper&) = delete;

    /// Open the port and run the handshake (SN, MODNAME, SWVERS, and the SESTO SENSO 3 submodel).
    FocuserIdentity connect(const FocuserConnectionConfig& config);
    void disconnect();

    /// False once an exchange saw the port gone (decision 0009 rule 2). Lock-free.
    bool link_alive() const noexcept;
    /// The loss reason, kept until the next connect or disconnect; empty when none.
    std::string link_fault() const;

    /// MOT1 CAL_MAXPOS: the calibrated travel in steps (0 when the focuser was never calibrated).
    std::int32_t get_max_position();
    FocuserStatus get_status();
    /// MOT1 NTC_T, the motor temperature in degrees C.
    double get_motor_temperature();
    /// EXT_T, the optional external probe; nullopt when no probe answers a plausible value.
    std::optional<double> get_external_temperature();
    /// GOTO (SESTO SENSO 3) or MOVE_ABS (ESATTO, SESTO SENSO 2); throws unless the focuser answers "done".
    void move_to(std::int32_t position);
    /// MOT1 MOT_STOP.
    void stop();

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace alpacacore::vendor::primalucelab
