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

// Connect/disconnect/operate concurrency stress for the PrimaLuceLab focuser
// (issue #101). The driver and its protocol wrapper run over FakePrimaLuceLabFocuser
// on a pty, so connects succeed and the storm reaches the handshake, the state poll
// and the Move and Halt commands, not just the connect-failure path.

#include <alpacacore/focuser_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_driver.h>

#include <chrono>
#include <memory>

#include "catch2_compat.h"
#include "concurrency_stress.h"
#include "fake_primalucelab_focuser.h"

using alpacacore::AlpacaDriver;

TEST_CASE("PrimaLuceLab focuser - concurrent connect/disconnect/operate stress", "[primalucelab][focuser][stress]") {
    alpacacore::test::FakePrimaLuceLabFocuser focuser;
    auto driver = alpacacore::vendor::primalucelab::create_primalucelab_focuser(0, focuser.slave_path());

    // NotConnected while a lifecycle thread has the driver down; DriverException when a command
    // lands while the poll is faulted by the churn (a reply cut off by a disconnect).
    alpacacore::test::StressCallGuard guard(
        {alpacacore::AlpacaError::NotConnected, alpacacore::AlpacaError::DriverException});
    alpacacore::test::run_lifecycle_stress(*driver, [&guard](AlpacaDriver& d) {
        auto& f = static_cast<alpacacore::FocuserDriver&>(d);
        guard([&] { static_cast<void>(f.get_position()); });
        guard([&] { static_cast<void>(f.get_is_moving()); });
        guard([&] { static_cast<void>(f.get_max_step()); });
        guard([&] { static_cast<void>(f.get_temperature()); });
        guard([&] { static_cast<void>(f.get_device_firmware()); });
        guard([&] { static_cast<void>(f.get_device_state()); });
        guard([&] { static_cast<void>(f.get_name()); });
        guard([&] { f.move(31000); });
        guard([&] { f.halt(); });
        guard([&] { f.move(29000); });
    });

    CHECK(alpacacore::test::settle_connected(*driver, false));
    CHECK(focuser.count("MODNAME") > 0);  // the storm reached the handshake, not only the failure path

    INFO(guard.report());
    CHECK(guard.unexpected_count() == 0);
    CHECK(guard.total_calls() > 0);
}

TEST_CASE("PrimaLuceLab focuser - destruction races an in-flight connect", "[primalucelab][focuser][stress]") {
    // A fresh fake per iteration: a shared pty would hand the next driver the replies queued for the last one.
    alpacacore::test::run_destruction_during_connect_stress_fresh_fake(
        []() { return std::make_unique<alpacacore::test::FakePrimaLuceLabFocuser>(); },
        [](alpacacore::test::FakePrimaLuceLabFocuser& focuser) {
            return alpacacore::vendor::primalucelab::create_primalucelab_focuser(0, focuser.slave_path());
        },
        25);
}

TEST_CASE("PrimaLuceLab focuser - racing disconnect is never dropped", "[primalucelab][focuser][stress]") {
    alpacacore::test::FakePrimaLuceLabFocuser focuser;
    auto driver = alpacacore::vendor::primalucelab::create_primalucelab_focuser(0, focuser.slave_path());
    CHECK(alpacacore::test::connect_then_disconnect_settles_disconnected(*driver) == false);
}
