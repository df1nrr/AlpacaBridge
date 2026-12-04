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

#include <alpacacore/focuser_driver.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_protocol_wrapper.h>

#include <memory>
#include <string>

namespace alpacacore::vendor::primalucelab {

/**
 * @brief PrimaLuceLab SESTO SENSO 3, ESATTO or SESTO SENSO 2 focuser on a configured port.
 *
 * @param device_number Alpaca device number
 * @param serial_port   Serial port path (e.g. "/dev/ttyACM0")
 * @param clock         Clock for the state poll and the move-start grace (tests pass a FakeTaskClock)
 */
std::unique_ptr<FocuserDriver> create_primalucelab_focuser(int device_number, const std::string& serial_port,
                                                           util::TaskClock& clock = util::default_task_clock());

/// The focuser found at connect: the @p focuser_index-th (0-based) focuser the scan finds.
std::unique_ptr<FocuserDriver> create_primalucelab_focuser_by_index(int device_number, int focuser_index);

/// Test seam (serial-autodetect rules): the port comes from @p resolver at connect.
std::unique_ptr<FocuserDriver> create_primalucelab_focuser_deferred(
    int device_number, util::ConnectionResolver<FocuserConnectionConfig> resolver,
    util::TaskClock& clock = util::default_task_clock());

/// The scan body of the by-index factory: the port of the @p focuser_index-th focuser found.
FocuserConnectionConfig resolve_primalucelab_focuser_by_index(int focuser_index);

}  // namespace alpacacore::vendor::primalucelab
