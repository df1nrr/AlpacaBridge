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

// The PrimaLuceLab schema. No vendor header: compiles in every build, so
// GET /management/v1/devicecatalog reports `available` only when the factory is built.

#include "../../catalog/builtin_descriptors.h"
#include "primalucelab_fields.h"

namespace alpacacore::catalog {

void register_primalucelab_schema(DeviceCatalog& catalog) {
    Schema schema;
    schema.key = DeviceKey{"primalucelab", DeviceType::Focuser};
    schema.display_name = "PrimaLuceLab Focuser (SESTO SENSO 3, ESATTO)";
    schema.build_option = "ALPACACORE_ENABLE_PRIMALUCELAB";
    schema.fields = primalucelab_focuser_fields();
    catalog.add(std::move(schema));
}

}  // namespace alpacacore::catalog
