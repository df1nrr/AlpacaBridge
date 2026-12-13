### Added

- **Conditions safety monitor** (AlpacaCore, new vendor `conditions`): a SafetyMonitor that applies rain, wind, gust, humidity and cloud limits, reading-age limits and a hold-off to other ObservingConditions devices of the same bridge, chosen by device number: a weather device (OpenWeather, WeeWX, ...) and an optional cloud device (an allsky camera), whose CloudCover wins while it has one. Connect connects both devices and the poll reconnects one that dropped. Configured in the web UI.

### Changed

- **Allsky** (fork add-on): the allsky vendor is the camera's ObservingConditions device only. Its SafetyMonitor, which polled OpenWeather with its own API key, is removed: register a `conditions` SafetyMonitor over the OpenWeather and allsky devices instead. A configured allsky SafetyMonitor no longer loads.

### Added (tests)

- **Conditions cases** (AlpacaCore): `test_conditions_safetymonitor.cpp` over two scripted ObservingConditions sources (`fake_observingconditions_source.h`) and a fixed clock (defaults, metadata, hold-off, each rule, clouds from the camera or the weather device, old readings, sensors a source lacks, connect failures, a lost or removed source, the poll's reconnect, state machine and unsupported members, the registry source), the `[stress]` registration, the contract sweep entry and the routing config round-trip.
