---
applyTo: "AlpacaCore/src/vendors/primalucelab/**,AlpacaCore/include/alpacacore/vendor/primalucelab/**,AlpacaCore/tests/*primalucelab*,AlpacaCore/conformu/PrimaLuceLab/**"
---

### PrimaLuceLab

Devices: Focuser (SESTO SENSO 3, including the SC and LS submodels; ESATTO 2", 3", 4" and the LP models; SESTO SENSO 2).
The first SESTO SENSO speaks an older, non-JSON protocol and is refused; ARCO rotators and GIOTTO/ALTO are not driven.

Protocol: from INDI's `drivers/focuser/primalucacommandset.cpp` and `sestosenso3.cpp` (PrimaLuceLab USB protocol
document v4.0 as INDI cites it; not confirmed against the vendor's Windows ASCOM driver). Not yet validated with
ConformU on hardware. The focuser is a USB CDC port at 115200 8N1. A request is a JSON object sent with no
terminator, e.g. `{"req":{"get":{"MOT1":{"ABS_POS_STEP":""}}}}`; each reply is one JSON line,
`{"res":{"get":{"MOT1":{"ABS_POS_STEP":1234}}}}`. Lines starting `ERR:` are skipped, as INDI's `sendRequest()` does;
a refused request carries an `ERROR` member. The wrapper parses the replies with its own small reader (decision 0013
rule 4: no JSON type in an AlpacaCore interface).

- Handshake: `MODNAME` names the family (`SESTOSENSO3`, `ESATTO2LP`, ...); `SN`, `SWVERS.SWAPP` and, on the
  SESTO SENSO 3, the `srv` `GET_MODEL_SUBMODEL` service (`SubModel = SESTOSENSO3SC`) are read for the log, the Name
  and the web UI. A model the driver does not drive is refused at once, not retried.
- Move: the SESTO SENSO 3 takes `{"GOTO": n}`; the ESATTO and SESTO SENSO 2 take `{"MOVE_ABS": {"STEP": n}}`.
  Halt is `MOT_STOP`. A command answers `"done"`.
- Position is `MOT1 ABS_POS_STEP`; older ESATTO/SESTO SENSO 2 firmware without it falls back to `ABS_POS`.
- IsMoving follows INDI's `isMotorBusy()`: `STATUS.BUSY` 1, or `STATUS.MST` anything but `stop` (the firmware
  reports BUSY 0 while still braking in `dec`). After a Move, IsMoving stays true until a poll measured after the
  command shows the motor stopped, at the target or after a 2 s start grace (INDI `MOVE_START_GRACE_MS`).
- MaxStep is `MOT1 CAL_MAXPOS`, read at connect; a focuser that reports 0 (never calibrated) is refused at connect.
  Calibration is left to the PrimaLuceLab app or INDI.
- Temperature is the external probe (`EXT_T`) when one answers a value inside (-127, 90), else the motor NTC
  (`MOT1 NTC_T`); read on every tenth poll. No temperature compensation, no step size.
- State is served from a `util::PolledState` (two exchanges every 500 ms); Move and Halt run under
  `command_mutex_` (an I/O-level lock, before `mutex_`).
- TODO: the USB descriptor strings and VID:PID are unconfirmed; auto-detect matches PrimaLuceLab, SESTO or ESATTO
  in the by-id name or sysfs descriptor, and the web form recommends an explicit port.
- TODO: the motor rates, currents, hold, presets, backlash and recovery delay INDI exposes are not exposed here.
