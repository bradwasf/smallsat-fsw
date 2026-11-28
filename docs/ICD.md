# Interface Control Document

> Generated from `dictionary/smallsat.yaml` by `tools/dictgen/generate.py`. Do not edit by hand.
>
> Dictionary `smallsat-fsw` version 1, CRC-32 `0xFD6A19FA` (reported in `HK_SYSTEM.dict_crc`, checked by the ground tool).

## 1. Framing and packet structure

Every packet in both directions is a CCSDS Space Packet (CCSDS 133.0-B-2) followed by a CRC-16, COBS-encoded and terminated by a single `0x00` byte. All multi-byte fields are big-endian.

```
byte stream : [ COBS( space packet ) ] 0x00 [ COBS( space packet ) ] 0x00 ...
telemetry   : primary header (6) | time (6) | payload (n)   | CRC-16 (2)
telecommand : primary header (6) | opcode (2) | arguments (n) | CRC-16 (2)
```

| Primary header field | Bits | Value |
|---|---|---|
| Packet version number | 3 | 0 |
| Packet type | 1 | 0 = telemetry, 1 = telecommand |
| Secondary header flag | 1 | 1 |
| APID | 11 | see tables below |
| Sequence flags | 2 | 3 (unsegmented) |
| Sequence count | 14 | per-APID counter, wraps at 16383 |
| Packet data length | 16 | bytes after the primary header, minus 1 |

- **Telemetry secondary header:** `u32` seconds and `u16` fraction (1/65536 s) of mission elapsed time at packet generation.
- **Telecommand secondary header:** `u16` opcode.
- **CRC-16:** CRC-16/CCITT-FALSE (poly `0x1021`, init `0xFFFF`) over every byte from the start of the primary header to the last payload byte.
- **COBS:** Consistent Overhead Byte Stuffing (Cheshire and Baker, 1999); frame delimiter `0x00`.
- **Telecommand APID:** `0x0C0`.

## 2. Telemetry packets

| Packet | APID | Payload bytes | Default period | Priority | Origin |
|---|---|---|---|---|---|
| [HK_SYSTEM](#hk_system) | `0x010` | 77 | 1 s | 2 | flight |
| [ADCS_STATE](#adcs_state) | `0x020` | 105 | 1 s | 3 | flight |
| [ADCS_ACT](#adcs_act) | `0x021` | 68 | 1 s | 3 | flight |
| [SCHED_STATS](#sched_stats) | `0x030` | 128 | 5 s | 5 | flight |
| [EVENT](#event) | `0x040` | 27 | asynchronous | 1 | flight |
| [CMD_ACK](#cmd_ack) | `0x041` | 6 | asynchronous | 0 | flight |
| [PARAM_VALUE](#param_value) | `0x042` | 10 | asynchronous | 1 | flight |
| [SIM_TRUTH](#sim_truth) | `0x7F0` | 105 | 1 s | 9 | simulator |

Priority: lower value is downlinked first when the byte budget is limited.

### HK_SYSTEM

System housekeeping (mode, command counters, fault flags, scheduler health).

| Offset | Field | Type | Unit | Description |
|---|---|---|---|---|
| 0 | `mode` | u8 |  | Current mode (enum [Mode](#mode)) |
| 1 | `prev_mode` | u8 |  | Mode before the last transition (enum [Mode](#mode)) |
| 2 | `reset_cause` | u8 |  | Cause of the last boot (enum [ResetCause](#resetcause)) |
| 3 | `boot_count` | u16 |  | Boots since the parameter image was created |
| 5 | `uptime_s` | u32 | s | Seconds since boot |
| 9 | `dict_crc` | u32 |  | CRC-32 of the dictionary this build was generated from |
| 13 | `cmd_accepted` | u16 |  | Commands that passed validation |
| 15 | `cmd_rejected` | u16 |  | Commands rejected by validation |
| 17 | `cmd_completed` | u16 |  | Commands executed successfully |
| 19 | `cmd_failed` | u16 |  | Commands that failed during execution |
| 21 | `last_opcode` | u16 |  | Opcode of the last command seen |
| 23 | `last_reason` | u8 |  | Result of the last command seen (enum [AckReason](#ackreason)) |
| 24 | `faults_latched` | u32 |  | Faults latched since last CLEAR_FAULTS (bit flags [FaultId](#faultid)) |
| 28 | `faults_active` | u32 |  | Faults whose monitor is tripped right now (bit flags [FaultId](#faultid)) |
| 32 | `events_raised` | u32 |  | Events raised since boot |
| 36 | `events_dropped` | u32 |  | Events dropped because the downlink queue was full |
| 40 | `tlm_packets_sent` | u32 |  | Telemetry packets downlinked |
| 44 | `tlm_packets_deferred` | u32 |  | Packet slots deferred by the byte budget |
| 48 | `tlm_packets_dropped` | u32 |  | Periodic samples superseded before they could be sent |
| 52 | `tlm_bytes_sent` | u32 | B | Framed bytes downlinked |
| 56 | `uplink_frame_errors` | u16 |  | Uplink frames discarded by the COBS deframer |
| 58 | `frame_overruns` | u32 |  | Base ticks whose tasks ran past the tick period |
| 62 | `ticks_skipped` | u32 |  | Base ticks skipped to resynchronise after an overrun |
| 66 | `frame_max_us` | u32 | us | Worst-case base tick execution time since boot |
| 70 | `seq_state` | u8 |  | Stored sequence state (enum [SeqState](#seqstate)) |
| 71 | `seq_next` | u8 |  | Index of the next sequence entry |
| 72 | `seq_count` | u8 |  | Entries loaded in the stored sequence |
| 73 | `param_crc` | u32 |  | CRC-32 of the live parameter table |

### ADCS_STATE

Attitude determination and control state as known on board.

| Offset | Field | Type | Unit | Description |
|---|---|---|---|---|
| 0 | `mode` | u8 |  | Current mode (enum [Mode](#mode)) |
| 1 | `flags` | u16 |  | ADCS status flags (bit flags [AdcsFlag](#adcsflag)) |
| 3 | `gyro_selected` | u8 |  | Gyro unit in use (0 = A, 1 = B) |
| 4 | `wheel_enabled_mask` | u8 |  | Bit n set = wheel n used by the allocator |
| 5 | `q_est` | f32[4] |  | Estimated attitude, body to inertial (w, x, y, z) |
| 21 | `rate_rps` | f32[3] | rad/s | Bias-corrected body rate |
| 33 | `gyro_bias_rps` | f32[3] | rad/s | Estimated gyro bias of the selected unit |
| 45 | `q_ref` | f32[4] |  | Commanded attitude, body to inertial |
| 61 | `att_err_deg` | f32 | deg | Angle between estimated and commanded attitude |
| 65 | `att_sigma_deg` | f32[3] | deg | MEKF 1-sigma attitude uncertainty per body axis |
| 77 | `sun_body` | f32[3] |  | Measured sun unit vector in the body frame |
| 89 | `sun_angle_deg` | f32 | deg | Angle between body +X (array normal) and the measured sun vector |
| 93 | `mag_body_ut` | f32[3] | uT | Measured magnetic field in the body frame |

### ADCS_ACT

Actuator commands and wheel state.

| Offset | Field | Type | Unit | Description |
|---|---|---|---|---|
| 0 | `wheel_speed_rps` | f32[4] | rad/s | Measured wheel speeds |
| 16 | `wheel_torque_cmd_nm` | f32[4] | N.m | Commanded wheel motor torques |
| 32 | `mtq_dipole_am2` | f32[3] | A.m2 | Commanded magnetorquer dipoles |
| 44 | `wheel_momentum_nms` | f32[3] | N.m.s | Total wheel momentum in the body frame |
| 56 | `torque_cmd_nm` | f32[3] | N.m | Body control torque requested by the controller |

### SCHED_STATS

Per-task execution time statistics, indexed by TaskId.

| Offset | Field | Type | Unit | Description |
|---|---|---|---|---|
| 0 | `exec_mean_ns` | u32[12] | ns | Mean execution time |
| 48 | `exec_max_ns` | u32[12] | ns | Maximum execution time |
| 96 | `overruns` | u16[12] |  | Runs that exceeded the task budget |
| 120 | `frame_mean_ns` | u32 | ns | Mean base tick execution time |
| 124 | `frame_max_ns` | u32 | ns | Maximum base tick execution time |

### EVENT

One on-board event. Sent when raised (asynchronous).

| Offset | Field | Type | Unit | Description |
|---|---|---|---|---|
| 0 | `event_id` | u16 |  | Event identifier (see Events) |
| 2 | `severity` | u8 |  | 0 DEBUG, 1 INFO, 2 WARNING, 3 ERROR, 4 CRITICAL |
| 3 | `time_us` | u64 | us | Time the event was raised |
| 11 | `args` | u32[4] |  | Event arguments (meaning per event) |

### CMD_ACK

Command acknowledgement. Sent on accept/reject and on completion (asynchronous).

| Offset | Field | Type | Unit | Description |
|---|---|---|---|---|
| 0 | `opcode` | u16 |  | Opcode of the acknowledged command (0xFFFF if it could not be parsed) |
| 2 | `sequence` | u16 |  | Sequence count of the acknowledged command packet (0x4000 + entry index for stored commands) |
| 4 | `stage` | u8 |  | Acknowledgement stage (enum [AckStage](#ackstage)) |
| 5 | `reason` | u8 |  | Reason code (enum [AckReason](#ackreason)) |

### PARAM_VALUE

Reply to PARAM_GET (asynchronous).

| Offset | Field | Type | Unit | Description |
|---|---|---|---|---|
| 0 | `param_id` | u16 |  | Parameter identifier |
| 2 | `value` | f64 |  | Current value |

### SIM_TRUTH

Truth data written by the SIL harness into the recorded stream. Never produced by flight software; it exists so the ground tool can plot true errors next to on-board telemetry.

| Offset | Field | Type | Unit | Description |
|---|---|---|---|---|
| 0 | `q_true` | f32[4] |  | True attitude, body to inertial |
| 16 | `rate_true_rps` | f32[3] | rad/s | True body rate |
| 28 | `point_err_deg` | f32 | deg | Angle between the true and commanded attitude |
| 32 | `est_err_deg` | f32 | deg | Angle between the true and estimated attitude |
| 36 | `sun_angle_deg` | f32 | deg | True angle between body +X and the sun |
| 40 | `wheel_speed_rps` | f32[4] | rad/s | True wheel speeds |
| 56 | `wheel_momentum_nms` | f32[3] | N.m.s | True wheel momentum in the body frame |
| 68 | `gyro_bias_rps` | f32[3] | rad/s | True bias of the selected gyro |
| 80 | `disturbance_nm` | f32[3] | N.m | Total disturbance torque in the body frame |
| 92 | `in_eclipse` | u8 |  | 1 when the spacecraft is in Earth's shadow |
| 93 | `position_km` | f32[3] | km | True inertial position |

## 3. Telecommands

Validation order: frame length, CRC-16, header (version, type, APID), opcode, argument length,
argument ranges, allowed in current mode. The first failing stage produces a `CMD_ACK` with stage
`REJECTED` and the matching [AckReason](#ackreason).

| Command | Opcode | Argument bytes | Allowed in modes |
|---|---|---|---|
| [NOOP](#noop) | `0x0001` | 0 | all |
| [SET_MODE](#set_mode) | `0x0002` | 1 | DETUMBLE, SUN_SAFE, NOMINAL_POINTING, SAFE |
| [CLEAR_FAULTS](#clear_faults) | `0x0003` | 4 | all |
| [PARAM_SET](#param_set) | `0x0010` | 10 | all |
| [PARAM_GET](#param_get) | `0x0011` | 2 | all |
| [PARAM_SAVE](#param_save) | `0x0012` | 0 | all |
| [PARAM_RESTORE](#param_restore) | `0x0013` | 0 | all |
| [GYRO_SELECT](#gyro_select) | `0x0020` | 1 | DETUMBLE, SUN_SAFE, NOMINAL_POINTING, SAFE |
| [WHEEL_ENABLE](#wheel_enable) | `0x0021` | 2 | DETUMBLE, SUN_SAFE, NOMINAL_POINTING, SAFE |
| [SET_TARGET_NADIR](#set_target_nadir) | `0x0022` | 0 | SUN_SAFE, NOMINAL_POINTING |
| [SET_TARGET_INERTIAL](#set_target_inertial) | `0x0023` | 16 | SUN_SAFE, NOMINAL_POINTING |
| [ORBIT_UPDATE](#orbit_update) | `0x0024` | 56 | all |
| [TLM_SET_PERIOD](#tlm_set_period) | `0x0030` | 4 | all |
| [SEQ_CLEAR](#seq_clear) | `0x0040` | 0 | all |
| [SEQ_APPEND](#seq_append) | `0x0041` | 40 | all |
| [SEQ_START](#seq_start) | `0x0042` | 0 | DETUMBLE, SUN_SAFE, NOMINAL_POINTING |
| [SEQ_ABORT](#seq_abort) | `0x0043` | 0 | all |

### NOOP

Does nothing; verifies the command path end to end.

No arguments.

### SET_MODE

Request a mode transition. The mode manager guards still apply.

| Offset | Argument | Type | Unit | Min | Max | Description |
|---|---|---|---|---|---|---|
| 0 | `mode` | u8 |  | 1 | 4 | Target mode (enum [Mode](#mode)) |

### CLEAR_FAULTS

Clear latched fault flags and re-arm their monitors.

| Offset | Argument | Type | Unit | Min | Max | Description |
|---|---|---|---|---|---|---|
| 0 | `mask` | u32 |  |  |  | Bits to clear (bit flags [FaultId](#faultid)) |

### PARAM_SET

Set one parameter. The value is range-checked against the parameter table.

| Offset | Argument | Type | Unit | Min | Max | Description |
|---|---|---|---|---|---|---|
| 0 | `param_id` | u16 |  |  |  | Parameter identifier |
| 2 | `value` | f64 |  | -1e+12 | 1e+12 | New value |

### PARAM_GET

Request a PARAM_VALUE packet.

| Offset | Argument | Type | Unit | Min | Max | Description |
|---|---|---|---|---|---|---|
| 0 | `param_id` | u16 |  |  |  | Parameter identifier |

### PARAM_SAVE

Save the live parameter table to non-volatile memory (CRC protected).

No arguments.

### PARAM_RESTORE

Replace the live parameter table with the image in non-volatile memory.

No arguments.

### GYRO_SELECT

Select the gyro unit used for control and estimation.

| Offset | Argument | Type | Unit | Min | Max | Description |
|---|---|---|---|---|---|---|
| 0 | `unit` | u8 |  | 0 | 1 | 0 = A, 1 = B |

### WHEEL_ENABLE

Include or exclude a wheel from torque allocation.

| Offset | Argument | Type | Unit | Min | Max | Description |
|---|---|---|---|---|---|---|
| 0 | `wheel` | u8 |  | 0 | 3 | Wheel index |
| 1 | `enable` | u8 |  | 0 | 1 | 1 to enable |

### SET_TARGET_NADIR

Point body +Z at nadir with body +X along the velocity direction.

No arguments.

### SET_TARGET_INERTIAL

Hold an inertial attitude.

| Offset | Argument | Type | Unit | Min | Max | Description |
|---|---|---|---|---|---|---|
| 0 | `q` | f32[4] |  | -1 | 1 | Target attitude, body to inertial (w, x, y, z) |

### ORBIT_UPDATE

Upload an orbit state vector for the on-board propagator.

| Offset | Argument | Type | Unit | Min | Max | Description |
|---|---|---|---|---|---|---|
| 0 | `epoch_s` | f64 | s | 0 | 1e+09 | Mission elapsed time of the state |
| 8 | `r_eci_m` | f64[3] | m | -1e+08 | 1e+08 | Inertial position |
| 32 | `v_eci_mps` | f64[3] | m/s | -12000 | 12000 | Inertial velocity |

### TLM_SET_PERIOD

Change the downlink period of a periodic packet.

| Offset | Argument | Type | Unit | Min | Max | Description |
|---|---|---|---|---|---|---|
| 0 | `apid` | u16 |  | 0 | 2047 | Packet APID |
| 2 | `period_ds` | u16 | 0.1 s | 1 | 6000 | New period in telemetry cycles |

### SEQ_CLEAR

Abort and erase the stored command sequence.

No arguments.

### SEQ_APPEND

Append one time-tagged command to the stored sequence.

| Offset | Argument | Type | Unit | Min | Max | Description |
|---|---|---|---|---|---|---|
| 0 | `time_type` | u8 |  | 0 | 1 | Relative to the previous entry or absolute MET (enum [SeqTimeType](#seqtimetype)) |
| 1 | `time_ms` | u32 | ms |  |  | Delay or absolute mission elapsed time |
| 5 | `opcode` | u16 |  |  |  | Opcode of the stored command |
| 7 | `arg_len` | u8 |  | 0 | 32 | Number of valid bytes in args |
| 8 | `args` | u8[32] |  |  |  | Serialized arguments of the stored command |

### SEQ_START

Start executing the stored sequence from its first entry.

No arguments.

### SEQ_ABORT

Stop the running sequence; entries stay loaded.

No arguments.

## 4. Events

Events are downlinked in `EVENT` packets as an identifier plus up to four 32-bit arguments.
The text below is rendered on the ground; no strings exist on board.

| Event | ID | Severity | Arguments | Ground text |
|---|---|---|---|---|
| BOOT | `0x0001` | INFO | reset_cause, boot_count | `Boot #{1}, reset cause {0}` |
| MODE_CHANGE | `0x0002` | INFO | from (Mode), to (Mode), reason (ModeChangeReason) | `Mode {0} -> {1} (reason {2})` |
| MODE_REJECTED | `0x0003` | WARNING | from (Mode), to (Mode), reason (ModeChangeReason) | `Mode request {0} -> {1} rejected (reason {2})` |
| CMD_REJECTED | `0x0010` | WARNING | opcode, reason (AckReason) | `Command 0x{0:04X} rejected: {1}` |
| PARAM_CHANGED | `0x0011` | INFO | param_id | `Parameter {0} changed` |
| PARAM_IMAGE_SAVED | `0x0012` | INFO | crc | `Parameter image saved, CRC 0x{0:08X}` |
| PARAM_IMAGE_LOADED | `0x0013` | INFO | crc | `Parameter image loaded, CRC 0x{0:08X}` |
| PARAM_IMAGE_INVALID | `0x0014` | ERROR | error | `Parameter image invalid (error {0}); using defaults` |
| TASK_OVERRUN | `0x0020` | WARNING | task (TaskId), exec_us, budget_us | `Task {0} ran {1} us (budget {2} us)` |
| FRAME_OVERRUN | `0x0021` | ERROR | tick, elapsed_us | `Tick {0} overran: {1} us` |
| WATCHDOG_STARVED | `0x0022` | CRITICAL | rate_group, age_ms | `Rate group {0} silent for {1} ms; watchdog not serviced` |
| MONITOR_TRIPPED | `0x0030` | WARNING | monitor (MonitorId), fault (FaultId), value (f32) | `Monitor {0} tripped (fault {1}, value {2:.4g})` |
| FAULT_RESPONSE | `0x0031` | ERROR | fault (FaultId), response (FdirResponse) | `Fault {0}: response {1}` |
| FAULTS_CLEARED | `0x0032` | INFO | mask | `Faults cleared, mask 0x{0:08X}` |
| GYRO_SWITCHED | `0x0040` | WARNING | from, to | `Gyro switched {0} -> {1}` |
| WHEEL_DISABLED | `0x0041` | WARNING | wheel | `Wheel {0} removed from allocation` |
| WHEEL_ENABLED | `0x0042` | INFO | wheel | `Wheel {0} added to allocation` |
| ESTIMATOR_INITIALIZED | `0x0043` | INFO | source | `Attitude estimator initialised (source {0}: 0 TRIAD, 1 star tracker)` |
| ESTIMATOR_RESET | `0x0044` | WARNING |  | `Attitude estimator reset` |
| DETUMBLE_COMPLETE | `0x0045` | INFO | rate_mdps | `Detumble complete, rate {0} mdeg/s` |
| SEQ_STARTED | `0x0050` | INFO | count | `Sequence started, {0} entries` |
| SEQ_DISPATCHED | `0x0051` | INFO | index, opcode | `Sequence entry {0}: opcode 0x{1:04X}` |
| SEQ_COMPLETE | `0x0052` | INFO | count | `Sequence complete, {0} entries` |
| SEQ_ABORTED | `0x0053` | WARNING | index | `Sequence aborted at entry {0}` |

## 5. Parameters

Set with `PARAM_SET`, read with `PARAM_GET`, persisted with `PARAM_SAVE`.

| ID | Parameter | Type | Default | Min | Max | Unit | Description |
|---|---|---|---|---|---|---|---|
| 0 | `bdot_gain` | f32 | 200000 | 0 | 1e+07 | A.m2.s/T | B-dot gain |
| 1 | `detumble_exit_rate_dps` | f32 | 0.4 | 0.05 | 5 | deg/s | Body rate below which detumble is considered complete |
| 2 | `detumble_exit_hold_s` | f32 | 120 | 1 | 3600 | s | Time the rate must stay below the exit threshold |
| 3 | `sun_bandwidth_rps` | f32 | 0.05 | 0.001 | 1 | rad/s | Sun-pointing closed-loop natural frequency |
| 4 | `sun_damping` | f32 | 1 | 0.1 | 5 |  | Sun-pointing damping ratio |
| 5 | `point_bandwidth_rps` | f32 | 0.2 | 0.001 | 2 | rad/s | Pointing closed-loop natural frequency |
| 6 | `point_damping` | f32 | 0.9 | 0.1 | 5 |  | Pointing damping ratio |
| 7 | `dump_enable` | u32 | 1 | 0 | 1 |  | 1 enables magnetorquer momentum dumping |
| 8 | `dump_gain` | f32 | 0.002 | 0 | 1 | 1/s | Momentum dumping gain |
| 9 | `wheel_bias_rps` | f32 | 100 | 0 | 400 | rad/s | Null-space wheel speed bias that keeps wheels away from zero crossings |
| 10 | `wheel_null_gain` | f32 | 0.02 | 0 | 1 | 1/s | Null-space speed regulation gain |
| 11 | `st_enable` | u32 | 1 | 0 | 1 |  | 1 lets the estimator use star tracker measurements |
| 12 | `mekf_sigma_arw` | f32 | 6e-05 | 1e-08 | 0.01 | rad/sqrt(s) | Gyro angle random walk assumed by the MEKF |
| 13 | `mekf_sigma_rrw` | f32 | 2e-07 | 1e-10 | 0.001 | rad/s^1.5 | Gyro rate random walk assumed by the MEKF |
| 14 | `mekf_sigma_st_arcsec` | f32 | 40 | 1 | 3600 | arcsec | Star tracker noise assumed by the MEKF (per axis) |
| 15 | `mekf_sigma_mag_deg` | f32 | 3 | 0.1 | 30 | deg | Magnetometer direction noise assumed by the MEKF |
| 16 | `mekf_sigma_sun_deg` | f32 | 4 | 0.1 | 30 | deg | Sun sensor direction noise assumed by the MEKF |
| 17 | `igrf_degree` | u32 | 2 | 1 | 3 |  | Truncation degree of the on-board geomagnetic field model |
| 18 | `fdir_enable` | u32 | 1 | 0 | 1 |  | 1 enables autonomous fault responses (monitors always run) |
| 19 | `gyro_jump_limit_dps` | f32 | 0.5 | 0.01 | 100 | deg/s | Largest credible gyro change between 100 Hz samples |
| 20 | `gyro_disagree_limit_dps` | f32 | 0.3 | 0.01 | 100 | deg/s | Largest credible difference between the two gyros (low-passed) |
| 21 | `wheel_residual_limit_rps` | f32 | 15 | 1 | 500 | rad/s | Wheel speed observer residual limit |
| 22 | `att_err_limit_deg` | f32 | 20 | 1 | 180 | deg | Attitude error limit in NOMINAL_POINTING |
| 23 | `rate_limit_dps` | f32 | 6 | 0.5 | 100 | deg/s | Body rate limit in wheel-controlled modes |
| 24 | `wheel_momentum_limit_nms` | f32 | 0.025 | 0.001 | 1 | N.m.s | Per-wheel momentum warning limit |
| 25 | `tlm_budget_bps` | u32 | 9600 | 1200 | 4000000 | bit/s | Downlink budget enforced by the telemetry scheduler |
| 26 | `epoch_gmst_rad` | f32 | 1.744 | -6.2832 | 6.2832 | rad | Greenwich sidereal angle at mission elapsed time zero |
| 27 | `epoch_sun_lon_rad` | f32 | 3.1241 | -6.2832 | 6.2832 | rad | Ecliptic longitude of the sun at mission elapsed time zero |
| 28 | `slew_rate_limit_dps` | f32 | 1 | 0.05 | 10 | deg/s | Slew rate limit in wheel-controlled modes |
| 29 | `point_integral_gain` | f32 | 0.002 | 0 | 0.1 | 1/s^3 | Pointing integral gain (0 disables integral action) |

## 6. Enumerations

### Mode

| Value | Name |
|---|---|
| 0 | BOOT |
| 1 | DETUMBLE |
| 2 | SUN_SAFE |
| 3 | NOMINAL_POINTING |
| 4 | SAFE |

### ModeChangeReason

| Value | Name |
|---|---|
| 0 | COMMAND |
| 1 | AUTONOMOUS |
| 2 | FDIR |

### ResetCause

| Value | Name |
|---|---|
| 0 | POWER_ON |
| 1 | WATCHDOG |

### AckStage

| Value | Name |
|---|---|
| 0 | ACCEPTED |
| 1 | REJECTED |
| 2 | COMPLETED |
| 3 | FAILED |

### AckReason

| Value | Name |
|---|---|
| 0 | OK |
| 1 | TRUNCATED |
| 2 | CRC_MISMATCH |
| 3 | BAD_HEADER |
| 4 | UNKNOWN_APID |
| 5 | UNKNOWN_OPCODE |
| 6 | BAD_LENGTH |
| 7 | ARG_OUT_OF_RANGE |
| 8 | WRONG_MODE |
| 9 | QUEUE_FULL |
| 10 | EXEC_FAILED |
| 11 | GUARD_FAILED |

### PointingTarget

| Value | Name |
|---|---|
| 0 | NADIR |
| 1 | INERTIAL |

### SeqState

| Value | Name |
|---|---|
| 0 | IDLE |
| 1 | RUNNING |

### SeqTimeType

| Value | Name |
|---|---|
| 0 | RELATIVE |
| 1 | ABSOLUTE |

### FaultId

| Value | Name |
|---|---|
| 0 | GYRO_A_FAULT |
| 1 | GYRO_B_FAULT |
| 2 | GYRO_BOTH_FAILED |
| 3 | GYRO_DISAGREE |
| 4 | MAG_STALE |
| 5 | WHEEL_0_FAULT |
| 6 | WHEEL_1_FAULT |
| 7 | WHEEL_2_FAULT |
| 8 | WHEEL_3_FAULT |
| 9 | ATTITUDE_ERROR |
| 10 | BODY_RATE_HIGH |
| 11 | WHEEL_MOMENTUM_HIGH |
| 12 | PARAM_IMAGE_INVALID |

### MonitorId

| Value | Name |
|---|---|
| 0 | GYRO_A_STALE |
| 1 | GYRO_A_FROZEN |
| 2 | GYRO_A_JUMP |
| 3 | GYRO_B_STALE |
| 4 | GYRO_B_FROZEN |
| 5 | GYRO_B_JUMP |
| 6 | GYRO_DISAGREE |
| 7 | MAG_STALE |
| 8 | WHEEL_0_RESIDUAL |
| 9 | WHEEL_1_RESIDUAL |
| 10 | WHEEL_2_RESIDUAL |
| 11 | WHEEL_3_RESIDUAL |
| 12 | ATTITUDE_ERROR |
| 13 | BODY_RATE |
| 14 | WHEEL_MOMENTUM |

### FdirResponse

| Value | Name |
|---|---|
| 0 | FLAG_ONLY |
| 1 | SWITCH_GYRO |
| 2 | DISABLE_WHEEL |
| 3 | ENTER_SAFE |

### AdcsFlag

| Value | Name |
|---|---|
| 0 | STAR_TRACKER_VALID |
| 1 | SUN_VALID |
| 2 | MAG_VALID |
| 3 | ESTIMATOR_INITIALIZED |
| 4 | ESTIMATOR_CONVERGED |
| 5 | GYRO_VALID |
| 6 | TARGET_INERTIAL |
| 7 | MOMENTUM_DUMP_ACTIVE |
| 8 | WHEEL_TORQUE_SATURATED |

### TaskId

| Value | Name |
|---|---|
| 0 | GYRO_ACQUIRE |
| 1 | ATTITUDE_PROPAGATE |
| 2 | UPLINK_POLL |
| 3 | SENSOR_ACQUIRE |
| 4 | EPHEMERIS |
| 5 | ATTITUDE_UPDATE |
| 6 | FDIR |
| 7 | COMMAND_EXEC |
| 8 | MODE_MANAGER |
| 9 | CONTROL |
| 10 | TELEMETRY |
| 11 | HOUSEKEEPING |
