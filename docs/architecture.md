# Architecture

This document describes how the flight software is put together and why. The
interface (packets, commands, events, parameters) is in the generated
[ICD](ICD.md); what has been verified and how is in
[verification.md](verification.md); measured numbers are in
[results.md](results.md).

## 1. Component view

```mermaid
flowchart TB
    subgraph ground["Ground segment (Python)"]
        tool["smallsat-ground<br/>monitor · send · record · plot · report"]
    end

    subgraph fsw["Flight software — C++20, no heap after init, no exceptions, no RTTI"]
        direction TB
        app["app::FlightSoftware<br/>12 tasks, command handlers, telemetry producers"]
        subgraph framework["Framework libraries"]
            direction LR
            sched["sched<br/>cyclic executive"]
            bus["bus<br/>typed pub/sub"]
            comms["comms<br/>COBS · space packets<br/>validation chain<br/>TM scheduler · sequencer"]
            mode["mode<br/>transition table"]
            fdir["fdir<br/>monitors · responses<br/>software watchdog"]
            params["params<br/>typed table + NVM image"]
            core["core<br/>containers · CRC · math<br/>clock · event log"]
        end
        gnc["gnc<br/>B-dot · TRIAD · MEKF · sun pointing<br/>quaternion feedback · wheel allocation<br/>momentum dumping · orbit/sun/field models"]
        hal["hal<br/>device interfaces"]
    end

    subgraph platform["Platform bindings"]
        direction LR
        posix["platform/posix<br/>steady clock · periodic timer · UDP link"]
        simdev["sil/sim_devices<br/>simulated drivers + fault injection"]
    end

    plant["sim::Plant<br/>rigid body · 4 wheels · 3 torquers<br/>orbit · IGRF · sun/eclipse · sensor models"]
    dict[["dictionary/smallsat.yaml"]]

    dict -. "generates C++ headers" .-> fsw
    dict -. "generates dictionary_gen.py" .-> ground
    dict -. "generates" .-> icd["docs/ICD.md"]

    tool <-- "CCSDS packets, COBS framed<br/>UDP (fsw_rt) or log file (sil_run)" --> comms
    app --> framework
    app --> gnc
    app --> hal
    hal --- simdev
    comms --- posix
    simdev --- plant
```

Dependency rule: arrows point down. `core` depends on nothing but the C++
standard library (the freestanding-friendly part of it plus `<cmath>`);
framework libraries depend on `core` and on the generated dictionary; `gnc`
depends on `core` only; `app` is the only place where everything meets. The
plant simulator and the SIL harness are ordinary C++ and are never linked into
a flight library.

| Library | Responsibility | Notes |
|---|---|---|
| `fsw/core` | `StaticVector`, `RingBuffer`, lock-free `SpscQueue`, `BlockPool`, CRC-16/CRC-32, `Clock`, `Vec3`/`Quat`/`Matrix`, `EventLog`, `Result<T>`, big-endian `ByteWriter`/`ByteReader` | mostly header-only and `constexpr` |
| `fsw/bus` | compile-time topic registry, latest-value slots with generation counters and staleness, bounded queues | header-only |
| `fsw/sched` | cyclic executive, rate groups, execution-time statistics, deadline monitor | |
| `fsw/comms` | COBS, CCSDS space packets, telecommand validation chain, telemetry scheduler, stored command sequencer, `Link` | |
| `fsw/params` | typed parameter table generated from the dictionary, CRC-protected image | |
| `fsw/fdir` | monitor table, fault-to-response table, latched faults, software watchdog | |
| `fsw/mode` | mode transition table with guards, entry/exit actions | |
| `fsw/hal` | abstract devices: gyro, magnetometer, sun sensor, star tracker, wheel, torquer, watchdog timer, NVM | interfaces only |
| `fsw/gnc` | estimation, control, guidance and environment models | no dependency on the framework |
| `fsw/app` | the ADCS application: tasks, bus topics, command handlers, telemetry | |
| `fsw/platform/posix` | monotonic clock, absolute-deadline periodic timer, UDP link | the only code allowed to block |

## 2. Flight-code rules and how they are enforced

| Rule | Enforcement |
|---|---|
| No exceptions, no RTTI | every flight library is compiled with `-fno-exceptions -fno-rtti`; `rules.no_heap_exceptions_rtti_stdio_symbols` runs `nm -u` on the built libraries and fails on any reference to `__cxa_throw`, `__dynamic_cast`, type-info symbols, ... |
| No heap after initialisation | SIL and real-time executables link `sil/alloc_guard.cpp`, which replaces global `operator new`; after the `init_complete` latch any allocation inside a flight frame aborts the process. In addition the `nm` check proves that the flight libraries contain no reference to `operator new`, `malloc`, ... at all: they do not allocate during initialisation either. |
| Warnings are errors | `-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror` on every flight library (GCC 16, Apple clang 21 and LLVM clang 23 locally) |
| No recursion | clang-tidy `misc-no-recursion` on the flight libraries |
| Bounded loops | every loop iterates over a fixed-capacity container or has an explicit bound (for example `OrbitPropagator::kMaxStepsPerCall`, `kCommandsPerCycle`, `kUplinkBytesPerTick`) |
| No blocking calls in tasks | HAL calls are non-blocking by contract; the only blocking code is `platform/posix` and it is called by the runner, not by tasks |
| No iostream / stdio | same `nm` check (`printf`, `std::cout`, `fopen`, ...) |
| Explicit endianness, no struct casting | all serialization goes through `ByteWriter`/`ByteReader` (big-endian, bounds-checked); `cppcoreguidelines-pro-type-reinterpret-cast` is enabled, and the two casts required by the sockets API are individually annotated |
| Errors as values | `Result<T>` / `Status`, both `[[nodiscard]]` |
| Units | in names (`rate_rps`, `time_us`, `dipole_am2`, `budget_us`) |

## 3. Scheduling: rate groups and timeline

One base tick of 10 ms. Three rate groups are derived from it by integer
division; the phase offsets put the 10 Hz and 1 Hz groups on different ticks
so that their execution times never add up.

| Rate group | Runs on ticks | Tasks, in execution order | Budget per task |
|---|---|---|---|
| 100 Hz | every tick | `gyro_acquire`, `attitude_propagate`, `uplink_poll` | 300 µs |
| 10 Hz | `tick % 10 == 1` | `sensor_acquire`, `ephemeris`, `attitude_update`, `fdir`, `command_exec`, `mode_manager`, `control`, `telemetry` | 800 µs |
| 1 Hz | `tick % 100 == 5` | `housekeeping` | 800 µs |

Worst-case tick by construction: 3 × 300 + 8 × 800 = 7300 µs of budget in a
10 000 µs tick.

```mermaid
gantt
    title One second of base ticks (first 12 shown): which rate groups run on which tick
    dateFormat x
    axisFormat %L ms
    section 100 Hz
    gyro · propagate · uplink :a0, 0, 2
    gyro · propagate · uplink :a1, 10, 12
    gyro · propagate · uplink :a2, 20, 22
    gyro · propagate · uplink :a3, 30, 32
    gyro · propagate · uplink :a4, 40, 42
    gyro · propagate · uplink :a5, 50, 52
    gyro · propagate · uplink :a6, 60, 62
    gyro · propagate · uplink :a7, 70, 72
    gyro · propagate · uplink :a8, 80, 82
    gyro · propagate · uplink :a9, 90, 92
    gyro · propagate · uplink :a10, 100, 102
    gyro · propagate · uplink :a11, 110, 112
    section 10 Hz
    sensors → ephemeris → MEKF update → FDIR → commands → mode → control → telemetry :b1, 12, 18
    sensors → … → telemetry :b2, 112, 118
    section 1 Hz
    housekeeping :c1, 52, 54
```

Within the 10 Hz group the order is the data flow: sensors are read before
estimation, FDIR runs before the mode manager and the mode manager before
control, so a fault detected in a cycle changes the actuator commands of that
same cycle.

Deadline monitoring: each task run is timed through the `Clock` interface. A
run longer than its budget raises `TASK_OVERRUN`; a tick longer than 10 ms
raises `FRAME_OVERRUN` and the runner skips the missed ticks
(`CyclicExecutive::skip_ticks`) so that rate groups stay phase-locked to time
instead of running late for ever. Overrun events are throttled (first, then
every 100th).

The executive never sleeps and never reads a system clock. A *runner* calls
`run_frame()`:

- `sil::Harness` sets a `SimClock` and calls it in a loop (deterministic,
  about 14 000 × real time);
- `apps/fsw_rt` calls it from `posix::PeriodicTimer`, which sleeps to absolute
  deadlines (`clock_nanosleep(TIMER_ABSTIME)` on Linux, `mach_wait_until` on
  macOS) and reports missed periods.

## 4. Data flow through the bus

A topic is a message *type*. The set of topics is the template parameter pack
of `Bus<...>`, so publishing or reading an unregistered type does not compile,
lookup is free, and the storage is inside the bus object. Topics have
latest-value semantics (slot + generation counter + publish timestamp) unless
they opt into a bounded queue.

```mermaid
flowchart LR
    gyro_acquire -- "GyroData (100 Hz)" --> attitude_propagate
    sensor_acquire -- "MagData · SunData<br/>StarTrackerData · WheelData" --> attitude_update
    ephemeris -- "EphemerisData" --> attitude_update
    attitude_propagate -. "MEKF state" .-> attitude_update
    attitude_update -- "AttitudeData" --> control
    ephemeris -- "EphemerisData" --> control
    sensor_acquire -- "MagData · SunData · WheelData" --> control
    control -- "ControlData" --> fdir
    gyro_acquire -- "gyro health" --> fdir
    fdir -- "ModeRequest (queue, depth 4)" --> mode_manager
    mode_manager -- "mode" --> control
    control -- "ControlData" --> telemetry
    attitude_update -- "AttitudeData" --> telemetry
    control ==> actuators[(wheels · torquers)]
```

Why latest-value by default: a 10 Hz consumer of a 100 Hz topic wants the
newest sample, not a backlog; nothing can overflow and no task can block
another. `Subscription<M>` gives a task "is there a new sample, and how many
did I miss". Queued topics are for messages where every instance matters
(`ModeRequest`).

The bus is not synchronized: under the cyclic executive every task runs to
completion on one thread. Data that crosses a thread boundary uses
`SpscQueue` (the `LoopbackLink` is built on it and is tested with real threads
under ThreadSanitizer).

## 5. Telecommand path and validation chain

```mermaid
flowchart LR
    link["Link::receive<br/>(64 bytes/tick max)"] --> cobs["COBS deframer<br/>drops malformed/oversized frames"]
    cobs --> s1{"frame size"}
    s1 -- ok --> s2{"CRC-16"}
    s2 -- ok --> s3{"header:<br/>version · type · APID · length"}
    s3 -- ok --> s4{"opcode known"}
    s4 -- ok --> s5{"argument length"}
    s5 -- ok --> s6{"argument ranges<br/>(dictionary, NaN rejected)"}
    s6 -- ok --> s7{"allowed in<br/>current mode"}
    s7 -- ok --> q["command queue (8)"]
    q --> exec["command_exec (10 Hz)<br/>generated dispatch → handler"]
    s1 & s2 & s3 & s4 & s5 & s6 & s7 -- reject --> nack["CMD_ACK REJECTED + reason<br/>CMD_REJECTED event"]
    q -- accepted --> ack1["CMD_ACK ACCEPTED"]
    exec --> ack2["CMD_ACK COMPLETED<br/>or FAILED + reason"]
    seq["stored sequence<br/>(time-tagged entries)"] -- "enters at 'opcode known'" --> s4
```

- The chain is an array of stage functions (`comms/command_validator.cpp`);
  the first stage that fails determines the reason code.
- Nothing from a packet is trusted before its CRC has passed: a CRC reject
  reports opcode `0xFFFF`.
- The argument decoders, range checks and the opcode table are generated from
  the dictionary. `dict::dispatch()` calls `handler.on(const cmd::X&)`; the
  application must provide one overload per command or it does not compile.
- Stored commands re-enter the chain at the opcode stage when they are
  released, so the mode check uses the mode *at release time*. A stored
  command that fails validation aborts the sequence.
- Two-stage acknowledgement: `ACCEPTED`/`REJECTED` from validation,
  `COMPLETED`/`FAILED` from execution (for example a mode-manager guard).

## 6. Telemetry path

Periodic packets are sampled when they are *sent*, so a packet delayed by the
link budget still carries current data. Asynchronous packets (acknowledgements,
events, parameter replies) are copied into `BlockPool` blocks and queued.
Each 10 Hz cycle a token bucket is refilled with `tlm_budget_bps / 80` bytes
and packets go out in strict priority order until one does not fit. The event
log is drained into `EVENT` packets only while enough asynchronous slots stay
free for acknowledgements.

## 7. Mode state machine

```mermaid
stateDiagram-v2
    [*] --> BOOT
    BOOT --> DETUMBLE: auto — 5 s elapsed, magnetometer valid, clean reset
    BOOT --> SAFE: auto — reset cause is not power-on
    DETUMBLE --> SUN_SAFE: auto — rate below threshold for hold time, gyro and 3 wheels available
    DETUMBLE --> SUN_SAFE: command — gyro and 3 wheels available
    DETUMBLE --> SAFE: command / FDIR
    SUN_SAFE --> NOMINAL_POINTING: command — estimator converged, gyro and 3 wheels available
    SUN_SAFE --> DETUMBLE: command
    SUN_SAFE --> SAFE: command / FDIR
    NOMINAL_POINTING --> SUN_SAFE: command
    NOMINAL_POINTING --> DETUMBLE: command
    NOMINAL_POINTING --> SAFE: command / FDIR
    SAFE --> DETUMBLE: command — no SAFE-causing fault latched
    SAFE --> SUN_SAFE: command — no SAFE-causing fault latched
```

The diagram is the table `kModeTransitions` in `fsw/mode/mode_manager.hpp`:
13 rows of (from, to, allowed triggers, guard). Anything not in the table
cannot happen. Ground commands, FDIR requests and autonomous progress all go
through the same table. SAFE has no autonomous exit. The unit test
`ModeManager.ExhaustiveRequestMatrix` checks all 5 × 5 × 3 requests, with all
guards passing and with all guards failing, against an independently written
expectation.

| Mode | Sensors used | Actuators | Control law |
|---|---|---|---|
| BOOT | — | none | — |
| DETUMBLE | magnetometer | torquers | B-dot |
| SUN_SAFE | sun sensors, gyro | wheels, torquers (dumping) | sun-pointing PD on the sun vector; rate damping in eclipse |
| NOMINAL_POINTING | star tracker, magnetometer, sun sensors, gyro (MEKF) | wheels, torquers (dumping) | quaternion feedback PID with rate limit and gyroscopic feed-forward |
| SAFE | magnetometer | torquers | B-dot (needs no gyro, no wheels, no estimator, no orbit knowledge) |

## 8. FDIR

Detection and recovery are two tables (`fsw/fdir/fdir.hpp`).

**Monitor table** (detection): each monitor is a check with a persistence
counter; a tripped monitor raises one fault. Persistence is counted in
evaluations of that monitor.

| Monitor | Kind | Rate | Persistence | Raises fault |
|---|---|---|---|---|
| `GYRO_x_STALE` | stale (sample counter stops) | 100 Hz | 10 (0.1 s) | `GYRO_x_FAULT` |
| `GYRO_x_FROZEN` | limit on consecutive identical samples (> 20) | 100 Hz | 1 | `GYRO_x_FAULT` |
| `GYRO_x_JUMP` | rate of change of the rate magnitude (> `gyro_jump_limit_dps` per sample) | 100 Hz | 3 | `GYRO_x_FAULT` |
| `GYRO_DISAGREE` | limit on low-passed difference between units | 100 Hz | 100 (1 s) | `GYRO_DISAGREE` |
| `MAG_STALE` | stale | 10 Hz | 20 (2 s) | `MAG_STALE` |
| `WHEEL_n_RESIDUAL` | limit on speed-observer residual | 10 Hz | 5 (0.5 s) | `WHEEL_n_FAULT` |
| `ATTITUDE_ERROR` | limit, armed 600 s after entering NOMINAL_POINTING | 10 Hz | 600 (60 s) | `ATTITUDE_ERROR` |
| `BODY_RATE` | limit, wheel-controlled modes only | 10 Hz | 50 (5 s) | `BODY_RATE_HIGH` |
| `WHEEL_MOMENTUM` | limit on per-wheel momentum | 10 Hz | 100 (10 s) | `WHEEL_MOMENTUM_HIGH` |

**Response table** (recovery): each fault has exactly one response.

| Fault | Response |
|---|---|
| `GYRO_A_FAULT`, `GYRO_B_FAULT` | `SWITCH_GYRO`: mark the unit unhealthy; if it was selected, select the other one and re-open the MEKF bias and attitude uncertainty; if the other one is unhealthy too, raise `GYRO_BOTH_FAILED` |
| `GYRO_BOTH_FAILED` | `ENTER_SAFE` |
| `WHEEL_n_FAULT` | `DISABLE_WHEEL`: remove the wheel from the allocation (pseudo-inverse is recomputed) |
| `ATTITUDE_ERROR`, `BODY_RATE_HIGH` | `ENTER_SAFE` |
| `GYRO_DISAGREE`, `MAG_STALE`, `WHEEL_MOMENTUM_HIGH`, `PARAM_IMAGE_INVALID` | `FLAG_ONLY` (telemetry flag and event) |

Faults latch: they stay set in `HK_SYSTEM.faults_latched` until the ground
sends `CLEAR_FAULTS`, and a response runs once per latch. Faults whose
response is `ENTER_SAFE` also block leaving SAFE while latched (the mask is
derived from the response table at compile time). The parameter `fdir_enable`
turns responses off while leaving detection, latching and events on.

**Software watchdog**: every rate group checks in when it completes; at the
end of each tick the watchdog services the hardware timer only if every group
checked in within its window (50 ms, 300 ms, 3 s). A hung task, a starved rate
group and a stuck scheduler therefore all end in a hardware reset. After a
reset whose cause is not power-on, BOOT goes to SAFE.

## 9. Dictionary as single source of truth

`dictionary/smallsat.yaml` defines telemetry packets, commands (with argument
ranges and the modes in which each is allowed), events (with ground-side
format strings), parameters (type, default, range) and every enumeration.
`tools/dictgen/generate.py` runs at build time and emits:

| Output | Used by |
|---|---|
| `<build>/generated/fsw/dict/{enums,telemetry,commands,events,params}.hpp` | flight code: structs with big-endian `encode`/`decode`, range checks, opcode table, `dispatch()`, typed event emitters, typed parameter handles |
| `<build>/generated/fsw/dict/reflect.hpp` | tests, SIL harness, tools: field visitors and name tables (never flight code) |
| `ground/smallsat_ground/dictionary_gen.py` | ground tool |
| `docs/ICD.md` | people |

The CRC-32 of the YAML file is compiled into the flight software, reported in
`HK_SYSTEM.dict_crc`, stored in the parameter image (an image from a different
dictionary is refused) and checked by the ground dashboard.

## 10. Simulation and SIL

`sim::Plant` integrates the truth with RK4 at 100 Hz: rigid body with four
wheels (friction, torque and speed saturation, seizure) and three torquers,
two-body + J2 orbit, IGRF-13 field to degree 3, sun with cylindrical eclipse,
gravity-gradient, residual-dipole and aerodynamic torques, and sensor models
(two gyros with angle random walk, rate random walk, turn-on bias and
misalignment; magnetometer with bias, scale error and noise; six cosine sun
sensors; star tracker with anisotropic noise and rate/sun/Earth exclusion;
wheel tachometers).

The truth deliberately differs from what the flight software assumes:

| Quantity | Flight software | Truth |
|---|---|---|
| Inertia | diag(0.13, 0.10, 0.05) kg·m² | full matrix with products of inertia, diagonal 4 % off |
| Geomagnetic field | IGRF-13 truncated to degree 2 | degree 3 |
| Orbit at boot | compiled-in state vector | offset by 1.8 km and 1.6 m/s |
| Residual dipole, aerodynamic torque, wheel friction | not modelled | 0.01 A·m², flat-plate drag, viscous + Coulomb |
| Sensors | ideal models | biases, scale factors, misalignments, noise |

`sil::Harness` runs one process, one thread, in lockstep: set the simulated
clock, run one flight frame, step the plant with the commands that frame
produced, drain the downlink, check assertions. Scenario files (`scenarios/`)
script commands, fault injections and assertions. Because nothing depends on
wall-clock time or thread scheduling, a seed reproduces a run bit for bit.

## 11. Design rationale (short form)

- **Cyclic executive, not RTOS tasks.** For a single-core ADCS computer with
  three harmonic rates the cyclic executive gives determinism for free: no
  preemption, so no priority inversion, no locks, no data races between tasks,
  and the worst-case tick is a sum. It is also what makes bit-exact SIL
  replay possible. The cost is that one slow task delays everything behind it,
  which is why every task has a budget, a deadline monitor and a watchdog. The
  framework does not prevent a preemptive design later: the bus has a clear
  place for locking, and cross-thread data already goes through `SpscQueue`.
- **Pub/sub bus, not direct calls.** Tasks do not hold references to each
  other; each reads the topics it needs. That keeps `gnc` free of framework
  dependencies, makes the data flow explicit (section 4), and lets tests
  drive one component with hand-made messages.
- **No heap.** Allocation failure and fragmentation are failure modes that
  cannot be tested exhaustively; fixed-capacity containers turn "out of
  memory" into an explicit, local, testable error at a known place.
- **Generated serialization.** Hand-written packet code on two sides of a link
  drifts apart; one dictionary and a cross-language test cannot.
- **Tables for modes and FDIR.** A reviewer can read the complete behaviour in
  one screen, and tests can enumerate it.
- **How this compares with NASA cFS and F Prime.** cFS composes separately
  loaded apps over a software bus with message IDs resolved at run time, on an
  OS abstraction layer with preemptive tasks; F Prime generates typed
  component ports and wires them in a topology, with active components that
  own threads and queues. This project is deliberately smaller: one process,
  one thread, compile-time topics, and no dynamic loading. It borrows the
  ideas that matter at this scale: rate groups and a dictionary-driven
  command/telemetry/event/parameter interface (F Prime), a software bus and
  table-driven limit checking with stored command sequences (cFS LC/SC), and
  CCSDS packets end to end.
