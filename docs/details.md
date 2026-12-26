# smallsat-flight-software

A C++20 flight software framework written to embedded flight-code rules (no
heap, no exceptions, no RTTI, deterministic cyclic scheduling), running a
small-satellite attitude determination and control application, with CCSDS
telemetry and commanding, FDIR, a deterministic software-in-the-loop simulator
with fault injection, and a dictionary-driven Python ground tool.

```mermaid
flowchart LR
    dict[["dictionary.yaml<br/>packets · commands · events · parameters"]]

    subgraph ground["Ground tool (Python)"]
        tool["monitor · send · record · plot"]
    end

    subgraph fsw["Flight software (C++20: no heap, no exceptions, -Werror)"]
        direction TB
        comms["comms: COBS · CCSDS space packets · 7-stage command validation<br/>telemetry scheduler with byte budget · stored sequences"]
        exec["sched: cyclic executive, 100 / 10 / 1 Hz rate groups, deadline monitor"]
        bus(["bus: typed publish/subscribe, compile-time topic registry"])
        modefdir["mode: table-driven manager · fdir: monitor table, fault responses, watchdog"]
        gnc["gnc: B-dot · TRIAD · MEKF with gyro bias · sun pointing<br/>quaternion feedback · 4-wheel allocation · momentum dumping"]
        hal["hal: gyro ×2 · magnetometer · sun sensors · star tracker · wheels ×4 · torquers ×3"]
        comms --- bus
        exec --- bus
        modefdir --- bus
        gnc --- bus
        gnc --- hal
    end

    subgraph sim["Plant simulator + SIL harness"]
        plant["rigid body · wheels · torquers · orbit (J2) · IGRF · sun/eclipse<br/>sensor models · scripted fault injection"]
    end

    dict -. generates .-> comms
    dict -. generates .-> tool
    tool <-- "telemetry / commands<br/>UDP or recorded log" --> comms
    hal <-- "lockstep, seeded,<br/>about 14 000x real time" --> plant
```

![Ground monitor during a live session with fsw_rt](img/dashboard.svg)

*The ground tool's live monitor, captured from a real session
(`tools/demo_dashboard.sh`): the flight software running against the plant on
the wall clock, commanded over UDP through detumble, sun-safe and into nadir
pointing, then told to take wheel 3 out of the allocation. Rows marked
`[sim]` are simulator truth, not flight telemetry.*

## Measured results

Everything below is produced by code in this repository; the commands are in
[Reproducing](#reproducing-every-number-and-figure) and the full tables are in
[docs/results.md](results.md) (generated). Closed-loop numbers come from
the flight software flying the plant simulator in the SIL, one seed per
scenario.

| | Result |
|---|---|
| Detumble from a 10 deg/s tip-off to below 0.5 deg/s (magnetorquers only) | **3593 s = 0.63 orbits** |
| Nadir pointing error, 99.73rd percentile over two orbits (star tracker + gyro MEKF, 4 wheels) | **0.0285 deg (102 arcsec)** |
| MEKF attitude error, 99.73rd percentile | **0.0191 deg (69 arcsec)** |
| Same pointing without a star tracker (magnetometer + sun sensors) | 9.6 deg with the default degree-2 on-board field model; 1.33 deg with a degree-3 model |
| Net wheel momentum over 10 orbits | stays below **0.35 mN·m·s** with magnetic dumping; grows to 3.08 mN·m·s without |
| Gyro dropout / stuck-at / noise burst: time to select the redundant gyro | **0.1 s / 0.3 s / 0.1 s**, mode unchanged, pointing stays within 0.13 deg |
| Wheel seizure: time to exclude the wheel and reallocate to three | **0.8 s**; 7.1 deg transient, back below 0.1 deg after 111 s, then same accuracy as before |
| Loss of both gyros: time to SAFE | 0.3 s |
| Heap allocations in flight code over 62 h of simulated flight (22.5 million frames) | **0** (during initialisation and after) |
| SIL speed | about **14 000x real time** (median of the long scenarios; 10 orbits in 4.2 s) |
| Determinism | identical telemetry hash across runs and across processes (19.5 MB stream) |
| Tests | **164 ctest entries pass**: 139 unit tests, 15 SIL scenarios (195 assertions) plus 4 SIL checks (determinism x2, zero-heap, timing), 3 fuzz regressions, 1 link-symbol rule check, 2 Python entries (26 pytest cases, generated files in sync) |
| Sanitizers | 161 / 161 under ASan + UBSan; lock-free queue tests under TSan |
| Fuzzing (libFuzzer + ASan + UBSan) | 3 targets x 10 million executions, no findings in flight code |
| Line coverage of the flight libraries | 93.65 % |
| Static analysis | clang-tidy clean on all 19 flight source files (bugprone, cert, performance, no-recursion, ...) |
| Flight software footprint (64-bit host build) | 78 kB code and constants, 12.3 kB of RAM in one statically sized object |
| CPU use at the 100 Hz base rate (host) | 0.37 µs mean per tick of 10 000 µs available; no frame overrun in 1.5 million profiled ticks (see note) |

## Build and run

Needs CMake 3.25+, Ninja, a C++20 compiler and [uv](https://docs.astral.sh/uv/)
(runs the code generator and the ground tool; it creates a project-local
virtual environment on first use). Built and tested here with Apple clang 21,
LLVM clang 23 and GCC 16 on macOS (arm64).

```sh
cmake --preset release
cmake --build --preset release
ctest --preset release          # unit tests, 15 SIL scenarios, fuzz regression, Python tests
```

Live session (two terminals):

```sh
build/release/apps/fsw_rt                                   # flight software + plant on the wall clock, UDP
uv run --project ground smallsat-ground monitor             # live dashboard
uv run --project ground smallsat-ground send SET_MODE mode=Mode.SAFE     # in a third terminal
```

Run one scenario and look at its telemetry:

```sh
build/release/apps/sil_run scenarios/06_wheel_seizure.scn --record seizure.tlm
uv run --project ground smallsat-ground decode seizure.tlm --packet EVENT
uv run --project ground smallsat-ground monitor --replay seizure.tlm --speed 200
```

## What is in here

| Path | Contents |
|---|---|
| `dictionary/smallsat.yaml` | single source of truth: 8 telemetry packets, 17 commands, 24 events, 30 parameters, enumerations |
| `tools/dictgen/` | generator: YAML to C++ headers, Python module and [docs/ICD.md](ICD.md) |
| `fsw/core` `bus` `sched` `comms` `params` `fdir` `mode` `hal` | the framework (flight-code rules apply) |
| `fsw/gnc`, `fsw/app` | ADCS algorithms and the application that wires everything into 12 tasks |
| `fsw/platform/posix` | monotonic clock, absolute-deadline timer, UDP link |
| `sim/` | plant: dynamics, environment, sensors (ordinary C++) |
| `sil/` | lockstep harness, scenario language, simulated drivers with fault injection, heap guard |
| `scenarios/` | 15 scenario files: timeline of commands, faults and assertions |
| `apps/` | `sil_run` (scenario player), `fsw_rt` (real-time executable), `fsw_footprint` |
| `ground/` | `smallsat-ground`: codec, dashboard, command sender, plots, report |
| `tests/`, `fuzz/` | unit tests, cross-language test tool, fuzz targets |
| `docs/` | [architecture](architecture.md), [verification matrix](verification.md), [ICD](ICD.md), [results](results.md) |

About 6 000 lines of flight C++, 2 800 of simulator, harness and executables,
3 700 of C++ tests and fuzz targets, 3 000 of Python (generator, ground tool
and its tests).

### Flight-code rules, and what enforces them

- `-fno-exceptions -fno-rtti -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror`
  on every flight library, with GCC and clang.
- **No heap.** A ctest step runs `nm -u` over the built flight libraries and
  fails on any reference to `operator new`, `malloc`, `__cxa_throw`,
  `__dynamic_cast`, `printf`, `std::cout`, ... In the Release build here the
  complete list of external symbols the flight libraries need is `memcpy`,
  `bzero`, `atan2`, `sincos`, the stack protector, and in the POSIX platform
  layer the socket and clock calls. On top of that, the SIL and real-time executables replace global
  `operator new` and abort on any allocation made inside a flight frame after
  the `init_complete` latch; a death test proves the guard fires.
- No recursion (clang-tidy `misc-no-recursion`), bounded loops, errors as
  `[[nodiscard]] Result<T>`, big-endian serialization through a bounds-checked
  cursor (no struct casting), units in names.

### Dictionary as single source of truth

One YAML file defines everything that crosses the link. The generator emits
C++ structs with `encode`/`decode`, range checks, the opcode table and a
`dispatch()` that will not compile unless the application handles every
command; typed event emitters; typed parameter handles; the Python module the
ground tool decodes with; and the ICD. A cross-language test encodes every
packet in C++ and decodes it in Python, and encodes every command in Python
and runs it through the C++ validation chain. The dictionary's CRC is compiled
into the flight software, downlinked, and checked by the dashboard.

### Software-in-the-loop

One process, one thread, lockstep, seeded. A scenario is a text file:

```
at 1200  cmd SET_MODE mode=Mode.NOMINAL_POINTING
at 4000  fault wheel2 seize
measure  detected after 4000 first fault.WHEEL_2_FAULT == 1
measure  recovered after 4000 first point_err_deg < 0.1 hold 120
from 5000 to end expect point_err_deg < 0.1
at end   expect measure.detected < 4002
```

The harness plays the ground too: it decodes everything that comes down, so a
scenario can assert on acknowledgement reason codes and event counts as well
as on plant truth.

## Key plots

All figures are drawn by the ground tool from telemetry it decoded out of SIL
recordings (`smallsat-ground plot`).

![Detumble](img/detumble.png)

![Pointing and estimation error](img/pointing.png)

![Momentum with and without dumping](img/momentum.png)

![Wheel seizure](img/wheel_seizure.png)

![Gyro failover](img/gyro_failover.png)

## Quality gates

| Gate | Command | Result on this machine |
|---|---|---|
| Unit + SIL + fuzz regression + Python | `ctest --preset release` | 164 / 164 |
| Same, built with GCC 16 | `CXX=g++-16 cmake -S . -B build/gcc -G Ninja && cmake --build build/gcc && ctest --test-dir build/gcc -LE python` | 162 / 162 |
| ASan + UBSan | `cmake --preset asan && cmake --build --preset asan && ctest --preset asan` | 161 / 161 (the heap-guard checks and link-symbol rule run in the non-sanitizer builds) |
| TSan (lock-free queue, loopback link) | `cmake --preset tsan && cmake --build --preset tsan && ctest --preset tsan` | 3 / 3 |
| libFuzzer + ASan + UBSan | `CXX=/opt/homebrew/opt/llvm/bin/clang++ tools/run_fuzzers.sh 10000000` | uplink stream, command packet and COBS targets: 10 000 000 executions each, no crash |
| clang-tidy on the flight libraries | `tools/run_clang_tidy.sh` | clean (LLVM 23.1.5) |
| clang-format | `tools/format.sh --check` | clean (pinned 18.1.8) |
| Coverage | `tools/coverage.sh` | 93.65 % lines, 94.71 % functions of `fsw/` |
| Python lint | `uv run --project ground ruff check ground tools` | clean |

The one thing the fuzzer found was in the fuzz harness itself (a
float-to-unsigned conversion of a negative value in its checksum, caught by
UBSan after 9 064 executions); it was fixed and the runs above are after the
fix. Coverage gaps are the POSIX platform layer (only `fsw_rt` uses it, and
ctest does not run `fsw_rt`) and defensive branches.

`.github/workflows/ci.yml` runs the same gates on Ubuntu (GCC and clang) and
macOS. **It has not been executed**: this repository has not been pushed yet.

## Reproducing every number and figure

```sh
ctest --preset release                                      # writes build/release/sil/*.json and *.tlm
uv run --project ground smallsat-ground report              # regenerates docs/results.md
uv run --project ground smallsat-ground plot                # regenerates docs/img/*.png
tools/demo_dashboard.sh                                     # regenerates docs/img/dashboard.svg (live session, about 2 min)
tools/coverage.sh                                           # coverage figure
CXX=/opt/homebrew/opt/llvm/bin/clang++ tools/run_fuzzers.sh # fuzzing figures (needs a clang with libFuzzer)
```

Closed-loop numbers are bit-reproducible on the same binary (that is what the
determinism tests check). They can differ in the last digits between compilers
because floating-point contraction differs. The seven main closed-loop
scenarios (1, 2, 3, 5, 6, 7b, 13) also pass with seeds 1 to 6
(`sil_run <scenario> --seed N`); ctest runs one seed each.

## References

- CCSDS 133.0-B-2, *Space Packet Protocol*, 2020.
- S. Cheshire and M. Baker, "Consistent Overhead Byte Stuffing", *IEEE/ACM Transactions on Networking*, 7(2), 1999.
- F. L. Markley and J. L. Crassidis, *Fundamentals of Spacecraft Attitude Determination and Control*, Springer, 2014.
- J. R. Wertz (ed.), *Spacecraft Attitude Determination and Control*, Kluwer, 1978.
- E. J. Lefferts, F. L. Markley and M. D. Shuster, "Kalman Filtering for Spacecraft Attitude Estimation", *Journal of Guidance, Control, and Dynamics*, 5(5), 1982.
- H. D. Black, "A Passive System for Determining the Attitude of a Satellite", *AIAA Journal*, 2(7), 1964 (TRIAD).
- A. C. Stickler and K. T. Alfriend, "Elementary Magnetic Attitude Control System", *Journal of Spacecraft and Rockets*, 13(5), 1976 (B-dot).
- G. Avanzini and F. Giulietti, "Magnetic Detumbling of a Rigid Spacecraft", *Journal of Guidance, Control, and Dynamics*, 35(4), 2012.
- B. Wie, *Space Vehicle Dynamics and Control*, AIAA, 2008 (quaternion feedback).
- D. A. Vallado, *Fundamentals of Astrodynamics and Applications*, Microcosm, 2013.
- P. Alken et al., "International Geomagnetic Reference Field: the thirteenth generation", *Earth, Planets and Space*, 73:49, 2021.
- D. Blackman and S. Vigna, "Scrambled Linear Pseudorandom Number Generators", *ACM Transactions on Mathematical Software*, 47(4), 2021 (xoshiro256**).
- NASA core Flight System (cFS) and NASA/JPL F Prime: public documentation, used for the comparison in [docs/architecture.md](architecture.md).

## License

MIT, see [LICENSE](../LICENSE).
