# smallsat-flight-software

![Ground monitor during a live session](docs/img/dashboard.svg)

Spacecraft flight software and an attitude determination and control system (ADCS) in C++20, written to
embedded flight-code rules: no heap, no exceptions, no RTTI, deterministic 100 / 10 / 1 Hz cyclic scheduling.
It runs a multiplicative EKF with 4-wheel control and FDIR, speaks CCSDS telemetry and commands, and is
verified in a lockstep software-in-the-loop simulator with fault injection. One YAML dictionary generates the
C++ packet code, the Python ground tool and the ICD.

## Results

| | Result |
|---|---|
| Nadir pointing error, 99.73rd percentile over two orbits | **0.0285 deg** |
| Detumble from 10 deg/s to below 0.5 deg/s (magnetorquers only) | 0.63 orbits |
| Wheel seizure: exclude the wheel and reallocate to three | **0.8 s**, back below 0.1 deg after 111 s |
| Heap allocations in flight code over 62 h of simulated flight | **0** |
| SIL speed | about **14 000x** real time |
| Tests | **164 / 164** ctest entries pass; 3 fuzz targets x 10M executions, no findings |

## Run it

Needs CMake 3.25+, Ninja, a C++20 compiler and [uv](https://docs.astral.sh/uv/).

```sh
cmake --preset release
cmake --build --preset release
ctest --preset release                                       # unit tests, 15 SIL scenarios, fuzz regression
build/release/apps/fsw_rt                                    # live flight software + plant over UDP
uv run --project ground smallsat-ground monitor              # dashboard (second terminal)
```

## More

- [Full write-up](docs/details.md): flight-code rules, dictionary, SIL, quality gates, references
- [Architecture](docs/architecture.md), [verification matrix](docs/verification.md), [ICD](docs/ICD.md), [results](docs/results.md)

## License

MIT, see [LICENSE](LICENSE).
