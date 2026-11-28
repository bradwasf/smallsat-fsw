# Verification matrix

Each row is a requirement-like claim made by this project and the test that
proves it. Test names are ctest names (`ctest --preset release -R <name>`);
`unit.X.Y` is GoogleTest case `X.Y`, `sil.N` plays `scenarios/N.scn`.
Measured values are in [results.md](results.md).

## Framework core

| # | Claim | Proven by |
|---|---|---|
| C1 | Fixed-capacity vector, ring buffer and block pool report exhaustion as errors and never write out of bounds | `unit.StaticVector.*`, `unit.RingBuffer.*`, `unit.BlockPool.*` (also run under ASan/UBSan) |
| C2 | The block pool rejects double release and foreign handles | `unit.BlockPool.RejectsDoubleReleaseAndBadHandle` |
| C3 | The SPSC queue delivers every item once, in order, untorn, between two real threads | `unit.SpscQueueThreads.EveryItemArrivesOnceInOrder`, `unit.SpscQueueThreads.MultiWordPayloadIsNeverTorn`, `unit.LoopbackLinkThreads.*` under ThreadSanitizer (`ctest --preset tsan`) |
| C4 | CRC-16/CCITT-FALSE and CRC-32 match the published check values, work incrementally and at compile time, and detect every single-bit error | `unit.Crc.*` |
| C5 | Serialization is big-endian, bounds-checked and never reads or writes past a buffer | `unit.ByteIo.*` |
| C6 | Math library: quaternion convention, rotation composition, matrix inverse, exp/log maps; identities hold at compile time | `unit.Vec3.*`, `unit.Mat3.*`, `unit.Quat.*`, `static_assert`s in `tests/unit/test_math.cpp` |
| C7 | Events are recorded as (id, severity, time, 4 arguments) with no formatting; on overflow the earliest events are kept and drops are counted | `unit.EventLog.*` |
| C8 | Simulated and wall clocks are interchangeable behind `Clock` | every SIL scenario (simulated clock), `sil.timing_profile` (host clock for execution timing), `fsw_rt` |

## Bus

| # | Claim | Proven by |
|---|---|---|
| B1 | Publishing or reading an unregistered topic, or using the wrong delivery semantics, does not compile | `static_assert`s on the `CanPublish` / `CanSend` concepts in `tests/unit/test_bus.cpp` |
| B2 | Latest-value semantics with generation counters; subscribers see each sample once and learn how many they missed | `unit.Bus.LatestValueAndGeneration`, `unit.Bus.SubscriptionSeesEachSampleOnceAndCountsMisses` |
| B3 | Staleness queries (never published, or older than a limit) | `unit.Bus.StalenessQueries` |
| B4 | Queued topics are FIFO, bounded, and count drops | `unit.Bus.QueuedTopicIsFifoBoundedAndCountsDrops` |

## Scheduler

| # | Claim | Proven by |
|---|---|---|
| S1 | Rate groups run at the derived rates, in a fixed order, independent of registration order across groups | `unit.CyclicExecutive.RateGroupsRunAtDerivedRatesInDeterministicOrder` |
| S2 | Identical inputs give identical execution traces | `unit.CyclicExecutive.SameInputsGiveIdenticalTraces` |
| S3 | Per-task min/mean/max execution time and overrun counts | `unit.CyclicExecutive.ExecutionTimeStatistics`, `sil.timing_profile` |
| S4 | A task exceeding its budget raises `TASK_OVERRUN`; a tick exceeding the base period raises `FRAME_OVERRUN`; reports are throttled | `unit.CyclicExecutive.DeadlineMonitorRaisesTaskOverrunEvent`, `unit.CyclicExecutive.FrameOverrunIsDetectedAndReportIsThrottled`, `sil.09_overrun_watchdog` |
| S5 | The software watchdog services the hardware timer only while every rate group checks in | `unit.SoftwareWatchdog.*` |
| S6 | An injected 35 ms task overrun raises both deadline events, skips exactly the missed ticks and does not reset; an injected 3 s hang resets the software, which reboots into SAFE with reset cause WATCHDOG | `sil.09_overrun_watchdog` |
| S7 | The twelve application tasks fit their budgets on the host with margin | `sil.timing_profile` (measured, reported in results.md, not asserted) |

## Dictionary and code generation

| # | Claim | Proven by |
|---|---|---|
| D1 | Every generated telemetry packet and command round-trips, `kSize` equals the encoded size, and a truncated buffer is reported | `unit.Dictionary.EveryTelemetryPacketRoundTrips`, `unit.Dictionary.EveryCommandRoundTripsAndIsInTheTable` |
| D2 | C++ encodes, Python decodes: every telemetry packet, every field, bit for bit | `python.ground_tests` (`test_xlang.py::test_cpp_encodes_python_decodes`) |
| D3 | Python encodes, C++ validates and decodes: every command passes the flight validation chain and decodes to the same arguments | `python.ground_tests` (`test_xlang.py::test_python_encodes_cpp_validates_and_decodes`) |
| D4 | Generated range checks follow the dictionary and reject NaN | `unit.Dictionary.RangeChecksFollowTheDictionary`, `unit.CommandValidator.NanAndInfinityArgumentsAreOutOfRange` |
| D5 | The Python module and the ICD in the source tree match the dictionary | `python.dictionary_up_to_date`, `test_codec.py::test_generated_module_matches_the_dictionary_file` |
| D6 | Flight software and ground agree on the dictionary version at run time | `test_sil_log.py::test_dictionary_crc_reported_by_flight_software_matches_the_ground` |
| D7 | Every event format string renders | `test_codec.py::test_every_format_string_renders` |

## Parameters

| # | Claim | Proven by |
|---|---|---|
| P1 | Typed access; reading a parameter as the wrong type does not compile | typed handles `ParamF32` / `ParamU32` (by construction), `unit.ParamTable.StartsWithDictionaryDefaults` |
| P2 | Setting validates id, range, NaN and integrality; a failed set leaves the table unchanged | `unit.ParamTable.SetValidatesRangeTypeAndId`, `unit.ParamTable.EveryParameterAcceptsItsLimitsAndRejectsBeyond`, `sil.08_command_rejection` |
| P3 | The saved image round-trips and every single-bit corruption of it is rejected without touching the live table | `unit.ParamTable.ImageRoundTrip`, `unit.ParamTable.CorruptedImageIsRejectedForEverySingleBitFlip` |
| P4 | Parameters survive a power cycle; a corrupted image is detected at boot, defaults are used and a fault is flagged | `sil.12_parameter_persistence` |

## Communications

| # | Claim | Proven by |
|---|---|---|
| T1 | Primary header bit layout per CCSDS 133.0-B-2 | `unit.SpacePacket.PrimaryHeaderBitLayout`, `test_codec.py::test_command_packet_layout` (independent Python implementation, same bytes) |
| T2 | Telemetry packets carry a timestamp and a CRC; any single-bit error is detected | `unit.SpacePacket.TelemetryRoundTripWithTimestamp`, `unit.SpacePacket.TelemetryParseRejectsCorruption`, `test_codec.py::test_parse_rejects_every_single_bit_error` |
| T3 | COBS matches published vectors, round-trips all lengths 0..600 including 254-byte blocks, and rejects malformed input | `unit.Cobs.*`, `test_codec.py::test_cobs_*`, `fuzz.fuzz_cobs` |
| T4 | The deframer reassembles split frames, drops malformed and oversized frames, and resynchronises | `unit.CobsDeframer.*`, `fuzz.fuzz_cobs` |
| T5 | Each validation stage rejects with its own reason; nothing from a packet with a bad CRC is echoed | `unit.CommandValidator.EachStageRejectsWithItsOwnReason` |
| T6 | Corrupted, wrong-APID, unknown, wrong-length, out-of-range and wrong-mode commands are rejected end to end with the right reason in `CMD_ACK`, and nothing is executed | `sil.08_command_rejection`, `test_sil_log.py::test_acknowledgements_tell_the_story_of_the_scenario` |
| T7 | The mode permission table matches the dictionary for every command in every mode | `unit.CommandValidator.ModeTableMatchesDictionaryForEveryCommandAndMode` |
| T8 | The uplink path survives arbitrary bytes, and everything it accepts satisfies the dictionary | `fuzz.fuzz_uplink_stream`, `fuzz.fuzz_command_packet` (seeded regression in ctest, under ASan/UBSan in the `asan` preset; coverage-guided with libFuzzer via `tools/run_fuzzers.sh`) |
| T9 | Telemetry scheduler: per-packet periods, strict priority, asynchronous before periodic | `unit.TelemetryScheduler.PeriodicPacketsFollowTheirPeriods`, `unit.TelemetryScheduler.PriorityOrderAndAsyncBeforePeriodic` |
| T10 | The byte budget is never exceeded; low priority absorbs the shortfall but is not starved; queued acknowledgements are delayed, never lost | `unit.TelemetryScheduler.ByteBudgetDefersLowPriorityAndNeverExceedsRate`, `unit.TelemetryScheduler.AsyncQueueIsBoundedAndPacketsSurviveDeferral` |
| T11 | Per-APID sequence counts are gapless in a real downlink | `test_sil_log.py::test_sequence_counts_are_gapless_per_apid` |
| T12 | Every downlinked byte of a SIL run decodes on the ground | `test_sil_log.py::test_every_downlinked_byte_decodes`; every SIL scenario also fails if the harness decoder rejects a frame |
| T13 | Stored sequences: relative and absolute time tags, upload/start/abort, self-control forbidden, re-validation at release | `unit.CommandSequencer.*`, `sil.11_stored_sequence` |

## FDIR and modes

| # | Claim | Proven by |
|---|---|---|
| F1 | Limit, stale and rate-of-change monitors trip only after full persistence; NaN counts as a violation | `unit.Fdir.LimitMonitorNeedsFullPersistence`, `unit.Fdir.ValueExactlyAtLimitDoesNotTripAndNanDoes`, `unit.Fdir.StaleMonitorTripsWhenGenerationStopsAdvancing`, `unit.Fdir.RateOfChangeMonitorIgnoresSlowChangesAndFirstSample` |
| F2 | Faults latch; a response runs once per latch and again only after a ground clear | `unit.Fdir.FaultLatchesResponseRunsOnceAndActiveFollowsTheMonitor` |
| F3 | Every fault has exactly one response; the monitor table is indexed by monitor id | `unit.FdirTables.*` |
| F4 | Detection keeps working with responses disabled | `unit.Fdir.DisabledMonitorResetsAndDisabledResponsesStillLatch` |
| M1 | Only the transitions in the table can happen: all 75 (from, to, trigger) requests, with guards passing and failing | `unit.ModeManager.ExhaustiveRequestMatrix` |
| M2 | Autonomous transitions and guard conditions | `unit.ModeManager.AutonomousTransitions`, `unit.ModeManager.GuardDetails` |
| M3 | Entry/exit actions run, events are raised, rejected requests have no side effects | `unit.ModeManager.EntryExitActionsEventsAndTimeInMode` |
| M4 | SAFE is sticky: no autonomous exit, and no commanded exit while the causing fault is latched | `sil.07a_gyro_loss_safe`, `unit.ModeManager.GuardDetails` |

## Flight-code rules

| # | Claim | Proven by |
|---|---|---|
| R1 | The flight libraries reference no heap, exception, RTTI or stdio symbol | `rules.no_heap_exceptions_rtti_stdio_symbols` |
| R2 | A full SIL scenario (1.5 million frames) runs with zero heap allocations in flight code, during initialisation and after | `sil.zero_heap_after_init`; every SIL scenario aborts on the first violation |
| R3 | The allocation guard really aborts | `unit.AllocGuard.CountsBeforeLatchAndAbortsAfter` (death test) |
| R4 | Warnings are errors with GCC and clang | the build itself (`fsw_flight_rules`) |
| R5 | No recursion; static-analysis clean | `tools/run_clang_tidy.sh` (`misc-no-recursion`, bugprone, cert, performance and others) |
| R6 | No undefined behaviour or memory errors under the whole test suite | `ctest --preset asan` |

## GNC algorithms

| # | Claim | Proven by |
|---|---|---|
| G1 | The geomagnetic model equals the gradient of an independently coded potential at degrees 1 to 3, equals the closed-form dipole at degree 1, and is finite at the poles | `unit.Geomag.*` |
| G2 | The orbit propagator conserves energy and reproduces the analytic J2 node rate within 3 %; per-call work is bounded | `unit.Orbit.*` |
| G3 | Nadir reference axes and rate | `unit.Guidance.NadirReferenceAxesAndRate` |
| G4 | TRIAD recovers the attitude and rejects near-parallel vectors | `unit.Triad.*` |
| G5 | The MEKF converges attitude and gyro bias, is consistent with its covariance, keeps the covariance symmetric positive, gates outliers, and leaves the unobservable axis alone | `unit.Mekf.*` |
| G6 | Wheel allocation delivers the requested torque with 4 wheels and with any 3; saturation preserves direction; the null-space bias produces no body torque | `unit.WheelAllocator.*`, `unit.Spacecraft.PyramidGeometry` |
| G7 | B-dot does negative work; momentum dumping opposes wheel momentum; sun pointing and quaternion feedback push in the right direction; integral action removes a constant disturbance without wind-up | `unit.Bdot.*`, `unit.MomentumDump.*`, `unit.SunPointing.*`, `unit.PointingController.*` |
| G8 | The wheel observer flags a seized wheel and not a healthy or saturated one | `unit.WheelObserver.*` |
| G9 | Gyro manager derives freshness, frozen-output and disagreement signals and never switches on its own | `unit.GyroManager.*` |

## Mission scenarios (closed loop, flight software against the plant)

| # | Scenario from the brief | Proven by | Pass criteria in the scenario file |
|---|---|---|---|
| 1 | Detumble from 10 deg/s to under 0.5 deg/s | `sil.01_detumble` | rate below 0.5 deg/s held 300 s within 12 000 s; autonomous hand-over to SUN_SAFE; no faults |
| 2 | Sun acquisition | `sil.02_sun_acquisition` | sun within 10 deg of the array normal held 60 s within 3000 s; estimator converged |
| 3 | Nominal pointing, real 3-sigma pointing and MEKF error | `sil.03_nominal_pointing` | true pointing error below 0.1 deg and estimation error below 0.05 deg for two orbits; 99.73rd percentiles below 0.05 / 0.02 deg |
| 3b | (extra) pointing without star tracker | `sil.03b_coarse_pointing` | below 15 deg with the degree-2 field model, below 2 deg with degree 3 |
| 4 | Wheel momentum bounded over 10 orbits with dumping | `sil.04_momentum_management` | net wheel momentum below 2 mN·m·s and wheel speed below 300 rad/s for 10 orbits, pointing below 0.1 deg |
| 4b | (control case) dumping disabled | `sil.04b_momentum_no_dumping` | momentum exceeds the 2 mN·m·s bound that scenario 4 holds |
| 5 | Gyro failure switches to the redundant gyro without leaving the mode | `sil.05_gyro_failover` | dropout, stuck-at and noise burst each: unit B selected within 1 s, fault latched, mode unchanged, pointing below 0.2 deg throughout |
| 6 | Wheel seizure detected, allocation reconfigures to three wheels, pointing maintained | `sil.06_wheel_seizure` | fault latched and wheel excluded within 2 s; pointing back below 0.1 deg within 300 s and held; mode unchanged |
| 7 | Loss of both gyros or persistent attitude error drives SAFE | `sil.07a_gyro_loss_safe`, `sil.07b_attitude_error_safe` | SAFE within 1 s of losing the second gyro; SAFE 60 s after the attitude error exceeds its limit; rates bounded in SAFE; ground recovery works |
| 8 | Corrupted, unknown, out-of-range and wrong-mode commands rejected with the right reason | `sil.08_command_rejection` | 42 assertions on reason codes, counters and absence of side effects |
| 9 | Injected task overrun raises the deadline event; watchdog behaves as designed | `sil.09_overrun_watchdog` | see S6 |
| 10 | Bit-exact determinism | `sil.10_determinism_in_process`, `sil.10_determinism_across_processes` | identical telemetry and truth hashes for three runs in one process and for two separate processes; a different seed gives a different hash |
| 11 | (Tier 3) stored command sequence | `sil.11_stored_sequence` | relative and absolute entries released on time; sequence aborts on a command invalid in the current mode |
| 12 | (extra) parameter persistence | `sil.12_parameter_persistence` | see P4 |
| 13 | (extra) star tracker outage and recovery | `sil.13_star_tracker_outage` | estimate back below 0.05 deg within 10 s of the tracker returning |

## Not verified

Stated plainly so that nothing above is read as more than it is:

- No hardware in the loop and no target processor: timing and footprint are
  host measurements; there is no worst-case execution time analysis and stack
  depth is not measured.
- The GitHub Actions workflow has not been executed (the repository has not
  been pushed); the same commands were run locally on macOS with Apple clang
  21, LLVM clang 23 and GCC 16.
- clang-tidy was run locally with LLVM 23; the workflow pins 18.1.8 on Linux,
  which was not run.
- The plant shares the orbit, gravity and geomagnetic *code* with the flight
  software (they differ in truncation degree and initial state), so an error
  common to both would not show up in closed loop. The geomagnetic and orbit
  code is checked against independent references in `unit.Geomag.*` and
  `unit.Orbit.*`.
- One seed per scenario in ctest. Scenarios 1, 2, 3, 5, 6, 7b and 13 were
  additionally run by hand with seeds 1 to 6 (`sil_run <scenario> --seed N`,
  42 runs, all pass); there is no Monte Carlo campaign.
