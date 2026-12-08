# rebot-teleop / rebot-armd 1.6.7 release notes

[中文](release_notes_1.6.7.zh-CN.md)

`rebot-armd` for the Seeed reCamera (SG2002), shipped in the `rebot-teleop` package. Follows 1.6.6.

Released 2026-12-08. Tag `v1.6.7` on the commit that adds these notes; the release binaries were built from `7597280c` (the notes commit changes only these two files).

Hardware results are from the SO-ARM101 (Feetech) only. The B601-DM (Damiao) was not available and was **not tested on this release**. Unless a line says "measured on the SO-ARM101", results are host, mock or simulation results.

## Assets

| File | What it is |
|---|---|
| `rebot-teleop_1.6.7_riscv64.deb` | The reCamera package (`armd`, `rebot-vision`, vision models, RobStride and FashionStar kits). Install with `opkg install` or from the reCamera console. |
| `armd-1.6.7-riscv64-musl` | The `armd` binary alone. |
| `rebot-vision-1.6.7-riscv64` | The vision binary alone. |
| `SHA256SUMS` | Checksums of the files above. |

SDK: `rebot-companion` `main` at `2eae981`, bundled in the deb under `/usr/share/rebot-teleop/python` (see "SDK").

SHA256SUMS:

```
5241cb259decfb7153de32f8b6ab66a76f81576e12483fbe88274e17f89d517c  armd-1.6.7-riscv64-musl
f441b5e090dcd3f7a527f0eb1b84043e88b588c5d37d45de74b1712e9be37027  rebot-teleop_1.6.7_riscv64.deb
ef025654063292c0f6ef3f00ec700966fdfbc3ec6f190fccf5122f2cd5bed343  rebot-vision-1.6.7-riscv64
```

## What's New

### SO-ARM101 (Feetech): SAFE-HOLD and torque-off fixes

These changes are specific to the Feetech driver unless a line says otherwise.

- **SAFE-HOLD keeps live servo feedback.** In 1.6.6, a SAFE-HOLD entered after scheduled releases did not stage a bus schedule slot, so the hold loop made no feedback reads and no hold writes; feedback froze and the operator release always returned `stale_feedback`. The hold loop now stages a schedule each tick (cadence odd, odd, even; a hold write about every 60 ms). The SAFE-HOLD reason is published in the observation as a fault code with static repair text.
- **Operator release at verified rest, then clean exit.** `safe_hold_release` at a verified rest pose turns torque off, and armd exits without latching an E-stop, so a service restart works without a servo power cycle. This exit path is generic code (not Feetech-specific).
- **Park torque-off refusal at rest is a typed refusal.** When the rest-pose gate refuses a park torque-off before any bus write (`TORQUE_OFF_WOULD_DROP`), armd stays armed, reports the vetoing axis and quantity, and retries. In 1.6.6 this path escalated to a SAFE-HOLD with the executor frozen. This path is generic code.
- **Startup servo survey.** The survey intake is bounded, there is no same-survey retry, and a failed round resets the streak. A reply older than `REPLY_LIFETIME` = 100 ms is rejected, and reusing the same request key within that window is forbidden. 100 ms is the assumption chosen from a measured 13.6 ms reply time (7x margin). Assumption and residual risk (a stale position sample after a whole-SoC stall longer than 100 ms) are documented in `docs/control_safety_contract.md`.
- **Recovered-bus SAFE-HOLD release.** A `startup_energized` SAFE-HOLD with all axes proven OFF and two full feedback rounds can be released by the operator, so a survey that lost replies no longer needs a power cut.
- **Idle writer stall.** A writer stall while idle and untorqued re-proves torque-off with a bounded read-only probe (Feetech only; probe waits are sliced at 2 ms) instead of entering an energized SAFE-HOLD.
- **New diagnostic `torque_unproven`** for a startup survey that did not complete.

### Torque shadow and enable diagnostics

- Torque shadow (still not authoritative): parity contract change so that a send counts only with in-attempt proof, otherwise the interval is marked unverifiable (PR4a); deferred resumable shadow storage with capture-only stop-class taps (PR4a-2 steps 1 and 2).
- `ENABLE_FAILED` observability: the observation lists all latched faults (a `WatchdogTimeout` latched under `ENABLE_FAILED` is now visible), the supervisor torque flag is reconciled after a confirmed protective Off, and enable expiry counters are in the details.
- Cockpit/diagnostics: `rt-probe` measurement feature and endpoint exist only in probe builds, not in the release deb.

### External tool I/O (electronic sucker): included in source, disabled at runtime

- The off-RT tool I/O core and the electronic-sucker kit from contributor PRs #2 and #3 are merged into the source tree.
- Contributor PRs #4 (cockpit dual-zone suction panel), #5 (sequence `ToolIo` step) and #6 (suction TCP pivot calibration and measurement capabilities) are also merged. With tool I/O disabled: the cockpit panel shows `disabled_in_release`; saving or running a sequence that contains a `ToolIo` step is refused before any motion (`UNSUPPORTED`); suction calibration and measurement capabilities are not advertised.
- **In this release a configured tool adapter is not started.** armd starts normally and logs one warning; `GET` tool I/O reports reason `disabled_in_release`; tool commands are refused with `disabled_in_release`. The tool capability and observation fields report unavailable.
- Reason: code review found 6 blockers and several important issues in the dispatch path (authority checked before a mutex wait). Full enablement follows a dispatch-authority redesign planned for 1.6.8. Fixes already made are kept in the source (WS release escape hatch auth, per-zone release state, link-loss holding state, rest-evidence freshness, start-velocity handling).

### Other changes

- reCamera kit: Wi-Fi power saving (`wlan0` power_save) is turned off on a managed station connection and checked after association.
- Servo identification: stale received data is refused in the capture completeness audit, and the fit uses the command time recorded before submission.
- Workspace: the fixed sweep budget reports a cap that matches the allowance.
- Simulation: the folded pose is held again when torque is disabled near it.
- Tools: `feetech-bench` subcommands for read lengths and latency, broadcast and goal-torque probes, FIFO and EEPROM timing, and sync-read chunk recording (bench tool, not used by armd at runtime).
- Docs: grasp `measurement_ref` and its refusal codes; FashionStar admission status.

### Internal

- `model.rs` split into modules (4556 to 166 lines in the root file; move only).
- Test stabilisation: fresh snapshot per servo-identification admission case, paced mock clocks in startup tests, deterministic flush-budget counts in place of a wall-clock p99 gate, `PLAN_STALE`-independent fixtures.
- Companion (SDK) changes bundled from `rebot-companion` `main` `2eae981`: RUNNER-LC (policy runner lease handling), S2R-4 (sim-to-real real-arm eval session), PORT-D (fault hints, grasp phase B fields, operator-auth clock).

## SDK

`rebot-companion` `main` at `2eae981`, bundled in the deb. It adds the policy runner owned session, the sim-to-real real-arm eval harness and camera parity check, and the PORT-D changes listed above. A checkout with local edits to `examples/scenes/module_assembly/train_and_export.py` can conflict on pull.

## Tested

### SO-ARM101, real arm (final build `1.6.7~dev6.7597280c`)

The released `armd` binary is bit-identical to the one in `1.6.7~dev6.7597280c` (sha256 `5241cb25…`); only the package version string differs.

- 4-cycle smoke (home, joint moves, gripper, stop mid-move, park): 4/4; torque shadow 28581 comparisons, 0 unexplained; control release p99 12.4 ms, max 17.2 ms, 0 over 20 ms, 0 late.

### SO-ARM101, real arm (build `1.6.7~dev5.8919ba89`, same safety code before contributor PRs #4–#6 were merged)

- The test build `dev5` is the release commit `8919ba89`; it differs from the release build only by the version string.
- **Smoke:** 6 of 6 cycles (home, joint move, gripper, stop mid-motion, park) completed, 0 faults. Run from the host over a tunnel with `obs_hz` 2 (at `obs_hz` 10 over the WAN the armd WebSocket closed with `WRITE_TIMEOUT`).
- **Control release timing (SG2002, vision on):** p99 12.5 ms, max 16.5 ms, 0 releases over 20 ms, 0 late.
- **Torque shadow:** about 49,000 new comparisons, 0 new divergences in the smoke run. 4 unexplained records in the full session come from a failed enable and a fault clear (see Known issues).
- **SAFE-HOLD inject acceptance** (feature-gated fault-injection build, not shipped): inject at rest, armd latched E-stop with `DRIVER_WRITE_FAILED` visible and SAFE-HOLD `teardown_while_energized`; feedback live (age 5 to 12 ms). The first `safe_hold_release` was refused 409 `stale_feedback`; the retry returned 204 "released at verified rest"; armd exited cleanly without a second signal; restart came up Idle, untorqued, no fault, `auto_qualified`.
- **Restart loop:** 5 of 5 restarts with vision running came up Idle, untorqued, `auto_qualified`.
- Earlier builds (`dev2` to `dev4`): 6/6 smoke cycles on `dev2`; dev3 smoke failed in cycle 5 (park torque-off refused after the rest gate, SAFE-HOLD, E-stop), which led to the park refusal and SAFE-HOLD schedule fixes; `dev4` smoke 5 of 6 cycles ok, one `PLAN_STALE` refusal on a home request (next cycle ok).
- Evidence: `hw-evidence/shadow-so-dev5-20261208/`.

### B601-DM, real arm

- **Not tested on this release.** The hardware was unavailable. The SAFE-HOLD schedule, release, recovered-bus and idle-stall changes are Feetech-specific. The clean exit after release and the park refusal path are generic code and have not been run on the Damiao driver.

### Host and simulation

- Gate on the release commit `8919ba89`: `cargo nextest` 4172 run, 4172 passed; alloc/lock suite 278; WS replay 8; clippy, riscv64 and wasm32 builds, source limits (0 errors) and cockpit node tests pass. Flake-prone tests were run 20 times under load: 20/20.
- Companion `2eae981`: 1426 passed, 40 skipped.

## Not yet verified on hardware

- B601-DM on this release, including the generic clean exit and park refusal.
- Tool I/O on any hardware (disabled in this release).
- RobStride and FashionStar (carried over from 1.6.6).
- Carried over from 1.6.6: `measurement_ref` grasp, `Arm.grasp_search`, `rebot-servo-id` on the B601-DM.

## Known issues

- **SO-ARM101 enable can fail under high CPU load.** `FEETECH_GOAL_MISMATCH` ("Enable proof expired") gives `ENABLE_FAILED`, a non-recoverable fault that needs a cockpit fault clear. Seen on 2026-12-08 when a Python smoke ran on the device (load 8.3), and on earlier builds on 2026-12-02 to 2026-12-06. Planned for 1.6.8.
- **Transient `stale_feedback` on SAFE-HOLD release.** The first release attempt can be refused 409; retry succeeds (seen once in the dev5 acceptance run). Planned for 1.6.8.
- **Startup reply loss gives `startup_energized` SAFE-HOLD.** With vision running, lost replies in the startup survey can latch SAFE-HOLD; the recovered-bus release is the recovery. Starting armd before vision on restart is planned for 1.6.8.
- **Torque shadow model gaps** for protective-disable and lease-loss intent (4 unexplained records in the dev5 session: 3 `write_disable_protective` after a failed enable, 1 `stop_lease_loss` after a fault clear). Diagnostic only; the shadow does not drive torque.
- Tool I/O is disabled (see above). B601-DM is untested.
- The enable-drift protection (0.5 s after enable, 0.3 rad) may turn torque off off-rest during SAFE-HOLD now that SAFE-HOLD reads run.
- With the wrist camera mounted, one SO-ARM101 run had J4 outside the rest-gate tolerance after park (0.399 rad against a 0.1365 rest, tolerance 0.15), and a later run measured 0.164; the profile rest pose was not changed.
- Intermittent Feetech reply loss (26 `serial_timeout` in one smoke run) after base-board and cable work; hardware check pending.
- Test timing: some wall-clock tests fail intermittently under host load and pass alone (`rt_m_motion` watchdog, legacy lock bounds).

## Not in this release

- Full tool I/O enablement (dispatch-authority redesign).
- Torque reducer as the authoritative path.
- Damiao parity for the SAFE-HOLD changes and DM tests.
- Residual RL and delta-pose policies, and sim-to-real steps 3 to 5.

## Upgrade notes

- Wire changes: SAFE-HOLD observation carries a fault code with repair text; new diagnostic `torque_unproven`; `obs.faults` lists all latched faults; tool I/O status reports `disabled_in_release`. Clients that ignore unknown fields are unaffected.
- Behaviour changes: after `safe_hold_release` at verified rest, armd exits and the service must be started again (it does not restart itself).
- The package installs nothing under `/userdata`; settings there are not replaced. Profile files under `/usr/share/rebot-teleop/profile` are replaced on upgrade.
