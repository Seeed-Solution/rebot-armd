# Integrating an External End-Effector Tool Pack

> Note: Tool I/O (electronic sucker) is disabled in 1.6.7; enabled after the dispatch-authority redesign.

Every non-jaw tool pack (`tool.json`) is mutually exclusive with the stock jaw gripper: one arm
runs one active end-effector at a time. Follow these steps when adding a new external I/O
end-effector (vacuum suction, screwdriver, etc.) to `rebot-armd`.

## 1. Tool pack manifest & overlay (`src/tool.rs`, `kits/*/tools/<name>/tool.json`)

- Create `tool.json` declaring `id`, `name`, `kind` (`"gripper"` | `"suction"` | `"screwdriver"`),
  `robots`, `attach_body`, `tcp_offset`, and `io` channels.
- Keep `tcp_offset` at `[0, 0, 0]` in the shipped template (which keeps `commissioning_required = true`
  until calibrated on-site) and omit `armd.dynamics` until the physical tool's mass/CoM delta
  relative to the stock jaw is weighed.
- `apply_tool_overlay` clears `gripper_policy` and `damiao_gripper` for non-jaw tools so J7
  resolves to standard POS_VEL and stays frozen during Home/Park (`src/rt_core/requests/motion.rs`,
  `src/supervisor/motion.rs`), without altering the `v1:<sha256>` canonical digest contract.
  Suction packs (`kind == "suction"`) preserve baseline `GraspSetup` so depth measurement
  (`measure_multiview`) and calibration (`calibration_apply`/`kinematics`/`verify`) remain available;
  non-suction non-jaw tools continue to clear `grasp`.

**Done when**: `armd --tool-info <path> --robot b601dm` validates and `apply_tool_overlay` passes
startup validation on `rebot-dm`.

## 2. External I/O adapter & safety interlock (`src/tool_io/`, `src/main_cli.rs`, `src/main_tool_io.rs`)

- Implement `EndEffectorIo` strictly off the RT thread (`armd-control` never touches network I/O,
  mutexes, or heap allocations for tool I/O). Reference implementations:
  - `ElectronicSuckerWsAdapter` (`src/tool_io/electronic_sucker.rs`, WS/HTTP hardware controller)
  - `SimIoAdapter` (`src/tool_io/sim_io.rs`, MuJoCo `rebot-sim /sim/io` via `--tool-url sim://...`)
- Wrap the adapter in `ToolIoRuntime` (`src/tool_io/safety.rs`) and evaluate rest/safety states
  against live `StateHub` snapshots (`is_at_rest_position_from`), never the executor's detached shell:
  - E-Stop / Fault / SAFE-HOLD while holding → bounded retention (30 s default); while idle → immediate cut.
  - Active release/vent pulse → serialized through `ToolIoRuntime` so safety polls never truncate physical venting.
  - Daemon shutdown & verified-rest SAFE-HOLD release (`src/main_tool_io.rs`) → wait full vent pulse when parked safely; disable keepalive on abnormal exit.
- Overlay `obs.tool_io` off-RT in `src/supervisor/observation.rs` and `src/api/ws.rs`, and
  advertise `schema.capabilities.tool_io` in `ArmSupervisor::schema()`.

**Done when**: `cargo test --features testing --lib tool_io::` and
`cargo test --features testing --test test_tool_io_stage2` pass.

## 3. REST, WebSocket, and SAFE-HOLD routing (`src/api/`)

- Register lease-gated control (`/api/v1/tool/io`) as `Fenced` during faults/SAFE-HOLD, and the
  operator-authenticated escape hatch (`/api/v1/tool/io/release`) as `Allowed` in both REST
  (`src/api/routes.rs`) and WS (`src/api/ws/dispatch.rs::safe_hold()`).
- Keep the route-table policy tests in `src/api/routes.rs` updated whenever changing `Allowed` routes.

## 4. Suction TCP & camera calibration (`scripts/pivot_tcp_calib.py`, `src/calibration.rs`, `src/api/cockpit/panels/calibration/verify.js`)

- Calibrate the suction TCP offset in `end_link` frame via 4+ multi-tilt poses (varying J4/J5 tilt,
  not J6 alone) with `python3 scripts/pivot_tcp_calib.py --url http://<armd>:8080`, then paste
  the solved `tcp_offset` into `tool.json` (or `/userdata/rebot-teleop/tools/<name>/tool.json`).
- In the Cockpit calibration wizard (`verify.js`), suction tools bypass the jaw fingertip sticker
  and jaw-closed check, synthesize `tip_cam_m = X⁻¹ · tcp_offset_m` with `edge_to_low_m = 0.0`,
  and refuse with a warning if `tcp_offset_m` is still `[0, 0, 0]`.

## 5. Verification gates (matching `.github/workflows/ci.yml`)

- `cargo clippy --all-targets --locked --features testing -- -D warnings`
- `cargo test --workspace --features testing --locked` and `cargo test --doc --locked`
- `cargo check --target wasm32-unknown-unknown --lib --no-default-features --locked` + `scripts/build_jog_wasm.sh` + `scripts/jog_wasm_parity.mjs`
- Web cockpit self-tests (`scripts/view_ik_selftest.mjs`, `scripts/calib_selftest.mjs`, `scripts/calib_wizard_selftest.mjs`, `tests/test_rpc_error_contract.js`, `tests/test_mit_recovery_confirm.js`)
- `python3 scripts/check_source_limits` (`errors=0`, keep new files `<= 1500` lines)
