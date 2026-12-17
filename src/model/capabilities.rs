//! Observation schema capability summary (`capabilities`).

use serde::{Deserialize, Serialize};

use super::{ArmConfig, CalibrationTools};

/// Version of the capability summary in the observation schema (`capabilities`).
pub const CAPABILITIES_VERSION: u32 = 12;

/// Vision features armd offers.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct VisionCapabilities {
    /// armd proxies a detector's API under `/api/v1/detection/*` (upstream
    /// `ARMD_DETECTOR_URL`). Whether a detector is reachable is not checked here.
    pub detection_proxy: bool,
    /// `POST /api/v1/vision/detector` (operator): switch the detector between the default
    /// `detect` and `segment` models (`vision_detectors` profile section). Whether the provider
    /// can switch models shows in `GET /api/v1/vision/mode` `models`.
    #[serde(default)]
    pub detector_switch: bool,
    /// `POST /api/v1/vision/models` (operator): switch the detector variant and/or depth model
    /// slot from the provider's catalogue (`GET /api/v1/vision/mode` `models.catalogue`).
    #[serde(default)]
    pub model_switch: bool,
    /// armd proxies the provider's mode API at this route (`GET`/`POST`). Present from
    /// capabilities version 2; whether the provider has it shows in `modes`.
    pub mode_endpoint: String,
    /// Modes the provider reports (`off`, `yolo`, `aruco`, `both` for rebot-vision);
    /// empty when the provider is unreachable or has no mode API.
    pub modes: Vec<String>,
    /// The provider's current base mode, when it reports one.
    pub mode: Option<String>,
    /// The provider's perception API version (`api_version`), when it reports one.
    pub api_version: Option<u32>,
    /// The provider runs `/api/trigger` in every mode, when it reports so.
    pub trigger: Option<bool>,
    /// Whether the provider loaded its YOLO model, when it reports so.
    pub yolo_available: Option<bool>,
    /// The provider runs the pipelines a trigger names (`{"pipelines": [...]}`, perception
    /// API 2). Present from capabilities version 3; false when the provider does not report it.
    pub per_request_pipelines: bool,
    /// The provider serves continuous inference per caller through `/api/v1/vision/subscribe`
    /// (perception API 2). Present from capabilities version 3.
    pub subscriptions: bool,
}

/// armd's route for the vision mode API.
pub const VISION_MODE_ENDPOINT: &str = "/api/v1/vision/mode";

/// One compiled-in grasp planner backend (`capabilities.grasp_backends`).
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct GraspBackendCapability {
    pub name: String,
    pub available: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

/// What this armd instance supports, derived from the profile and the driver, so clients
/// can adapt without probing routes. Missing in schemas from older armd versions.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct Capabilities {
    /// [`CAPABILITIES_VERSION`]; 0 when the schema has no `capabilities` object.
    pub version: u32,
    /// `profile_version` of the loaded arm profile.
    pub profile_version: u32,
    /// Cartesian actions (`/api/v1/action/move_*`): 7-DOF profile with a kinematics model.
    pub cartesian: bool,
    /// Cartesian workspace check: kinematics model and workspace box.
    pub workspace_check: bool,
    /// `/api/v1/action/gripper`: gripper policy on a profile with a 7th (gripper) joint.
    pub gripper: bool,
    /// `/api/v1/action/grasp`: 7-DOF, kinematics, gripper policy and grasp setup.
    pub grasp: bool,
    /// Grasp tasks (`GraspSetup.tasks`, request `task`, `TASK_UNSUPPORTED`); same value as `grasp`.
    pub grasp_tasks: bool,
    /// Gravity-compensation mode; same value as `observation.gravity_comp.supported`.
    pub gravity_comp: bool,
    /// The profile sets per-joint Damiao mapping ranges (`damiao_ranges`); the startup
    /// range check result is `observation.driver_range_check`.
    pub damiao_ranges: bool,
    /// armd bounds servo streams itself (speed and lead caps, blocked hold) and publishes
    /// `observation.motion_limit`. Present from capabilities version 4.
    pub servo_guard: bool,
    /// Read-only `/api/v1/diagnostics/boots` and `/api/v1/diagnostics/blackbox` exist
    /// (their `enabled` says whether this armd writes the files). Present from
    /// capabilities version 5.
    pub diagnostics: bool,
    /// `/api/v1/ws?obs_hz=N` limits the observation rate per connection. Present from
    /// capabilities version 6, like the fields below.
    pub obs_rate: bool,
    /// `observation.fault` carries `{code, message, recoverable}` in Fault / EStop.
    pub fault_codes: bool,
    /// Named poses: `GET /api/v1/poses`, WS `/api/v1/poses/save|delete`, action `move_to_pose`.
    pub poses: bool,
    /// Keep-out boxes (`workspace.keepout_boxes`, `/api/v1/workspace/keepout`); needs the
    /// workspace check.
    pub keepout: bool,
    /// The profile `speed_cap` section is honoured and published as `schema.speed_cap`.
    pub speed_cap: bool,
    /// `observation.residual_torques` can be non-null (profile gravity model); it stays null
    /// without torque feedback.
    pub residual_torques: bool,
    /// `GET /api/v1/diagnostics/tick`.
    pub tick_stats: bool,
    /// `/api/v1/action/place`: 7-DOF, kinematics and gripper policy.
    pub place: bool,
    /// Collision guard (`collision` profile section, `/api/v1/safety/collision`,
    /// `observation.collision`): profile gravity model and a driver that reports torque.
    pub collision_guard: bool,
    /// `GET /api/v1/safety/describe`: limits, stops and faults generated from the running config.
    pub safety_describe: bool,
    /// Episode replay (`/api/v1/action/replay`) and episode management
    /// (`GET /api/v1/dataset/episodes`, `DELETE /api/v1/dataset/episodes/{id}`). Present from
    /// capabilities version 7. Whether storage is on shows in the listing's `enabled`.
    pub replay: bool,
    /// Torque-saturation guard (`torque_guard` profile section, `schema.torque_guard`,
    /// `motion_limit.reason` = `torque`, action code `TORQUE_LIMIT`): enabled in the profile
    /// with `damiao_ranges`, and a driver that reports torque. Present from capabilities
    /// version 8.
    pub torque_guard: bool,
    /// Supply power budget (`power_budget` profile section, `observation.power`,
    /// `schema.power_budget`, `GET /api/v1/diagnostics/power`): enabled in the profile and a
    /// driver that reports torque. Present from capabilities version 9.
    pub power_budget: bool,
    /// Actions accept `approach: "same_side" | "direct"` (and `move_to` / `move_relative`
    /// `precise`); the profile settings are `schema.backlash_approach` (`src/backlash.rs`).
    #[serde(default)]
    pub backlash_approach: bool,
    #[serde(default)]
    pub auto_yaw: bool,
    /// `move_to`, `move_relative` and `place` accept `yaw: "outward"` (yaw = atan2(y, x) of the
    /// target, the path's yaw follows atan2(y, x); `motion::PathOpts`); same value as
    /// `cartesian`. Absent (false) from older armd.
    #[serde(default)]
    pub yaw_outward: bool,
    /// `move_to` and `move_relative` accept `path: "joint"` (IK of the goal, then the joint-space
    /// quintic of `move_to_pose` with `speed_scale`; `motion::PathMode`); same value as
    /// `cartesian`. Absent (false) from older armd.
    #[serde(default)]
    pub move_path_joint: bool,
    #[serde(default)]
    pub move_relative_jog: bool, // `move_relative` `jog: true` (no settle, `motion::parse_jog`); = `cartesian`
    /// `POST /api/v1/grasp/measure` and the WS command of that path (no lease): one depth
    /// measurement at the current pose with the frame's table fit; same value as `grasp`.
    /// Absent (false) from older armd.
    #[serde(default)]
    pub grasp_measure: bool,
    /// Grasp dry run `strategy: "adaptive"` (pose selection over approach directions and
    /// contacts, `pose_preferences`, `evidence`, `budget_ms`): `grasp` on a 6-DOF arm. Absent
    /// (false) from older armd.
    #[serde(default)]
    pub grasp_select: bool,
    /// Live grasp execution with `strategy: "adaptive"` (`grasp_select` phase B): `grasp` on a
    /// 6-DOF arm. Absent (false) from older armd (phase A was dry-run only).
    #[serde(default)]
    pub grasp_select_exec: bool,
    /// Compiled-in grasp planner backends (`top_down`, `adaptive`) with per-profile availability
    /// and reason when unavailable. Present from capabilities version 12.
    #[serde(default)]
    pub grasp_backends: Vec<GraspBackendCapability>,
    /// Set by the owner only when the mounted transport matches the simulation follower.
    #[cfg(feature = "ibvs-mask")]
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub ibvs_simulation: bool,
    /// Action `/api/v1/action/measure_multiview` (lease, operator session): motion-stereo object
    /// measurement from views around the object (`ActionStatus.measurement`); same value as `grasp`.
    /// Absent (false) from older armd.
    #[serde(default)]
    pub measure_multiview: bool,
    /// `/api/v1/action/grasp` accepts `measurement_ref` from `measure_multiview` as bounded
    /// height and footprint evidence (REST/WS dry-run and WS live); same value as `grasp`.
    /// Absent (false) from older armd.
    #[serde(default)]
    pub grasp_multiview_evidence: bool,
    /// Camera calibration wizard: `GET /api/v1/calibration`, WS `/api/v1/calibration/apply`
    /// and `/api/v1/calibration/restore`, `camera_mount.q_end_cam`; same value as `grasp`.
    #[serde(default)]
    pub calibration_apply: bool,
    /// `/api/v1/calibration/apply` accepts `kinematics` (the built-in model with a grasp
    /// setup; URDF chains: false), `schema.kinematics_correction`.
    #[serde(default)]
    pub calibration_kinematics: bool,
    /// Self-service verification (T20): apply fields `tool` / `acceptance` / `table_z_source`,
    /// action `calib_hover` and `GET /api/v1/calibration/hover`; same value as `calibration_apply`
    /// on the built-in model.
    #[serde(default)]
    pub calibration_verify: bool,
    /// Calibration tools of this arm (driver + profile): which ones it supports, their joints and
    /// requirements. Filled in by the supervisor's schema (it depends on the driver); None in a
    /// schema built from the profile alone. Present from capabilities version 10.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub calibration_tools: Option<CalibrationTools>,
    /// Teach v1 (episode store, recorder ownership, sequences): `{version: 1, episodes,
    /// sequences}`; `episodes` is false while episode storage is off. Present from
    /// capabilities version 11; absent (null) from older armd.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub teach: Option<TeachCapabilities>,
    pub vision: VisionCapabilities,
    /// Camera image orientation `{version: 1}`: `GET`/`POST /api/v1/vision/orientation`,
    /// `POST /api/v1/vision/orientation/restart`, `observation.camera_orientation`, refusal
    /// `CAMERA_ORIENTATION_UNSUPPORTED`. Absent (null) from older armd.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub camera_orientation: Option<CameraOrientationCapability>,
    /// On-device policy runtime capabilities; omitted unless compiled with `policy-runtime`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub policy_runtime: Option<PolicyRuntimeCapabilities>,
    /// Multi-arm cell capabilities; omitted when no cell config is active (off by default).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cell: Option<crate::cell::CellCapabilities>,
    /// External non-joint end-effector I/O (`/api/v1/tool/io`).
    #[serde(default)]
    pub tool_io: bool,
    /// Reason `tool_io` is unavailable when disabled (omitted when available or not applicable).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_io_reason: Option<String>,
}

/// Policy-runtime features compiled into this armd instance.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct PolicyRuntimeCapabilities {
    pub backends: Vec<String>,
    pub inputs: Vec<String>,
    pub modes: Vec<String>,
    /// `speed_gate`: a live start is refused with `POLICY_TOO_SLOW` after a warm-up, and the
    /// start ACK carries `warmup_infer_us` / `too_slow`; `policy_stats`: per-step timing in the
    /// `policy` action status; `policy_delete`: `DELETE /api/v1/sandbox/policies/{id}`.
    pub features: Vec<String>,
}

impl PolicyRuntimeCapabilities {
    #[cfg(all(feature = "policy-runtime", not(target_arch = "wasm32")))]
    pub fn compiled_default() -> Self {
        let mut backends = vec!["mlp".to_string()];
        if cfg!(feature = "policy-tract") {
            backends.push("tract".to_string());
        }
        Self {
            backends,
            inputs: vec![
                "proprioception".to_string(),
                "detector_top1_box_norm_v1".to_string(),
            ],
            modes: vec!["shadow".to_string(), "live_sim".to_string()],
            features: ["speed_gate", "policy_stats", "policy_delete"].map(String::from).to_vec(),
        }
    }
}

/// `capabilities.teach`.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct TeachCapabilities {
    pub version: u32,
    /// `GET /api/v1/episodes`, `/api/v1/datasets`, WS `/api/v1/record/*`, `/api/v1/episodes/*`,
    /// `/api/v1/datasets/*`, `POST /api/v1/episodes/import`.
    pub episodes: bool,
    /// `GET /api/v1/sequences`, WS `/api/v1/sequences/save|delete`, action `run_sequence`.
    pub sequences: bool,
}

/// `capabilities.camera_orientation`.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct CameraOrientationCapability {
    pub version: u32,
}

/// Version of `capabilities.teach`.
pub const TEACH_VERSION: u32 = 1;

impl Capabilities {
    #[cfg(all(feature = "ibvs-mask", not(target_arch = "wasm32")))]
    pub(crate) fn enable_ibvs_simulation(&mut self, config: &ArmConfig) {
        self.ibvs_simulation = true;
        self.grasp_backends = crate::grasp::backend_capabilities(config);
    }

    /// Capabilities that follow from the profile alone. `gravity_comp` also depends on
    /// the driver and the URDF check; this sets it from the profile only.
    pub fn from_config(config: &ArmConfig) -> Self {
        let arm_with_gripper = config.has_cartesian_with_gripper();
        let kin = config.kinematics.is_some();
        let six_arm = config.arm_dof() == 6 && matches!(config.dof, 6 | 7);
        let gripper = config.gripper_index().is_some() && config.gripper_policy.is_some();
        #[cfg(not(target_arch = "wasm32"))]
        let grasp_measure = arm_with_gripper
            && kin
            && config.grasp.is_some()
            && config.gripper_policy.is_some();
        #[cfg(target_arch = "wasm32")]
        let grasp_measure = false;
        let grasp = grasp_measure && config.gripper_policy.is_some();
        #[cfg(not(target_arch = "wasm32"))]
        let grasp_backends = crate::grasp::backend_capabilities_filtered(config, false);
        #[cfg(target_arch = "wasm32")]
        let grasp_backends = Vec::new();
        #[cfg(all(feature = "policy-runtime", not(target_arch = "wasm32")))]
        let policy_runtime = Some(PolicyRuntimeCapabilities::compiled_default());
        #[cfg(not(all(feature = "policy-runtime", not(target_arch = "wasm32"))))]
        let policy_runtime = None;
        Self {
            version: CAPABILITIES_VERSION,
            profile_version: config.profile_version,
            cartesian: arm_with_gripper && kin,
            workspace_check: kin && config.workspace.is_some(),
            gripper,
            grasp,
            grasp_tasks: grasp,
            gravity_comp: config.six_plus_gripper() && config.gravity_model.is_some() && config.gravity_comp.is_some(),
            damiao_ranges: config.damiao_ranges.is_some(),
            servo_guard: true,
            diagnostics: true,
            obs_rate: true,
            fault_codes: true,
            poses: true,
            keepout: kin && config.workspace.is_some(),
            speed_cap: true,
            residual_torques: config.gravity_model.is_some() && six_arm,
            tick_stats: true,
            place: arm_with_gripper && kin && config.gripper_policy.is_some(),
            // The driver half is applied by ArmSupervisor::get_schema.
            collision_guard: config.gravity_model.is_some() && six_arm,
            safety_describe: true,
            replay: true,
            // The driver half is applied by ArmSupervisor::get_schema.
            torque_guard: crate::torque_guard::TorqueGuardInfo::from_config(config).is_some(),
            // The driver half is applied by ArmSupervisor::get_schema.
            power_budget: config.power_budget.as_ref().is_some_and(|p| p.enabled),
            backlash_approach: true,
            auto_yaw: false,
            yaw_outward: arm_with_gripper && kin,
            move_path_joint: arm_with_gripper && kin,
            move_relative_jog: arm_with_gripper && kin,
            grasp_measure,
            grasp_select: grasp && config.arm_dof() == 6,
            grasp_select_exec: grasp && config.arm_dof() == 6,
            grasp_backends,
            #[cfg(feature = "ibvs-mask")]
            ibvs_simulation: false,
            measure_multiview: grasp_measure,
            grasp_multiview_evidence: grasp,
            calibration_apply: grasp_measure,
            calibration_kinematics: grasp_measure && config.arm_model.chain().is_none(),
            calibration_verify: grasp_measure && config.arm_model.chain().is_none(),
            calibration_tools: None,
            #[cfg(not(target_arch = "wasm32"))]
            teach: Some(TeachCapabilities { version: TEACH_VERSION, episodes: true, sequences: true }),
            #[cfg(target_arch = "wasm32")]
            teach: None,
            vision: VisionCapabilities {
                detection_proxy: true,
                detector_switch: cfg!(not(target_arch = "wasm32")),
                model_switch: cfg!(not(target_arch = "wasm32")),
                mode_endpoint: VISION_MODE_ENDPOINT.to_string(),
                ..Default::default()
            },
            policy_runtime,
            #[cfg(not(target_arch = "wasm32"))]
            camera_orientation: crate::camera_orientation::enabled().then_some(CameraOrientationCapability { version: crate::camera_orientation::CAPABILITY_VERSION }),
            #[cfg(target_arch = "wasm32")]
            camera_orientation: None,
            cell: None,
            tool_io: false,
            tool_io_reason: None,
        }
    }

    /// Overlay runtime external tool I/O availability onto static config capabilities.
    /// Suction calibration / measurement capabilities are only advertised when `tool_io` is
    /// actually enabled and active tool kind is `"suction"`.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn with_tool_io(mut self, config: &ArmConfig, tool_io_enabled: bool) -> Self {
        self.tool_io = tool_io_enabled;
        if !tool_io_enabled && config.active_tool.kind == "suction" {
            self.tool_io_reason = Some("disabled_in_release".to_string());
        } else {
            self.tool_io_reason = None;
        }
        if tool_io_enabled
            && config.active_tool.kind == "suction"
            && config.has_cartesian_with_gripper()
            && config.kinematics.is_some()
            && config.grasp.is_some()
        {
            let no_chain = config.arm_model.chain().is_none();
            self.grasp_measure = true;
            self.measure_multiview = true;
            self.calibration_apply = true;
            self.calibration_kinematics = no_chain;
            self.calibration_verify = no_chain;
        }
        self
    }
}
