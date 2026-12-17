#[cfg(test)]
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::Arc;

use serde_json::{json, Value};

use super::{GraspStrategyPlugin, PluginPolicy, StrategyRegistry};
use crate::grasp::backend::{backend_capabilities_in, parse_explicit_planner_in};
use crate::grasp::orchestrator::GraspOutcome;
use crate::grasp::{BoxFuture, GraspRequest, Orchestrator, PendingGrasp, PlannedGrasp};
#[cfg(feature = "ibvs-mask")]
use crate::grasp::Planner;
use crate::macro_action::Stop;
use crate::model::ArmConfig;
use crate::rt_core::requests::actions::ActionPrepEnv;
use crate::supervisor::ArmError;

struct DummyPlugin {
    name: &'static str,
    aliases: &'static [&'static str],
    policy: PluginPolicy,
}

impl GraspStrategyPlugin for DummyPlugin {
    fn name(&self) -> &'static str {
        self.name
    }

    fn aliases(&self) -> &'static [&'static str] {
        self.aliases
    }

    fn policy(&self) -> PluginPolicy {
        self.policy
    }

    fn availability(&self, _config: &ArmConfig) -> Result<(), String> {
        Ok(())
    }

    fn prepare_check(
        &self,
        _env: &ActionPrepEnv,
        _body: &Value,
        _request: &GraspRequest,
    ) -> Result<(), ArmError> {
        Ok(())
    }

    fn plan(&self, _pending: PendingGrasp) -> Result<PlannedGrasp, ArmError> {
        unreachable!("dummy plugin is never planned")
    }

    fn execute<'a>(
        &'a self,
        _orch: &'a Orchestrator,
        _planned: &'a PlannedGrasp,
    ) -> BoxFuture<'a, Result<GraspOutcome, Stop>> {
        Box::pin(async { unreachable!("dummy plugin is never executed") })
    }
}

fn default_test_policy() -> PluginPolicy {
    PluginPolicy {
        requires_simulation: false,
        supports_point_norm: false,
        supports_measurement_ref: true,
        requires_tcp_in_envelope: false,
        requires_lift_settled: false,
    }
}

#[test]
fn registry_rejects_unrepresentable_core_invalid_and_duplicate_names_atomically() {
    let mut reg = StrategyRegistry::with_builtins();
    let baseline_len = reg.list().len();

    for bad_name in [
        "custom_vla",
        "top_down",
        "legacy",
        "adaptive",
        "IbvsMask",
        "1bad",
        "bad-name",
        "",
        "ibvs_mask",
        "ibvs",
    ] {
        let plugin = Arc::new(DummyPlugin {
            name: bad_name,
            aliases: &[],
            policy: default_test_policy(),
        });
        let res = catch_unwind(AssertUnwindSafe(|| reg.register(plugin)));
        assert!(res.is_err(), "expected panic for plugin name {bad_name:?}");
        assert_eq!(reg.list().len(), baseline_len);
    }

    #[cfg(feature = "ibvs-mask")]
    {
        let dup = Arc::new(DummyPlugin {
            name: "ibvs_mask",
            aliases: &["ibvs"],
            policy: default_test_policy(),
        });
        assert!(catch_unwind(AssertUnwindSafe(|| reg.register(dup))).is_err());
        assert_eq!(reg.list().len(), baseline_len);
    }
}

#[test]
fn backend_capabilities_are_unique_and_ordered() {
    let cfg = ArmConfig::rebot_dm();
    let caps = crate::grasp::backend_capabilities(&cfg);
    let names: Vec<&str> = caps.iter().map(|c| c.name.as_str()).collect();
    #[cfg(feature = "ibvs-mask")]
    assert_eq!(names, vec!["top_down", "adaptive", "ibvs_mask"]);
    #[cfg(not(feature = "ibvs-mask"))]
    assert_eq!(names, vec!["top_down", "adaptive"]);

    let filtered = crate::grasp::backend_capabilities_filtered(&cfg, false);
    let filtered_names: Vec<&str> = filtered.iter().map(|c| c.name.as_str()).collect();
    assert_eq!(filtered_names, vec!["top_down", "adaptive"]);

    let empty = StrategyRegistry::new();
    let empty_caps = backend_capabilities_in(&cfg, true, &empty);
    let empty_names: Vec<&str> = empty_caps.iter().map(|c| c.name.as_str()).collect();
    assert_eq!(empty_names, vec!["top_down", "adaptive"]);
}

#[test]
fn resolve_in_handles_aliases_and_conflicts() {
    let reg = StrategyRegistry::with_builtins();
    #[cfg(feature = "ibvs-mask")]
    {
        use crate::grasp::PlannerSource;
        let a = Planner::resolve_in(&json!({"strategy": "ibvs"}), Some("pick"), Some(Planner::IbvsMask), &reg).unwrap();
        assert_eq!(a.planner, Planner::IbvsMask);
        assert_eq!(a.source, PlannerSource::Task);

        assert_eq!(
            parse_explicit_planner_in(&json!({"strategy": "ibvs"}), &reg).unwrap(),
            Some(Planner::IbvsMask)
        );
        assert_eq!(
            parse_explicit_planner_in(&json!({"strategy": "ibvs_mask"}), &reg).unwrap(),
            Some(Planner::IbvsMask)
        );

        let err = Planner::resolve_in(
            &json!({"strategy": "adaptive"}),
            Some("pick"),
            Some(Planner::IbvsMask),
            &reg,
        )
        .unwrap_err()
        .to_string();
        assert!(err.contains("ibvs_mask") && err.contains("adaptive"), "{err}");
    }
    #[cfg(not(feature = "ibvs-mask"))]
    {
        assert!(parse_explicit_planner_in(&json!({"strategy": "ibvs"}), &reg).is_err());
        assert!(parse_explicit_planner_in(&json!({"strategy": "ibvs_mask"}), &reg).is_err());
    }
}

#[cfg(feature = "ibvs-mask")]
mod missing_plugin_fault_injection {
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::time::{Duration, Instant};

    use super::*;
    use crate::grasp::admission::{begin_executor_inner_with_registry, begin_with_stamp_with_registry};
    use crate::grasp::orchestrator::run_with_registry;
    use crate::grasp::planning::{
        dry_run_consume_with_source, dry_run_finalize_pending, parse_grasp_with_registry,
        plan_with_registry, prepare_from_env_parts,
    };
    use crate::grasp::{DetectionFrame, DetectionSource, GraspSetup, ModeInfo};
    use crate::grasp_select::SelectionLogContext;
    use crate::model::JawOpening;
    use crate::rt_core::executor::ExecutorConfig;
    use crate::rt_core::reply_router::ExternalDestinationPolicy;
    use crate::rt_core::requests::actions::ActionSnapshot;
    use crate::supervisor::{ArmSupervisor, SupervisorInner};

    struct CountingSource {
        mode_calls: AtomicUsize,
    }

    impl CountingSource {
        fn new() -> Self {
            Self {
                mode_calls: AtomicUsize::new(0),
            }
        }
    }

    impl DetectionSource for CountingSource {
        fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
            Box::pin(async { Ok(true) })
        }

        fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
            Box::pin(async { Ok(()) })
        }

        fn mode_info(&self) -> BoxFuture<'_, Result<ModeInfo, String>> {
            self.mode_calls.fetch_add(1, Ordering::SeqCst);
            Box::pin(async { Err("mode probe".to_string()) })
        }

        fn next_frame(&self, _after: Option<u64>, _wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
            Box::pin(async { Ok(None) })
        }
    }

    #[derive(Debug)]
    struct DryRunPlanObservation {
        reachable: bool,
        has_preflight_spec: bool,
        has_fresh_target_gate: bool,
    }

    fn calibrated_ibvs_config() -> (ArmConfig, GraspSetup, crate::calibration::CalibrationFile) {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.camera_mount.offset_m = Some([0.0, 0.0, 0.05]);
        cfg.gripper_policy.as_mut().unwrap().jaw_opening = Some(JawOpening {
            calibrated: true,
            ..JawOpening::sim_default()
        });
        let mut setup = GraspSetup::default()
            .patched(&json!({"tasks": {"pick": {"planner": "ibvs_mask", "requires": {"depth": "metric"}}}}))
            .unwrap();
        setup.cx_px = Some(320.0);
        setup.cy_px = Some(180.0);
        cfg.camera_mount.q_end_cam = Some(crate::kinematics::r_to_quat(
            &cfg.arm_model.r_end_cam(&cfg.camera_mount, setup.camera_tilt_deg),
        ));
        let cal = serde_json::from_value(json!({
            "camera_mount": cfg.camera_mount,
            "intrinsics": {
                "fx": setup.fx_px, "fy": setup.fy_px, "cx": 320, "cy": 180,
                "width": 640, "height": 360,
                "k1": 0, "k2": 0, "k3": 0, "p1": 0, "p2": 0
            }
        }))
        .unwrap();
        cfg.grasp = Some(setup.clone());
        (cfg, setup, cal)
    }

    async fn mock_ibvs_supervisor(
        cfg: ArmConfig,
        setup: &GraspSetup,
        cal: &crate::calibration::CalibrationFile,
    ) -> Arc<ArmSupervisor> {
        let sup = Arc::new(ArmSupervisor::new(cfg));
        sup.set_follower("mock").await;
        {
            let mut inner = sup.inner().write().await;
            inner.set_calibration(Some(cal.clone()));
            inner.lease_enabled = false;
            let stamp = inner.current_admission_stamp();
            let admitted = inner.check_admission(stamp).unwrap();
            SupervisorInner::enable_torque(admitted).unwrap();
            inner.set_grasp_setup(setup.clone());
        }
        sup
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn missing_plugin_fails_closed_before_and_after_install() {
        let (cfg, setup, cal) = calibrated_ibvs_config();
        let empty = StrategyRegistry::new();
        let builtins = StrategyRegistry::with_builtins();

        assert!(Planner::IbvsMask.availability_in(&cfg, &empty).is_err());
        assert!(parse_grasp_with_registry(&json!({"task": "pick", "point_norm": [0.5, 0.5]}), &setup, &empty).is_err());

        let sup = mock_ibvs_supervisor(cfg.clone(), &setup, &cal).await;
        let stamp = sup.capture_admission_stamp();
        let snap = ActionSnapshot::capture(&sup, stamp, Instant::now() + Duration::from_secs(2))
            .await
            .unwrap();
        let body = json!({"task": "pick", "point_norm": [0.5, 0.5]});

        assert!(prepare_from_env_parts(
            &snap.env,
            &snap.commanded_positions,
            || snap.plan_input_in(crate::motion::GoalFrame::EndLink),
            &body,
            &empty,
        )
        .is_err());

        let pending_for_dry_missing = prepare_from_env_parts(
            &snap.env,
            &snap.commanded_positions,
            || snap.plan_input_in(crate::motion::GoalFrame::EndLink),
            &body,
            &builtins,
        )
        .unwrap();
        let res_missing =
            dry_run_finalize_pending(pending_for_dry_missing, SelectionLogContext::default(), &empty).await;
        let obs = DryRunPlanObservation {
            reachable: res_missing.reachable,
            has_preflight_spec: res_missing.preflight_spec.is_some(),
            has_fresh_target_gate: res_missing.fresh_target_gate.is_some(),
        };
        assert!(!obs.reachable);
        assert!(!obs.has_preflight_spec);
        assert!(!obs.has_fresh_target_gate);

        let src_missing = CountingSource::new();
        let dry_missing =
            dry_run_consume_with_source(&src_missing, res_missing, crate::camera_orientation::epoch()).await;
        assert!(!dry_missing.reachable);
        assert_eq!(src_missing.mode_calls.load(Ordering::SeqCst), 0);

        // Positive control: with builtins, the same CountingSource observes preflight mode_info call.
        let pending_for_dry_ok = prepare_from_env_parts(
            &snap.env,
            &snap.commanded_positions,
            || snap.plan_input_in(crate::motion::GoalFrame::EndLink),
            &body,
            &builtins,
        )
        .unwrap();
        let res_ok =
            dry_run_finalize_pending(pending_for_dry_ok, SelectionLogContext::default(), &builtins).await;
        assert!(res_ok.reachable);
        assert!(res_ok.preflight_spec.is_some());
        let src_ok = CountingSource::new();
        let _ = dry_run_consume_with_source(&src_ok, res_ok, crate::camera_orientation::epoch()).await;
        assert_eq!(src_ok.mode_calls.load(Ordering::SeqCst), 1);

        // Pre-install missing plugin on Legacy owner.
        assert!(plan_with_registry(
            prepare_from_env_parts(
                &snap.env,
                &snap.commanded_positions,
                || snap.plan_input_in(crate::motion::GoalFrame::EndLink),
                &body,
                &builtins,
            )
            .unwrap(),
            &empty,
        )
        .is_err());

        let make_planned = || {
            let p = prepare_from_env_parts(
                &snap.env,
                &snap.commanded_positions,
                || snap.plan_input_in(crate::motion::GoalFrame::EndLink),
                &body,
                &builtins,
            )
            .unwrap();
            plan_with_registry(p, &builtins).unwrap()
        };
        let src_arc = Arc::new(CountingSource::new());
        {
            let mut inner = sup.inner().write().await;
            let err = begin_with_stamp_with_registry(
                &mut inner,
                sup.capture_admission_stamp(),
                &sup,
                src_arc.clone(),
                make_planned(),
                &empty,
            )
            .unwrap_err();
            let api = crate::api::rest::ApiError::from(err);
            assert_eq!(api.code.as_deref().unwrap_or(&api.error), "UNSUPPORTED");
        }
        assert!(sup.get_observation().await.action.is_none());
        assert_eq!(src_arc.mode_calls.load(Ordering::SeqCst), 0);

        // Pre-install missing plugin on Executor owner.
        let sup_exec = mock_ibvs_supervisor(cfg, &setup, &cal).await;
        let handle = sup_exec
            .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
            .await
            .unwrap();
        let hub = sup_exec.hub();
        tokio::time::timeout(Duration::from_secs(2), async {
            while hub.latest().is_none_or(|s| s.rt.owner.boot.is_zero()) {
                tokio::time::sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .unwrap();
        let exec_err = begin_executor_inner_with_registry(
            &sup_exec,
            sup_exec.capture_admission_stamp(),
            src_arc.clone(),
            make_planned(),
            ExternalDestinationPolicy::ConnectionOrGlobal,
            false,
            None,
            &empty,
        )
        .await
        .unwrap_err();
        let exec_api = crate::api::rest::ApiError::from(exec_err);
        assert_eq!(exec_api.code.as_deref().unwrap_or(&exec_api.error), "UNSUPPORTED");
        assert!(sup_exec.get_observation().await.action.is_none());
        assert_eq!(src_arc.mode_calls.load(Ordering::SeqCst), 0);
        handle.stop_and_join();

        // Post-install missing plugin: install action with builtins, then run orchestrator with empty registry.
        let planned_post = make_planned();
        let stamp_post = sup.capture_admission_stamp();
        let id = {
            let mut inner = sup.inner().write().await;
            let spec = crate::grasp::begin_macro_spec(
                &planned_post,
                inner.boot_id,
                inner.config.dof,
                inner.config.gripper_index(),
                Instant::now() + Duration::from_secs(5),
            )
            .unwrap();
            let action_stamp = crate::rt_core::requests::actions::ActionStamp {
                arm: inner.core.id(),
                boot: inner.boot_id,
                admission: stamp_post,
                config_revision: planned_post.input.workspace_revision,
                calibration_revision: None,
                poses_revision: None,
                sequences_revision: None,
                grasp_setup_revision: None,
                gripper_calib_revision: None,
                power_budget_revision: None,
                parent_generation: 0,
                deadline: Instant::now() + Duration::from_secs(5),
            };
            let owner_ctx = crate::rt_core::requests::actions::OwnerCheckCtx::for_legacy(&inner);
            crate::rt_core::requests::actions::install_begin_macro_with_measurement(
                &mut inner,
                &action_stamp,
                &owner_ctx,
                &spec,
                None,
                None,
                None,
            )
            .unwrap()
        };

        run_with_registry(
            sup.clone(),
            src_arc.clone(),
            id,
            planned_post,
            stamp_post,
            Instant::now() + Duration::from_secs(5),
            &empty,
        )
        .await;

        let obs_after = sup.get_observation().await;
        let action = obs_after.action.expect("failed action record should be published");
        assert_eq!(action.state, "failed");
        assert_eq!(action.code.as_deref(), Some("UNSUPPORTED"));
        assert!(action.holding.is_none());
        assert!(action.held_width_m.is_none());
        assert_eq!(src_arc.mode_calls.load(Ordering::SeqCst), 0);
    }
}
