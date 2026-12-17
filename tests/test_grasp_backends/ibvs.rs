use super::*;

async fn calibrated_scene(owner: Owner) -> Scene {
    let (mut cfg, setup) = mounted_dm();
    let planner = Planner::IbvsMask;
    assert!(planner.availability(&cfg).is_err());
    cfg.gripper_policy.as_mut().unwrap().jaw_opening = Some(armd::model::JawOpening {
        calibrated: true,
        ..armd::model::JawOpening::sim_default()
    });
    assert!(planner.availability(&cfg).is_ok());
    let mut no_lens = cfg.clone();
    no_lens.camera_mount.offset_m = None;
    assert!(planner.availability(&no_lens).is_err());
    let mut setup = setup.patched(&json!({"tasks":{"pick":{"planner":"ibvs"}}})).unwrap();
    let mut q: Vec<f32> = solve_camera_down(&cfg, &setup, [0.30, 0.0, 0.26])
        .into_iter().map(|v| v as f32).collect();
    q.push(0.0);
    setup.cx_px = Some(320.0);
    setup.cy_px = Some(180.0);
    cfg.camera_mount.q_end_cam = Some(kinematics::r_to_quat(
        &cfg.arm_model.r_end_cam(&cfg.camera_mount, setup.camera_tilt_deg)));
    let cal = serde_json::from_value(json!({
        "camera_mount": cfg.camera_mount,
        "intrinsics": {"fx":setup.fx_px,"fy":setup.fy_px,"cx":320,"cy":180,"width":640,"height":360,
                       "k1":0,"k2":0,"k3":0,"p1":0,"p2":0}
    })).unwrap();
    Scene::start_with_calibration(owner, cfg, setup, q, Some(cal)).await
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ibvs_dry_run_and_live_planning_bind_calibration_both_owners() {
    for owner in Owner::BOTH {
        let sc = calibrated_scene(owner).await;
        let src = RecordingSource::unreachable();
        for strategy in ["ibvs_mask", "ibvs"] {
            let body = json!({"point_norm":[0.5,0.5], "strategy":strategy});
            let dry = grasp::dry_run_task(&sc.sup, &src, &body).await.fields();
            assert_eq!(dry["reachable"], true, "{owner:?}: {dry:?}");
            assert_eq!(dry["planner"], "ibvs_mask");
            let mut task = body.clone();
            task["task"] = json!("pick");
            let planned = grasp::plan(sc.prepare_live(&task).await.unwrap()).unwrap();
            assert_eq!(planned.request.planner, Planner::IbvsMask);
            assert_eq!(planned.request.planner_source, grasp::PlannerSource::Task);
            assert!(planned.jaw.is_none() && planned.adaptive.is_none());
        }
        // An upward-facing optical axis cannot intersect the table. Admission can
        // still validate the current pose and start closed-loop acquisition.
        let mut pending = sc
            .prepare_live(&json!({"point_norm":[0.5,0.5],"strategy":"ibvs"}))
            .await
            .unwrap();
        let end = pending.input.arm.fk(&pending.input.q0);
        let tcp = armd::motion::end_to_tcp(&end, &pending.input.tcp_offset);
        pending.input.cam.q_end_cam = Some(kinematics::r_to_quat(&kinematics::transpose(&end.r)));
        let planned = grasp::plan(pending).unwrap();
        assert_eq!(
            planned.target,
            [
                tcp.p[0],
                tcp.p[1],
                sc.setup.table_z_m + sc.setup.grasp_height_m
            ]
        );
        assert_eq!(src.mode_calls.load(Ordering::SeqCst), 0);
        sc.stop();

        let so = Scene::start_so101(owner, json!({"pick":{"planner":"ibvs_mask"}})).await;
        for (selector, code) in [
            (json!({"strategy":"ibvs"}), "UNSUPPORTED"),
            (json!({"task":"pick"}), TASK_UNSUPPORTED),
        ] {
            let mut body = selector;
            body["point_norm"] = json!([0.5, 0.5]);
            let fields = grasp::dry_run_task(&so.sup, &src, &body).await.fields();
            assert_eq!(fields["reachable"], false);
            assert_eq!(fields["code"], code);
            assert!(fields["message"].as_str().unwrap().contains("ibvs_mask"));
        }
        so.stop();
    }
}

#[test]
fn point_selection_defaults_clip_at_edges_and_preserve_explicit_fields() {
    let parse = |body: Value| grasp::parse_grasp(&body, &GraspSetup::default());
    let mid = parse(json!({"strategy":"ibvs","point_norm":[0.5,0.5]})).unwrap();
    assert_eq!(mid.label, "object");
    assert_eq!(mid.box_norm, [0.47, 0.47, 0.53, 0.53]);
    let edge = parse(json!({"strategy":"ibvs_mask","label":null,"box_norm":null,"point_norm":[0,1]})).unwrap();
    assert_eq!(edge.box_norm, [0.0, 0.97, 0.03, 1.0]);
    let both =
        parse(json!({"point_norm":[0,1],"label":"cup","box_norm":[0.1,0.2,0.3,0.4]})).unwrap();
    assert_eq!(
        (both.label.as_str(), both.box_norm, both.point_norm),
        ("cup", [0.1, 0.2, 0.3, 0.4], None)
    );
    for bad in [
        json!([0.5]),
        json!([0, 1.01]),
        json!(["1", 0]),
        json!([true, 1]),
        json!([0, 0, 0]),
    ] {
        assert!(parse(json!({"point_norm":bad,"label":"cup","box_norm":[0,0,1,1]})).is_err());
    }
    assert!(parse(json!({"box_norm":[0,0,1,1]})).is_err());
    assert!(parse(json!({"label":"cup"})).is_err());
}

async fn assert_refused(sc: &Scene, body: Value, code: &str, field: &str) {
    let source = RecordingSource::unreachable();
    let dry = grasp::dry_run_task(&sc.sup, &source, &body).await.fields();
    assert_eq!(dry["reachable"], false, "{dry:?}");
    assert_eq!(dry["code"], code, "{dry:?}");
    assert!(dry["message"].as_str().unwrap().contains(field), "{dry:?}");
    let live = sc.prepare_live(&body).await.err().expect("must refuse before planning");
    let api = armd::api::rest::ApiError::from(live);
    assert_eq!(api.code.as_deref().unwrap_or(&api.error), code);
    assert!(api.message.contains(field), "{}", api.message);
    assert_eq!(source.mode_calls.load(Ordering::SeqCst), 0);
    assert!(sc.sup.hub().latest().is_none_or(|s| s.obs.action.is_none()));
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ibvs_selection_and_torque_errors_match_dry_run_and_live() {
    for owner in Owner::BOTH {
        let sc = calibrated_scene(owner).await;
        for strategy in [Value::Null, json!("legacy"), json!("adaptive")] {
            assert_refused(&sc, json!({"strategy": strategy, "point_norm":[0.5,0.5]}),
                "INVALID_COMMAND", "point_norm").await;
        }
        for torque in [0.001, 1.01, 1e100] {
            assert_refused(&sc, json!({"strategy":"ibvs","point_norm":[0.5,0.5],"close_torque_nm":torque}),
                "INVALID_COMMAND", "close_torque_nm").await;
        }
        assert_refused(&sc, json!({"task":"pick","point_norm":[0.5,0.5],"measurement_ref":"bad"}),
            "UNSUPPORTED", "measurement_ref").await;
        let pending = sc.prepare_live(&json!({"task":"pick","point_norm":[0.5,0.5],"close_torque_nm":0.2})).await.unwrap();
        assert_eq!(pending.request.planner, Planner::IbvsMask);
        assert_eq!(pending.request.close_torque_nm, Some(0.2));
        sc.stop();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn suction_refuses_gripper_only_parameters_before_tool_io() {
    let mut pack = armd::tool::load_tool_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/kits/recamera-b601dm/tools/electronic-sucker/tool.json"
    )).unwrap();
    pack.tcp_offset = Some([0.105, 0.0, 0.0]);
    let mut cfg = armd::tool::apply_tool_overlay(&ArmConfig::rebot_dm(), &pack).unwrap();
    cfg.active_tool.commissioning_required = false;
    let setup = GraspSetup::default().patched(&json!({"tasks":{"pick":{"planner":"ibvs_mask"}}})).unwrap();
    cfg.grasp = Some(setup.clone());
    assert!(Planner::TopDown.availability(&cfg).is_ok());
    assert!(Planner::IbvsMask.availability(&cfg).is_err());
    for owner in Owner::BOTH {
        let sc = Scene::start(owner, cfg.clone(), setup.clone(), vec![0.0; cfg.dof]).await;
        assert_refused(&sc, json!({"strategy":"ibvs","point_norm":[0.5,0.5]}), "UNSUPPORTED", "ibvs_mask").await;
        assert_refused(&sc, json!({"task":"pick","point_norm":[0.5,0.5]}), TASK_UNSUPPORTED, "ibvs_mask").await;
        assert_refused(&sc, json!({"label":"sheet","box_norm":[0.4,0.4,0.6,0.6],"close_torque_nm":0.2}),
            "UNSUPPORTED", "close_torque_nm").await;
        sc.stop();
    }
}

#[test]
fn public_strategy_parser_retains_legacy_type_and_semantics() {
    use armd::grasp_select::Strategy;
    let result: Option<Strategy> = grasp::parse_explicit_strategy(&json!({"strategy":"adaptive"})).unwrap();
    assert_eq!(result, Some(Strategy::Adaptive));
    assert_eq!(grasp::parse_explicit_strategy(&json!({})).unwrap(), None);
    assert_eq!(grasp::parse_explicit_strategy(&json!({"strategy":"legacy"})).unwrap(), Some(Strategy::Legacy));
    assert!(grasp::parse_explicit_strategy(&json!({"strategy":"ibvs"})).is_err());
}

#[tokio::test]
async fn ibvs_rejects_placeholder_intrinsics_before_a_child_can_start() {
    for owner in Owner::BOTH {
        let (mut cfg, setup) = mounted_dm();
        cfg.gripper_policy.as_mut().unwrap().jaw_opening = Some(armd::model::JawOpening {
            calibrated: true, ..armd::model::JawOpening::sim_default()
        });
        let sc = Scene::start(owner, cfg, setup, vec![0.0;7]).await;
        assert_refused(&sc, json!({"strategy":"ibvs","label":"cup","box_norm":[0.1,0.1,0.3,0.3]}),
            "UNSUPPORTED", "intrinsics").await;
        sc.stop();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ibvs_begin_rechecks_owner_before_installing_a_prepared_plan() {
    let scene = calibrated_scene(Owner::Legacy).await;
    for owner in Owner::BOTH {
        let pending = scene.prepare_live(&json!({"point_norm":[0.5,0.5],"strategy":"ibvs"})).await.unwrap();
        let planned = grasp::plan(pending).unwrap();
        assert_eq!(planned.request.planner, Planner::IbvsMask);
        // A plan prepared on a trusted simulator cannot confer authority on a different owner.
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
        let src = Arc::new(RecordingSource::unreachable());
        let handle = if owner == Owner::Executor {
            let handle = sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(5))).await.unwrap();
            let hub = sup.hub();
            tokio::time::timeout(Duration::from_secs(2), async {
                while hub.latest().is_none_or(|s| s.rt.owner.boot.is_zero()) {
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
            }).await.unwrap();
            Some(handle)
        } else {
            None
        };
        let stamp = sup.capture_admission_stamp();
        let result = match owner {
            Owner::Legacy => {
                let mut inner = sup.inner().write().await;
                grasp::begin_with_stamp(&mut inner, stamp, &sup, src.clone(), planned)
            }
            Owner::Executor => grasp::begin_executor(&sup, stamp, src.clone(), planned).await,
        };
        assert!(matches!(result, Err(ArmError::Rejected { status: 403, code, .. }) if code == "UNSUPPORTED"));
        assert!(sup.get_observation().await.action.is_none());
        assert_eq!(src.mode_calls.load(Ordering::SeqCst), 0);
        if let Some(handle) = handle {
            handle.stop_and_join();
        }
    }
    scene.stop();
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ibvs_companion_payload_and_malformed_frame_id() {
    for owner in Owner::BOTH {
        let sc = calibrated_scene(owner).await;
        let src = RecordingSource::unreachable();
        let companion_box = json!({
            "strategy": "ibvs",
            "label": "object",
            "box_norm": [0.47, 0.47, 0.53, 0.53],
        });
        let dry = grasp::dry_run_task(&sc.sup, &src, &companion_box).await.fields();
        assert_eq!(dry["reachable"], true, "{owner:?}: {dry:?}");
        assert_eq!(dry["planner"], "ibvs_mask");
        assert_eq!(src.mode_calls.load(Ordering::SeqCst), 0);

        assert_refused(
            &sc,
            json!({"strategy": "ibvs", "point_norm": [0.5, 0.5], "frame_id": "bad"}),
            "INVALID_COMMAND",
            "frame_id",
        )
        .await;
        sc.stop();
    }
}
