use super::chunking_ring_tests::{
    make_chunk_snapshot_and_contract, make_constant_chunk, CountingChunkBackend,
};
use super::*;
use std::sync::atomic::Ordering;

#[test]
fn chunking_commit_gate_drops_source_expiring_before_commit_in_same_period_and_replans() {
    let state_dim = ArmConfig::default().dof;
    let state = vec![0.0f32; state_dim];
    let c0 = make_constant_chunk(state_dim, &[0.1, 0.2, 0.3, 0.4]);
    let c1 = make_constant_chunk(state_dim, &[0.5, 0.6, 0.7, 0.8]);
    let origin = Instant::now();
    let period_ns = Duration::from_millis(50).as_nanos(); // 20 Hz

    // 20 Hz, replan_every=4 -> fresh limit=100ms, cached limit=300ms.
    let (snap, contract, cfg) = make_chunk_snapshot_and_contract(4, 4, None);
    let (backend, calls) = CountingChunkBackend::new(state_dim, 4 * state_dim, vec![c0, c1]);
    let mut prep =
        PreparedPolicy::from_backend(snap, contract, Box::new(backend), &cfg).unwrap();
    let gate_params = CommitGateParams {
        max_fresh_joint_age_ms: 100,
        max_cached_joint_age_ms: 300,
        max_fresh_vision_age_ms: None,
        max_cached_vision_age_ms: None,
        horizon_ms: 200,
        vision_generation: None,
        vision_target: None,
        live_ticket_ctx: None,
        embedding_clock_override_ms: None,
    };

    // Period 0: fresh inference with base age 90 ms; at t=5ms age=95ms <= 100ms -> submits c0[0].
    let src0 = ChunkSource::from_joint(origin, Some(90));
    prep.plan_chunk_step(&state, None, 0, src0, None).unwrap();
    let d0 = prep
        .commit_gate(origin + Duration::from_millis(5), origin, period_ns, None, &gate_params)
        .unwrap();
    assert!(matches!(d0, CommitGateDecision::Submit { commit_period: 0, .. }));
    assert_eq!(calls.load(Ordering::Relaxed), 1);

    // Part 1: fresh inference inside the limit at plan_chunk_step (age 94 ms <= 100 ms)
    // that expires before commit within the SAME period (period 0, age 107 ms > 100 ms)
    // -> not submitted, chunk dropped, forced replan on period 1.
    let (snap_b, contract_b, cfg_b) = make_chunk_snapshot_and_contract(4, 4, None);
    let (backend_b, calls_b) = CountingChunkBackend::new(
        state_dim,
        4 * state_dim,
        vec![
            make_constant_chunk(state_dim, &[0.1, 0.2, 0.3, 0.4]),
            make_constant_chunk(state_dim, &[0.5, 0.6, 0.7, 0.8]),
        ],
    );
    let mut prep_b =
        PreparedPolicy::from_backend(snap_b, contract_b, Box::new(backend_b), &cfg_b).unwrap();
    let src_fresh = ChunkSource::from_joint(origin, Some(92));
    let fresh_plan_limits = ChunkFreshnessLimits {
        now: origin + Duration::from_millis(2),
        max_source_joint_age_ms: 300,
        max_source_vision_age_ms: None,
        horizon_ms: 200,
        vision_generation: None,
        vision_target: None,
        live_ticket_ctx: None,
    };
    prep_b
        .plan_chunk_step(&state, None, 0, src_fresh, Some(&fresh_plan_limits))
        .unwrap();
    assert_eq!(calls_b.load(Ordering::Relaxed), 1);
    let d_exp = prep_b
        .commit_gate(origin + Duration::from_millis(15), origin, period_ns, None, &gate_params)
        .unwrap();
    assert_eq!(d_exp, CommitGateDecision::Skip { commit_period: 0 });
    assert_eq!(prep_b.chunk_buffer_len(), 0, "expired chunk must be dropped");

    // Next period (period 1, t=52ms): fresh source replans immediately -> calls_b == 2, submits c1[0]=0.5.
    let src_next = ChunkSource::from_joint(origin + Duration::from_millis(50), Some(5));
    prep_b
        .plan_chunk_step(&state, None, 1, src_next, None)
        .unwrap();
    assert_eq!(calls_b.load(Ordering::Relaxed), 2);
    let d_next = prep_b
        .commit_gate(origin + Duration::from_millis(52), origin, period_ns, None, &gate_params)
        .unwrap();
    match d_next {
        CommitGateDecision::Submit { target, commit_period } => {
            assert_eq!(commit_period, 1);
            assert!((target[0] - 0.5).abs() < 1e-6);
        }
        other => panic!("expected replanned Submit on period 1, got {other:?}"),
    }

    // Part 2: cached entry inside cached limit (200 ms) during plan_chunk_step in period 2
    // (t=105ms, age=195ms <= 200ms) that expires before commit within the SAME period 2
    // (t=115ms, age=205ms > 200ms) -> not submitted, chunk dropped, forced replan on period 3.
    let (snap_c, contract_c, cfg_c) = make_chunk_snapshot_and_contract(4, 4, None);
    let (backend_c, calls_c) = CountingChunkBackend::new(
        state_dim,
        4 * state_dim,
        vec![
            make_constant_chunk(state_dim, &[0.1, 0.2, 0.3, 0.4]),
            make_constant_chunk(state_dim, &[0.5, 0.6, 0.7, 0.8]),
        ],
    );
    let mut prep_c =
        PreparedPolicy::from_backend(snap_c, contract_c, Box::new(backend_c), &cfg_c).unwrap();
    let cached_gate = CommitGateParams {
        max_fresh_joint_age_ms: 100,
        max_cached_joint_age_ms: 200,
        max_fresh_vision_age_ms: None,
        max_cached_vision_age_ms: None,
        horizon_ms: 100,
        vision_generation: None,
        vision_target: None,
        live_ticket_ctx: None,
        embedding_clock_override_ms: None,
    };
    prep_c
        .plan_chunk_step(&state, None, 0, ChunkSource::from_joint(origin, Some(90)), None)
        .unwrap();
    assert!(matches!(
        prep_c.commit_gate(origin + Duration::from_millis(2), origin, period_ns, None, &cached_gate).unwrap(),
        CommitGateDecision::Submit { commit_period: 0, .. }
    ));
    // Period 2 ([100ms, 150ms)): at t=105ms age=195ms <= 200ms (passes pruning),
    // then at commit t=115ms (STILL period 2!) age=205ms > 200ms -> Skip & drop chunk.
    let plan_limits_p2 = ChunkFreshnessLimits {
        now: origin + Duration::from_millis(105),
        max_source_joint_age_ms: 200,
        max_source_vision_age_ms: None,
        horizon_ms: 100,
        vision_generation: None,
        vision_target: None,
        live_ticket_ctx: None,
    };
    prep_c
        .plan_chunk_step(
            &state,
            None,
            2,
            ChunkSource::from_joint(origin + Duration::from_millis(105), Some(5)),
            Some(&plan_limits_p2),
        )
        .unwrap();
    assert_eq!(calls_c.load(Ordering::Relaxed), 1, "still inside limit during plan_chunk_step");
    let d_cached_exp = prep_c
        .commit_gate(
            origin + Duration::from_millis(115),
            origin,
            period_ns,
            Some(0),
            &cached_gate,
        )
        .unwrap();
    assert_eq!(d_cached_exp, CommitGateDecision::Skip { commit_period: 2 });
    assert_eq!(prep_c.chunk_buffer_len(), 0);
    // Period 3 (t=152ms): replans c1!
    prep_c
        .plan_chunk_step(
            &state,
            None,
            3,
            ChunkSource::from_joint(origin + Duration::from_millis(150), Some(5)),
            None,
        )
        .unwrap();
    assert_eq!(calls_c.load(Ordering::Relaxed), 2);
    let d_replan = prep_c
        .commit_gate(
            origin + Duration::from_millis(152),
            origin,
            period_ns,
            Some(0),
            &cached_gate,
        )
        .unwrap();
    match d_replan {
        CommitGateDecision::Submit { target, commit_period } => {
            assert_eq!(commit_period, 3);
            assert!((target[0] - 0.5).abs() < 1e-6);
        }
        other => panic!("expected replanned Submit on period 3, got {other:?}"),
    }
}

#[test]
fn chunking_commit_gate_rejects_old_target_when_period_boundary_passes_before_submit() {
    let state_dim = ArmConfig::default().dof;
    let state = vec![0.0f32; state_dim];
    let c0 = make_constant_chunk(state_dim, &[0.05, 0.15, 0.25, 0.35]);
    let origin = Instant::now();
    let period_ns = Duration::from_millis(50).as_nanos();
    let gate_params = CommitGateParams {
        max_fresh_joint_age_ms: 100,
        max_cached_joint_age_ms: 300,
        max_fresh_vision_age_ms: None,
        max_cached_vision_age_ms: None,
        horizon_ms: 200,
        vision_generation: None,
        vision_target: None,
        live_ticket_ctx: None,
        embedding_clock_override_ms: None,
    };

    let (snap, contract, cfg) = make_chunk_snapshot_and_contract(4, 4, None);
    let (backend, _) = CountingChunkBackend::new(state_dim, 4 * state_dim, vec![c0]);
    let mut prep =
        PreparedPolicy::from_backend(snap, contract, Box::new(backend), &cfg).unwrap();

    // Planned and pruned at t=48ms (period 0 -> staged target is c0[0]=0.05),
    // then 50ms boundary passes before submit (t=52ms -> period 1):
    // old period-0 target (0.05) must NOT be submitted; period-1 slot (0.15) is selected.
    prep.plan_chunk_step(
        &state,
        None,
        0,
        ChunkSource::from_joint(origin + Duration::from_millis(45), Some(2)),
        None,
    )
    .unwrap();
    let d1 = prep
        .commit_gate(origin + Duration::from_millis(52), origin, period_ns, None, &gate_params)
        .unwrap();
    match d1 {
        CommitGateDecision::Submit { target, commit_period } => {
            assert_eq!(commit_period, 1);
            assert!(
                (target[0] - 0.15).abs() < 1e-6,
                "old period-0 target (0.05) must not be submitted after boundary; got {}",
                target[0]
            );
        }
        other => panic!("expected Submit for period 1, got {other:?}"),
    }

    // Now plan at t=198ms (period 3, the LAST slot c0[3]=0.35), then 200ms boundary passes
    // before commit (t=202ms -> period 4, missing from buffer) -> Skip, old 0.35 NOT submitted.
    prep.plan_chunk_step(
        &state,
        None,
        3,
        ChunkSource::from_joint(origin + Duration::from_millis(195), Some(2)),
        None,
    )
    .unwrap();
    let d4 = prep
        .commit_gate(
            origin + Duration::from_millis(202),
            origin,
            period_ns,
            Some(1),
            &gate_params,
        )
        .unwrap();
    assert_eq!(d4, CommitGateDecision::Skip { commit_period: 4 });
    assert_eq!(prep.chunk_buffer_len(), 0);
}

#[test]
fn chunking_commit_gate_evaluates_embedding_deadline_against_gate_now() {
    let state_dim = ArmConfig::default().dof;
    let state = vec![0.0f32; state_dim];
    let origin = Instant::now();
    let origin_ms = monotonic_ms_at(origin);
    let period_ns = Duration::from_millis(50).as_nanos();

    // Ticket deadline is origin_ms + 30 ms; live_ticket_ctx carries an earlier sample (origin_ms + 5 ms).
    let ticket = InferenceTicket::new(
        1,
        7,
        1,
        Some(3),
        10,
        1,
        origin_ms + 60_000,
        origin_ms + 30,
        origin_ms + 1_000,
    );
    let earlier_ctx = TicketVerificationContext {
        policy_instance_id: Some(1),
        lease_generation: Some(7),
        producer_epoch: Some(1),
        model_generation: Some(3),
        invalidation_generation: 10,
        clock_handshake_generation: 1,
        now_armd_ms: origin_ms + 5, // earlier sample: would falsely pass if not recomputed from gate `now`
    };

    // Case 1: chunk_size=4 fresh inference — deadline passes at t=20ms, expires at t=40ms (still period 0).
    let c0 = make_constant_chunk(state_dim, &[0.1, 0.2, 0.3, 0.4]);
    let (snap, contract, cfg) = make_chunk_snapshot_and_contract(4, 2, None);
    let (backend, _) = CountingChunkBackend::new(state_dim, 4 * state_dim, vec![c0]);
    let mut prep =
        PreparedPolicy::from_backend(snap, contract, Box::new(backend), &cfg).unwrap();
    let mut src = ChunkSource::from_joint(origin, Some(5));
    src.embedding_ticket = Some(ticket);
    let gate_params = CommitGateParams {
        max_fresh_joint_age_ms: 100,
        max_cached_joint_age_ms: 200,
        max_fresh_vision_age_ms: None,
        max_cached_vision_age_ms: None,
        horizon_ms: 100,
        vision_generation: None,
        vision_target: None,
        live_ticket_ctx: Some(earlier_ctx.clone()),
        embedding_clock_override_ms: None,
    };
    prep.plan_chunk_step(&state, None, 0, src, None).unwrap();
    // Gate `now` = origin + 40 ms (> deadline origin_ms + 30 ms) -> must Skip and clear ring,
    // ignoring earlier_ctx.now_armd_ms (origin_ms + 5 ms).
    let d_exp = prep
        .commit_gate(
            origin + Duration::from_millis(40),
            origin,
            period_ns,
            None,
            &gate_params,
        )
        .unwrap();
    assert_eq!(d_exp, CommitGateDecision::Skip { commit_period: 0 });
    assert_eq!(prep.chunk_buffer_len(), 0);

    // Re-plan and check at gate `now` = origin + 20 ms (<= deadline) -> Submit succeeds.
    prep.plan_chunk_step(&state, None, 0, src, None).unwrap();
    assert!(matches!(
        prep.commit_gate(
            origin + Duration::from_millis(20),
            origin,
            period_ns,
            None,
            &gate_params,
        )
        .unwrap(),
        CommitGateDecision::Submit { commit_period: 0, .. }
    ));

    // Case 2: chunk_size=1 also evaluates the embedding deadline against gate `now`.
    let c1 = make_constant_chunk(state_dim, &[0.25]);
    let (snap1, contract1, cfg1) = make_chunk_snapshot_and_contract(1, 1, None);
    let (backend1, _) = CountingChunkBackend::new(state_dim, state_dim, vec![c1]);
    let mut prep1 =
        PreparedPolicy::from_backend(snap1, contract1, Box::new(backend1), &cfg1).unwrap();
    prep1.plan_chunk_step(&state, None, 0, src, None).unwrap();
    assert_eq!(
        prep1
            .commit_gate(
                origin + Duration::from_millis(40),
                origin,
                period_ns,
                None,
                &gate_params,
            )
            .unwrap(),
        CommitGateDecision::Skip { commit_period: 0 }
    );
}

#[tokio::test]
async fn chunking_overrunning_replan_commits_current_period_or_nothing() {
    // Part A: 60 ms replan at 20 Hz (50 ms period) starting in period 0 with chunk_size=4
    // lands in period 1 -> action submitted must be chunk[1] (0.15), not chunk[0] (0.05).
    let (snap, contract, cfg) = make_chunk_snapshot_and_contract(4, 2, None);
    let dim = cfg.dof;
    let c0 = make_constant_chunk(dim, &[0.05, 0.15, 0.25, 0.35]);
    let (backend, _) = CountingChunkBackend::new(dim, 4 * dim, vec![c0]);
    let prep = PreparedPolicy::from_backend(snap, contract, Box::new(backend), &cfg)
        .unwrap()
        .with_infer_delay(Duration::from_millis(60));

    let sup = Arc::new(ArmSupervisor::new(cfg.clone()));
    let lease_gen = sup.acquire_lease("chunk-overrun-a").await.unwrap();
    let action_id = {
        let mut inner = sup.inner().write().await;
        let epoch_id = inner.safety.epoch_id();
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        SupervisorInner::begin_policy_run(admitted, PolicyRunStart {
                epoch_id,
                connection_id: "chunk-overrun-a".into(),
                lease_generation: lease_gen,
                policy_id: "chunk_overrun_a".into(),
                artifact_digest: prep.artifact_digest().to_string(),
                backend: prep.backend_name().to_string(),
                mode: PolicyMode::Shadow,
                sim_only: true,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })
            .unwrap()
    };
    let handle = spawn_policy_runner(
        sup.clone(),
        action_id,
        prep,
        20.0,
        compute_policy_deadline(Some(0.095)).unwrap(),
        None,
        None,
    );
    handle.await.unwrap();
    let obs = sup.get_observation().await;
    let pol = obs.policy.expect("policy observation");
    assert_eq!(pol.steps, 1, "expected exactly 1 committed step before 95 ms deadline");
    let first_target = pol.last_shadow_target.expect("shadow target");
    assert!(
        (first_target[0] - 0.15).abs() < 1e-6,
        "60 ms replan at 20 Hz must commit period 1 (0.15), not period 0 (0.05); got {}",
        first_target[0]
    );

    // Part B: 115 ms replan at 20 Hz with chunk_size=2 lands in period >= 2, which the
    // 2-slot chunk [0, 1] cannot cover -> nothing is submitted on that tick.
    let (snap2, contract2, cfg2) = make_chunk_snapshot_and_contract(2, 2, None);
    let c_short = make_constant_chunk(dim, &[0.05, 0.15]);
    let (backend2, _) = CountingChunkBackend::new(dim, 2 * dim, vec![c_short]);
    let prep2 = PreparedPolicy::from_backend(snap2, contract2, Box::new(backend2), &cfg2)
        .unwrap()
        .with_infer_delay(Duration::from_millis(115));

    let sup2 = Arc::new(ArmSupervisor::new(cfg2));
    let lease_gen2 = sup2.acquire_lease("chunk-overrun-b").await.unwrap();
    let action_id2 = {
        let mut inner = sup2.inner().write().await;
        let epoch_id = inner.safety.epoch_id();
        let stamp = inner.current_admission_stamp();
        let admitted = inner.check_admission(stamp).unwrap();
        SupervisorInner::begin_policy_run(admitted, PolicyRunStart {
                epoch_id,
                connection_id: "chunk-overrun-b".into(),
                lease_generation: lease_gen2,
                policy_id: "chunk_overrun_b".into(),
                artifact_digest: prep2.artifact_digest().to_string(),
                backend: prep2.backend_name().to_string(),
                mode: PolicyMode::Shadow,
                sim_only: true,
                max_first_step_rad: None,
                max_step_rad: None,
                tag: None,
                i_am_at_the_arm: false,
                verified_release_gate: None,
            })
            .unwrap()
    };
    let handle2 = spawn_policy_runner(
        sup2.clone(),
        action_id2,
        prep2,
        20.0,
        compute_policy_deadline(Some(0.14)).unwrap(),
        None,
        None,
    );
    handle2.await.unwrap();
    let obs2 = sup2.get_observation().await;
    let pol2 = obs2.policy.expect("policy observation");
    assert_eq!(pol2.steps, 0, "overrun past chunk buffer must submit nothing");
    assert!(pol2.last_shadow_target.is_none());
}

#[test]
fn chunking_manifest_rejects_invalid_specs() {
    let base = serde_json::json!({
        "format": "rebot-onnx-policy/v1",
        "name": "bad_chunk",
        "unit_mode": "rad",
        "action_dim": 7,
        "action_space": "joint_positions",
        "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6", "g"],
        "model_file": "model.rmlp"
    });
    for bad_chunk in [
        serde_json::json!({"chunk_size": 0}),
        serde_json::json!({"chunk_size": 4, "replan_every": 5}),
        serde_json::json!({"chunk_size": 4, "replan_every": 0}),
        serde_json::json!({"chunk_size": 4, "temporal_ensemble_k": -0.1}),
        serde_json::json!({"chunk_size": 4, "temporal_ensemble_k": 100.001}),
        serde_json::json!({"chunk_size": 4, "temporal_ensemble_k": 1.0e300}),
        serde_json::json!({"chunk_size": 4, "temporal_ensemble_k": "0.1"}),
        serde_json::json!({"chunk_size": 200}), // > MAX_CHUNK_SIZE
    ] {
        let mut pj = base.clone();
        pj["chunking"] = bad_chunk;
        assert!(
            StrictPolicyContract::parse(&serde_json::to_vec(&pj).unwrap()).is_err(),
            "expected invalid chunking manifest to fail: {pj}"
        );
    }
    // Boundary values 0.0 and 100.0 are accepted for temporal_ensemble_k.
    for ok_k in [0.0f64, 0.01, 100.0] {
        let mut pj = base.clone();
        pj["chunking"] = serde_json::json!({"chunk_size": 4, "replan_every": 2, "temporal_ensemble_k": ok_k});
        let c = StrictPolicyContract::parse(&serde_json::to_vec(&pj).unwrap()).unwrap();
        assert_eq!(c.chunking.temporal_ensemble_k, Some(ok_k as f32));
    }
    // Mismatched outputs.action.shape when chunk_size=4 (expected 28, given 7)
    let mut pj = base.clone();
    pj["chunking"] = serde_json::json!({"chunk_size": 4, "replan_every": 2});
    pj["outputs"] = serde_json::json!({"action": {"name": "a", "shape": [1, 7]}});
    assert!(StrictPolicyContract::parse(&serde_json::to_vec(&pj).unwrap()).is_err());

    // Unflattened [K, D] and [1, K, D] output shapes are rejected with instructions to export [1, K*D].
    for unflat in [serde_json::json!([4, 7]), serde_json::json!([1, 4, 7])] {
        let mut pj = base.clone();
        pj["chunking"] = serde_json::json!({"chunk_size": 4, "replan_every": 2});
        pj["outputs"] = serde_json::json!({"action": {"name": "a", "shape": unflat}});
        let err = StrictPolicyContract::parse(&serde_json::to_vec(&pj).unwrap()).unwrap_err();
        let msg = err.to_string();
        assert!(
            msg.contains("[1, 28]"),
            "expected error to recommend flattened [1, 28], got: {msg}"
        );
    }
    // Flattened [1, K*D] and [K*D] output shapes are accepted.
    for flat in [serde_json::json!([1, 28]), serde_json::json!([28])] {
        let mut pj = base.clone();
        pj["chunking"] = serde_json::json!({"chunk_size": 4, "replan_every": 2});
        pj["outputs"] = serde_json::json!({"action": {"name": "a", "shape": flat}});
        assert!(StrictPolicyContract::parse(&serde_json::to_vec(&pj).unwrap()).is_ok());
    }
}

#[test]
#[ignore = "requires local exported bundle path via REBOT_TEST_RECAMERA_BUNDLE"]
fn loads_and_steps_exported_microduck_recamera_bundle_when_present() {
    let Some(bundle_env) = std::env::var_os("REBOT_TEST_RECAMERA_BUNDLE") else {
        eprintln!("skipped: REBOT_TEST_RECAMERA_BUNDLE is not set");
        return;
    };
    let bundle = PathBuf::from(bundle_env);
    if !bundle.join("policy.json").is_file() {
        eprintln!(
            "skipped: policy.json not found in REBOT_TEST_RECAMERA_BUNDLE ({})",
            bundle.display()
        );
        return;
    }
    let snap = PolicySnapshot::load_from_dir(&bundle).expect("load_from_dir");
    let contract = StrictPolicyContract::parse(&snap.policy_json_bytes).expect("parse contract");
    assert_eq!(contract.chunking.chunk_size, 24);
    assert_eq!(contract.chunking.replan_every, 2);
    assert_eq!(contract.expected_input_dim(), 135);
    assert_eq!(contract.expected_output_dim(), 168);

    let backend = super::super::load_backend(&snap, &contract).expect("load RMLP backend");
    assert_eq!(backend.backend_name(), "mlp");
    let mut cfg = ArmConfig::default();
    cfg.dof = 7;
    cfg.joint_names = vec![
        "joint1".into(),
        "joint2".into(),
        "joint3".into(),
        "joint4".into(),
        "joint5".into(),
        "joint6".into(),
        "gripper".into(),
    ];
    while cfg.limits.len() < 7 {
        cfg.limits.push(cfg.limits[0].clone());
    }
    for (i, name) in cfg.joint_names.iter().enumerate() {
        cfg.limits[i].name = name.clone();
    }
    let mut prep = PreparedPolicy::from_backend(snap, contract, backend, &cfg).expect("from_backend");
    let warm = prep.warmup(5, Duration::from_secs(5)).expect("warmup");
    let state = vec![0.0f32; cfg.dof];
    let emb = vec![0.0f32; 128];
    for _ in 0..6 {
        let act = prep.step_infer_with_vision(&state, Some(&emb)).expect("step_infer_with_vision");
        assert_eq!(act.len(), cfg.dof);
        assert!(act.iter().all(|v| v.is_finite()));
    }
    eprintln!("microduck recamera_bundle RMLP warmup p50={}us max={}us", warm.p50, warm.max);
}

#[cfg(not(target_arch = "wasm32"))]
async fn start_executor_shadow_run(
    sup: &Arc<ArmSupervisor>,
    handle: &crate::rt_core::executor::RtExecutorHandle,
    client_id: u64,
    conn_name: &str,
    lease_gen: u64,
    epoch_id: u64,
    prep: &PreparedPolicy,
    fps: f64,
    deadline: Option<Instant>,
) -> (u64, crate::rt_core::requests::policy::PolicyTokenGuard) {
    use crate::model::HolderLabel;
    use crate::rt_core::broker::{ActionId, Authority, ClientId, Reply};
    use crate::rt_core::requests::lease::ConnectionHandle;
    use crate::rt_core::requests::policy::{
        BeginPolicySpec, PolicyCommand, ReservePolicyLoadSpec,
    };

    let token_guard = sup.policy_cancel_slots().claim_slot().unwrap();
    let conn = ConnectionHandle::try_new(client_id, conn_name).unwrap();
    let _ = handle.open_connection_async(client_id).await.unwrap();
    let authority = Authority {
        lease_generation: lease_gen,
        epoch: epoch_id,
        stop_generation: sup.current_stop_gen(),
        config_revision: 0,
        parent_generation: 0,
    };
    let boot = handle.boot();
    let res_r = handle
        .submit_policy_command_async(
            ClientId(client_id),
            1,
            authority,
            Instant::now() + Duration::from_secs(2),
            PolicyCommand::ReserveLoad(ReservePolicyLoadSpec {
                load_token: token_guard.token(),
                cancel_slot: token_guard.slot(),
                admission_request_id: 1,
                prepared_boot: boot,
                connection: conn,
                mode: PolicyMode::Shadow,
                sim_only: true,
                i_am_at_the_arm: false,
                operator: crate::auth::OperatorGrant::unenforced(),
                reservation_expires_at: Instant::now() + Duration::from_secs(10),
            }),
            |req_id| token_guard.record_admitted_req(req_id.0),
        )
        .await
        .unwrap();
    assert!(matches!(res_r, Reply::Ack { .. }), "ReserveLoad failed: {res_r:?}");

    let begin_r = handle
        .submit_policy_command_async(
            ClientId(client_id),
            2,
            authority,
            Instant::now() + Duration::from_secs(2),
            PolicyCommand::BeginPolicy(BeginPolicySpec {
                load_token: token_guard.token(),
                cancel_slot: token_guard.slot(),
                admission_request_id: 1,
                prepared_boot: boot,
                connection: conn,
                operator: crate::auth::OperatorGrant::unenforced(),
                calibration_revision: 0,
                policy_id: HolderLabel::new("exec_chunk"),
                artifact_digest: HolderLabel::new(prep.artifact_digest()),
                backend: HolderLabel::new(prep.backend_name()),
                mode: PolicyMode::Shadow,
                sim_only: true,
                i_am_at_the_arm: false,
                max_first_step_rad: DEFAULT_MAX_FIRST_STEP_RAD,
                max_step_rad: None,
                max_input_age_ms: max_policy_input_age_ms(fps),
                max_vision_age_ms: prep.contract().vision.as_ref().map(|v| v.max_staleness_ms),
                vision_stale_hold: prep
                    .contract()
                    .vision
                    .as_ref()
                    .is_some_and(|v| v.on_stale == VisionStalePolicy::Hold),
                period_us: period_us_for_fps(fps),
                deadline,
                has_verified_release_gate: false,
                gate_policy_sha256: HolderLabel::new(""),
                gate_calibration_digest: HolderLabel::new(""),
                gate_max_speed_scale: 1.0,
                gate_is_production_release: false,
                production_qualified_verified: false,
                residual_enabled: prep.residual_enabled(),
            }),
            |req_id| token_guard.record_admitted_req(req_id.0),
        )
        .await
        .unwrap();
    let action_id = match begin_r {
        Reply::Ack {
            action: Some(ActionId(id)),
            ..
        } => id,
        other => panic!("BeginPolicy failed: {other:?}"),
    };
    (action_id, token_guard)
}

#[cfg(not(target_arch = "wasm32"))]
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn chunking_executor_replan_cadence_overrun_commit_gate_and_vision_hold_clear() {
    use crate::grasp::Detection;
    use crate::rt_core::broker::ClientId;
    use crate::rt_core::executor::ExecutorConfig;
    use std::sync::atomic::AtomicBool;
    use super::super::vision::PolicyVisionFrame;

    // Part A: chunk_size=4, replan_every=4 at 20 Hz on OWNER_EXECUTOR serves cached slots
    // without replanning every tick (proves ChunkRunContext does not spuriously clear ring).
    let (snap_a, contract_a, cfg_a) = make_chunk_snapshot_and_contract(4, 4, None);
    let dim = cfg_a.dof;
    let c_a = make_constant_chunk(dim, &[0.02, 0.04, 0.06, 0.08]);
    let (backend_a, calls_a) = CountingChunkBackend::new(dim, 4 * dim, vec![c_a]);
    let prep_a = PreparedPolicy::from_backend(snap_a, contract_a, Box::new(backend_a), &cfg_a)
        .unwrap();

    let sup_a = Arc::new(ArmSupervisor::new(cfg_a));
    let lease_a = sup_a.acquire_lease("exec-chunk-a").await.unwrap();
    let exec_a = sup_a
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    let deadline_wait = Instant::now() + Duration::from_secs(2);
    while sup_a.hub().latest().is_none() && Instant::now() < deadline_wait {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let epoch_a = sup_a.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    let dl_a = compute_policy_deadline(Some(0.185)).unwrap();
    let (aid_a, guard_a) = start_executor_shadow_run(
        &sup_a, &exec_a, 101, "exec-chunk-a", lease_a, epoch_a, &prep_a, 20.0, dl_a,
    )
    .await;
    let runner_a = spawn_executor_policy_runner(ExecutorPolicyRunParams {
        supervisor: sup_a.clone(),
        handle: exec_a.clone(),
        client: ClientId(101),
        action_id: aid_a,
        lease_generation: lease_a,
        epoch_id: epoch_a,
        mode: PolicyMode::Shadow,
        prepared: prep_a,
        fps: 20.0,
        deadline: dl_a,
        vision_source: None,
        sandbox: None,
        verified_release_gate: None,
        policy_live_allowed: true,
        has_driver: false,
        token_guard: guard_a,
        pending_qual_guard: None,
        policy_run_use_guard: None,
    });
    runner_a.await.unwrap();
    let obs_a = sup_a.get_observation().await;
    let pol_a = obs_a.policy.expect("policy obs a");
    let n_calls_a = calls_a.load(Ordering::Relaxed);
    assert!(
        pol_a.steps >= 3,
        "expected >= 3 committed steps over 185 ms at 20 Hz, got {}",
        pol_a.steps
    );
    assert!(
        (n_calls_a as u64) < pol_a.steps,
        "cached chunk slots must execute without replanning every tick (calls={n_calls_a}, steps={})",
        pol_a.steps
    );
    exec_a.stop_and_join();

    // Part B: 60 ms replan at 20 Hz (50 ms period) on OWNER_EXECUTOR lands in period 1 ->
    // commit_gate_now selects slot 1 (0.15), not stale slot 0 (0.05).
    let (snap_b, contract_b, cfg_b) = make_chunk_snapshot_and_contract(4, 2, None);
    let c_b = make_constant_chunk(dim, &[0.05, 0.15, 0.25, 0.35]);
    let (backend_b, _) = CountingChunkBackend::new(dim, 4 * dim, vec![c_b]);
    let prep_b = PreparedPolicy::from_backend(snap_b, contract_b, Box::new(backend_b), &cfg_b)
        .unwrap()
        .with_infer_delay(Duration::from_millis(60));
    let sup_b = Arc::new(ArmSupervisor::new(cfg_b));
    let lease_b = sup_b.acquire_lease("exec-chunk-b").await.unwrap();
    let exec_b = sup_b
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    while sup_b.hub().latest().is_none() {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let epoch_b = sup_b.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    let dl_b = compute_policy_deadline(Some(0.095)).unwrap();
    let (aid_b, guard_b) = start_executor_shadow_run(
        &sup_b, &exec_b, 102, "exec-chunk-b", lease_b, epoch_b, &prep_b, 20.0, dl_b,
    )
    .await;
    spawn_executor_policy_runner(ExecutorPolicyRunParams {
        supervisor: sup_b.clone(),
        handle: exec_b.clone(),
        client: ClientId(102),
        action_id: aid_b,
        lease_generation: lease_b,
        epoch_id: epoch_b,
        mode: PolicyMode::Shadow,
        prepared: prep_b,
        fps: 20.0,
        deadline: dl_b,
        vision_source: None,
        sandbox: None,
        verified_release_gate: None,
        policy_live_allowed: true,
        has_driver: false,
        token_guard: guard_b,
        pending_qual_guard: None,
        policy_run_use_guard: None,
    })
    .await
    .unwrap();
    let obs_b = sup_b.get_observation().await;
    let pol_b = obs_b.policy.expect("policy obs b");
    assert_eq!(pol_b.steps, 1, "expected 1 committed step before 95 ms deadline");
    let tgt_b = pol_b.last_shadow_target.expect("shadow target b");
    assert!(
        (tgt_b[0] - 0.15).abs() < 1e-6,
        "executor 60 ms replan at 20 Hz must commit period 1 (0.15), got {}",
        tgt_b[0]
    );
    exec_b.stop_and_join();

    // Part C: 115 ms replan with chunk_size=2 on OWNER_EXECUTOR overruns past buffer -> 0 steps.
    let (snap_c, contract_c, cfg_c) = make_chunk_snapshot_and_contract(2, 2, None);
    let c_c = make_constant_chunk(dim, &[0.05, 0.15]);
    let (backend_c, _) = CountingChunkBackend::new(dim, 2 * dim, vec![c_c]);
    let prep_c = PreparedPolicy::from_backend(snap_c, contract_c, Box::new(backend_c), &cfg_c)
        .unwrap()
        .with_infer_delay(Duration::from_millis(115));
    let sup_c = Arc::new(ArmSupervisor::new(cfg_c));
    let lease_c = sup_c.acquire_lease("exec-chunk-c").await.unwrap();
    let exec_c = sup_c
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    while sup_c.hub().latest().is_none() {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let epoch_c = sup_c.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    let dl_c = compute_policy_deadline(Some(0.14)).unwrap();
    let (aid_c, guard_c) = start_executor_shadow_run(
        &sup_c, &exec_c, 103, "exec-chunk-c", lease_c, epoch_c, &prep_c, 20.0, dl_c,
    )
    .await;
    spawn_executor_policy_runner(ExecutorPolicyRunParams {
        supervisor: sup_c.clone(),
        handle: exec_c.clone(),
        client: ClientId(103),
        action_id: aid_c,
        lease_generation: lease_c,
        epoch_id: epoch_c,
        mode: PolicyMode::Shadow,
        prepared: prep_c,
        fps: 20.0,
        deadline: dl_c,
        vision_source: None,
        sandbox: None,
        verified_release_gate: None,
        policy_live_allowed: true,
        has_driver: false,
        token_guard: guard_c,
        pending_qual_guard: None,
        policy_run_use_guard: None,
    })
    .await
    .unwrap();
    let obs_c = sup_c.get_observation().await;
    let pol_c = obs_c.policy.expect("policy obs c");
    assert_eq!(pol_c.steps, 0, "executor overrun past chunk buffer must submit nothing");
    assert!(pol_c.last_shadow_target.is_none());
    exec_c.stop_and_join();

    // Part D: Vision Hold on OWNER_EXECUTOR clears the chunk ring and forces an immediate
    // replan when the target reappears (even with chunk_size=16, replan_every=16).
    struct ToggleVisionSource {
        present: Arc<AtomicBool>,
        frame_seq: AtomicU64,
    }
    impl PolicyVisionSource for ToggleVisionSource {
        fn next_frame<'a>(
            &'a self,
            _after_frame_id: u64,
            _wait_ms: u64,
        ) -> std::pin::Pin<
            Box<
                dyn std::future::Future<Output = Result<Option<PolicyVisionFrame>, String>>
                    + Send
                    + 'a,
            >,
        > {
            let present = self.present.load(Ordering::Acquire);
            let fid = self.frame_seq.fetch_add(1, Ordering::AcqRel) + 1;
            Box::pin(async move {
                tokio::time::sleep(Duration::from_millis(5)).await;
                let detections = if present {
                    vec![Detection {
                        label: "cube".into(),
                        score: 0.95,
                        raw_score_valid: true,
                        box_norm: [0.4, 0.4, 0.6, 0.6],
                        angle_deg: None,
                        angle_conf: None,
                        grasp_width_px: None,
                        mask_focus: false,
                        disp_fg: None,
                        disp_bg: None,
                        depth_conf: None,
                        length_px: None,
                        jaw_clear: None,
                        depth_angle_deg: None,
                        depth_angle_conf: None,
                        depth_width_px: None,
                        contour_norm: None,
                    }]
                } else {
                    vec![]
                };
                Ok(Some(PolicyVisionFrame {
                    frame_id: fid,
                    captured_at: Some(Instant::now()),
                    model_generation: Some(1),
                    detections,
                }))
            })
        }
    }

    let mut cfg_d = ArmConfig::default();
    let joint_names: Vec<String> = (1..=cfg_d.dof).map(|i| format!("j{i}")).collect();
    cfg_d.joint_names = joint_names.clone();
    cfg_d.limits = joint_names
        .iter()
        .map(|n| JointLimit::new(n.clone(), -2.0, 2.0, 2.0, 10.0))
        .collect();
    let pj_d = serde_json::json!({
        "format": "rebot-onnx-policy/v1",
        "name": "exec_chunk_hold",
        "unit_mode": "rad",
        "action_dim": cfg_d.dof,
        "action_space": "joint_positions",
        "joint_names": joint_names,
        "model_file": "model.rmlp",
        "chunking": {
            "chunk_size": 16,
            "replan_every": 16
        },
        "vision": {
            "source": "detector",
            "layout": "top1_box_norm_v1",
            "target_label": "cube",
            "min_score": 0.3,
            "max_staleness_ms": 400,
            "on_target_lost": "hold",
            "on_stale": "hold",
            "require_model_generation": true
        }
    });
    let pj_bytes_d = serde_json::to_vec(&pj_d).unwrap();
    let contract_d = StrictPolicyContract::parse(&pj_bytes_d).unwrap();
    let snap_d = PolicySnapshot {
        dir_path: PathBuf::from("/tmp/exec_chunk_hold"),
        policy_json_bytes: pj_bytes_d,
        model_rel_posix: "model.rmlp".into(),
        model_bytes: vec![1, 2, 3, 4],
        residual_model: None,
        release_digest: "deadbeef".into(),
    };
    let c_d0 = make_constant_chunk(cfg_d.dof, &[0.11; 16]);
    let c_d1 = make_constant_chunk(cfg_d.dof, &[0.22; 16]);
    let (backend_d, calls_d) =
        CountingChunkBackend::new(cfg_d.dof + 6, 16 * cfg_d.dof, vec![c_d0, c_d1]);
    let prep_d =
        PreparedPolicy::from_backend(snap_d, contract_d, Box::new(backend_d), &cfg_d).unwrap();

    let present = Arc::new(AtomicBool::new(true));
    let vis_src = Arc::new(ToggleVisionSource {
        present: present.clone(),
        frame_seq: AtomicU64::new(0),
    }) as Arc<dyn PolicyVisionSource>;

    let sup_d = Arc::new(ArmSupervisor::new(cfg_d));
    let lease_d = sup_d.acquire_lease("exec-chunk-d").await.unwrap();
    let exec_d = sup_d
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .unwrap();
    while sup_d.hub().latest().is_none() {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    let epoch_d = sup_d.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    let dl_d = compute_policy_deadline(Some(0.45)).unwrap();
    let (aid_d, guard_d) = start_executor_shadow_run(
        &sup_d, &exec_d, 104, "exec-chunk-d", lease_d, epoch_d, &prep_d, 20.0, dl_d,
    )
    .await;
    let runner_d = spawn_executor_policy_runner(ExecutorPolicyRunParams {
        supervisor: sup_d.clone(),
        handle: exec_d.clone(),
        client: ClientId(104),
        action_id: aid_d,
        lease_generation: lease_d,
        epoch_id: epoch_d,
        mode: PolicyMode::Shadow,
        prepared: prep_d,
        fps: 20.0,
        deadline: dl_d,
        vision_source: Some(vis_src),
        sandbox: None,
        verified_release_gate: None,
        policy_live_allowed: true,
        has_driver: false,
        token_guard: guard_d,
        pending_qual_guard: None,
        policy_run_use_guard: None,
    });

    // Wait for first replan (chunk 0 -> 0.11).
    let wait_c1 = Instant::now() + Duration::from_secs(2);
    while calls_d.load(Ordering::Relaxed) < 1 && Instant::now() < wait_c1 {
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
    assert_eq!(calls_d.load(Ordering::Relaxed), 1, "first replan must run");
    // Drop target for ~90 ms -> triggers VisionStepDecision::Hold and clears chunk ring!
    present.store(false, Ordering::Release);
    tokio::time::sleep(Duration::from_millis(90)).await;
    // Restore target -> cleared ring forces immediate replan (calls_d -> 2, target 0.22)!
    present.store(true, Ordering::Release);
    runner_d.await.unwrap();
    assert!(
        calls_d.load(Ordering::Relaxed) >= 2,
        "vision hold on executor must clear chunk ring and force replan on recovery (calls={})",
        calls_d.load(Ordering::Relaxed)
    );
    let obs_d = sup_d.get_observation().await;
    let tgt_d = obs_d.policy.and_then(|p| p.last_shadow_target).expect("shadow target d");
    assert!(
        (tgt_d[0] - 0.22).abs() < 1e-6,
        "after vision hold cleared ring, replanned chunk 1 (0.22) must be emitted, got {}",
        tgt_d[0]
    );
    exec_d.stop_and_join();
}

