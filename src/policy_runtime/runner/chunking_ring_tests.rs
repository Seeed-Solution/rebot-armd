use super::*;
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};

pub(super) struct CountingChunkBackend {
    in_dim: usize,
    out_dim: usize,
    calls: Arc<AtomicUsize>,
    chunks: Vec<Vec<f32>>,
}

impl CountingChunkBackend {
    pub(super) fn new(in_dim: usize, out_dim: usize, chunks: Vec<Vec<f32>>) -> (Self, Arc<AtomicUsize>) {
        let calls = Arc::new(AtomicUsize::new(0));
        (
            Self {
                in_dim,
                out_dim,
                calls: Arc::clone(&calls),
                chunks,
            },
            calls,
        )
    }
}

impl PolicyBackend for CountingChunkBackend {
    fn backend_name(&self) -> &'static str {
        "counting_chunk_mock"
    }
    fn input_dim(&self) -> usize {
        self.in_dim
    }
    fn output_dim(&self) -> usize {
        self.out_dim
    }
    fn infer(&mut self, _input: &[f32], output: &mut [f32]) -> Result<(), PolicyError> {
        let idx = self.calls.fetch_add(1, Ordering::Relaxed);
        let src = &self.chunks[idx.min(self.chunks.len() - 1)];
        output.copy_from_slice(src);
        Ok(())
    }
}

pub(super) fn make_chunk_snapshot_and_contract(
    chunk_size: usize,
    replan_every: usize,
    te_k: Option<f32>,
) -> (PolicySnapshot, StrictPolicyContract, ArmConfig) {
    let cfg = ArmConfig::default();
    let dim = cfg.dof;
    let names = cfg.joint_names.clone();
    let mut pj = serde_json::json!({
        "format": "rebot-onnx-policy/v1",
        "name": "chunk_unit_test",
        "unit_mode": "rad",
        "action_dim": dim,
        "action_space": "joint_positions",
        "joint_names": names,
        "model_file": "model.rmlp",
        "outputs": {
            "action": {
                "name": "action_chunk",
                "shape": [1, chunk_size * dim]
            }
        },
        "chunking": {
            "chunk_size": chunk_size,
            "replan_every": replan_every,
            "temporal_ensemble_k": te_k
        }
    });
    if te_k.is_none() {
        pj["chunking"].as_object_mut().unwrap().remove("temporal_ensemble_k");
    }
    let pj_bytes = serde_json::to_vec(&pj).unwrap();
    let contract = StrictPolicyContract::parse(&pj_bytes).unwrap();
    let snap = PolicySnapshot {
        dir_path: PathBuf::from("."),
        policy_json_bytes: pj_bytes,
        model_rel_posix: "model.rmlp".into(),
        model_bytes: Vec::new(),
        residual_model: None,
        release_digest: "0".repeat(64),
    };
    (snap, contract, cfg)
}

#[test]
fn chunking_replan_and_temporal_ensemble_exact_values() {
    // Test 1: Open-loop chunking without temporal ensemble (chunk_size=4, replan_every=2)
    let (snap, contract, cfg) = make_chunk_snapshot_and_contract(4, 2, None);
    let dim = cfg.dof;
    // Chunk 0 fills step 0..3 with [0.1, 0.2, 0.3, 0.4]; Chunk 1 fills step 2..5 with [0.5, 0.6, 0.7, 0.8]
    let mut c0 = Vec::with_capacity(4 * dim);
    let mut c1 = Vec::with_capacity(4 * dim);
    for k in 0..4 {
        c0.extend(std::iter::repeat_n((k + 1) as f32 * 0.1, dim));
        c1.extend(std::iter::repeat_n((k + 5) as f32 * 0.1, dim));
    }
    let (backend, calls) = CountingChunkBackend::new(dim, 4 * dim, vec![c0.clone(), c1.clone()]);
    let mut prep = PreparedPolicy::from_backend(snap, contract, Box::new(backend), &cfg).unwrap();
    let state = vec![0.0f32; dim];
    let a0 = prep.step_infer(&state).unwrap(); // replans chunk 0 -> 0.1
    let a1 = prep.step_infer(&state).unwrap(); // consumes chunk 0[1] -> 0.2
    let a2 = prep.step_infer(&state).unwrap(); // replans chunk 1 -> 0.5
    let a3 = prep.step_infer(&state).unwrap(); // consumes chunk 1[1] -> 0.6
    assert_eq!(calls.load(Ordering::Relaxed), 2);
    assert!((a0[0] - 0.1).abs() < 1e-6);
    assert!((a1[0] - 0.2).abs() < 1e-6);
    assert!((a2[0] - 0.5).abs() < 1e-6);
    assert!((a3[0] - 0.6).abs() < 1e-6);

    // Test 2: Temporal ensembling (chunk_size=4, replan_every=2, k=0.01)
    let (snap2, contract2, cfg2) = make_chunk_snapshot_and_contract(4, 2, Some(0.01));
    let (backend2, calls2) = CountingChunkBackend::new(dim, 4 * dim, vec![c0, c1]);
    let mut prep2 = PreparedPolicy::from_backend(snap2, contract2, Box::new(backend2), &cfg2).unwrap();
    let e0 = prep2.step_infer(&state).unwrap(); // only c0[0] = 0.1
    let e1 = prep2.step_infer(&state).unwrap(); // only c0[1] = 0.2
    let e2 = prep2.step_infer(&state).unwrap(); // overlaps c0[2]=0.3 (age 0) and c1[0]=0.5 (age 1)
    assert_eq!(calls2.load(Ordering::Relaxed), 2);
    assert!((e0[0] - 0.1).abs() < 1e-6);
    assert!((e1[0] - 0.2).abs() < 1e-6);
    let w0 = 1.0f32;
    let w1 = (-0.01f32).exp();
    let expected_e2 = (w0 * 0.3 + w1 * 0.5) / (w0 + w1);
    assert!((e2[0] - expected_e2).abs() < 1e-5, "got {}, expected {}", e2[0], expected_e2);
}

pub(super) fn make_constant_chunk(dim: usize, vals: &[f32]) -> Vec<f32> {
    let mut out = Vec::with_capacity(vals.len() * dim);
    for &v in vals {
        out.extend(std::iter::repeat_n(v, dim));
    }
    out
}

#[test]
fn chunking_skips_elapsed_periods_without_timeline_drift() {
    let state_dim = ArmConfig::default().dof;
    let state = vec![0.0f32; state_dim];
    let c0 = make_constant_chunk(state_dim, &[0.1, 0.2, 0.3, 0.4]);
    let c1 = make_constant_chunk(state_dim, &[0.5, 0.6, 0.7, 0.8]);

    // Case 1: Skip within chunk (chunk_size=4, replan_every=4):
    // step 0 takes c0[0], next step reports 2 elapsed periods -> takes c0[2], not c0[1], without replanning.
    let (snap, contract, cfg) = make_chunk_snapshot_and_contract(4, 4, None);
    let (backend, calls) = CountingChunkBackend::new(state_dim, 4 * state_dim, vec![c0.clone(), c1.clone()]);
    let mut prep = PreparedPolicy::from_backend(snap, contract, Box::new(backend), &cfg).unwrap();
    let a0 = prep.step_infer_periods(&state, 1).unwrap();
    let a2 = prep.step_infer_periods(&state, 2).unwrap(); // period 1 skipped -> c0[2]
    let a3 = prep.step_infer_periods(&state, 1).unwrap(); // period 3 -> c0[3]
    assert_eq!(calls.load(Ordering::Relaxed), 1);
    assert!((a0[0] - 0.1).abs() < 1e-6);
    assert!((a2[0] - 0.3).abs() < 1e-6, "expected chunk[2]=0.3, got {}", a2[0]);
    assert!((a3[0] - 0.4).abs() < 1e-6);
    // Next period (t=4) hits replan_every=4 and empty buffer -> replans c1.
    let a4 = prep.step_infer_periods(&state, 1).unwrap();
    assert_eq!(calls.load(Ordering::Relaxed), 2);
    assert!((a4[0] - 0.5).abs() < 1e-6);

    // Case 2: chunk_size=4, replan_every=2 with 2 elapsed periods:
    // elapsed periods since last replan reaches 2 >= replan_every -> triggers replan immediately.
    let (snap2, contract2, cfg2) = make_chunk_snapshot_and_contract(4, 2, None);
    let (backend2, calls2) = CountingChunkBackend::new(state_dim, 4 * state_dim, vec![c0, c1]);
    let mut prep2 = PreparedPolicy::from_backend(snap2, contract2, Box::new(backend2), &cfg2).unwrap();
    let b0 = prep2.step_infer_periods(&state, 1).unwrap();
    let b2 = prep2.step_infer_periods(&state, 2).unwrap();
    assert_eq!(calls2.load(Ordering::Relaxed), 2);
    assert!((b0[0] - 0.1).abs() < 1e-6);
    assert!((b2[0] - 0.5).abs() < 1e-6);
}

#[test]
fn chunking_skip_larger_than_buffer_triggers_immediate_replan() {
    let state_dim = ArmConfig::default().dof;
    let state = vec![0.0f32; state_dim];
    let c0 = make_constant_chunk(state_dim, &[0.1, 0.2, 0.3, 0.4]);
    let c1 = make_constant_chunk(state_dim, &[0.5, 0.6, 0.7, 0.8]);

    // Open-loop: skip 5 periods when only 3 remain -> discard all and replan immediately.
    let (snap, contract, cfg) = make_chunk_snapshot_and_contract(4, 4, None);
    let (backend, calls) = CountingChunkBackend::new(state_dim, 4 * state_dim, vec![c0.clone(), c1.clone()]);
    let mut prep = PreparedPolicy::from_backend(snap, contract, Box::new(backend), &cfg).unwrap();
    let a0 = prep.step_infer_periods(&state, 1).unwrap();
    let a5 = prep.step_infer_periods(&state, 5).unwrap();
    let a6 = prep.step_infer_periods(&state, 1).unwrap();
    assert_eq!(calls.load(Ordering::Relaxed), 2);
    assert!((a0[0] - 0.1).abs() < 1e-6);
    assert!((a5[0] - 0.5).abs() < 1e-6);
    assert!((a6[0] - 0.6).abs() < 1e-6);

    // Temporal ensembling: skip larger than buffer discards all stale entries so c1[0] is unblended.
    let (snap2, contract2, cfg2) = make_chunk_snapshot_and_contract(4, 2, Some(0.01));
    let (backend2, calls2) = CountingChunkBackend::new(state_dim, 4 * state_dim, vec![c0, c1]);
    let mut prep2 = PreparedPolicy::from_backend(snap2, contract2, Box::new(backend2), &cfg2).unwrap();
    let e0 = prep2.step_infer_periods(&state, 1).unwrap();
    let e5 = prep2.step_infer_periods(&state, 5).unwrap();
    assert_eq!(calls2.load(Ordering::Relaxed), 2);
    assert!((e0[0] - 0.1).abs() < 1e-6);
    assert!((e5[0] - 0.5).abs() < 1e-6, "stale entries should be discarded, got {}", e5[0]);
}

#[test]
fn chunking_temporal_ensemble_discards_skipped_periods() {
    let state_dim = ArmConfig::default().dof;
    let state = vec![0.0f32; state_dim];
    let c0 = make_constant_chunk(state_dim, &[0.1, 0.2, 0.3, 0.4]);
    let c1 = make_constant_chunk(state_dim, &[0.5, 0.6, 0.7, 0.8]);
    let c2 = make_constant_chunk(state_dim, &[0.9, 1.0, 1.1, 1.2]);

    let (snap, contract, cfg) = make_chunk_snapshot_and_contract(4, 2, Some(0.01));
    let (backend, calls) = CountingChunkBackend::new(state_dim, 4 * state_dim, vec![c0, c1, c2]);
    let mut prep = PreparedPolicy::from_backend(snap, contract, Box::new(backend), &cfg).unwrap();

    let e0 = prep.step_infer_periods(&state, 1).unwrap(); // t=0: c0[0]=0.1
    assert!((e0[0] - 0.1).abs() < 1e-6);
    assert_eq!(calls.load(Ordering::Relaxed), 1);

    // t=2 (periods_elapsed=2): skips c0[1]=0.2, triggers replan c1, ensembles c0[2]=0.3 with c1[0]=0.5.
    let e2 = prep.step_infer_periods(&state, 2).unwrap();
    assert_eq!(calls.load(Ordering::Relaxed), 2);
    let w0 = 1.0f32;
    let w1 = (-0.01f32).exp();
    let expected_e2 = (w0 * 0.3 + w1 * 0.5) / (w0 + w1);
    assert!((e2[0] - expected_e2).abs() < 1e-5, "got {}, expected {}", e2[0], expected_e2);

    // t=3 (periods_elapsed=1): no replan, ensembles c0[3]=0.4 with c1[1]=0.6.
    let e3 = prep.step_infer_periods(&state, 1).unwrap();
    assert_eq!(calls.load(Ordering::Relaxed), 2);
    let expected_e3 = (w0 * 0.4 + w1 * 0.6) / (w0 + w1);
    assert!((e3[0] - expected_e3).abs() < 1e-5, "got {}, expected {}", e3[0], expected_e3);

    // t=5 (periods_elapsed=2): skips c1[2]=0.7, triggers replan c2, ensembles c1[3]=0.8 with c2[0]=0.9.
    let e5 = prep.step_infer_periods(&state, 2).unwrap();
    assert_eq!(calls.load(Ordering::Relaxed), 3);
    let expected_e5 = (w0 * 0.8 + w1 * 0.9) / (w0 + w1);
    assert!((e5[0] - expected_e5).abs() < 1e-5, "got {}, expected {}", e5[0], expected_e5);
}

#[test]
fn chunking_size_one_is_unchanged_with_elapsed_periods() {
    let state_dim = ArmConfig::default().dof;
    let state = vec![0.0f32; state_dim];
    let chunks = vec![
        make_constant_chunk(state_dim, &[0.1]),
        make_constant_chunk(state_dim, &[0.25]),
        make_constant_chunk(state_dim, &[-0.3]),
        make_constant_chunk(state_dim, &[0.42]),
    ];

    let (snap_a, contract_a, cfg_a) = make_chunk_snapshot_and_contract(1, 1, None);
    let (backend_a, calls_a) = CountingChunkBackend::new(state_dim, state_dim, chunks.clone());
    let mut prep_a = PreparedPolicy::from_backend(snap_a, contract_a, Box::new(backend_a), &cfg_a).unwrap();

    let (snap_b, contract_b, cfg_b) = make_chunk_snapshot_and_contract(1, 1, None);
    let (backend_b, calls_b) = CountingChunkBackend::new(state_dim, state_dim, chunks);
    let mut prep_b = PreparedPolicy::from_backend(snap_b, contract_b, Box::new(backend_b), &cfg_b).unwrap();

    for elapsed in [1u32, 3, 10, 0] {
        let ref_out = prep_a.step_infer(&state).unwrap();
        let per_out = prep_b.step_infer_periods(&state, elapsed).unwrap();
        assert_eq!(
            per_out.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
            ref_out.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
            "chunk_size=1 must stay byte-identical for periods_elapsed={elapsed}"
        );
    }
    assert_eq!(calls_a.load(Ordering::Relaxed), 4);
    assert_eq!(calls_b.load(Ordering::Relaxed), 4);
}

#[test]
fn chunking_single_step_routes_through_commit_gate() {
    let state_dim = ArmConfig::default().dof;
    let state = vec![0.0f32; state_dim];
    let origin = Instant::now();
    let period_ns = Duration::from_millis(50).as_nanos();
    let chunks = vec![
        make_constant_chunk(state_dim, &[0.1]),
        make_constant_chunk(state_dim, &[0.2]),
        make_constant_chunk(state_dim, &[0.3]),
    ];

    let (snap, contract, cfg) = make_chunk_snapshot_and_contract(1, 1, None);
    let (backend, calls) = CountingChunkBackend::new(state_dim, state_dim, chunks);
    let mut prep =
        PreparedPolicy::from_backend(snap, contract, Box::new(backend), &cfg).unwrap();

    let gate_ok = CommitGateParams {
        max_fresh_joint_age_ms: 100,
        max_cached_joint_age_ms: 100,
        max_fresh_vision_age_ms: None,
        max_cached_vision_age_ms: None,
        horizon_ms: 50,
        vision_generation: Some(7),
        vision_target: None,
        live_ticket_ctx: None,
        embedding_clock_override_ms: None,
    };

    // Tick 0: fresh inference staged and committed through commit_gate -> 0.1.
    let mut src0 = ChunkSource::from_joint(origin, Some(5));
    src0.vision_generation = Some(7);
    prep.plan_chunk_step(&state, None, 0, src0, None).unwrap();
    assert_eq!(calls.load(Ordering::Relaxed), 1);
    match prep
        .commit_gate(origin + Duration::from_millis(5), origin, period_ns, None, &gate_ok)
        .unwrap()
    {
        CommitGateDecision::Submit { target, commit_period } => {
            assert_eq!(commit_period, 0);
            assert!((target[0] - 0.1).abs() < 1e-6);
        }
        other => panic!("expected Submit on single-step tick 0, got {other:?}"),
    }

    // Calling commit_gate again without a new plan_chunk_step skips (no stale reuse).
    assert_eq!(
        prep.commit_gate(origin + Duration::from_millis(10), origin, period_ns, Some(0), &gate_ok)
            .unwrap(),
        CommitGateDecision::Skip { commit_period: 0 }
    );

    // Tick 1: generation mismatch at commit_gate refuses submission.
    let mut src1 = ChunkSource::from_joint(origin + Duration::from_millis(50), Some(5));
    src1.vision_generation = Some(7);
    prep.plan_chunk_step(&state, None, 1, src1, None).unwrap();
    assert_eq!(calls.load(Ordering::Relaxed), 2);
    let gate_bad_gen = CommitGateParams {
        vision_generation: Some(8),
        ..gate_ok.clone()
    };
    assert_eq!(
        prep.commit_gate(
            origin + Duration::from_millis(55),
            origin,
            period_ns,
            Some(0),
            &gate_bad_gen,
        )
        .unwrap(),
        CommitGateDecision::Skip { commit_period: 1 }
    );

    // Tick 2: fresh inference commits 0.3.
    let mut src2 = ChunkSource::from_joint(origin + Duration::from_millis(100), Some(5));
    src2.vision_generation = Some(7);
    prep.plan_chunk_step(&state, None, 2, src2, None).unwrap();
    assert_eq!(calls.load(Ordering::Relaxed), 3);
    match prep
        .commit_gate(origin + Duration::from_millis(105), origin, period_ns, Some(0), &gate_ok)
        .unwrap()
    {
        CommitGateDecision::Submit { target, commit_period } => {
            assert_eq!(commit_period, 2);
            assert!((target[0] - 0.3).abs() < 1e-6);
        }
        other => panic!("expected Submit on single-step tick 2, got {other:?}"),
    }
}

#[test]
fn chunking_ring_capacity_does_not_grow_over_50_steps() {
    let state_dim = ArmConfig::default().dof;
    let state = vec![0.0f32; state_dim];
    let chunk_size = 8usize;
    let chunks: Vec<Vec<f32>> = (0..60)
        .map(|c| {
            let vals: Vec<f32> = (0..chunk_size)
                .map(|k| ((c * chunk_size + k) % 20) as f32 * 0.02 - 0.2)
                .collect();
            make_constant_chunk(state_dim, &vals)
        })
        .collect();

    // Case 1: Open-loop chunking (replan_every=2) over 50 steps including occasional skips.
    let (snap_ol, contract_ol, cfg_ol) = make_chunk_snapshot_and_contract(chunk_size, 2, None);
    let (backend_ol, _) =
        CountingChunkBackend::new(state_dim, chunk_size * state_dim, chunks.clone());
    let mut prep_ol =
        PreparedPolicy::from_backend(snap_ol, contract_ol, Box::new(backend_ol), &cfg_ol)
            .unwrap();
    let initial_ol = prep_ol.chunk_ring.storage_snapshot();
    assert_eq!(initial_ol.0, chunk_size);
    assert_eq!(initial_ol.2, chunk_size * state_dim);
    for step in 0..50usize {
        let elapsed = if step > 0 && step.is_multiple_of(11) { 3 } else { 1 };
        let act = prep_ol.step_infer_periods(&state, elapsed).unwrap();
        assert_eq!(act.len(), state_dim);
        assert!(act.iter().all(|v| v.is_finite()));
        assert_eq!(
            prep_ol.chunk_ring.storage_snapshot(),
            initial_ol,
            "open-loop ChunkRing reallocated on step {step}"
        );
    }

    // Case 2: Worst-case temporal ensembling (replan_every=1, full chunk_size overlap) over 50 steps.
    let (snap_te, contract_te, cfg_te) =
        make_chunk_snapshot_and_contract(chunk_size, 1, Some(0.05));
    let (backend_te, calls_te) =
        CountingChunkBackend::new(state_dim, chunk_size * state_dim, chunks);
    let mut prep_te =
        PreparedPolicy::from_backend(snap_te, contract_te, Box::new(backend_te), &cfg_te)
            .unwrap();
    let initial_te = prep_te.chunk_ring.storage_snapshot();
    assert_eq!(initial_te.0, chunk_size);
    assert_eq!(initial_te.2, chunk_size * chunk_size * state_dim);
    for step in 0..50usize {
        let elapsed = if step > 0 && step.is_multiple_of(13) { 2 } else { 1 };
        let act = prep_te.step_infer_periods(&state, elapsed).unwrap();
        assert_eq!(act.len(), state_dim);
        assert!(act.iter().all(|v| v.is_finite()));
        assert_eq!(
            prep_te.chunk_ring.storage_snapshot(),
            initial_te,
            "temporal-ensemble ChunkRing reallocated on step {step}"
        );
    }
    assert_eq!(calls_te.load(Ordering::Relaxed), 50);
}

#[test]
fn chunking_stale_source_drops_chunk_and_forces_replan() {
    let state_dim = ArmConfig::default().dof;
    let state = vec![0.0f32; state_dim];
    let c0 = make_constant_chunk(state_dim, &[0.1, 0.2, 0.3, 0.4]);
    let c1 = make_constant_chunk(state_dim, &[0.5, 0.6, 0.7, 0.8]);

    // 20 Hz, replan_every=4 -> STALE_INPUT=100ms, horizon=200ms, max_source_age=300ms.
    let max_age_ms = max_cached_chunk_source_age_ms(20.0, 4);
    assert_eq!(max_age_ms, 300);

    let (snap, contract, cfg) = make_chunk_snapshot_and_contract(4, 4, None);
    let (backend, calls) =
        CountingChunkBackend::new(state_dim, 4 * state_dim, vec![c0.clone(), c1.clone()]);
    let mut prep =
        PreparedPolicy::from_backend(snap, contract, Box::new(backend), &cfg).unwrap();

    let t0 = Instant::now();
    let src0 = ChunkSource::from_joint(t0, Some(10));
    let fresh_at_t0 = ChunkFreshnessLimits {
        now: t0,
        max_source_joint_age_ms: max_age_ms,
        max_source_vision_age_ms: None,
        horizon_ms: 200,
        vision_generation: None,
        vision_target: None,
        live_ticket_ctx: None,
    };
    let a0 = prep
        .step_infer_with_source(&state, None, 1, src0, Some(&fresh_at_t0))
        .unwrap();
    assert!((a0[0] - 0.1).abs() < 1e-6);
    assert_eq!(calls.load(Ordering::Relaxed), 1);

    // 50 ms later: source age = 60 ms <= 300 ms -> uses cached c0[1].
    let t1 = t0 + Duration::from_millis(50);
    let fresh_at_t1 = ChunkFreshnessLimits { now: t1, ..fresh_at_t0.clone() };
    let a1 = prep
        .step_infer_with_source(&state, None, 1, ChunkSource::from_joint(t1, Some(10)), Some(&fresh_at_t1))
        .unwrap();
    assert!((a1[0] - 0.2).abs() < 1e-6);
    assert_eq!(calls.load(Ordering::Relaxed), 1);

    // 350 ms after t0: source age = 360 ms > 300 ms -> chunk dropped and replans c1 immediately.
    let t2 = t0 + Duration::from_millis(350);
    let stale_at_t2 = ChunkFreshnessLimits { now: t2, ..fresh_at_t0 };
    let a2 = prep
        .step_infer_with_source(&state, None, 1, ChunkSource::from_joint(t2, Some(10)), Some(&stale_at_t2))
        .unwrap();
    assert_eq!(calls.load(Ordering::Relaxed), 2);
    assert!((a2[0] - 0.5).abs() < 1e-6, "stale chunk must be dropped and replanned, got {}", a2[0]);
}

#[test]
fn chunking_invalidated_ticket_and_run_context_clear_ring() {
    let state_dim = ArmConfig::default().dof;
    let state = vec![0.0f32; state_dim];
    let c0 = make_constant_chunk(state_dim, &[0.1, 0.2, 0.3, 0.4]);
    let c1 = make_constant_chunk(state_dim, &[0.5, 0.6, 0.7, 0.8]);

    let (snap, contract, cfg) = make_chunk_snapshot_and_contract(4, 4, None);
    let (backend, calls) = CountingChunkBackend::new(state_dim, 4 * state_dim, vec![c0, c1]);
    let mut prep =
        PreparedPolicy::from_backend(snap, contract, Box::new(backend), &cfg).unwrap();

    let t0 = Instant::now();
    let ticket = InferenceTicket::new(1, 7, 1, Some(3), 10, 1, 50_000, 1_000, 1_000);
    let target_a = DetectorTargetIdentity::from_detection(None, "cube", [0.1, 0.2, 0.3, 0.4]);
    let mut src0 = ChunkSource::from_joint(t0, Some(5));
    src0.embedding_ticket = Some(ticket);
    src0.vision_target = Some(target_a);

    let valid_ctx = TicketVerificationContext {
        policy_instance_id: Some(1),
        lease_generation: Some(7),
        producer_epoch: Some(1),
        model_generation: Some(3),
        invalidation_generation: 10,
        clock_handshake_generation: 1,
        now_armd_ms: 500,
    };
    let valid_limits = ChunkFreshnessLimits {
        now: t0,
        max_source_joint_age_ms: 300,
        max_source_vision_age_ms: None,
        horizon_ms: 200,
        vision_generation: None,
        vision_target: Some(target_a),
        live_ticket_ctx: Some(valid_ctx.clone()),
    };
    let a0 = prep
        .step_infer_with_source(&state, None, 1, src0, Some(&valid_limits))
        .unwrap();
    assert!((a0[0] - 0.1).abs() < 1e-6);
    assert_eq!(prep.chunk_buffer_len(), 3);

    // Invalidate the source embedding ticket (invalidation_generation bumped 10 -> 11).
    let invalidated_limits = ChunkFreshnessLimits {
        live_ticket_ctx: Some(TicketVerificationContext {
            invalidation_generation: 11,
            ..valid_ctx.clone()
        }),
        ..valid_limits.clone()
    };
    assert!(prep.prune_chunk_buffer(&invalidated_limits));
    assert_eq!(prep.chunk_buffer_len(), 0);

    // Repopulate buffer, then verify every ChunkRunContext trigger clears the whole ring:
    // stop/E-stop/fault (active_ok=false), lease change, lease revocation, mode switch.
    let base_ctx = ChunkRunContext {
        mode: PolicyMode::Shadow,
        epoch_id: 1,
        lease_generation: Some(7),
        active_ok: true,
    };
    prep.sync_run_context(base_ctx);
    let _ = prep
        .step_infer_with_source(&state, None, 1, src0, Some(&valid_limits))
        .unwrap();
    assert_eq!(calls.load(Ordering::Relaxed), 2);
    assert_eq!(prep.chunk_buffer_len(), 3);

    // Stop / E-stop / Fault
    assert!(prep.sync_run_context(ChunkRunContext { active_ok: false, ..base_ctx }));
    assert_eq!(prep.chunk_buffer_len(), 0);

    // Repopulate and test lease revocation
    prep.sync_run_context(base_ctx);
    let _ = prep.step_infer_with_source(&state, None, 1, src0, Some(&valid_limits)).unwrap();
    assert_eq!(prep.chunk_buffer_len(), 3);
    assert!(prep.sync_run_context(ChunkRunContext { lease_generation: None, ..base_ctx }));
    assert_eq!(prep.chunk_buffer_len(), 0);

    // Repopulate and test lease change
    prep.sync_run_context(base_ctx);
    let _ = prep.step_infer_with_source(&state, None, 1, src0, Some(&valid_limits)).unwrap();
    assert_eq!(prep.chunk_buffer_len(), 3);
    assert!(prep.sync_run_context(ChunkRunContext { lease_generation: Some(8), ..base_ctx }));
    assert_eq!(prep.chunk_buffer_len(), 0);

    // Repopulate and test shadow <-> live mode switch
    let live_ctx = ChunkRunContext {
        mode: PolicyMode::Live,
        lease_generation: Some(8),
        ..base_ctx
    };
    let _ = prep.step_infer_with_source(&state, None, 1, src0, Some(&valid_limits)).unwrap();
    assert_eq!(prep.chunk_buffer_len(), 3);
    assert!(prep.sync_run_context(live_ctx));
    assert_eq!(prep.chunk_buffer_len(), 0);

    // Repopulate and test detector target lost (target_a -> Absent) clears ring
    let _ = prep.step_infer_with_source(&state, None, 1, src0, Some(&valid_limits)).unwrap();
    assert_eq!(prep.chunk_buffer_len(), 3);
    let target_lost_limits = ChunkFreshnessLimits {
        vision_target: Some(DetectorTargetIdentity::Absent),
        ..valid_limits
    };
    assert!(prep.prune_chunk_buffer(&target_lost_limits));
    assert_eq!(prep.chunk_buffer_len(), 0);
}

#[test]
fn chunking_commit_gate_target_identity_keeps_stationary_and_clears_on_move_or_label() {
    use crate::grasp::Detection;
    use super::super::manifest::{VisionFeatureSpec, VisionLayout, VisionSourceKind, VisionTargetLostPolicy};

    let state_dim = ArmConfig::default().dof;
    let state = vec![0.0f32; state_dim];
    let origin = Instant::now();
    let period_ns = Duration::from_millis(50).as_nanos();

    let make_det = |label: &str, box_norm: [f64; 4]| Detection {
        label: label.to_string(),
        score: 0.95,
        raw_score_valid: true,
        box_norm,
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
    };
    let vision_spec = VisionFeatureSpec {
        source: VisionSourceKind::Detector,
        layout: VisionLayout::Top1BoxNormV1,
        target_label: None,
        min_score: 0.3,
        max_staleness_ms: 500,
        max_sync_skew_ms: 500,
        on_target_lost: VisionTargetLostPolicy::Hold,
        on_stale: VisionStalePolicy::Stop,
        require_model_generation: false,
    };

    // Part 1: Stationary target across 10 new frames (frame_id 1..=10, small box jitter with IoU >= 0.5)
    // keeps the chunk without dropping or replanning.
    let chunk_size = 12usize;
    let vals: Vec<f32> = (0..chunk_size).map(|i| 0.05 + i as f32 * 0.01).collect();
    let c0 = make_constant_chunk(state_dim, &vals);
    let (snap, contract, cfg) = make_chunk_snapshot_and_contract(chunk_size, chunk_size, None);
    let (backend, calls) =
        CountingChunkBackend::new(state_dim, chunk_size * state_dim, vec![c0]);
    let mut prep =
        PreparedPolicy::from_backend(snap, contract, Box::new(backend), &cfg).unwrap();

    let frame0 = super::super::vision::PolicyVisionFrame {
        frame_id: 1,
        captured_at: Some(origin),
        detections: vec![make_det("cube", [0.20, 0.20, 0.40, 0.40])],
        model_generation: None,
    };
    let (_, id0) = extract_top1_target(&frame0, &vision_spec).unwrap();
    let mut src0 = ChunkSource::from_joint(origin, Some(5));
    src0.vision_target = Some(id0);
    prep.plan_chunk_step(&state, None, 0, src0, None).unwrap();
    assert_eq!(calls.load(Ordering::Relaxed), 1);

    let mut last_committed = None;
    for step in 0u64..10 {
        // New frame_id every step with tiny 0.01 jitter (IoU ~0.82 >= 0.5).
        let jitter = if step % 2 == 0 { 0.0 } else { 0.01 };
        let frame_n = super::super::vision::PolicyVisionFrame {
            frame_id: 1 + step,
            captured_at: Some(origin + Duration::from_millis(step * 50)),
            detections: vec![make_det(
                "cube",
                [0.20 + jitter, 0.20, 0.40 + jitter, 0.40],
            )],
            model_generation: None,
        };
        let (_, id_n) = extract_top1_target(&frame_n, &vision_spec).unwrap();
        let gate = CommitGateParams {
            max_fresh_joint_age_ms: 100,
            max_cached_joint_age_ms: 1000,
            max_fresh_vision_age_ms: None,
            max_cached_vision_age_ms: None,
            horizon_ms: 600,
            vision_generation: None,
            vision_target: Some(id_n),
            live_ticket_ctx: None,
            embedding_clock_override_ms: None,
        };
        let d = prep
            .commit_gate(
                origin + Duration::from_millis(step * 50 + 5),
                origin,
                period_ns,
                last_committed,
                &gate,
            )
            .unwrap();
        match d {
            CommitGateDecision::Submit { target, commit_period } => {
                assert_eq!(commit_period, step);
                assert!((target[0] - vals[step as usize]).abs() < 1e-6);
            }
            other => panic!("stationary target at frame {} must keep chunk, got {other:?}", 1 + step),
        }
        last_committed = Some(step);
    }
    assert_eq!(calls.load(Ordering::Relaxed), 1, "chunk must stay alive across 10 stationary frames");
    assert_eq!(prep.chunk_buffer_len(), 2);

    // Part 2: Target moved to IoU < 0.5 (same label) or changed label (same box) clears the ring.
    let target_cube = DetectorTargetIdentity::from_detection(None, "cube", [0.20, 0.20, 0.40, 0.40]);
    let target_moved_low_iou =
        DetectorTargetIdentity::from_detection(None, "cube", [0.35, 0.20, 0.55, 0.40]); // IoU = (0.05*0.2)/(0.08-0.01) = 0.14 < 0.5
    let target_other_label =
        DetectorTargetIdentity::from_detection(None, "cup", [0.20, 0.20, 0.40, 0.40]);
    let c4 = make_constant_chunk(state_dim, &[0.1, 0.2, 0.3, 0.4]);

    for replacement in [target_moved_low_iou, target_other_label] {
        let (snap_r, contract_r, cfg_r) = make_chunk_snapshot_and_contract(4, 4, None);
        let (backend_r, _) =
            CountingChunkBackend::new(state_dim, 4 * state_dim, vec![c4.clone()]);
        let mut prep_r =
            PreparedPolicy::from_backend(snap_r, contract_r, Box::new(backend_r), &cfg_r)
                .unwrap();
        let mut src_r = ChunkSource::from_joint(origin, Some(5));
        src_r.vision_target = Some(target_cube);
        let gate_same = CommitGateParams {
            max_fresh_joint_age_ms: 100,
            max_cached_joint_age_ms: 300,
            max_fresh_vision_age_ms: None,
            max_cached_vision_age_ms: None,
            horizon_ms: 200,
            vision_generation: None,
            vision_target: Some(target_cube),
            live_ticket_ctx: None,
            embedding_clock_override_ms: None,
        };
        prep_r.plan_chunk_step(&state, None, 0, src_r, None).unwrap();
        assert!(matches!(
            prep_r.commit_gate(origin + Duration::from_millis(5), origin, period_ns, None, &gate_same).unwrap(),
            CommitGateDecision::Submit { commit_period: 0, .. }
        ));
        assert_eq!(prep_r.chunk_buffer_len(), 3);

        let gate_replaced = CommitGateParams {
            vision_target: Some(replacement),
            ..gate_same
        };
        let d1 = prep_r
            .commit_gate(
                origin + Duration::from_millis(55),
                origin,
                period_ns,
                Some(0),
                &gate_replaced,
            )
            .unwrap();
        assert_eq!(d1, CommitGateDecision::Skip { commit_period: 1 });
        assert_eq!(prep_r.chunk_buffer_len(), 0);
    }

    // Part 3: TrackId matching ignores box movement; changed TrackId clears ring.
    let tid1 = DetectorTargetIdentity::from_detection(Some(42), "cube", [0.1, 0.2, 0.3, 0.4]);
    let tid2 = DetectorTargetIdentity::from_detection(Some(43), "cube", [0.1, 0.2, 0.3, 0.4]);
    let (snap_t, contract_t, cfg_t) = make_chunk_snapshot_and_contract(4, 4, None);
    let (backend_t, _) = CountingChunkBackend::new(state_dim, 4 * state_dim, vec![c4]);
    let mut prep_t =
        PreparedPolicy::from_backend(snap_t, contract_t, Box::new(backend_t), &cfg_t).unwrap();
    let mut src_t = ChunkSource::from_joint(origin, Some(5));
    src_t.vision_target = Some(tid1);
    let gate_t1 = CommitGateParams {
        max_fresh_joint_age_ms: 100,
        max_cached_joint_age_ms: 300,
        max_fresh_vision_age_ms: None,
        max_cached_vision_age_ms: None,
        horizon_ms: 200,
        vision_generation: None,
        vision_target: Some(tid1),
        live_ticket_ctx: None,
        embedding_clock_override_ms: None,
    };
    prep_t.plan_chunk_step(&state, None, 0, src_t, None).unwrap();
    assert!(matches!(
        prep_t.commit_gate(origin + Duration::from_millis(5), origin, period_ns, None, &gate_t1).unwrap(),
        CommitGateDecision::Submit { commit_period: 0, .. }
    ));
    assert!(matches!(
        prep_t.commit_gate(origin + Duration::from_millis(55), origin, period_ns, Some(0), &gate_t1).unwrap(),
        CommitGateDecision::Submit { commit_period: 1, .. }
    ));
    let gate_t2 = CommitGateParams { vision_target: Some(tid2), ..gate_t1 };
    let d2 = prep_t
        .commit_gate(origin + Duration::from_millis(105), origin, period_ns, Some(1), &gate_t2)
        .unwrap();
    assert_eq!(d2, CommitGateDecision::Skip { commit_period: 2 });
    assert_eq!(prep_t.chunk_buffer_len(), 0);
}

#[test]
fn chunking_horizon_over_1000ms_is_refused_in_manifest_and_at_start() {
    let base = serde_json::json!({
        "format": "rebot-onnx-policy/v1",
        "name": "horizon_test",
        "unit_mode": "rad",
        "action_dim": 7,
        "action_space": "joint_positions",
        "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6", "g"],
        "model_file": "model.rmlp"
    });

    // 21 * (1000 / 20) = 1050 ms > 1000 ms -> refused at manifest parse.
    let mut over = base.clone();
    over["fps"] = serde_json::json!(20.0);
    over["chunking"] = serde_json::json!({"chunk_size": 24, "replan_every": 21});
    let err = StrictPolicyContract::parse(&serde_json::to_vec(&over).unwrap()).unwrap_err();
    let msg = err.to_string();
    assert!(msg.contains("replan_every") && msg.contains("fps"), "unexpected error: {msg}");

    // Exact boundary: 20 * (1000 / 20) = 1000 ms -> accepted.
    let mut exact = base.clone();
    exact["fps"] = serde_json::json!(20.0);
    exact["chunking"] = serde_json::json!({"chunk_size": 24, "replan_every": 20});
    assert!(StrictPolicyContract::parse(&serde_json::to_vec(&exact).unwrap()).is_ok());

    // Manifest omits fps -> accepted at parse, refused at start when effective fps yields > 1000 ms.
    let mut no_fps = base;
    no_fps["chunking"] = serde_json::json!({"chunk_size": 24, "replan_every": 15});
    let contract = StrictPolicyContract::parse(&serde_json::to_vec(&no_fps).unwrap()).unwrap();
    let start_err = validate_chunking_horizon(contract.chunking, 10.0).unwrap_err();
    let start_msg = start_err.to_string();
    assert!(
        start_msg.contains("replan_every") && start_msg.contains("fps"),
        "unexpected start error: {start_msg}"
    );
    assert!(validate_chunking_horizon(contract.chunking, 20.0).is_ok());
}

#[test]
fn chunking_commit_gate_selects_current_period_or_skips_when_exhausted() {
    let state_dim = ArmConfig::default().dof;
    let state = vec![0.0f32; state_dim];
    let c0 = make_constant_chunk(state_dim, &[0.05, 0.15, 0.25, 0.35]);
    let origin = Instant::now();
    let period_ns = Duration::from_millis(50).as_nanos();
    let gate_params = CommitGateParams {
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

    // Case 1: planned in period 0, commit_gate runs at 60 ms (period 1) -> submits chunk[1]=0.15.
    let (snap, contract, cfg) = make_chunk_snapshot_and_contract(4, 2, None);
    let (backend, _) = CountingChunkBackend::new(state_dim, 4 * state_dim, vec![c0]);
    let mut prep =
        PreparedPolicy::from_backend(snap, contract, Box::new(backend), &cfg).unwrap();
    prep.plan_chunk_step(&state, None, 0, ChunkSource::from_joint(origin, Some(5)), None)
        .unwrap();
    let decision = prep
        .commit_gate(origin + Duration::from_millis(60), origin, period_ns, None, &gate_params)
        .unwrap();
    match decision {
        CommitGateDecision::Submit { target, commit_period } => {
            assert_eq!(commit_period, 1);
            assert!((target[0] - 0.15).abs() < 1e-6);
        }
        other => panic!("expected Submit for period 1, got {other:?}"),
    }
    assert_eq!(prep.chunk_buffer_len(), 2);

    // Case 2: overrun larger than chunk buffer -> Skip and ring cleared.
    let (snap2, contract2, cfg2) = make_chunk_snapshot_and_contract(2, 2, None);
    let c_short = make_constant_chunk(state_dim, &[0.05, 0.15]);
    let (backend2, _) = CountingChunkBackend::new(state_dim, 2 * state_dim, vec![c_short]);
    let mut prep2 =
        PreparedPolicy::from_backend(snap2, contract2, Box::new(backend2), &cfg2).unwrap();
    prep2
        .plan_chunk_step(&state, None, 0, ChunkSource::from_joint(origin, Some(5)), None)
        .unwrap();
    let decision2 = prep2
        .commit_gate(origin + Duration::from_millis(115), origin, period_ns, None, &gate_params)
        .unwrap();
    assert_eq!(decision2, CommitGateDecision::Skip { commit_period: 2 });
    assert_eq!(prep2.chunk_buffer_len(), 0);
}

