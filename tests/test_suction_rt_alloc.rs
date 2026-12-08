//! Zero-heap-allocation RT proof for suction `EndPointFloorAllowance` verification inside
//! `SupervisorInner::check_measured_start_bridge_rt`.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use armd::chain::{CertCurveKind, EndPointFloorAllowance, WorkspaceEvaluator};
use armd::grasp::suction::SuctionGraspSpec;
use armd::model::ArmConfig;
use armd::motion::{ActionStatus, JointPath};
use armd::SupervisorInner;
use serde_json::json;

struct Counting;

thread_local! {
    static COUNTING_HERE: Cell<bool> = const { Cell::new(false) };
    static ALLOCS_HERE: Cell<usize> = const { Cell::new(0) };
}

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let _ = COUNTING_HERE.try_with(|on| {
            if on.get() {
                let _ = ALLOCS_HERE.try_with(|c| c.set(c.get() + 1));
            }
        });
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        let _ = COUNTING_HERE.try_with(|on| {
            if on.get() {
                let _ = ALLOCS_HERE.try_with(|c| c.set(c.get() + 1));
            }
        });
        unsafe { System.dealloc(ptr, layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let _ = COUNTING_HERE.try_with(|on| {
            if on.get() {
                let _ = ALLOCS_HERE.try_with(|c| c.set(c.get() + 1));
            }
        });
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

fn measure_allocs<R>(f: impl FnOnce() -> R) -> (R, usize) {
    ALLOCS_HERE.with(|c| c.set(0));
    COUNTING_HERE.with(|on| on.set(true));
    let out = f();
    COUNTING_HERE.with(|on| on.set(false));
    let count = ALLOCS_HERE.with(|c| c.get());
    (out, count)
}

#[test]
fn compliant_floor_rt_bridge_check_makes_zero_heap_allocations() {
    let base = ArmConfig::rebot_dm();
    let mut pack = armd::tool::load_tool_file(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/kits/recamera-b601dm/tools/electronic-sucker/tool.json"
    ))
    .unwrap();
    pack.tcp_offset = Some([0.105, 0.0, 0.0]);
    let mut cfg = armd::tool::apply_tool_overlay(&base, &pack).unwrap();
    cfg.active_tool.commissioning_required = false;

    let spec = SuctionGraspSpec::default();
    let lip_pts = spec.compliant_lip_points_end(&cfg.tcp_offset);
    let allowance =
        EndPointFloorAllowance::new(lip_pts, spec.max_bellows_overtravel_m).unwrap();
    if let Some(ws) = cfg.workspace.as_mut() {
        ws.check_points_end_m = lip_pts
            .iter()
            .map(|p| [p[0] as f32, p[1] as f32, p[2] as f32])
            .collect();
    }
    if let Some(grasp) = cfg.grasp.as_mut() {
        grasp.suction = Some(Box::new(spec));
    }

    let mut inner = SupervisorInner::new(cfg.clone());
    // Ready inspect pose inside workspace bounds.
    let start = vec![0.0f32, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0];
    inner.measured_positions = start.clone();
    inner.commanded_positions = start.clone();
    inner.last_action = Some(
        serde_json::from_value::<ActionStatus>(json!({
            "id": 1,
            "kind": "grasp",
            "state": "running",
            "phase": "descend",
            "progress": 0.5,
            "started_at": 0.0
        }))
        .unwrap(),
    );
    let (ws, cam) = {
        let (ws, cam) = inner.workspace_policy().unwrap();
        (ws.clone(), cam.clone())
    };

    let mut q_arr = [0.0f32; 7];
    q_arr.copy_from_slice(&start[..7]);
    let path = JointPath {
        dof: 7,
        arm_dof: 6,
        q: vec![q_arr, q_arr],
        s: vec![0.0, 1.0],
        duration: 0.1,
        power_scale: 1.0,
    };
    let eval = WorkspaceEvaluator::new_with_tcp(&cfg.arm_model, &ws, &cam, cfg.tcp_offset)
        .with_end_point_floor_allowance(Some(allowance));
    let mut cert = eval
        .certify_timed_cartesian_path_from_measured(
            Some(&start),
            &path,
            inner.workspace_revision,
            inner.safety.epoch_id(),
            "plan",
        )
        .expect("certify compliant start pose");
    cert.parent_id = 1;
    cert.child_seq = 1;

    // Warm up internal RT workspace scratch buffers off-RT before switching to RT-owned mode.
    inner
        .check_measured_start_bridge_rt(
            Some(&cert),
            CertCurveKind::Linear,
            &start,
            &start,
            &start,
            Some((1, 1)),
            "descend",
        )
        .expect("warmup compliant bridge check");
    inner.rt_executor_owned = true;

    // 1. Live RT bridge verification with EndPointFloorAllowance: 0 allocations (accepted).
    let ((), allocs_ok) = measure_allocs(|| {
        for _ in 0..50 {
            inner
                .check_measured_start_bridge_rt(
                    Some(&cert),
                    CertCurveKind::Linear,
                    &start,
                    &start,
                    &start,
                    Some((1, 1)),
                    "descend",
                )
                .expect("compliant suction child bridge must pass");
        }
    });
    assert_eq!(
        allocs_ok, 0,
        "accepted compliant-floor RT bridge check must make 0 heap allocations"
    );

    // 2. Live RT refusal when allowance does not match active suction spec: 0 allocations.
    let bad_allowance = EndPointFloorAllowance::new(lip_pts, 0.012).unwrap();
    let mut bad_cert = WorkspaceEvaluator::new_with_tcp(&cfg.arm_model, &ws, &cam, cfg.tcp_offset)
        .with_end_point_floor_allowance(Some(bad_allowance))
        .certify_timed_cartesian_path_from_measured(
            Some(&start),
            &path,
            inner.workspace_revision,
            inner.safety.epoch_id(),
            "plan",
        )
        .expect("certify mismatched allowance");
    bad_cert.parent_id = 1;
    bad_cert.child_seq = 1;
    let (res_refused, allocs_refused) = measure_allocs(|| {
        inner.check_measured_start_bridge_rt(
            Some(&bad_cert),
            CertCurveKind::Linear,
            &start,
            &start,
            &start,
            Some((1, 1)),
            "descend",
        )
    });
    assert!(res_refused.is_err());
    assert_eq!(
        allocs_refused, 0,
        "refused compliant-floor RT bridge check must make 0 heap allocations"
    );

    // 3. Live RT refusal when active action is not grasp/place: 0 allocations.
    inner.last_action = Some(
        serde_json::from_value::<ActionStatus>(json!({
            "id": 2,
            "kind": "move_to",
            "state": "running",
            "phase": "move",
            "progress": 0.5,
            "started_at": 0.0
        }))
        .unwrap(),
    );
    let (res_wrong_action, allocs_wrong_action) = measure_allocs(|| {
        inner.check_measured_start_bridge_rt(
            Some(&cert),
            CertCurveKind::Linear,
            &start,
            &start,
            &start,
            Some((1, 1)),
            "descend",
        )
    });
    assert!(res_wrong_action.is_err());
    assert_eq!(
        allocs_wrong_action, 0,
        "non-grasp/place compliant-floor refusal must make 0 heap allocations"
    );
}
