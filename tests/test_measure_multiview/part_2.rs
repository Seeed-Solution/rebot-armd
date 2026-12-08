
impl ArmDriver for QueuedFeedbackArm {
    fn capabilities(&self) -> DriverCapabilities { self.inner.capabilities() }
    fn enable_state(&self) -> EnableState { self.inner.enable_state() }
    fn is_feedback_valid(&self) -> bool { self.inner.is_feedback_valid() }
    fn is_enabled(&self) -> bool { self.inner.is_enabled() }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        self.inner.feedback_ages()
    }
    fn feedback_instants(&self) -> Vec<Option<Instant>> {
        let c = self.ctrl.lock().unwrap();
        c.instants.iter().copied().map(Some).collect()
    }
    fn feedback_seqs(&self) -> Vec<u64> {
        let c = self.ctrl.lock().unwrap();
        c.seqs.to_vec()
    }
    fn feedback_queue_bounds(&self) -> Vec<Option<Instant>> {
        let c = self.ctrl.lock().unwrap();
        c.bounds.iter().copied().map(Some).collect()
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let now = Instant::now();
        let step = {
            let mut c = self.ctrl.lock().unwrap();
            // Release held joint if its unhold deadline arrived.
            if let Some((_, Some(unhold_at))) = c.held_joint {
                if now >= unhold_at {
                    c.held_joint = None;
                }
            }
            let held = c.held_joint.map(|(j, _)| j);
            // Enqueue normal 50 Hz bus replies for unheld joints.
            for j in 0..7 {
                if held != Some(j) {
                    let s = c.applied_step[j];
                    c.rx_queue.push_back((j, s));
                }
            }
            // Move any scheduled queued CAN frames whose delivery time has arrived into rx_queue.
            let mut remaining = VecDeque::new();
            while let Some(ev) = c.pending_rx.pop_front() {
                if now >= ev.deliver_at {
                    c.rx_queue.push_back((ev.joint, ev.step_rad));
                } else {
                    remaining.push_back(ev);
                }
            }
            c.pending_rx = remaining;
            // Bounded drain, stamped at decode time (just like DamiaoArmDriver::read_joint_states).
            for _ in 0..c.drain_limit {
                let attempt = Instant::now();
                let Some((j, step_rad)) = c.rx_queue.pop_front() else {
                    c.rx_empty = attempt;
                    break;
                };
                c.applied_step[j] = step_rad;
                c.instants[j] = Instant::now();
                c.seqs[j] = c.seqs[j].wrapping_add(1);
                c.bounds[j] = c.rx_empty;
            }
            c.applied_step
        };
        let mut s = self.inner.read_joint_states()?;
        for (i, js) in s.iter_mut().enumerate().take(7) {
            js.position += step[i];
        }
        Ok(s)
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        self.inner.read_cached_joint_states_into(out)?;
        let step = self.ctrl.lock().unwrap().applied_step;
        for (i, js) in out.iter_mut().enumerate().take(7) {
            js.position += step[i];
        }
        Some(())
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> { self.inner.write_joint_targets(targets) }
    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> { self.inner.set_torque(enabled) }
    fn supports_rt_executor(&self) -> Result<(), &'static str> { self.inner.supports_rt_executor() }
    fn rt_ext(&self) -> Option<&dyn armd::driver::rt_contract::RtDriverExt> { self.inner.rt_ext() }
    fn rt_ext_mut(&mut self) -> Option<&mut dyn armd::driver::rt_contract::RtDriverExt> { self.inner.rt_ext_mut() }
    armd::ext_accessors!(joint_mode);
}
impl armd::driver::JointModeExt for QueuedFeedbackArm {
    fn supports_mit_mode_switch(&self) -> bool { false }
    fn set_joint_modes(&mut self, modes: &[JointMode], hold: &[JointTarget]) -> Result<(), ArmDriverError> { self.inner.set_joint_modes(modes, hold) }
}

async fn rig_with_driver(config: ArmConfig, driver: Box<dyn ArmDriver>) -> Rig {
    let mut config = config;
    config.lease_timeout_ms = config.lease_timeout_ms.max(120_000);
    let (cam, _, look) = geometry(&config);
    let sup = Arc::new(ArmSupervisor::new(config).with_driver(driver));
    {
        let mut inner = sup.inner().write().await;
        inner.commanded_positions = START.to_vec();
        inner.measured_positions = START.to_vec();
        inner.target_positions = START.to_vec();
    }
    let scene = Scene::new(0.0, vec![BoxObj { xy: [look[0], look[1]], yaw: 0.3, size: [0.05, 0.03, HEIGHT] }]);
    let vision = Arc::new(FakeVision { sup: sup.clone(), cam, scene: Arc::new(scene), hide_after_start: AtomicBool::new(false), frame: AtomicU64::new(0),
        snapshots: AtomicU64::new(0), snapshot_delay_ms: AtomicU64::new(0), trigger_delay_ms: AtomicU64::new(0), freeze_snapshot: AtomicBool::new(false),
        shake_on_snapshot: Mutex::new(None), shake_on_gray_trigger: Mutex::new(None), clock: Mutex::new(None), snapshot: Mutex::new(None), served: Mutex::new(Vec::new()),
        rot_err: Mutex::new(0.0), markers: Mutex::new(Vec::new()), aruco: AtomicBool::new(false),
        gray: AtomicBool::new(true), instance_id: Mutex::new("rv-fb-1".into()), gray_ring: Mutex::new(VecDeque::new()),
        gray_fetches: AtomicU64::new(0), gray_fetch_delay_ms: AtomicU64::new(0), gray_fail_queue: Mutex::new(VecDeque::new()),
        gray_fail_after_start: Mutex::new(None), on_gray_fetch: Mutex::new(None),
        gray_trigger_timeouts: AtomicU64::new(0), on_gray_trigger_timeout: Mutex::new(None),
        hold_supported: AtomicBool::new(true), holds: AtomicU64::new(0), releases: Mutex::new(Vec::new()), held: AtomicBool::new(false),
        hold_restart_after: AtomicU64::new(0), release_args: Mutex::new(Vec::new()), hold_clients: Mutex::new(Vec::new()), on_trigger: Mutex::new(None), contours: AtomicBool::new(false) });
    let exec = sup
        .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .expect("start RT executor");
    let deps = GraspDeps { source: vision.clone(), setup_path: None };
    let router = armd::api::create_router_with(sup.clone(), armd::api::proxy::DetectorUpstream::parse("http://127.0.0.1:9").unwrap(), deps, armd::OperatorAuth::disabled());
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server = tokio::spawn(async move { let _ = axum::serve(listener, router).await; });
    let (mut ws, generation) = common::controller(addr).await;
    let epoch = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    let ack = common::rpc(&mut ws, generation, epoch, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let epoch = sup.fresh_snapshot(None).await.unwrap().obs.epoch_id;
    Rig { sup, vision, ws, generation, epoch, _exec: Some(exec), server }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn gray_sample_b_waits_for_staggered_joint_update_and_rejects_cached_or_stale() {
    // 1. Pre-fence queued CAN frame (old 0-step pose) delivered 25 ms AFTER the fence (advancing
    //    seq by +1 with a post-fence decode timestamp), followed by the genuine post-fence frame
    //    (+8 mrad step on J5) at 90 ms (seq +2). A timestamp-only fence would accept the queued
    //    pre-fence frame and miss the move; requiring seq +2 catches J5 -> MOVED.
    {
        let inner_arm = common::TestArm::new();
        inner_arm.0.lock().unwrap().q = START;
        let ctrl = Arc::new(Mutex::new(FeedbackControl::new(Instant::now())));
        let drv = QueuedFeedbackArm { inner: inner_arm, ctrl: ctrl.clone() };
        let mut r = rig_with_driver(ArmConfig::rebot_dm(), Box::new(drv)).await;
        let ctrl_cb = ctrl.clone();
        *r.vision.on_gray_fetch.lock().unwrap() = Some(Box::new(move || {
            let t = Instant::now();
            let mut c = ctrl_cb.lock().unwrap();
            let prev_step = c.applied_step[4];
            c.held_joint = Some((4, Some(t + Duration::from_millis(120))));
            c.pending_rx.push_back(ScheduledRxFrame { deliver_at: t + Duration::from_millis(25), joint: 4, step_rad: prev_step });
            c.pending_rx.push_back(ScheduledRxFrame { deliver_at: t + Duration::from_millis(90), joint: 4, step_rad: prev_step + 0.008 });
        }));
        let ack = r.start(json!({"pose_refine": "off"})).await;
        let id = ack["action_id"].as_u64().unwrap_or_else(|| panic!("{ack}"));
        let a = r.wait(id, 60.0).await;
        assert_eq!((a["state"].as_str(), a["code"].as_str()), (Some("failed"), Some("MOVED")), "{a}");
        assert!(a["message"].as_str().unwrap().contains("J5"), "{a}");
    }

    // 2. Only ONE pre-fence queued frame arrives after the fence (seq +1, fresh decode timestamp),
    //    and no second post-fence update arrives within 500 ms -> fails STALE_TELEMETRY.
    {
        let inner_arm = common::TestArm::new();
        inner_arm.0.lock().unwrap().q = START;
        let ctrl = Arc::new(Mutex::new(FeedbackControl::new(Instant::now())));
        let drv = QueuedFeedbackArm { inner: inner_arm, ctrl: ctrl.clone() };
        let mut r = rig_with_driver(ArmConfig::rebot_dm(), Box::new(drv)).await;
        let ctrl_cb = ctrl.clone();
        *r.vision.on_gray_fetch.lock().unwrap() = Some(Box::new(move || {
            let t = Instant::now();
            let mut c = ctrl_cb.lock().unwrap();
            let prev_step = c.applied_step[4];
            c.held_joint = Some((4, None));
            c.pending_rx.push_back(ScheduledRxFrame { deliver_at: t + Duration::from_millis(25), joint: 4, step_rad: prev_step });
        }));
        let ack = r.start(json!({"label": "box", "speed_scale": 0.5})).await;
        let id = ack["action_id"].as_u64().unwrap_or_else(|| panic!("{ack}"));
        let a = r.wait(id, 60.0).await;
        assert_eq!((a["state"].as_str(), a["code"].as_str()), (Some("failed"), Some("STALE_TELEMETRY")), "{a}");
    }

    // 3. Staggered 2nd post-fence update for J5 arrives at 80 ms with 0 step -> waits and succeeds,
    //    recording feedback_wait_b_ms >= 50 ms.
    {
        let inner_arm = common::TestArm::new();
        inner_arm.0.lock().unwrap().q = START;
        let ctrl = Arc::new(Mutex::new(FeedbackControl::new(Instant::now())));
        let drv = QueuedFeedbackArm { inner: inner_arm, ctrl: ctrl.clone() };
        let mut r = rig_with_driver(ArmConfig::rebot_dm(), Box::new(drv)).await;
        let fired = Arc::new(AtomicBool::new(false));
        let ctrl_cb = ctrl.clone();
        let fired_cb = fired.clone();
        *r.vision.on_gray_fetch.lock().unwrap() = Some(Box::new(move || {
            if !fired_cb.swap(true, Ordering::SeqCst) {
                let t = Instant::now();
                let mut c = ctrl_cb.lock().unwrap();
                c.held_joint = Some((4, Some(t + Duration::from_millis(120))));
                c.pending_rx.push_back(ScheduledRxFrame { deliver_at: t + Duration::from_millis(25), joint: 4, step_rad: 0.0 });
                c.pending_rx.push_back(ScheduledRxFrame { deliver_at: t + Duration::from_millis(80), joint: 4, step_rad: 0.0 });
            }
        }));
        let ack = r.start(json!({"label": "box", "speed_scale": 0.5})).await;
        let id = ack["action_id"].as_u64().unwrap_or_else(|| panic!("{ack}"));
        let a = r.wait(id, 150.0).await;
        assert_eq!(a["state"], "done", "{a}");
        let wait_b = a["measurement"]["views"][0]["feedback_wait_b_ms"].as_f64().unwrap();
        assert!(wait_b >= 50.0, "expected staggered wait >= 50 ms, got {wait_b}");
    }

    // 4. Frozen J3 feedback delivers 0 updates after fetch -> fails STALE_TELEMETRY.
    {
        let inner_arm = common::TestArm::new();
        inner_arm.0.lock().unwrap().q = START;
        let ctrl = Arc::new(Mutex::new(FeedbackControl::new(Instant::now())));
        let drv = QueuedFeedbackArm { inner: inner_arm, ctrl: ctrl.clone() };
        let mut r = rig_with_driver(ArmConfig::rebot_dm(), Box::new(drv)).await;
        let ctrl_cb = ctrl.clone();
        *r.vision.on_gray_fetch.lock().unwrap() = Some(Box::new(move || {
            ctrl_cb.lock().unwrap().held_joint = Some((2, None));
        }));
        let ack = r.start(json!({"label": "box", "speed_scale": 0.5})).await;
        let id = ack["action_id"].as_u64().unwrap_or_else(|| panic!("{ack}"));
        let a = r.wait(id, 60.0).await;
        assert_eq!((a["state"].as_str(), a["code"].as_str()), (Some("failed"), Some("STALE_TELEMETRY")), "{a}");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn gray_sample_b_rejects_two_old_replies_drained_after_the_fence() {
    // At the fence the RX queue already holds a backlog: filler replies of other joints and two
    // OLD replies of J5, which then stays silent. The bounded drain (8 frames per tick, 6 fresh
    // replies arrive per tick) decodes the backlog over several ticks after the fence, so J5's
    // decode stamps are post-fence and its counter advances by 2. Neither proves a post-fence
    // sample: with no fresh J5 reply the capture must fail STALE_TELEMETRY.
    let inner_arm = common::TestArm::new();
    inner_arm.0.lock().unwrap().q = START;
    let ctrl = Arc::new(Mutex::new(FeedbackControl::new(Instant::now())));
    let drv = QueuedFeedbackArm { inner: inner_arm, ctrl: ctrl.clone() };
    let mut r = rig_with_driver(ArmConfig::rebot_dm(), Box::new(drv)).await;
    let ctrl_cb = ctrl.clone();
    *r.vision.on_gray_fetch.lock().unwrap() = Some(Box::new(move || {
        let mut c = ctrl_cb.lock().unwrap();
        let old = c.applied_step[4];
        c.held_joint = Some((4, None));
        c.drain_limit = 8;
        for k in 0..20 {
            let j = [0, 1, 2, 3, 5, 6][k % 6];
            let s = c.applied_step[j];
            c.rx_queue.push_back((j, s));
        }
        c.rx_queue.push_back((4, old));
        c.rx_queue.push_back((4, old));
    }));
    let ack = r.start(json!({"label": "box", "speed_scale": 0.5})).await;
    let id = ack["action_id"].as_u64().unwrap_or_else(|| panic!("{ack}"));
    let a = r.wait(id, 60.0).await;
    assert_eq!((a["state"].as_str(), a["code"].as_str()), (Some("failed"), Some("STALE_TELEMETRY")), "{a}");
    let c = ctrl.lock().unwrap();
    assert!(c.seqs[4] >= 3, "both old J5 replies were decoded after the fence: seq {}", c.seqs[4]);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn gray_trigger_timeout_resamples_sample_a() {
    let inner_arm = common::TestArm::new();
    inner_arm.0.lock().unwrap().q = START;
    let ctrl = Arc::new(Mutex::new(FeedbackControl::new(Instant::now())));
    let drv = QueuedFeedbackArm { inner: inner_arm, ctrl: ctrl.clone() };
    let mut r = rig_with_driver(ArmConfig::rebot_dm(), Box::new(drv)).await;

    // First gray trigger times out while J4 shifts +6 mrad (above the 2 mrad pose_refine=off
    // bracket limit); second trigger succeeds at the shifted pose. Keeping sample A from the
    // first attempt would fail MOVED or record the pre-timeout pose in bracket_rad[0].
    let shift = 0.006f32;
    r.vision.gray_trigger_timeouts.store(1, Ordering::SeqCst);
    let ctrl_cb = ctrl.clone();
    *r.vision.on_gray_trigger_timeout.lock().unwrap() = Some(Box::new(move || {
        ctrl_cb.lock().unwrap().applied_step[3] = shift;
    }));

    let ack = r.start(json!({"label": "box", "pose_refine": "off", "speed_scale": 0.5})).await;
    let id = ack["action_id"].as_u64().unwrap_or_else(|| panic!("{ack}"));
    let a = r.wait(id, 120.0).await;
    assert_eq!(a["state"], "done", "{a}");
    let v0 = &a["measurement"]["views"][0];
    let a_j4 = v0["bracket_rad"][0][3].as_f64().unwrap();
    let b_j4 = v0["bracket_rad"][1][3].as_f64().unwrap();
    let expected = f64::from(START[3] + shift);
    assert!((a_j4 - expected).abs() < 1e-4, "expected second sample A ({expected}), got {a_j4}");
    assert!((b_j4 - expected).abs() < 1e-4, "expected sample B ({expected}), got {b_j4}");
    let spread_mrad = v0["snapshot_tries_mrad"][0].as_f64().unwrap();
    assert!(spread_mrad < 0.2, "expected near-zero spread on retaken bracket, got {spread_mrad}");
}

#[test]
fn malformed_gray_descriptor_does_not_select_gray() {
    let mode = |gray_frames: Option<serde_json::Value>| {
        let mut v = json!({"mode": "yolo", "per_request_pipelines": true, "available": {"yolo": true, "gray": true}});
        if let Some(g) = gray_frames { v["gray_frames"] = g; }
        armd::grasp::ModeInfo::parse(Some(&v))
    };
    let good = json!({"encoding": "RGF1", "format": "gray8", "width": 640, "height": 360, "stride": 640,
        "frame_size": [640, 640], "crop": [0, 140, 640, 360], "ring": 4});
    assert_eq!(mm::select_frame_source(&mode(Some(good.clone()))), mm::FrameSource::Gray);
    // Absent descriptor (older provider advertising available.gray only): gray with the fixed v1 contract.
    assert_eq!(mm::select_frame_source(&mode(None)), mm::FrameSource::Gray);
    let mut bad = good.clone();
    bad["crop"] = json!([0, 140, 640]);
    assert_eq!(mm::select_frame_source(&mode(Some(bad))), mm::FrameSource::Snapshot);
    let mut bad = good.clone();
    bad["width"] = json!("640");
    assert_eq!(mm::select_frame_source(&mode(Some(bad))), mm::FrameSource::Snapshot);
    assert_eq!(mm::select_frame_source(&mode(Some(json!("RGF1")))), mm::FrameSource::Snapshot);
    for wrong in [json!("false"), json!(0), json!(null)] {
        let mut bad = good.clone();
        bad["exposure_qualified"] = wrong;
        assert_eq!(mm::select_frame_source(&mode(Some(bad))), mm::FrameSource::Snapshot);
    }
    let mut qualified = good.clone();
    qualified["exposure_qualified"] = json!(true);
    assert_eq!(mm::select_frame_source(&mode(Some(qualified))), mm::FrameSource::Gray);
    let mut unsupported = good;
    unsupported["stride"] = json!(704);
    assert_eq!(mm::select_frame_source(&mode(Some(unsupported))), mm::FrameSource::Snapshot);
    let mut remote = mode(None);
    remote.upstream_loopback = false;
    assert_eq!(mm::select_frame_source(&remote), mm::FrameSource::Snapshot);
}

/// TestArm whose feedback looks fresh (age 0) but, once `frozen`, reports the same per-joint
/// sequence counters: the supervisor keeps re-reading a cached sample.
struct FrozenFeedbackArm { inner: common::TestArm, frozen: Arc<AtomicBool>, seq: u64 }

impl ArmDriver for FrozenFeedbackArm {
    fn capabilities(&self) -> DriverCapabilities { self.inner.capabilities() }
    fn enable_state(&self) -> EnableState { self.inner.enable_state() }
    fn is_feedback_valid(&self) -> bool { true }
    fn is_enabled(&self) -> bool { self.inner.is_enabled() }
    fn feedback_ages(&self) -> Vec<Option<Duration>> { self.inner.feedback_ages() }
    fn feedback_seqs(&self) -> Vec<u64> { vec![self.seq; 7] }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        self.inner.read_cached_joint_states_into(out)
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        if !self.frozen.load(Ordering::SeqCst) { self.seq += 1; }
        self.inner.read_joint_states()
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> { self.inner.write_joint_targets(targets) }
    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> { self.inner.set_torque(enabled) }
    fn supports_rt_executor(&self) -> Result<(), &'static str> { self.inner.supports_rt_executor() }
    fn rt_ext(&self) -> Option<&dyn armd::driver::rt_contract::RtDriverExt> { self.inner.rt_ext() }
    fn rt_ext_mut(&mut self) -> Option<&mut dyn armd::driver::rt_contract::RtDriverExt> { self.inner.rt_ext_mut() }
    armd::ext_accessors!(joint_mode);
}
impl armd::driver::JointModeExt for FrozenFeedbackArm {
    fn supports_mit_mode_switch(&self) -> bool { false }
    fn set_joint_modes(&mut self, modes: &[JointMode], hold: &[JointTarget]) -> Result<(), ArmDriverError> { self.inner.set_joint_modes(modes, hold) }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn cached_feedback_without_new_samples_never_counts_as_still() {
    // feedback within the freshness bound but no new sample (sequence counters stand still): the
    // start view's still window never fills, so FEEDBACK_SLOW (not NOT_SETTLED: nothing was seen
    // moving) without any trigger, with the per-joint update counts
    for gray in [false, true] {
        let frozen = Arc::new(AtomicBool::new(false));
        let d = FrozenFeedbackArm { inner: common::TestArm::new(), frozen: frozen.clone(), seq: 0 };
        let mut r = rig_with_driver(ArmConfig::rebot_dm(), Box::new(d)).await;
        r.vision.gray.store(gray, Ordering::SeqCst);
        frozen.store(true, Ordering::SeqCst);
        let ack = r.start(json!({"label": "box"})).await;
        let id = ack["action_id"].as_u64().unwrap_or_else(|| panic!("{ack}"));
        let a = r.wait(id, 30.0).await;
        assert_eq!((a["state"].as_str(), a["code"].as_str()), (Some("failed"), Some("FEEDBACK_SLOW")), "gray {gray}: {a}");
        assert!(a["message"].as_str().unwrap().contains("0 of 10 samples") && a["message"].as_str().unwrap().contains("J1 0 (0"), "{a}");
        let s = &a["measurement"]["settle"];
        assert_eq!((s["code"].as_str(), s["window_samples"].as_u64(), s["joints"].as_array().map(Vec::len)), (Some("FEEDBACK_SLOW"), Some(0), Some(6)), "{a}");
        assert!(s["joints"].as_array().unwrap().iter().all(|j| j["updates"] == 0), "{a}");
        assert_eq!(r.vision.frame.load(Ordering::SeqCst), 0, "no trigger while the feedback is cached");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn a_move_and_return_between_the_bracket_samples_fails_moved() {
    // J4 jumps 10 mrad for 80 ms at the start of every trigger (200 ms) and comes back before
    // sample B: the endpoints agree, the joints polled in between do not
    for gray in [false, true] {
        let creep = Arc::new(Mutex::new(Creep::default()));
        let d = CreepArm { inner: common::TestArm::new(), creep: creep.clone() };
        let mut r = rig_driven(ArmConfig::rebot_dm(), false, Some(d)).await;
        r.vision.gray.store(gray, Ordering::SeqCst);
        r.vision.trigger_delay_ms.store(200, Ordering::SeqCst);
        let c = creep.clone();
        *r.vision.on_trigger.lock().unwrap() = Some(Box::new(move || {
            c.lock().unwrap().bump = Some((Instant::now(), Duration::from_millis(80), 0.010));
        }));
        let ack = r.start(json!({"pose_refine": "off"})).await;
        let id = ack["action_id"].as_u64().unwrap_or_else(|| panic!("{ack}"));
        let a = r.wait(id, 60.0).await;
        assert_eq!((a["state"].as_str(), a["code"].as_str()), (Some("failed"), Some("MOVED")), "gray {gray}: {a}");
        let msg = a["message"].as_str().unwrap();
        assert!(msg.contains("J4") && msg.contains("limit 2.0"), "{msg}");
        assert_eq!(r.vision.frame.load(Ordering::SeqCst), mm::SNAPSHOT_TRIES as u64, "gray {gray}");
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn r2_m6_executor_and_legacy_multiview_publish_measurement_before_terminal() {
    // M6: end-to-end 3-view `measure_multiview` through `measure_multiview.rs:2637` on BOTH
    // Legacy and Executor owners: the delivered terminal observation (`TerminalBroadcaster`),
    // `sup.observation().await`, and `sup.get_observation().await` must ALL carry
    // `action.measurement` (height_m within 3 mm of HEIGHT, method == "motion_stereo")
    // BEFORE the terminal is delivered!

    // 1) WS /api/v1/action/measure_multiview on Executor owner
    {
        let mut r = rig(ArmConfig::rebot_dm()).await;
        r.sup.start_dispatcher().unwrap();
        let delivered = Arc::new(Mutex::new(Vec::<armd::ArmObservation>::new()));
        let delivered_sink = Arc::clone(&delivered);
        let _sub = r.sup.test_subscribe_action_terminals(move |obs| {
            delivered_sink.lock().unwrap().push(obs.clone());
            true
        });
        let ack = r.start(json!({"label": "box", "speed_scale": 0.5})).await;
        assert_eq!(ack["type"], "command_ack", "{ack}");
        let id = ack["action_id"].as_u64().unwrap();
        let a = r.wait(id, 120.0).await;
        assert_eq!((a["kind"].as_str(), a["state"].as_str()), (Some("measure_multiview"), Some("done")), "{a}");
        let deadline = Instant::now() + Duration::from_secs(5);
        let term_obs = loop {
            if let Some(obs) = delivered.lock().unwrap().iter().find(|o| o.action.as_ref().is_some_and(|a| a.id == id)).cloned() {
                break obs;
            }
            assert!(Instant::now() < deadline, "legacy terminal observation for {id} not delivered");
            tokio::time::sleep(Duration::from_millis(10)).await;
        };
        let term_m = term_obs
            .action
            .as_ref()
            .and_then(|a| a.measurement.as_ref())
            .expect("legacy terminal observation must carry action.measurement before delivery");
        assert_eq!(term_m["method"], "motion_stereo", "{term_m}");
        let h = term_m["objects"][0]["height_m"].as_f64().unwrap();
        assert!((h - HEIGHT).abs() < 0.003, "legacy height {h}");
        let obs = r.sup.observation().await.unwrap();
        assert_eq!(obs.action.as_ref().and_then(|a| a.measurement.as_ref()), Some(term_m));
    }

    // 2) Executor owner (live RT executor, detached shell, zero SupervisorLock!)
    {
        let mut config = ArmConfig::rebot_dm();
        config.lease_timeout_ms = 600_000;
        let (cam, _, look) = geometry(&config);
        let sup = Arc::new(ArmSupervisor::new(config));
        sup.set_lease_enabled(false).await;
        {
            let mut inner = sup.inner().write().await;
            inner.commanded_positions = START.to_vec();
            inner.measured_positions = START.to_vec();
            inner.target_positions = START.to_vec();
            let s = inner.current_admission_stamp();
            let a = inner.check_admission(s).unwrap();
            armd::SupervisorInner::enable_torque(a).unwrap();
            inner.register_live_connection(77).unwrap();
            inner.tick(0.02);
        }
        sup.start_dispatcher().unwrap();
        let handle = sup
            .start_executor(armd::rt_core::executor::ExecutorConfig::for_tests(
                Duration::from_millis(20),
            ))
            .await
            .unwrap();
        // Attach PR L reply sink hook so begin_executor commits cleanly.
        let sink_terminals = Arc::new(Mutex::new(Vec::<(u64, armd::rt_core::broker::Outcome)>::new()));
        let sink_ref = Arc::clone(&sink_terminals);
        handle.attach_external_reply_sink(Arc::new(move |_cid, reply| {
            if let armd::rt_core::broker::Reply::Terminal { action, outcome, .. } = reply {
                sink_ref.lock().unwrap().push((action.0, outcome));
            }
            armd::rt_core::broker::DeliveryDecision::Delivered
        }));

        let delivered = Arc::new(Mutex::new(Vec::<armd::ArmObservation>::new()));
        let delivered_sink = Arc::clone(&delivered);
        let _sub = sup.test_subscribe_action_terminals(move |obs| {
            delivered_sink.lock().unwrap().push(obs.clone());
            true
        });

        let scene = Scene::new(0.0, vec![BoxObj { xy: [look[0], look[1]], yaw: 0.3, size: [0.05, 0.03, HEIGHT] }]);
        let vision = Arc::new(FakeVision {
            sup: sup.clone(), cam, scene: Arc::new(scene), hide_after_start: AtomicBool::new(false), frame: AtomicU64::new(0),
            snapshots: AtomicU64::new(0), snapshot_delay_ms: AtomicU64::new(0), trigger_delay_ms: AtomicU64::new(0), freeze_snapshot: AtomicBool::new(false),
            shake_on_snapshot: Mutex::new(None), shake_on_gray_trigger: Mutex::new(None), clock: Mutex::new(None), snapshot: Mutex::new(None), served: Mutex::new(Vec::new()),
            rot_err: Mutex::new(0.0), markers: Mutex::new(Vec::new()), aruco: AtomicBool::new(false),
            gray: AtomicBool::new(false), instance_id: Mutex::new("rv-exec-1".into()), gray_ring: Mutex::new(VecDeque::new()),
            gray_fetches: AtomicU64::new(0), gray_fetch_delay_ms: AtomicU64::new(0), gray_fail_queue: Mutex::new(VecDeque::new()),
            gray_fail_after_start: Mutex::new(None), on_gray_fetch: Mutex::new(None),
            gray_trigger_timeouts: AtomicU64::new(0), on_gray_trigger_timeout: Mutex::new(None),
            hold_supported: AtomicBool::new(true), holds: AtomicU64::new(0), releases: Mutex::new(Vec::new()), held: AtomicBool::new(false),
            hold_restart_after: AtomicU64::new(0), release_args: Mutex::new(Vec::new()), hold_clients: Mutex::new(Vec::new()), on_trigger: Mutex::new(None),
            contours: AtomicBool::new(false),
        });

        // Wait for first RT tick to publish so ActionSnapshot succeeds.
        let wait_tick = Instant::now() + Duration::from_secs(5);
        while sup.hub().published_seq() == 0 {
            assert!(Instant::now() < wait_tick, "RT executor never published");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        let mut adm = sup.capture_admission_stamp();
        adm.connection_id = 77;
        let snap = armd::rt_core::requests::actions::ActionSnapshot::capture(
            &sup,
            adm,
            Instant::now() + armd::rt_core::requests::actions::DEFAULT_ACTION_DEADLINE,
        )
        .await
        .unwrap();
        let plan = mm::prepare_from_snapshot(
            &snap,
            &json!({"label": "box", "speed_scale": 0.5}),
            snap.owner.authority.epoch,
        )
        .unwrap();
        let (id, _) = mm::begin_executor(&sup, adm, plan, vision).await.unwrap();

        // Wait for the terminal observation delivered by `TerminalBroadcaster`!
        let deadline = Instant::now() + Duration::from_secs(120);
        let term_obs = loop {
            if let Some(obs) = delivered.lock().unwrap().iter().find(|o| o.action.as_ref().is_some_and(|a| a.id == id)).cloned() {
                break obs;
            }
            assert!(Instant::now() < deadline, "executor terminal observation for {id} not delivered");
            tokio::time::sleep(Duration::from_millis(20)).await;
        };
        let act = term_obs.action.as_ref().expect("terminal action");
        assert_eq!((act.kind.as_str(), act.state.as_str()), ("measure_multiview", "done"), "{act:?}");
        let term_m = act
            .measurement
            .as_ref()
            .expect("M6: executor terminal observation MUST carry action.measurement BEFORE delivery");
        assert_eq!(term_m["method"], "motion_stereo", "{term_m}");
        assert_eq!(term_m["views"].as_array().unwrap().len(), 3);
        let h = term_m["objects"][0]["height_m"].as_f64().unwrap();
        assert!((h - HEIGHT).abs() < 0.003, "executor height {h}");

        // `sup.observation()` and `sup.get_observation()` must ALSO publish the same measurement!
        let obs = sup.observation().await.unwrap();
        assert_eq!(obs.action.as_ref().and_then(|a| a.measurement.as_ref()), Some(term_m));
        let obs2 = sup.get_observation().await;
        assert_eq!(obs2.action.as_ref().and_then(|a| a.measurement.as_ref()), Some(term_m));

        handle.stop_and_join();
    }
}

#[test]
fn object_result_prefers_top_band_for_tall_objects_and_falls_back_to_mid_height() {
    use armd::mview_stereo::footprint::{Footprint, Grade};
    use armd::mview_stereo::ObjectMeasure;

    let make_fp = || Footprint {
        length_m: 0.095,
        width_m: 0.065,
        centroid_m: [0.30, 0.0, 0.06],
        top_z_m: 0.12,
        yaw_deg: 25.0,
        yaw_determinate: true,
        views: vec![0, 1, 2],
        source: "seg_mask",
        length_confidence: Grade::Low,
        width_confidence: Grade::Low,
        view_spans_m: vec![[0.095, 0.065]; 3],
        height_sensitivity_m: [0.06, 0.02],
        max_ray_angle_deg: 35.0,
        rejected: Vec::new(),
        view_shifts_m: vec![[0.0, 0.0]; 3],
        chord_length_m: 0.095,
        chord_width_m: 0.065,
    };
    let make_m = |height_m: f64, footprint_method: &'static str, n_top_band_points: usize| ObjectMeasure {
        centroid_m: [0.30, 0.0, 0.5 * height_m],
        top_z_m: height_m,
        height_m,
        width_m: 0.050,
        length_m: 0.051,
        yaw_deg: 0.0,
        n_points: 40,
        n_edge_points: 20,
        n_top_points: 30,
        reproj_rms_px: 0.2,
        points: Vec::new(),
        top_method: "cluster",
        footprint_method,
        n_top_band_points,
    };

    let fp = Ok(make_fp());
    // Tall object (120 mm) with valid top-band outline -> uses top_band, ignoring smeared mid-height seg_mask.
    let tall_ok = mm::object_result(&make_m(0.12, "top_band", 20), &fp);
    assert_eq!(tall_ok.footprint_source, "top_band");
    assert_eq!(tall_ok.footprint_method, "top_band");
    assert!((tall_ok.m.width_m - 0.050).abs() < 1e-9 && (tall_ok.m.length_m - 0.051).abs() < 1e-9);

    // Tall object (120 mm) with too few top-band points -> falls back to mid-height seg_mask.
    let tall_sparse = mm::object_result(&make_m(0.12, "all_points", 0), &fp);
    assert_eq!(tall_sparse.footprint_source, "seg_mask");
    assert_eq!(tall_sparse.footprint_method, "mid_height");
    assert!((tall_sparse.m.length_m - 0.095).abs() < 1e-9);

    // Low object (34 mm banana) -> keeps mid-height seg_mask.
    let low = mm::object_result(&make_m(0.034, "top_band", 20), &fp);
    assert_eq!(low.footprint_source, "seg_mask");
    assert_eq!(low.footprint_method, "mid_height");
}
